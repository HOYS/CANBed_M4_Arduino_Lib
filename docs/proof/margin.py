"""Clock tolerance sweep: detune the PCAN's bit rate against the board.

Usage: python margin.py <serial port> <scheme> <board commands> <k_min> <k_max>
  scheme           new  -> PCAN sample point 80 %, SJW = Phase_Seg2
                   pr2  -> PCAN sample point 75 %, SJW = 1.5 % of the bit
                           (PR #2's 3 of 200 TQ)
  board commands   ';' separated can_timing_probe commands, e.g. "n 125000"
                   or "n 125000;q 4 149 50 3" (PR #2's register values)

The rate is 125 kbit/s. The PCAN runs from 80 MHz with a prescaler of 2, so
it has 320 + k TQ per bit and every step of k moves its rate by about
0.31 %. At each step the board sends 200 frames, the PCAN checks every
payload and sends 10 frames back, and the board reports its error counters.
"""
import sys
import threading
import time

import can
import serial

PORT, SCHEME = sys.argv[1], sys.argv[2]
BOARD_CMDS = sys.argv[3].split(";")
K_MIN, K_MAX = int(sys.argv[4]), int(sys.argv[5])
N, RATE, FCLK, BRP = 200, 125000, 80000000, 2

ser = serial.Serial(PORT, 115200, timeout=30)
time.sleep(0.3)
ser.reset_input_buffer()


def board(text):
    """Send one command, return the lines between its echo and 'done'."""
    ser.write((text + "\n").encode())
    out, echoed = [], False
    while True:
        line = ser.readline().decode(errors="replace").strip()
        if line == "":
            raise RuntimeError(f"board did not answer '{text}'")
        if not echoed:
            echoed = line == "> " + text
        elif line == "done":
            return " ".join(out)
        else:
            out.append(line)


def field(text, key):
    for tok in text.split():
        if tok.startswith(key + "="):
            return tok.split("=", 1)[1]
    return "?"


print(f"# scheme={SCHEME} board={BOARD_CMDS} frames per step={N}, {time.strftime('%Y-%m-%d %H:%M')}")
print("# pcan_off = PCAN rate against 125000; board->pcan ok/bad/error frames; pcan->board received of 10;")
print("# CEL/TEC/BO = board error log count, transmit error count, bus-off flag")
print(f"{'k':>3} {'pcan_bps':>10} {'pcan_off':>8} | {'ok':>4} {'bad':>3} {'err_fr':>6} | {'p->b':>4} | {'CEL':>3} {'TEC':>3} {'BO':>2}")
for k in range(K_MIN, K_MAX + 1):
    tq = 320 + k
    if SCHEME == "new":
        tseg2 = round(tq * 0.20)
        sjw = tseg2
    else:
        tseg2 = round(tq * 0.25)
        sjw = max(1, round(tq * 0.015))
    tseg1 = tq - 1 - tseg2
    if tseg1 > 256:                    # PCAN nominal TSEG1 limit
        tseg1 = 256
        tseg2 = tq - 1 - tseg1
        if SCHEME == "new":
            sjw = tseg2
    pcan_bps = FCLK / (BRP * tq)

    cfg = " ".join(board(c) for c in BOARD_CMDS)       # (re)configure the board
    if "CAN_FAIL" in cfg:
        print("board begin failed")
        break

    bus = can.Bus(interface="pcan", channel="PCAN_USBBUS1", fd=True, f_clock=FCLK,
                  nom_brp=BRP, nom_tseg1=tseg1, nom_tseg2=tseg2, nom_sjw=sjw,
                  data_brp=1, data_tseg1=29, data_tseg2=10, data_sjw=10)
    count = dict(ok=0, bad=0, err=0)
    stop = threading.Event()

    def rx():
        while not stop.is_set():
            m = bus.recv(0.05)
            if m is None:
                continue
            if m.is_error_frame:
                count["err"] += 1
            elif m.arbitration_id == 0x300:
                i = m.data[0] | (m.data[1] << 8)
                want = bytes([i & 0xFF, (i >> 8) & 0xFF] + [(i * 7 + j * 13) & 0xFF for j in range(2, 8)])
                count["ok" if bytes(m.data) == want else "bad"] += 1

    t = threading.Thread(target=rx)
    t.start()
    time.sleep(0.3)                    # the PCAN ACKs the frame queued by begin
    board("p")                         # clear the errors logged while nothing ACKed it
    board(f"x {N}")
    time.sleep(0.3)
    for i in range(10):
        try:
            bus.send(can.Message(arbitration_id=0x400 + i, is_extended_id=False,
                                 data=bytes([i, 0x5A, 0xA5, 0x00, 0xFF, 0x0F, 0xF0, i])), timeout=0.2)
        except can.CanError:
            pass
        time.sleep(0.01)
    time.sleep(0.3)
    stop.set()
    t.join()
    bus.shutdown()
    rep = board("r") + " " + board("p")
    print(f"{k:>3} {pcan_bps:>10.1f} {100 * (pcan_bps - RATE) / RATE:>+7.2f}% | {count['ok']:>4} {count['bad']:>3} "
          f"{count['err']:>6} | {field(rep, 'count'):>4} | {field(rep, 'CEL'):>3} {field(rep, 'TEC'):>3} "
          f"{field(rep, 'BO'):>2}", flush=True)
