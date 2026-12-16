"""Measure the CANBed M4's real bit rates with two independent instruments.

Usage: python proof.py <serial port> <scope ip> <output dir> [case filter]
  e.g. python proof.py COM5 10.0.0.150 results

Needs the can_timing_probe sketch on the board, a PCAN-USB FD (python-can),
a Siglent SDS1000X-E scope on the network with CH1 on CAN_H and CH2 on
CAN_L, and a terminated bus. Needs pyserial, python-can and Pillow.

For every case the board sends bursts of one fixed frame (id 0x555, payload
0x55), back to back. That frame has no stuff bits outside the CRC, so its
length in bits is known exactly.

Scope:  the scope is armed on an idle bus and triggers on the first start
        of frame. The bit time is fitted to the spacing of the recessive to
        dominant edges of CAN_H - CAN_L, each spacing being a whole number
        of bits. Only edges the board itself drives are used: for the
        nominal rate, those from the start of frame up to the bit rate
        switch (FD) or up to the ACK slot (classic); for the data rate,
        those inside the data bytes. The PCAN's ACK edge is left out
        because it arrives late (see below). Spacings more than 2 % of a
        bit off a whole number are also left out.
        Screenshots of the same capture are saved with the scope's time
        cursors set on two of those edges a known number of bits apart.
PCAN:   the PCAN stamps each received frame with its own crystal clock
        (1 us steps). Frames sent back to back start one frame length
        apart, plus a small fixed delay: the PCAN's ACK bit arrives late by
        the transceiver delay and the board stretches that bit to follow
        it. Comparing two frame types cancels most of that delay:
          classic:  1 byte and 8 byte frames differ by a known number of
                    nominal bits. The 1 byte payload is chosen so both
                    frames end the same way before the ACK.
          FD data:  32 and 64 byte frames differ by exactly 256 data bits.
          FD nominal: standard and extended id frames differ by exactly
                    19 nominal bits.
        The ACK delay still changes by some tens of ns with the frame
        content, so each comparison is repeated with several payloads.
        The mean is reported, with the spread between payloads as a guide
        to how far to trust it. The PCAN figure is the coarse cross-check;
        the scope is the precise one.
"""
import re
import socket
import sys
import threading
import time

import can
import numpy as np
import serial
from PIL import Image
import io

PORT, SCOPE, OUT = sys.argv[1], sys.argv[2], sys.argv[3]
FILTER = sys.argv[4] if len(sys.argv) > 4 else ""
BURST = 2000
FILLS = [0x55, 0x33, 0x66, 0x5A, 0x35, 0x56]   # no stuff bits in an FD frame

CASES = [  # name, board command, nominal, data (0 = classic)
    ("classic_125k", "n 125000", 125000, 0),
    ("classic_250k", "n 250000", 250000, 0),
    ("classic_500k", "n 500000", 500000, 0),
    ("classic_1M", "n 1000000", 1000000, 0),
    ("fd_500k_2M", "f 500000 2000000", 500000, 2000000),
    ("fd_1M_2M5", "f 1000000 2500000", 1000000, 2500000),
    ("fd_1M_4M", "f 1000000 4000000", 1000000, 4000000),
    ("fd_1M_5M", "f 1000000 5000000", 1000000, 5000000),
    ("fd_250k_3M", "f 250000 3000000", 250000, 3000000),
]

log_lines = []


def log(text=""):
    print(text, flush=True)
    log_lines.append(text)


# ---------------------------------------------------------------- board

class Board:
    def __init__(self, port):
        self.s = serial.Serial(port, 115200, timeout=30)
        time.sleep(0.3)
        self.s.reset_input_buffer()

    def cmd(self, text):
        """Send one command, return the lines between its echo and 'done'."""
        self.s.write((text + "\n").encode())
        out, echoed = [], False
        while True:
            line = self.s.readline().decode(errors="replace").strip()
            if line == "":
                raise RuntimeError(f"board did not answer '{text}'")
            if not echoed:
                echoed = line == "> " + text      # skip anything left from before
            elif line == "done":
                return out
            else:
                out.append(line)


# ---------------------------------------------------------------- PCAN

PCAN_CLOCKS = [80000000, 60000000, 40000000, 30000000, 24000000, 20000000]
NOM = dict(brp=1024, t1=256, t2=128, sjw=128)
DAT = dict(brp=1024, t1=32, t2=16, sjw=16)


def pcan_timing(fclk, rate, sp, lim, tq_min):
    best = None
    for brp in range(1, lim["brp"] + 1):
        tq = round(fclk / (brp * rate))
        if tq < tq_min:
            break
        if tq > 1 + lim["t1"] + lim["t2"]:
            continue
        t2 = min(max(1, round(tq * (1 - sp))), lim["t2"])
        t1 = tq - 1 - t2
        if t1 > lim["t1"]:
            t1 = lim["t1"]
            t2 = tq - 1 - t1
        if t1 < 1 or t2 < 1 or t2 > lim["t2"]:
            continue
        err = abs(fclk / (brp * tq) - rate) / rate * 1e6
        if best is None or err < best[0] - 0.5:
            best = (err, brp, t1, t2, min(t2, lim["sjw"], t1))
    return best


def open_pcan(nom, dat):
    """PCAN in FD mode with exact rates, 80 % / 75 % sample points."""
    best = None
    for fclk in PCAN_CLOCKS:
        n = pcan_timing(fclk, nom, 0.80, NOM, 8)
        d = pcan_timing(fclk, dat, 0.75, DAT, 5)
        if n and d and (best is None or max(n[0], d[0]) < best[0] - 0.5):
            best = (max(n[0], d[0]), fclk, n, d)
    _, fclk, n, d = best
    bus = can.Bus(interface="pcan", channel="PCAN_USBBUS1", fd=True, f_clock=fclk,
                  nom_brp=n[1], nom_tseg1=n[2], nom_tseg2=n[3], nom_sjw=n[4],
                  data_brp=d[1], data_tseg1=d[2], data_tseg2=d[3], data_sjw=d[4])
    info = (f"PCAN clock {fclk / 1e6:.0f} MHz, nominal brp/tseg1/tseg2/sjw "
            f"{n[1]}/{n[2]}/{n[3]}/{n[4]}, data {d[1]}/{d[2]}/{d[3]}/{d[4]}")
    return bus, info


class Receiver:
    def __init__(self, bus):
        self.bus, self.frames, self.errors = bus, [], 0
        self.stop = threading.Event()
        self.t = threading.Thread(target=self.run, daemon=True)
        self.t.start()

    def run(self):
        while not self.stop.is_set():
            m = self.bus.recv(0.05)
            if m is None:
                continue
            if m.is_error_frame:
                self.errors += 1
            else:
                self.frames.append((m.timestamp, m.arbitration_id, bytes(m.data), m.is_fd, m.bitrate_switch))

    def take(self):
        time.sleep(0.4)
        got, self.frames = self.frames, []
        return got

    def close(self):
        self.stop.set()
        self.t.join()


def classic_frame_bits(can_id, data):
    """Classic frame with an 11 bit id. Returns (bits from one start of frame
    to the next when sent back to back, bits from the last falling edge to
    the ACK slot)."""
    bits = [0] + [(can_id >> i) & 1 for i in range(10, -1, -1)] + [0, 0, 0]
    bits += [(len(data) >> i) & 1 for i in range(3, -1, -1)]
    for byte in data:
        bits += [(byte >> i) & 1 for i in range(7, -1, -1)]
    crc = 0
    for b in bits:
        top = ((crc >> 14) & 1) ^ b
        crc = (crc << 1) & 0x7FFF
        if top:
            crc ^= 0x4599
    bits += [(crc >> i) & 1 for i in range(14, -1, -1)]
    wire, run = [], 0
    for b in bits:
        run = run + 1 if wire and b == wire[-1] else 1
        wire.append(b)
        if run == 5:              # a stuff bit of the opposite level follows
            wire.append(1 - b)
            run = 1
    wire.append(1)                # CRC delimiter
    last_fall = max(i for i in range(1, len(wire)) if wire[i - 1] == 1 and wire[i] == 0)
    # ACK, ACK delimiter, 7 EOF, 3 intermission
    return len(wire) + 1 + 1 + 7 + 3, len(wire) - last_fall


def spacing(frames, can_id, payload):
    """Mean spacing of back to back frames, from PCAN timestamps."""
    ts = [f[0] for f in frames if f[1] == can_id and f[2] == payload]
    d = sorted(b - a for a, b in zip(ts, ts[1:]))
    if len(d) < 100:
        return None, len(ts), 0
    floor = d[len(d) // 20]                       # back to back spacing (5th percentile)
    # Drop the ones with a gap before them. Timestamps come in 1 us steps, so
    # allow more than one step above the floor.
    good = [x for x in d if x < floor + max(1.5e-6, 0.002 * floor)]
    return sum(good) / len(good), len(ts), len(good)


# ---------------------------------------------------------------- scope

class Scope:
    def __init__(self, host):
        self.s = socket.create_connection((host, 5025), timeout=20)

    def cmd(self, c):
        self.s.sendall((c + "\n").encode())
        if "?" in c:
            buf = b""
            while not buf.endswith(b"\n"):
                buf += self.s.recv(65536)
            return buf.decode(errors="replace").strip()
        time.sleep(0.05)

    def num(self, query, key):
        return float(re.search(key + r" ([-+0-9.Ee]+)", self.cmd(query)).group(1))

    def wave(self, ch):
        vdiv = self.num(f"{ch}:VDIV?", "VDIV")
        ofst = self.num(f"{ch}:OFST?", "OFST")
        self.s.sendall(f"{ch}:WF? DAT2\n".encode())
        buf = bytearray()
        while b"#9" not in buf:
            buf += self.s.recv(65536)
        i = buf.index(b"#9")
        n = int(buf[i + 2:i + 11])
        data = buf[i + 11:]
        while len(data) < n + 2:
            data += self.s.recv(1 << 20)
        return np.frombuffer(bytes(data[:n]), dtype=np.int8) * (vdiv / 25.0) - ofst

    def screenshot(self, path):
        self.s.sendall(b"SCDP\n")
        buf = b""
        while len(buf) < 6:
            buf += self.s.recv(65536)
        size = int.from_bytes(buf[2:6], "little")
        while len(buf) < size:
            buf += self.s.recv(1 << 20)
        Image.open(io.BytesIO(buf[:size])).save(path, optimize=True)


def tdiv_near(seconds):
    steps = [m * 10.0 ** e for e in range(-9, 0) for m in (1, 2, 5)]
    return min(steps, key=lambda v: abs(v - seconds))


def fit(intervals, t0, maxk):
    """Bit time from intervals that are each a whole number of bits."""
    iv = np.asarray(intervals)
    t = t0
    for strict in (False, False, True, True, True):
        k = np.round(iv / t)
        resid = np.abs(iv - k * t)
        if strict:      # within 2 % of a bit (at most 30 ns, at least 8 ns)
            ok = resid < max(min(0.02 * t, 30e-9), 8e-9)
        else:           # first passes: the clock itself may be up to 2 % off
            ok = resid < 0.02 * k * t + 8e-9
        ok &= (k >= 1) & (k <= maxk)
        if not ok.any():
            return None, 0
        t = iv[ok].sum() / k[ok].sum()
    return t, int(k[ok].sum())


def scope_measure(scope, board, name, nom, dat):
    """Arm on an idle bus, start a burst, measure bit times, save a screenshot."""
    tn = 1.0 / nom
    capture = min(tdiv_near(400 * tn), 500e-6)    # 7 ms at most: 3.5 M points per channel
    scope.cmd("DCST OFF")                         # no serial decode overlay
    scope.cmd("CRMS OFF")
    scope.cmd("TRSE EDGE,SR,C1,HT,OFF")
    scope.cmd("C1:TRSL POS")
    scope.cmd("C1:TRLV 3.1V")
    scope.cmd(f"TDIV {capture:.3E}")
    scope.cmd(f"TRDL {-6 * capture:.4E}")         # trigger one division from the left
    scope.cmd("TRMD SINGLE")
    time.sleep(1.0)
    result = []
    t = threading.Thread(target=lambda: result.extend(board.cmd(f"b {BURST} 32")))
    t.start()
    for _ in range(100):
        if "Stop" in scope.cmd("SAST?"):
            break
        time.sleep(0.2)
    t.join()
    sara = scope.num("SARA?", "SARA")
    scope.cmd("WFSU SP,0,NP,0,FP,0")
    h, l = scope.wave("C1"), scope.wave("C2")
    n = min(len(h), len(l))
    d = h[:n] - l[:n]
    mid = (d.max() + d.min()) / 2
    k = np.nonzero((d[:-1] < mid) & (d[1:] >= mid))[0]      # recessive -> dominant
    edges = (k + (mid - d[k]) / (d[k + 1] - d[k])) / sara   # interpolated crossings
    if len(edges) < 20:
        raise RuntimeError(f"{name}: only {len(edges)} edges captured, did the scope trigger?")
    out = {"points": n, "sara": sara, "edges": len(edges)}

    # A frame starts at the first edge and after every gap of more than 9.5
    # bits (ACK to the next start of frame is 11 bits). The frame is id 0x555,
    # payload 0x55: 8 bytes classic, 32 bytes FD.
    gaps = np.nonzero(np.diff(edges) > 9.5 * tn)[0]
    starts = np.concatenate(([edges[0]], edges[gaps + 1]))
    ack_bit = classic_frame_bits(0x555, bytes([0x55] * 8))[0] - 12
    nom_iv, dat_iv = [], []
    for t0 in starts:
        # bit 12 has an edge in both frame types: a first estimate of the bit time
        e12 = edges[np.argmin(np.abs(edges - (t0 + 12 * tn)))]
        t_est = (e12 - t0) / 12
        if abs(t_est - tn) > 0.02 * tn:
            continue                              # frame cut off by the end of the capture
        t_data = t_est * nom / dat if dat else 0
        if dat:
            n_end = t0 + 15.5 * t_est                       # before the bit rate switch
            d_lo, d_hi = t0 + 17.5 * t_est, t0 + 17 * t_est + 260 * t_data
            if d_hi > edges[-1]:
                continue
            sel = edges[(edges > d_lo) & (edges < d_hi)]
            dat_iv.append(np.diff(sel))
        else:
            n_end = t0 + (ack_bit - 0.5) * t_est            # before the ACK slot
            if n_end > edges[-1]:
                continue
        sel = edges[(edges > t0 - 0.25 * t_est) & (edges < n_end)]
        nom_iv.append(np.diff(sel))
    out["frames"] = len(nom_iv)
    out["tn"], out["tn_bits"] = fit(np.concatenate(nom_iv), tn, 8)
    if dat:
        out["td"], out["td_bits"] = fit(np.concatenate(dat_iv), 1.0 / dat, 6)
    if out["tn"] is None or (dat and out["td"] is None):
        raise RuntimeError(f"{name}: could not fit a bit time to the scope capture")
    # Screenshots: zoom into the stopped capture and put the scope's two time
    # cursors on measured edges a known number of bits apart, so the screen
    # shows the interval and 1 / interval.
    trig = edges[0]                               # start of the first frame
    out["shots"] = []

    def shot(tag, zoom, centre, first, bits, bit_time):
        e1 = edges[np.argmin(np.abs(edges - first))]
        e2 = edges[np.argmin(np.abs(edges - (e1 + bits * bit_time)))]
        scope.cmd(f"TDIV {zoom:.3E}")
        scope.cmd(f"TRDL {-centre:.4E}")          # screen centre, after the trigger
        time.sleep(2.0)                           # the scope must finish zooming first
        scope.cmd("CRMS MANUAL")
        scope.cmd(f"C1:CRST HREF,{e1 - trig:.6E}S,HDIF,{e2 - trig:.6E}S")
        time.sleep(3.0)                           # let the on-screen delay readout clear
        shown = float(re.search(r"HREL,([-+0-9.Ee]+)s", scope.cmd("C1:CRVA? HREL")).group(1))
        scope.screenshot(f"{OUT}/scope_{name}_{tag}.png")
        out["shots"].append((tag, zoom, bits, e2 - e1, shown))

    shot("nominal", tdiv_near(tn), 6 * tdiv_near(tn), trig, 12, out["tn"])
    if dat:
        td = out["td"]
        zoom = min(v for v in (m * 10.0 ** e for e in range(-9, 0) for m in (1, 2, 5)) if v >= 0.39 * tn)
        # first edge after the bit rate switch and the DLC, then about 3 nominal bits of data
        shot("data", zoom, 19 * tn, trig + 17.06 * tn + 5 * td, 2 * int(3 * tn / (2 * td)), td)
    scope.cmd("CRMS OFF")
    scope.cmd(f"TDIV {capture:.3E}")
    scope.cmd("TRDL 0")
    scope.cmd("TRMD AUTO")
    return out


# ---------------------------------------------------------------- run

def ppm(measured, nominal):
    return (measured - nominal) / nominal * 1e6


def main():
    board = Board(PORT)
    scope = Scope(SCOPE)
    log(f"# proof.py run, {time.strftime('%Y-%m-%d %H:%M')}")
    log(f"# scope: {scope.cmd('*IDN?').split(',')[1]}   burst: {BURST} frames")
    summary = []
    for name, setup, nom, dat in CASES:
        if FILTER and FILTER not in name:
            continue
        log()
        log(f"== {name}")
        bus, info = open_pcan(nom, dat if dat else 1000000)
        log(info)
        cfg = board.cmd(setup)
        for line in cfg:
            if line.startswith(("begin", "clock_hz", "NBTP", "nominal", "data")):
                log("board: " + line)
        if not any("CAN_OK" in line for line in cfg):
            bus.shutdown()
            continue
        clock = next(int(line.split("=")[1]) for line in cfg if line.startswith("clock_hz"))
        rx = Receiver(bus)
        rx.take()                                   # the frame queued by begin
        board.cmd("p")                              # clear the error logging counter

        sc = scope_measure(scope, board, name, nom, dat)
        rx.take()
        log(f"scope: {sc['points']} points at {sc['sara'] / 1e6:.0f} MSa/s, {sc['edges']} edges, "
            f"{sc['frames']} whole frames")
        for tag, zoom, bits, span, shown in sc["shots"]:
            log(f"scope: screenshot {tag} at {zoom * 1e6:g} us/div, cursors {bits} bits apart. "
                f"Scope readout dX = {shown * 1e6:.3f} us -> {bits / shown:.0f} bit/s "
                f"(edges from the waveform: {span * 1e6:.4f} us)")
        row = {"name": name, "clock": clock, "nom": nom, "dat": dat, "shots": sc["shots"]}
        got_all = [0, 0]

        def burst(length, ext, fill):
            board.cmd(f"b {BURST} {length} {ext} {fill}")
            sp, got, _ = spacing(rx.take(), 0x15555555 if ext else 0x555, bytes([fill] * length))
            got_all[0] += got
            got_all[1] += BURST
            return sp

        def mean_spread(rates):
            return float(np.mean(rates)), float(np.std(rates))

        if dat:
            rn, rd = [], []
            for fill in FILLS:
                s32, s64, sx = burst(32, 0, fill), burst(64, 0, fill), burst(32, 1, fill)
                rn.append(19.0 / (sx - s32))
                rd.append(256.0 / (s64 - s32))
                log(f"pcan: payload 0x{fill:02X}: spacing {s32 * 1e6:.4f} us (32 bytes), {s64 * 1e6:.4f} us "
                    f"(64 bytes), {sx * 1e6:.4f} us (32 bytes, extended id) -> "
                    f"nominal {rn[-1]:.0f}, data {rd[-1]:.0f} bit/s")
            row["pcan_n"], row["pcan_n_sd"] = mean_spread(rn)
            row["pcan_d"], row["pcan_d_sd"] = mean_spread(rd)
        else:
            rn = []
            for fill in FILLS:
                bits8, tail8 = classic_frame_bits(0x555, bytes([fill] * 8))
                fill1, bits1 = next((v, classic_frame_bits(0x555, bytes([v]))[0]) for v in range(1, 256)
                                    if classic_frame_bits(0x555, bytes([v]))[1] == tail8)
                s8, s1 = burst(8, 0, fill), burst(1, 0, fill1)
                tn = (s8 - s1) / (bits8 - bits1)
                rn.append(1 / tn)
                log(f"pcan: payload 0x{fill:02X}: spacing {s8 * 1e6:.4f} us ({bits8} bits), {s1 * 1e6:.4f} us "
                    f"({bits1} bits, payload 0x{fill1:02X}) -> {rn[-1]:.0f} bit/s, "
                    f"ACK delay {(s8 - bits8 * tn) * 1e9:.0f} ns")
            row["pcan_n"], row["pcan_n_sd"] = mean_spread(rn)
        row.update(rx=got_all[0], want=got_all[1])
        status = board.cmd("p")
        log("board: " + status[0])
        rx.close()
        row["errors"] = rx.errors
        bus.shutdown()

        row["scope_n"] = 1 / sc["tn"] if sc["tn"] else 0
        log(f"nominal: scope {row['scope_n']:.1f} bit/s ({ppm(row['scope_n'], nom):+.0f} ppm, "
            f"{sc['tn_bits']} bits)   pcan {row['pcan_n']:.1f} bit/s ({ppm(row['pcan_n'], nom):+.0f} ppm, "
            f"spread {row['pcan_n_sd'] / nom * 1e6:.0f} ppm)")
        if dat:
            row["scope_d"] = 1 / sc["td"] if sc["td"] else 0
            log(f"data:    scope {row['scope_d']:.1f} bit/s ({ppm(row['scope_d'], dat):+.0f} ppm, "
                f"{sc['td_bits']} bits)   pcan {row['pcan_d']:.1f} bit/s ({ppm(row['pcan_d'], dat):+.0f} ppm, "
            f"spread {row['pcan_d_sd'] / dat * 1e6:.0f} ppm)")
        log(f"pcan error frames: {rx.errors}")
        summary.append(row)

    log()
    log("== summary (ppm = offset from the requested rate; +/- = spread between payloads)")
    log(f"{'case':<14} {'clock':>5} {'phase':<8} {'requested':>9} {'scope bit/s':>12} {'ppm':>6} "
        f"{'pcan bit/s':>12} {'ppm':>6} {'+/-':>5} {'frames':>12} {'err':>3}")
    for r in summary:
        frames = f"{r['rx']}/{r['want']}"
        log(f"{r['name']:<14} {r['clock'] // 1000000:>4}M {'nominal':<8} {r['nom']:>9} {r['scope_n']:>12.1f} "
            f"{ppm(r['scope_n'], r['nom']):>+6.0f} {r['pcan_n']:>12.1f} {ppm(r['pcan_n'], r['nom']):>+6.0f} "
            f"{r['pcan_n_sd'] / r['nom'] * 1e6:>5.0f} {frames:>12} {r['errors']:>3}")
        if r["dat"]:
            log(f"{'':<14} {'':>5} {'data':<8} {r['dat']:>9} {r['scope_d']:>12.1f} "
                f"{ppm(r['scope_d'], r['dat']):>+6.0f} {r['pcan_d']:>12.1f} {ppm(r['pcan_d'], r['dat']):>+6.0f} "
                f"{r['pcan_d_sd'] / r['dat'] * 1e6:>5.0f}")
    log()
    log("== scope cursor readouts (as shown on the screenshots; cursor steps are 1/50 division)")
    for r in summary:
        for tag, zoom, bits, span, shown in r["shots"]:
            want = r["nom"] if tag == "nominal" else r["dat"]
            log(f"scope_{r['name']}_{tag}.png: {bits} bits in {shown * 1e6:.3f} us = {bits / shown:.0f} bit/s "
                f"({ppm(bits / shown, want):+.0f} ppm)")
    with open(f"{OUT}/proof_log.txt", "w", newline="\n") as f:
        f.write("\n".join(log_lines) + "\n")


if __name__ == "__main__":
    main()
