"""Volume test: board sends N frames, PCAN checks every payload; PCAN sends 10 back.

Usage:
  python volume.py classic <bitrate> <N>
  python volume.py fd <nominal> <data> <f_clock> <nb> <n1> <n2> <nj> <db> <d1> <d2> <dj> <N> <len>
"""
import os, sys, time, threading, subprocess, can

D = os.path.dirname(os.path.abspath(__file__))
def board(*cmds):
    return subprocess.run(["powershell", "-NoProfile", "-ExecutionPolicy", "Bypass", "-File",
                           f"{D}/cancmd.ps1", *cmds], capture_output=True, text=True, timeout=120).stdout
def field(out, key):
    for tok in out.replace("\n", " ").split():
        if tok.startswith(key + "="): return tok.split("=", 1)[1]
    return "?"

a = sys.argv
if a[1] == "classic":
    rate, N, L, fd = int(a[2]), int(a[3]), 8, False
    setup = f"n {rate}"
    mk = lambda: can.Bus(interface="pcan", channel="PCAN_USBBUS1", bitrate=rate)
    label = f"classic {rate}"
else:
    nom, dat, fclk = int(a[2]), int(a[3]), int(a[4]); t = [int(x) for x in a[5:13]]
    N, L, fd = int(a[13]), int(a[14]), True
    setup = f"f {nom} {dat}"
    mk = lambda: can.Bus(interface="pcan", channel="PCAN_USBBUS1", fd=True, f_clock=fclk,
                         nom_brp=t[0], nom_tseg1=t[1], nom_tseg2=t[2], nom_sjw=t[3],
                         data_brp=t[4], data_tseg1=t[5], data_tseg2=t[6], data_sjw=t[7])
    label = f"fd {nom}/{dat} len={L}"

board(setup); board("p")
bus = mk()
ok = bad = errf = brs_ok = 0
seen = set()
stop = threading.Event()
def rx():
    global ok, bad, errf, brs_ok
    while not stop.is_set():
        m = bus.recv(0.05)
        if m is None: continue
        if m.is_error_frame: errf += 1; continue
        if m.arbitration_id != 0x300: continue
        i = m.data[0] | (m.data[1] << 8)
        exp = bytes([i & 0xFF, (i >> 8) & 0xFF] + [(i * 7 + k * 13) & 0xFF for k in range(2, L)])
        if bytes(m.data) == exp and len(m.data) == L: ok += 1; seen.add(i)
        else: bad += 1
        if fd and m.is_fd and m.bitrate_switch: brs_ok += 1
th = threading.Thread(target=rx); th.start()
time.sleep(0.3)
t0 = time.time()
tx = board(f"x {N} {L}")
dt = time.time() - t0
time.sleep(0.3)
for i in range(10):
    data = bytes([i] + [(i * 31 + k) & 0xFF for k in range(L - 1)])
    try:
        bus.send(can.Message(arbitration_id=0x400 + i, is_extended_id=False, data=data,
                             is_fd=fd, bitrate_switch=fd), timeout=0.2)
    except can.CanError: pass
    time.sleep(0.01)
time.sleep(0.3)
stop.set(); th.join(); bus.shutdown()
rep = board("r", "p")
print(f"{label}: board sent={field(tx,'sent')} fails={field(tx,'fails')} | PCAN ok={ok}/{N} unique={len(seen)} "
      f"bad={bad} err_frames={errf}" + (f" brs={brs_ok}" if fd else "") +
      f" | board rx={field(rep,'count')}/10 CEL={field(rep,'CEL')} TEC={field(rep,'TEC')} REC={field(rep,'REC')}")
