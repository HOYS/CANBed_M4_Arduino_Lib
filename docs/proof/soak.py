"""Long two-way soak tests between the CANBed M4 and the PCAN-USB FD.

Usage: python soak.py <seconds_per_case> [filter]
Runs every classic rate the library defines and every supported FD speed pair.
Both nodes transmit at once (board id 0x300, PCAN id 0x400) at about 60 % total
bus load, and each side checks every payload and sequence number.
"""
import os, sys, time, threading, subprocess, can

D = os.path.dirname(os.path.abspath(__file__))
SECS = int(sys.argv[1]) if len(sys.argv) > 1 else 60
FILTER = sys.argv[2] if len(sys.argv) > 2 else ""
LOAD = 0.6
FD_LEN = 64

PCAN_CLOCKS = [80000000, 60000000, 40000000, 30000000, 24000000, 20000000]
NOM = dict(brp=1024, t1=256, t2=128, sjw=128)
DAT = dict(brp=1024, t1=32, t2=16, sjw=16)

def pcan_timing(fclk, rate, sp, lim, tq_min):
    """Same scheme as the board: SJW = TSEG2, sample point sp. Returns (err_ppm, brp, t1, t2, sjw)."""
    best = None
    for brp in range(1, lim["brp"] + 1):
        tq = round(fclk / (brp * rate))
        if tq < tq_min: break
        if tq > 1 + lim["t1"] + lim["t2"]: continue
        t2 = min(max(1, round(tq * (1 - sp))), lim["t2"]); t1 = tq - 1 - t2
        if t1 > lim["t1"]: t1 = lim["t1"]; t2 = tq - 1 - t1
        if t1 < 1 or t2 < 1 or t2 > lim["t2"]: continue
        err = abs(fclk / (brp * tq) - rate) / rate * 1e6
        if best is None or err < best[0] - 0.5:
            best = (err, brp, t1, t2, min(t2, lim["sjw"], t1))
    return best

def make_bus(nom, dat):
    """PCAN in FD mode (classic frames use the nominal timing, at 80 MHz resolution)."""
    best = None
    for fclk in PCAN_CLOCKS:
        n = pcan_timing(fclk, nom, 0.80, NOM, 8)
        d = pcan_timing(fclk, dat, 0.75, DAT, 5)
        if n and d:
            worst = max(n[0], d[0])
            if best is None or worst < best[0] - 0.5:
                best = (worst, fclk, n, d)
    worst, fclk, n, d = best
    bus = can.Bus(interface="pcan", channel="PCAN_USBBUS1", fd=True, f_clock=fclk,
                  nom_brp=n[1], nom_tseg1=n[2], nom_tseg2=n[3], nom_sjw=n[4],
                  data_brp=d[1], data_tseg1=d[2], data_tseg2=d[3], data_sjw=d[4],
                  receive_own_messages=True)   # echo = proof a frame went out on the bus
    return bus, f"PCAN {fclk/1e6:.0f}MHz nom {n[1]}/{n[2]}/{n[3]}/{n[4]} data {d[1]}/{d[2]}/{d[3]}/{d[4]} worst {worst:.0f}ppm"

def frame_time(nom, dat, fd, length):
    if not fd:
        return 130 / nom                                  # 8-byte classic incl. stuffing + IFS
    return 32 / nom + (30 + 8 * length) * 1.2 / dat       # FD with BRS

def kv(line):
    return {k: int(v) for k, v in (t.split("=") for t in line.split()[1:] if "=" in t)}

def run_case(name, setup_cmd, nom, dat, fd):
    length = FD_LEN if fd else 8
    interval = frame_time(nom, dat, fd, length) / (LOAD / 2)    # per node
    bus, pinfo = make_bus(nom, dat if fd else 1000000)
    cfg = subprocess.run(["powershell", "-NoProfile", "-ExecutionPolicy", "Bypass", "-File",
                          f"{D}/cancmd.ps1", setup_cmd], capture_output=True, text=True, timeout=60).stdout
    if "CAN_OK" not in cfg:
        bus.shutdown(); return f"{name:<14} board begin FAILED"
    clk = next((l.split("=")[1] for l in cfg.splitlines() if l.startswith("clock_hz=")), "?")
    time.sleep(0.2)
    st = dict(ok=0, bad=0, lost=0, dup=0, errf=0, sent=0, txerr=0)
    exp = [None]
    echo = dict(n=0, exp=None, gaps=[])   # PCAN's own transmitted frames, confirmed
    stop = threading.Event()

    def rx():
        while not stop.is_set():
            m = bus.recv(0.05)
            if m is None: continue
            if m.is_error_frame: st["errf"] += 1; continue
            if m.arbitration_id == 0x400 and not m.is_rx:   # echo of our own frame
                q = m.data[0] | (m.data[1] << 8)
                if echo["exp"] is not None and q != echo["exp"]:
                    echo["gaps"].append((echo["exp"], (q - echo["exp"]) & 0xFFFF))
                echo["exp"] = (q + 1) & 0xFFFF; echo["n"] += 1
                continue
            if m.arbitration_id != 0x300: continue
            seq = m.data[0] | (m.data[1] << 8)
            want = bytes([seq & 0xFF, seq >> 8] + [(seq * 7 + k * 13) & 0xFF for k in range(2, length)])
            if bytes(m.data) != want or (fd and not m.bitrate_switch): st["bad"] += 1; continue
            if exp[0] is not None:
                gap = (seq - exp[0]) & 0xFFFF
                if gap >= 0x8000 or gap == 0xFFFF: st["dup"] += 1; continue
                st["lost"] += gap
            exp[0] = (seq + 1) & 0xFFFF; st["ok"] += 1

    def tx():
        # n: schedule slots used (may skip ahead after a stall)
        # sent: frames actually sent; the sequence number comes only from this,
        # so skipping schedule slots never leaves a gap in the numbering
        n, sent, t0 = 0, 0, time.perf_counter()
        while not stop.is_set():
            due = int((time.perf_counter() - t0) / interval) + 1
            if due - n > 50:
                n = due - 1; st["skips"] = st.get("skips", 0) + 1   # don't burst after a stall
            while n < due and not stop.is_set():
                seq = sent & 0xFFFF
                data = bytes([seq & 0xFF, seq >> 8] + [(seq * 31 + k) & 0xFF for k in range(2, length)])
                try:
                    bus.send(can.Message(arbitration_id=0x400, is_extended_id=False, data=data,
                                         is_fd=fd, bitrate_switch=fd), timeout=0.05)
                    n += 1; sent += 1; st["sent"] += 1
                except can.CanError:
                    st["txerr"] += 1; break
            time.sleep(0.001)

    trx, ttx = threading.Thread(target=rx), threading.Thread(target=tx)
    trx.start()
    proc = subprocess.Popen(["powershell", "-NoProfile", "-ExecutionPolicy", "Bypass", "-File",
                             f"{D}/cancmd.ps1", f"k {SECS} {int(interval * 1e6)} {length}"],
                            stdout=subprocess.PIPE, text=True)
    lines = []
    for l in proc.stdout:               # start transmitting only once the board is reading
        lines.append(l)
        if l.startswith("soak_start"):
            ttx.start(); break
    out_rest, _ = proc.communicate(timeout=SECS + 90)
    out = "".join(lines) + out_rest
    if not ttx.is_alive() and "soak_start" not in out:
        stop.set(); trx.join(); bus.shutdown(); return f"{name:<14} board soak did not start"
    stop.set()
    if ttx.is_alive() or ttx.ident: ttx.join()
    trx.join()
    state = bus.state.name
    bus.shutdown()
    res = next((l for l in out.splitlines() if l.startswith("soak_result")), "")
    b = kv(res) if res else {}
    clean = (b and st["bad"] == 0 and st["lost"] == 0 and st["errf"] == 0 and b["rx_bad"] == 0
             and b["rx_lost"] == 0 and b["cel"] == 0 and b["busoff"] == 0 and b["lec_err"] == 0
             and b["dlec_err"] == 0 and b["fifo_lost"] == 0 and st["ok"] > 0 and b["rx_ok"] > 0)
    # Frames the PCAN never put on the bus (gaps in its own echo) can't reach the
    # board; a board-side loss at exactly those sequence numbers is not a CAN error.
    echo_missing = {(a + i) & 0xFFFF for a, n in echo["gaps"] for i in range(n)}
    board_missing = set()
    for l in out.splitlines():
        if l.startswith("lost_seq"):
            v = kv("x " + l)
            board_missing |= {(v["lost_seq"] + i) & 0xFFFF for i in range(v["count"])}
    pcan_drops = len(echo_missing)
    if (b and not clean and b.get("rx_lost", 0) == len(board_missing) and board_missing
            and board_missing <= echo_missing):
        b = dict(b, rx_lost=0)
        clean = (st["bad"] == 0 and st["lost"] == 0 and st["errf"] == 0 and b["rx_bad"] == 0
                 and b["cel"] == 0 and b["busoff"] == 0 and b["lec_err"] == 0 and b["dlec_err"] == 0
                 and b["fifo_lost"] == 0 and st["ok"] > 0 and b["rx_ok"] > 0)
    verdict = "PASS" if clean else "FAIL"
    if pcan_drops: verdict += f" ({pcan_drops} dropped by PCAN before the bus)"
    line = (f"{name:<14} {verdict}  clk={int(clk)/1e6 if clk != '?' else '?'}MHz  "
            f"board->PCAN ok={st['ok']} lost={st['lost']} bad={st['bad']} | "
            f"PCAN->board ok={b.get('rx_ok','?')} lost={b.get('rx_lost','?')} bad={b.get('rx_bad','?')} | "
            f"err_frames={st['errf']} cel={b.get('cel','?')} lec={b.get('lec_err','?')} dlec={b.get('dlec_err','?')} "
            f"busoff={b.get('busoff','?')} maxTEC={b.get('max_tec','?')} maxREC={b.get('max_rec','?')} "
            f"fifo_lost={b.get('fifo_lost','?')} txfull={b.get('txfull','?')} pcan_sent={st['sent']} pcan_txerr={st['txerr']} sched_skips={st.get('skips',0)} pcan={state}")
    line += f"\n               PCAN echo confirmed={echo['n']} echo_gaps={echo['gaps'][:8]}"
    lost = [l for l in out.splitlines() if l.startswith('lost_seq')]
    if lost: line += "\n               board " + "; ".join(lost)
    return line + "\n               " + pinfo

CLASSIC = [4096, 5000, 10000, 20000, 31250, 33300, 40000, 50000, 80000, 100000,
           125000, 200000, 250000, 500000, 1000000]
FD = [(125000, 500000), (250000, 500000), (250000, 750000), (250000, 1000000),
      (250000, 1500000), (250000, 2000000), (250000, 3000000), (250000, 4000000),
      (500000, 1000000), (500000, 2000000), (500000, 3000000), (500000, 4000000),
      (1000000, 2000000), (1000000, 2500000), (1000000, 3000000), (1000000, 4000000),
      (1000000, 5000000)]

cases = [(f"{r}", f"n {r}", r, r, False) for r in CLASSIC]
cases += [(f"FD {n//1000}k/{d/1e6:g}M", f"f {n} {d}", n, d, True) for n, d in FD]
cases = [c for c in cases if any(f == c[0] or (f and f in c[0] and f.startswith("FD")) for f in FILTER.split(","))] if FILTER else cases
print(f"{len(cases)} cases x {SECS}s, bus load ~{LOAD*100:.0f}%, FD frames {FD_LEN} bytes", flush=True)
passed = 0
for c in cases:
    line = run_case(*c)
    passed += " PASS " in line
    print(line, flush=True)
print(f"=== {passed}/{len(cases)} passed", flush=True)
