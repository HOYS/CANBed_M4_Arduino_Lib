# CAN bit timing on the CANBed M4

This page explains how the library sets CAN bit timing, why it does it that
way, and how we checked it on real hardware. It also covers what was wrong
with the two earlier approaches: this repo's commit `4b7d798` and
[Longan-Labs PR #2](https://github.com/Longan-Labs/CANBed_M4_Arduino_Lib/pull/2).

## Short version

The CANBed M4 has no crystal. Its CAN clock comes from the SAME51's
internal oscillator, and on the board we tested that clock runs about 0.4 %
fast and drifts.

Both earlier timing schemes gave the controller very little room to
resynchronise (a small SJW, the sync jump width). That makes a node
sensitive to clock error. With PR #2's settings the board stopped
communicating as soon as the other node was 0.3 % slower than nominal.

The library now calculates the timing for every bit rate instead of looking
it up in a table, and always sets SJW equal to Phase_Seg2. The default
sample point is 80 % (75 % in the FD data phase). On the same board the bus
then stayed error-free with the other node set anywhere from 1.5 % slow to
2.6 % fast, a window about six times wider than PR #2's.

Every bit rate we measured on the bus equals the requested rate plus the
board's clock error, on both a scope and a PCAN. The numbers, logs and
scope screenshots are in [Proof](#proof) below.

## The problem

### The CAN clock is not accurate

| Fact | Evidence |
|---|---|
| No crystal on the board | Longan's board definition builds with `-DCRYSTALLESS`. The SAME51 pins for XOSC0, XOSC1 and XOSC32K are used as D4/D5, SPI MISO, and SPI MOSI/SCK. |
| The CAN clock comes from the DFLL | GCLK1 (48 MHz) is the DFLL. GCLK2 (100 MHz) is DPLL1, fed from the DFLL divided by 48. Both CAN clock choices carry the DFLL's error. |
| The DFLL runs open loop, even on USB | Longan's `startup.c` sets `DFLLCTRLB` to `USBCRM` with `MODE = 0` and `DFLLMUL.MUL = 0`. USB clock recovery needs closed-loop mode and `MUL = 48000`, so it never engages. `DFLLVAL` never changed in any reading. |
| Measured error | GCLK1 routed to pin D5 and counted on a scope: 48.1724 MHz, 3592 ppm fast. CAN bit rates measured on the bus: 3615 to 4056 ppm fast (0.36 to 0.41 %). |

That is one board at room temperature. Other boards and other temperatures
will be different. We have not measured how different, but an uncalibrated
on-chip oscillator is expected to vary.

### How much clock error CAN tolerates

ISO 11898-1 limits how far each node's clock may be off. Both of these must
hold, with all values in time quanta (TQ):

```
df <= min(Phase_Seg1, Phase_Seg2) / (2 * (13 * bit_time - Phase_Seg2))
df <= SJW / (20 * bit_time)
```

The second limit is the one that hurts when SJW is small compared with the
bit. Here is the allowed clock error for each scheme:

| Scheme | Example (500 kbit/s) | Allowed clock error |
|---|---|---|
| Original driver (12+4 TQ, SJW 4) | 16 TQ | 0.98 % |
| `4b7d798` (87.5 % sample point, SJW about a quarter of Phase_Seg2) | 96 TQ, SJW 4 | 0.18 to 0.31 %, depending on the rate |
| PR #2 (75 % sample point, SJW 3) | 200 TQ, SJW 3 | 0.075 % (0.15 % at 1 Mbit/s) |
| This library (SJW = Phase_Seg2) | 200 TQ, SJW 40 | 0.78 % at an 80 % sample point |

Both earlier schemes allow less clock error than this board already has.

### Other problems in the earlier code

PR #2's table had wrong entries:

- Every `CAN_1000K_*` FD entry used `before_sp = 74` instead of 75, which
  made the 1 Mbit/s nominal rate 1.01 % fast.
- `CAN_1000K_3M250K` produced 3.571 Mbit/s (9.9 % fast).
- `CAN_1000K_4M500K` produced 4.167 Mbit/s (7.4 % slow).
- Speeds missing from the table fell back to a 4-quanta default, which
  landed 1 to 4 % off.

`4b7d798` validated the wrong thing. It checked the old 16-quanta prescaler
before computing its own, so it rejected 5 kbit/s even though it could have
produced it. It also had no range check of its own, so at very low rates
its prescaler would overflow the 9-bit register field without any error.

## The design

### 1. Calculate the timing, don't look it up

`mcan_calc_bit_timing()` in `src/mcan_timing.c` tries every prescaler and
picks, in this order:

1. the smallest bit rate error,
2. the sample point closest to the target,
3. the smallest prescaler, which gives the most TQ per bit and so the
   finest sample point.

It works for any rate, so there is no table to mistype. It is plain C with
no hardware access, so it can be tested on a PC. If it can't get within
0.1 % of the requested rate (`MCAN_TIMING_MAX_RATE_ERR_PPM`), `begin()`
returns `CAN_FAIL`. The limit is there because any bit rate error adds to
the clock error.

### 2. SJW = Phase_Seg2

With SJW equal to Phase_Seg2, the SJW limit above is never the smaller of
the two. The allowed clock error then depends only on the sample point and
is about (1 - SP) / 26. This is the change that matters most. The registers
allow it: NSJW goes up to 128 and DSJW up to 16, the same as the largest
Phase_Seg2.

### 3. Sample point: 80 % nominal, 75 % data phase

| Sample point | Allowed clock error with SJW = Phase_Seg2 |
|---|---|
| 87.5 % (the CiA recommendation for classic CAN) | about 0.49 % |
| 80 % (our default) | about 0.78 % |
| 75 % | about 0.98 % |

At 87.5 % this board would have only about 0.1 % of margin left, before any
temperature drift. 80 % keeps most of the late sampling that long buses
need and still leaves room for the oscillator. For the FD data phase, 75 %
is within the range commonly used for CAN FD.

Every node on a bus should use a similar sample point. If the other nodes
use something else, call `setSamplePoint()` before `begin()`.

### 4. Choose the CAN clock per rate

GCLK1 (48 MHz) and GCLK2 (100 MHz) divide evenly into different rates:

| Data rate | 48 MHz | 100 MHz |
|---|---|---|
| 500k, 1M, 2M, 4M | exact | exact |
| 750k, 1.5M, 3M | exact | not possible |
| 2.5M, 5M | not possible | exact |
| 3.25M, 4.5M | not possible | not possible |

`begin()` works out the timing on both clocks and uses the one with the
smaller rate error. On a tie it uses 100 MHz, which gives finer TQ. Every
classic rate defined in `mcp_can_dfs.h` (4096 bit/s to 1 Mbit/s) is within
3 ppm at 100 MHz. `canClockHz()` tells you which clock was chosen.

### 5. Transmitter delay compensation above 1 Mbit/s

In the FD data phase the transceiver's loop delay becomes a large part of
each bit. Above 1 Mbit/s the driver turns on transmitter delay compensation:
the controller measures the delay and checks its own transmitted bits that
much later, plus the offset to the sample point
(`TDCO = prescaler * (1 + TSEG1)`). The controller measured the loop delay
as 7 clock cycles at 100 MHz (70 ns) and 4 cycles at 48 MHz (about 83 ns),
the same at every rate.

### 6. Manual timing still works

If `mcan_config.quanta_prescale` (or `quanta_prescale_fd`) is non-zero,
that phase uses the `quanta_*` fields as given. They are checked against
the same register limits.

## Alternatives we considered

- Fix the entries in PR #2's table. That corrects the rates but keeps SJW
  at 3 of 200 TQ, a 0.075 % tolerance. The board would still fail against
  an accurate node.
- Keep `4b7d798`'s calculation. Its 87.5 % sample point and small SJW give
  0.18 to 0.31 %, still below this board's clock error.
- Fix the clock instead. Correcting Longan's DFLL setup (closed loop,
  `MUL = 48000`) would make the clock accurate, but only while the board is
  plugged into USB. A standalone board has nothing to lock to. That fix
  belongs in Longan's board package, and the timing needs the margin
  either way.
- Run CAN from the 120 MHz CPU clock. It divides evenly into more data
  rates, but it changes with the board's CPU speed setting (120, 150, 180
  or 200 MHz). The 48 and 100 MHz generators are fixed.

## Proof

Everything in this section was measured on 2026-12-17 on one CANBed M4
(USB powered, room temperature) with a PCAN-USB FD and a Siglent
SDS1204X-E scope on a terminated bus. The scripts, the board sketch, the
raw logs and the screenshots are in [proof/](proof/), so the run can be
repeated.

The board ran the library exactly as of commit
`203cab444f4b9a9063d99f52ceede1b1f786ad56` ("Utilize PR2 code to make CAN
timings accurate", on `master` of HOYS/CANBed_M4_Arduino_Lib). The library
was exported from that commit with `git archive` into an empty folder, and
the `can_timing_probe` sketch was built against that folder only:

```
git archive 203cab4 | tar -x -C lib203
arduino-cli compile --fqbn Longan:samd:CANBED_M4 --library lib203 can_timing_probe
```

The board was flashed with that build and then ran all of the tests below,
in the order they appear, from 08:40 to 09:56.

### What the board programs

The board reads its own timing registers back after `begin()`. Values are
in TQ.

| Case | Clock | Prescaler | TSEG1 | TSEG2 | SJW | Sample point |
|---|---|---|---|---|---|---|
| 125k | 100 MHz | 4 | 159 | 40 | 40 | 80.0 % |
| 250k | 100 MHz | 2 | 159 | 40 | 40 | 80.0 % |
| 500k | 100 MHz | 1 | 159 | 40 | 40 | 80.0 % |
| 1M | 100 MHz | 1 | 79 | 20 | 20 | 80.0 % |
| 250k nominal (with 3M data) | 48 MHz | 1 | 153 | 38 | 38 | 80.2 % |
| 2M data | 100 MHz | 2 | 18 | 6 | 6 | 76.0 % |
| 2.5M data | 100 MHz | 1 | 29 | 10 | 10 | 75.0 % |
| 3M data | 48 MHz | 1 | 11 | 4 | 4 | 75.0 % |
| 4M data | 100 MHz | 1 | 18 | 6 | 6 | 76.0 % |
| 5M data | 100 MHz | 1 | 14 | 5 | 5 | 75.0 % |

In every row the clock divided by the prescaler and by the number of TQ in
a bit (1 + TSEG1 + TSEG2) gives exactly the requested rate, and SJW equals
TSEG2.

### Bit rates on the bus, measured two ways

For each case the board sent bursts of one fixed frame, back to back. Two
instruments measured the bit rate independently.

- Scope: one long capture (3.5 million points at 500 MSa/s) of
  CAN_H - CAN_L. The bit time is fitted to the spacing of the dominant-going
  edges that the board itself drives.
- PCAN: the PCAN stamps each received frame using its own crystal. Two
  kinds of frame that differ by a known number of bits are compared, and
  the difference in their spacing gives the bit time. This is repeated with
  six payloads. The "spread" column is how much the six results differ.

"Offset" is how far the measured rate is from the requested one, in ppm
(1000 ppm = 0.1 %).

| Case | Clock | Requested | Scope bit/s | Offset | PCAN bit/s | Offset | Spread |
|---|---|---|---|---|---|---|---|
| Classic 125k | 100 MHz | 125,000 | 125,508.7 | +4070 | 125,523.5 | +4188 | 74 |
| Classic 250k | 100 MHz | 250,000 | 251,078.2 | +4313 | 251,031.1 | +4124 | 138 |
| Classic 500k | 100 MHz | 500,000 | 502,075.5 | +4151 | 502,123.3 | +4247 | 203 |
| Classic 1M | 100 MHz | 1,000,000 | 1,004,219.6 | +4220 | 1,004,132.2 | +4132 | 463 |
| FD 500k/2M, nominal | 100 MHz | 500,000 | 502,050.6 | +4101 | 502,362.6 | +4725 | 563 |
| FD 500k/2M, data | 100 MHz | 2,000,000 | 2,008,049.1 | +4025 | 2,008,612.9 | +4306 | 295 |
| FD 1M/2.5M, nominal | 100 MHz | 1,000,000 | 1,004,108.7 | +4109 | 1,004,857.3 | +4857 | 1073 |
| FD 1M/2.5M, data | 100 MHz | 2,500,000 | 2,510,029.4 | +4012 | 2,510,758.3 | +4303 | 258 |
| FD 1M/4M, nominal | 100 MHz | 1,000,000 | 1,004,489.7 | +4490 | 1,003,850.2 | +3850 | 448 |
| FD 1M/4M, data | 100 MHz | 4,000,000 | 4,017,468.6 | +4367 | 4,017,554.4 | +4389 | 264 |
| FD 1M/5M, nominal | 100 MHz | 1,000,000 | 1,004,374.7 | +4375 | 1,004,160.2 | +4160 | 475 |
| FD 1M/5M, data | 100 MHz | 5,000,000 | 5,021,293.5 | +4259 | 5,020,965.7 | +4193 | 215 |
| FD 250k/3M, nominal | 48 MHz | 250,000 | 251,028.4 | +4114 | 251,032.3 | +4129 | 435 |
| FD 250k/3M, data | 48 MHz | 3,000,000 | 3,012,277.0 | +4092 | 3,012,519.5 | +4173 | 372 |

How to read this:

- On the scope, every rate is 4000 to 4500 ppm fast. That is the board's
  oscillator. On 2026-12-14 its 48 MHz clock measured +3600 ppm directly
  on the clock pin, and on 2026-12-15 the same tests as here measured
  +3600 to +4100 ppm. The crystal-less oscillator wanders by a few hundred
  ppm from day to day. Nothing in the table is off by more than the
  oscillator, so the calculated timings add no error of their own.
- In each FD case the scope's nominal and data figures are within 130 ppm
  of each other. They come from the same clock, so they should match, and
  they do.
- The offset moves by a few hundred ppm from one case to the next. The run
  took about four minutes and the oscillator drifts.
- The scope is the precise instrument here. The PCAN figure is a coarser,
  independent cross-check. It is weakest for the FD nominal rate, because
  only 19 bits separate the two frames being compared. It agrees with the
  scope to within 750 ppm in every row. In 9 rows the difference is inside
  the PCAN's own spread. In the other 5 it is a little outside: by 33 to
  61 ppm in four of them, and by 192 ppm for FD 1M/4M nominal.

Across the run the PCAN received 276,000 frames (24,000 per classic case,
36,000 per FD case) and missed none. It reported no error frames, and the
board's transmit and receive error counters and its error log were all
zero after every case.

Raw log: [proof_log.txt](proof/results/proof_log.txt).

### Scope screenshots

Each screenshot is a zoom into the same capture the scope figure came
from. The two vertical cursors sit on edges a known number of bits apart,
so the scope's own dX readout can be checked by hand: bit rate = bits / dX.
The cursors move in steps of 1/50 of a division, so this check is good to
about 0.3 %. It confirms the rate. The table above is what resolves the
clock error.

Classic 1 Mbit/s, start of frame. The cursors are 12 bits apart and the
scope reads 11.94 us, which is 1,005,025 bit/s:

![Classic 1M](proof/results/scope_classic_1M_nominal.png)

FD 1M/5M at the bit rate switch. The wide bits on the left are the last
nominal bits; the fast bits after them are the data phase. The cursors are
14 data bits apart and the scope reads 2.79 us, which is 5,017,921 bit/s:

![FD 1M/5M data phase](proof/results/scope_fd_1M_5M_data.png)

FD 250k/3M on the 48 MHz clock. The cursors are 36 data bits apart and the
scope reads 11.96 us, which is 3,010,033 bit/s:

![FD 250k/3M data phase](proof/results/scope_fd_250k_3M_data.png)

All 14 screenshots and their readouts:

| Screenshot | Bits between cursors | Scope dX | Bit rate |
|---|---|---|---|
| [scope_classic_125k_nominal.png](proof/results/scope_classic_125k_nominal.png) | 12 | 95.60 us | 125,523 |
| [scope_classic_250k_nominal.png](proof/results/scope_classic_250k_nominal.png) | 12 | 47.80 us | 251,046 |
| [scope_classic_500k_nominal.png](proof/results/scope_classic_500k_nominal.png) | 12 | 23.88 us | 502,513 |
| [scope_classic_1M_nominal.png](proof/results/scope_classic_1M_nominal.png) | 12 | 11.94 us | 1,005,025 |
| [scope_fd_500k_2M_nominal.png](proof/results/scope_fd_500k_2M_nominal.png) | 12 | 23.92 us | 501,672 |
| [scope_fd_500k_2M_data.png](proof/results/scope_fd_500k_2M_data.png) | 12 | 5.98 us | 2,006,689 |
| [scope_fd_1M_2M5_nominal.png](proof/results/scope_fd_1M_2M5_nominal.png) | 12 | 11.96 us | 1,003,344 |
| [scope_fd_1M_2M5_data.png](proof/results/scope_fd_1M_2M5_data.png) | 6 | 2.39 us | 2,510,460 |
| [scope_fd_1M_4M_nominal.png](proof/results/scope_fd_1M_4M_nominal.png) | 12 | 11.94 us | 1,005,025 |
| [scope_fd_1M_4M_data.png](proof/results/scope_fd_1M_4M_data.png) | 12 | 2.99 us | 4,013,378 |
| [scope_fd_1M_5M_nominal.png](proof/results/scope_fd_1M_5M_nominal.png) | 12 | 11.94 us | 1,005,025 |
| [scope_fd_1M_5M_data.png](proof/results/scope_fd_1M_5M_data.png) | 14 | 2.79 us | 5,017,921 |
| [scope_fd_250k_3M_nominal.png](proof/results/scope_fd_250k_3M_nominal.png) | 12 | 47.80 us | 251,046 |
| [scope_fd_250k_3M_data.png](proof/results/scope_fd_250k_3M_data.png) | 36 | 11.96 us | 3,010,033 |

### Clock margin

This is the test that shows why SJW matters. At 125 kbit/s the PCAN's bit
rate was moved off nominal in steps of 0.31 %. At each step the board sent
200 frames and the PCAN sent 10 back. The PCAN used the same sample point
and SJW rule as the board timing under test.

| Board timing | Error-free with the PCAN set from | to | Outside that |
|---|---|---|---|
| This library | 1.54 % slow | 2.56 % fast | board goes bus-off, or the PCAN's frames are lost |
| PR #2 (registers set to 4 / 149 / 50 / 3) | exact | 0.95 % fast | bus-off with the PCAN only 0.31 % slow |

The board's own clock was about 0.42 % fast during this run, which is why
both windows sit toward the fast side. Counting that in, this library
tolerates the two clocks being about 2 % apart in either direction, and
PR #2's values tolerate about 0.4 to 0.5 %.

The window is wider than the 0.78 % the formula guarantees. Real frames
have more edges to resynchronise on than the formula's worst case, and
there were only two nodes on the bus. Treat 0.78 % as the guarantee and
the sweep as a comparison between the two schemes.

Raw logs: [margin_new.txt](proof/results/margin_new.txt) and
[margin_pr2.txt](proof/results/margin_pr2.txt).

### Volume and soak

Volume: 500 frames from the board to the PCAN with every payload checked,
and 10 frames back, at classic 125k and 1M and at FD 500k/2M, 1M/4M, 1M/5M
and 250k/3M (64-byte frames with bit rate switching). All delivered, no
errors. Raw log: [volume.txt](proof/results/volume.txt).

FD 1M/3.25M and 1M/4.5M, which no CAN clock can produce, both return
`CAN_FAIL`.

Soak: both nodes transmitting at the same time at about 60 % bus load, so
arbitration was exercised throughout. Each side checked every payload and
sequence number, and the board logged its error counters, bus-off events
and receive overflow.

| Run | Cases | Frames | Bus errors |
|---|---|---|---|
| 60 s each | All 15 classic rates (4096 bit/s to 1 Mbit/s) and all 17 supported FD pairs | 2,382,614 | 0 |
| 5 min each | Classic 500k and 1M; FD 500k/2M, 1M/2.5M, 1M/4M, 1M/5M, 250k/3M | 5,704,441 | 0 |

All 39 cases passed. Every frame that reached the bus was received
correctly in both directions. There were no error frames, no controller
errors, no bus-off and no receive overflow, and both error counters stayed
at zero throughout.

21 frames from the PCAN never arrived at the board: 16 in the 60-second
run (spread over 6 cases) and 5 in the 5-minute run (2 cases). None of
them ever reached the bus. The PCAN echoes back every frame it actually
transmits, and each missing sequence number is a gap in that echo: the
PCAN accepted the frame from the PC but never sent it. The worst case was
6 frames in 69,029 (classic 500k, 60 s), and it happens between the PC and
the PCAN. It does not involve the board or the bit timing.

Raw logs: [soak_60s.txt](proof/results/soak_60s.txt) and
[soak_300s.txt](proof/results/soak_300s.txt).

### Not tested

- Temperature. The clock drifted by a few hundred ppm during testing, but
  the board was not heated or cooled.
- More than one board.
- Long cables, many nodes, or other traffic on the bus.
