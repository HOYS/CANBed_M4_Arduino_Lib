# Timing proof kit

Everything needed to repeat the measurements in
[../bit-timing.md](../bit-timing.md).

| File | What it is |
|---|---|
| `can_timing_probe/` | Sketch for the board. Takes commands over USB serial to start CAN at any rate, send bursts and report the timing registers and error counters. |
| `proof.py` | Measures the real bit rates with a scope and with PCAN timestamps, and saves scope screenshots. |
| `margin.py` | Detunes the PCAN's bit rate step by step to find how much clock mismatch the bus survives. |
| `volume.py` | Board sends a burst, the PCAN checks every payload, then sends 10 frames back. |
| `soak.py` | Both nodes transmit at once at about 60 % bus load for a set time per case, and both check every payload and sequence number. |
| `cancmd.ps1` | Sends commands to the board over serial. `volume.py` and `soak.py` use it. Set `CANBED_PORT` if the board is not on COM5. |
| `results/` | Output of the run described in the doc: logs and screenshots. |

## Setup

- CANBed M4 with `can_timing_probe` uploaded, on USB. The results here
  come from the library at commit
  `203cab444f4b9a9063d99f52ceede1b1f786ad56`, built like this:

  ```
  git archive 203cab4 | tar -x -C lib203
  arduino-cli compile --fqbn Longan:samd:CANBED_M4 --library lib203 can_timing_probe
  arduino-cli upload -p COM5 --fqbn Longan:samd:CANBED_M4 can_timing_probe
  ```

  `--library` matters: without it the build picks up the older copy of
  the library bundled with Longan's board package.
- PCAN-USB FD on the same bus, bus terminated at both ends.
- Siglent SDS1000X-E scope on the network. CH1 on CAN_H, CH2 on CAN_L,
  10X probes, 1 V/div, offset -2.5 V.
- Python 3 with `python-can`, `pyserial`, `numpy` and `Pillow`.

## Running

```
python proof.py COM5 10.0.0.150 results
python margin.py COM5 new "n 125000" -9 9
python margin.py COM5 pr2 "n 125000;q 4 149 50 3" -4 4
python volume.py classic 125000 500
python volume.py fd 500000 2000000 80000000 1 127 32 32 1 29 10 10 500 64
python soak.py 60
python soak.py 300 "500000,1000000,FD 500k/2M,FD 1000k/2.5M,FD 1000k/4M,FD 1000k/5M,FD 250k/3M"
```

`volume.py` takes the PCAN's FD timing explicitly (clock, then nominal and
data prescaler / TSEG1 / TSEG2 / SJW). The other cases in the doc were
1M/4M `80000000 1 63 16 16 1 14 5 5`, 1M/5M `80000000 1 63 16 16 1 11 4 4`
and 250k/3M `60000000 1 191 48 48 1 14 5 5`. `soak.py` works out the
PCAN timing itself.

Use your own serial port and scope address. `proof.py` takes an optional
fourth argument to run only the cases whose name contains it, for example
`fd_1M`.

## Reading the results

`results/proof_log.txt` has, for each case, the timing registers the board
reports, the bit rate from the scope, the bit rate from the PCAN, and the
error counts on both sides. The summary table at the end is the one copied
into the doc.

Each `scope_*.png` is a screenshot of the same capture the scope figure
came from. The two vertical cursors sit on edges a known number of bits
apart (the log says how many), so the dX and 1/dX the scope prints can be
checked by hand: bit rate = bits / dX.

The comments at the top of `proof.py` explain how each instrument's figure
is worked out and what limits its accuracy.
