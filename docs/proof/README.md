# Timing proof kit

Everything needed to repeat the measurements in
[../bit-timing.md](../bit-timing.md).

| File | What it is |
|---|---|
| `can_timing_probe/` | Sketch for the board. Takes commands over USB serial to start CAN at any rate, send bursts and report the timing registers and error counters. |
| `proof.py` | Measures the real bit rates with a scope and with PCAN timestamps, and saves scope screenshots. |
| `margin.py` | Detunes the PCAN's bit rate step by step to find how much clock mismatch the bus survives. |
| `results/` | Output of the run described in the doc: logs and screenshots. |

## Setup

- CANBed M4 with `can_timing_probe` uploaded, on USB.
- PCAN-USB FD on the same bus, bus terminated at both ends.
- Siglent SDS1000X-E scope on the network. CH1 on CAN_H, CH2 on CAN_L,
  10X probes, 1 V/div, offset -2.5 V.
- Python 3 with `python-can`, `pyserial`, `numpy` and `Pillow`.

## Running

```
python proof.py COM5 10.0.0.150 results
python margin.py COM5 new "n 125000" -9 9
python margin.py COM5 pr2 "n 125000;q 4 149 50 3" -4 4
```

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
