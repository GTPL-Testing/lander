# Stand Python: MTV driver and the old procedures

**`gs-stand` uses this folder**: `stand/mtv_helper.py` imports the MTV servo classes here
(`mtv_module.py`, `mtv_servo.py`, `mtv_calibration.py`) to drive the valve. Do not delete it.

The rest are the team's Python procedures from the Jetson, formerly `jetson stuff/jetson/mtv/`.
`gs-stand` (`crates/gs-stand`) is the stand runner; the timed procedures here are kept as the
reference the TOML sequences in `stand/sequences/` were ported from. This is a recommendation
from the monorepo migration, not yet a confirmed team decision, so nothing here was deleted.

| File | What |
|---|---|
| `procedure.py`, `rcs_procedure.py` | The old timed runners (`hotfire.py`, `coldflow.py`, `kaboom_test.py` build their profiles). |
| `mtv_module.py`, `mtv_servo.py` | The MTV classes. `stand/mtv_helper.py` still imports these for gs-stand's `python` MTV backend. |
| `calibrate_mtv.py`, `mtv_calibration.py`, `CALIBRATE_MTV.md` | Interactive MTV calibration. |
| `mtv_calibration.txt` | Output of `calibrate_mtv.py`. |
| `rcs_load_test.py`, `RCS_LOAD_TEST.md` | Operator-driven single-servo RCS checkout. |
| `click_checks.py`, `encoder.py`, `mtv_test.py` | Manual control and bench helpers. |
| `bench/` | Older one-off Jetson bench scripts (serial reader, GPIO pin readers) and wiring notes. |
| `data_logs/` | Where the scripts write new CSV logs (git-ignored). Past logs are in the `stand-logs/` folder of the Testing repo. |
| `tests/test_mtv.py` | Unit tests with Jetson.GPIO and pyserial mocked: `python3 -m unittest tests.test_mtv` from this directory (needs `pyserial` importable). |

The C++ HX711-on-Jetson experiment (`hx711.cpp`, `main.cpp`, `CMakeLists.txt`) was removed: the
load cells are read by the HX711 Arduino, nothing built or referenced it, and it is in git history.
