#!/usr/bin/env python3
"""MTV servo helper for gs-stand's `python` backend.

Reuses the team's `MTV` / `Servo` classes from `stand/legacy-python/` (Jetson.GPIO PWM) instead
of re-implementing the Jetson PWM in Rust. gs-stand spawns this once and writes one line per
command on stdin:

    <percent>\n     valve opening in percent, 0 (closed) to 100 (open)
    quit\n          command closed, stop PWM, GPIO.cleanup(), exit

The calibration (pins, close angle, servo 2 offset, servo and valve directions, gear ratio,
servo range) is `[mtv]` in stand/config.toml, the one calibration source. gs-stand passes the
values it loaded as arguments; run by hand, `--config` reads the same table.

percent -> valve angle is procedure.py's `percent_to_angle` (percent / 100 * full_open), then
`MTV.command(angle)` applies the calibration. Constructing `MTV` starts both servos at the
calibrated closed position.

Errors are fatal on purpose: a command that is not a number in 0..100, or a failed
`MTV.command`, prints the reason to stderr and exits non-zero. gs-stand polls the child, sees
the exit, raises a Critical "MTV backend failed" event and refuses to Arm until it is fixed.

Run by hand for a bench check (from ground/):
    printf '0\\n20\\n0\\nquit\\n' | python3 stand/mtv_helper.py --legacy-dir stand/legacy-python --config stand/config.toml
"""
import argparse
import math
import os
import sys


def fail(message: str, code: int) -> int:
    print(f"mtv_helper: {message}", file=sys.stderr, flush=True)
    return code


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--legacy-dir", required=True)
    ap.add_argument("--config", help="read [mtv] from this stand/config.toml (explicit flags override it)")
    ap.add_argument("--pin1", type=int)
    ap.add_argument("--pin2", type=int)
    ap.add_argument("--close-angle", type=float)
    ap.add_argument("--gear-ratio", type=float)
    ap.add_argument("--servo2-offset", type=float)
    ap.add_argument("--servo-range", type=float)
    ap.add_argument("--servo1-direction", type=int, choices=(-1, 1))
    ap.add_argument("--servo2-direction", type=int, choices=(-1, 1))
    ap.add_argument("--valve-direction", type=int, choices=(-1, 1))
    ap.add_argument("--full-open", type=float, default=90.0)
    ap.add_argument("--dry-run", action="store_true", help="print instead of driving PWM")
    args = ap.parse_args()

    sys.path.insert(0, os.path.abspath(args.legacy_dir))
    settings = {}
    if args.config:
        try:
            from mtv_calibration import load_stand_config  # type: ignore
            settings = load_stand_config(args.config)
        except Exception as e:  # noqa: BLE001
            return fail(f"cannot read [mtv] from {args.config}: {e}", 2)
    explicit = {
        "pin1": args.pin1,
        "pin2": args.pin2,
        "close_angle": args.close_angle,
        "gear_ratio": args.gear_ratio,
        "servo2_offset": args.servo2_offset,
        "servo_range": args.servo_range,
        "servo1_direction": args.servo1_direction,
        "servo2_direction": args.servo2_direction,
        "valve_direction": args.valve_direction,
    }
    settings.update({k: v for k, v in explicit.items() if v is not None})
    missing = [k for k in explicit if k not in settings]
    if missing:
        return fail(f"missing calibration {', '.join(missing)} (pass --config or every flag)", 2)
    if not 0 < args.full_open <= 90:
        return fail(f"--full-open {args.full_open} outside (0, 90]", 2)

    mtv = None
    if not args.dry_run:
        try:
            # mtv_module sets JETSON_MODEL_NAME and imports Jetson.GPIO itself.
            from mtv_module import MTV  # type: ignore
        except Exception as e:  # noqa: BLE001
            return fail(f"cannot import legacy MTV from {args.legacy_dir}: {e}", 2)
        try:
            mtv = MTV(**settings)
        except Exception as e:  # noqa: BLE001
            return fail(f"MTV setup failed: {e}", 2)
    print(f"mtv_helper: ready ({settings})", file=sys.stderr, flush=True)

    code = 0
    try:
        for line in sys.stdin:
            line = line.strip()
            if not line:
                continue
            if line == "quit":
                break
            try:
                percent = float(line)
            except ValueError:
                code = fail(f"not a number: {line!r}", 3)
                break
            if not math.isfinite(percent) or not 0.0 <= percent <= 100.0:
                code = fail(f"percent {percent} outside 0..100", 3)
                break
            angle = percent / 100.0 * args.full_open
            if mtv is None:
                print(f"mtv_helper: dry-run {percent:.2f} % -> {angle:.2f} deg", file=sys.stderr, flush=True)
                continue
            try:
                mtv.command(angle)
            except Exception as e:  # noqa: BLE001
                code = fail(f"MTV.command({angle:.2f}) failed: {e}", 4)
                break
    finally:
        if mtv is not None:
            try:
                mtv.command(0)
                mtv.stop()
                import Jetson.GPIO as GPIO  # type: ignore

                GPIO.cleanup()
            except Exception as e:  # noqa: BLE001
                code = code or fail(f"cleanup failed: {e}", 5)
    return code


if __name__ == "__main__":
    sys.exit(main())
