#!/usr/bin/env python3
"""Interactive TVC zero calibration over USB CDC. Requires pyserial."""
import argparse
from dataclasses import dataclass
import os
from pathlib import Path
import secrets
import tempfile
import time

DEFAULT_SAVE = Path(__file__).resolve().parents[1] / "tvc-trim.txt"


@dataclass(frozen=True)
class State:
    x: int
    y: int
    x_pulse: int
    y_pulse: int
    neutral: int
    minimum: int
    maximum: int

    def validate(self):
        if not (0 < self.minimum <= self.neutral <= self.maximum <= 65535):
            raise ValueError("Invalid firmware pulse limits")
        self.validate_trims(self.x, self.y)
        if (self.x_pulse, self.y_pulse) != (self.neutral + self.x, self.neutral + self.y):
            raise ValueError("Applied pulses do not match reported trims")
        return self

    def validate_trims(self, x, y):
        for trim in (x, y):
            if not (-32768 <= trim <= 32767 and self.minimum <= self.neutral + trim <= self.maximum):
                raise ValueError(f"Trim must be {self.minimum-self.neutral}..{self.maximum-self.neutral} us")


class Client:
    def __init__(self, port, timeout=3.0):
        self.port = port
        self.timeout = timeout
        self.sequence = secrets.randbelow(0xFFFFFFFF)

    def request(self, trims=None):
        self.sequence = (self.sequence + 1) & 0xFFFFFFFF
        ident = str(self.sequence)
        command = f"GET {ident}\n" if trims is None else f"SET {ident} {trims[0]} {trims[1]}\n"
        payload = command.encode("ascii")
        if self.port.write(payload) != len(payload):
            raise RuntimeError("Incomplete serial write; position is uncertain")
        deadline = time.monotonic() + self.timeout
        pending = bytearray()
        while time.monotonic() < deadline:
            byte = self.port.read(1)
            if not byte:
                continue
            pending.extend(byte)
            if len(pending) > 256:
                raise RuntimeError("Oversized firmware reply")
            if byte != b"\n":
                continue
            words = pending.decode("ascii", errors="replace").split()
            pending.clear()
            if len(words) < 3 or words[:2] != ["TVC1", ident]:
                continue  # Ignore other firmware logs or stale acknowledgements.
            if words[2] == "ERR":
                raise RuntimeError("Teensy rejected command: " + " ".join(words[3:]))
            if len(words) != 10 or words[2] != "OK":
                raise RuntimeError("Malformed tuning acknowledgement")
            state = State(*map(int, words[3:])).validate()
            if trims is not None and (state.x, state.y) != trims:
                raise RuntimeError("Teensy acknowledged different trims; nothing saved")
            return state
        raise TimeoutError("No matching TVC1 acknowledgement. Check port/firmware; position may be uncertain")


def save_trim(path, state):
    """Atomic replacement: no history and no loss of previous file on failed write."""
    state.validate()
    contents = (
        "// Confirmed TVC trim in microseconds; X=bottom/p8, Y=top/p7.\n"
        "// Replace the two constants in teensy41-firmware/src/config.rs, then rebuild/flash.\n"
        f"// Neutral={state.neutral} us; applied X={state.x_pulse} us, Y={state.y_pulse} us.\n"
        f"pub const TVC_X_TRIM_US: i16 = {state.x};\n"
        f"pub const TVC_Y_TRIM_US: i16 = {state.y};\n"
    )
    temporary = None
    try:
        with tempfile.NamedTemporaryFile(mode="w", encoding="utf-8", dir=path.parent, delete=False) as handle:
            temporary = Path(handle.name)
            handle.write(contents)
            handle.flush()
            os.fsync(handle.fileno())
        os.replace(temporary, path)
    finally:
        if temporary is not None:
            temporary.unlink(missing_ok=True)


def apply_and_save(client, path, state, trims):
    state.validate_trims(*trims)
    confirmed = client.request(trims)
    if path is not None:
        save_trim(path, confirmed)
    return confirmed


def parse_trims(text, state):
    words = text.lower().split()
    if len(words) == 2 and words[0] in ("x", "y"):
        value = int(words[1])
        return (value, state.y) if words[0] == "x" else (state.x, value)
    if len(words) == 2:
        return tuple(map(int, words))
    raise ValueError("Enter: x 10 | y -10 | 10 -10 | status | save | quit")


def show(state):
    print(f"X/bottom/p8: trim={state.x:+d} us, pulse={state.x_pulse} us; "
          f"Y/top/p7: trim={state.y:+d} us, pulse={state.y_pulse} us")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", required=True, help="/dev/ttyACM0 in WSL or COM7 in Windows")
    storage = parser.add_mutually_exclusive_group()
    storage.add_argument("--save", type=Path, default=DEFAULT_SAVE, help="Latest confirmed trim file")
    storage.add_argument("--no-save", action="store_true", help="Temporary position checks; never write the zero-trim file")
    parser.add_argument("--status-only", action="store_true", help="Read current trims without moving or saving")
    args = parser.parse_args()
    try:
        import serial
    except ImportError:
        parser.error("Install pyserial using this Python's pip: python -m pip install pyserial")
    try:
        with serial.Serial(args.port, 115200, timeout=0.1, write_timeout=2) as port:
            port.dtr = True
            time.sleep(0.3)
            port.reset_input_buffer()
            # Invalidate an abandoned partial command; a bare newline could apply it.
            port.write(b" !\n")
            client = Client(port)
            state = client.request()
            show(state)
            if args.status_only:
                return 0
            print("Keep ESC/motor power disconnected and linkage clear. Start with 5-10 us adjustments.")
            print("Absolute trims in microseconds, NOT degrees or increments. X=bottom/p8; Y=top/p7.")
            print("Commands: x 10 | y -10 | 10 -10 | status | save | quit")
            if args.no_save:
                print("Temporary checkout: saving disabled. Restore the calibrated offsets before quitting.")
            else:
                print(f"Each confirmed change overwrites {args.save.resolve()}")
            print("Opening does not load or overwrite saved trims. Closing holds the last position.")
            while True:
                text = input("trim> ").strip().lower()
                if text in ("quit", "exit", "q"):
                    break
                if not text:
                    continue
                if text in ("status", "save"):
                    if text == "save" and args.no_save:
                        print("Saving is disabled for this checkout session.")
                        continue
                    state = client.request()
                    if text == "save":
                        save_trim(args.save, state)
                        print("Saved current confirmed trims.")
                else:
                    try:
                        trims = parse_trims(text, state)
                        state.validate_trims(*trims)
                    except ValueError as error:
                        print(error)
                        continue
                    state = apply_and_save(client, None if args.no_save else args.save, state, trims)
                    print("Applied temporarily; calibration file unchanged." if args.no_save else "Applied and saved.")
                show(state)
    except (EOFError, KeyboardInterrupt):
        print("\nClosed. Servos hold their last commanded position while powered.")
    except (OSError, RuntimeError, ValueError, serial.SerialException) as error:
        print(f"Stopped: {error}. No automatic movement retry. Previous saved file is preserved on failure.")
        print("A command may have applied before communication or saving failed; reconnect and use status/save.")
        return 1
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
