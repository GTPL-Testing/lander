import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch

from tvc_tune import Client, State, apply_and_save, parse_trims, save_trim


class FakePort:
    def __init__(self, reply="OK 20 -15 1520 1485 1500 900 2100", stale=False):
        self.reply = reply
        self.stale = stale
        self.buffer = bytearray()
        self.writes = []

    def write(self, data):
        self.writes.append(data)
        ident = data.decode().split()[1]
        if self.stale:
            self.buffer.extend(b"TVC1 -1 OK 99 99 1599 1599 1500 900 2100\n")
        self.buffer.extend(f"TVC1 {ident} {self.reply}\n".encode())
        return len(data)

    def read(self, _size):
        result = bytes(self.buffer[:1])
        del self.buffer[:1]
        return result


class TuningTests(unittest.TestCase):
    def setUp(self):
        self.state = State(0, 0, 1500, 1500, 1500, 900, 2100)

    def test_absolute_axis_edits_preserve_other_axis(self):
        current = State(20, -15, 1520, 1485, 1500, 900, 2100)
        self.assertEqual(parse_trims("x -10", current), (-10, -15))
        self.assertEqual(parse_trims("y +10", current), (20, 10))
        self.assertEqual(parse_trims("5 -5", current), (5, -5))
        for text in ["1", "x 1.5", "x 2 3", "nan 0"]:
            with self.assertRaises(ValueError):
                parse_trims(text, current)

    def test_acknowledged_changes_replace_file_without_history(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "trim.txt"
            save_trim(path, self.state)
            client = Client(FakePort(stale=True))
            confirmed = apply_and_save(client, path, self.state, (20, -15))
            self.assertEqual((confirmed.x, confirmed.y), (20, -15))
            text = path.read_text()
            self.assertIn("pub const TVC_X_TRIM_US: i16 = 20;", text)
            self.assertIn("pub const TVC_Y_TRIM_US: i16 = -15;", text)
            self.assertEqual(text.count("pub const"), 2)
            self.assertNotIn("i16 = 0;", text)

    def test_rejected_mismatched_and_malformed_replies_preserve_file(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "trim.txt"
            save_trim(path, self.state)
            previous = path.read_bytes()
            for reply in ["ERR range", "OK 0 0 1500 1500 1500 900 2100",
                          "OK 20 -15 1500 1485 1500 900 2100", "OK garbage"]:
                with self.assertRaises((RuntimeError, ValueError)):
                    apply_and_save(Client(FakePort(reply)), path, self.state, (20, -15))
                self.assertEqual(path.read_bytes(), previous)

    def test_timeout_does_not_save_or_retry_movement(self):
        port = FakePort()
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "trim.txt"
            with self.assertRaises(TimeoutError):
                apply_and_save(Client(port, timeout=0), path, self.state, (20, -15))
            self.assertFalse(path.exists())
            self.assertEqual(len(port.writes), 1)

    def test_invalid_trim_never_sent(self):
        port = FakePort()
        with self.assertRaises(ValueError):
            apply_and_save(Client(port), Path("unused.txt"), self.state, (601, 0))
        self.assertEqual(port.writes, [])

    def test_temporary_checkout_applies_without_saving(self):
        with patch("tvc_tune.save_trim") as save:
            confirmed = apply_and_save(Client(FakePort()), None, self.state, (20, -15))
            self.assertEqual((confirmed.x, confirmed.y), (20, -15))
            save.assert_not_called()

    def test_failed_atomic_replace_keeps_previous_and_removes_temporary(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "trim.txt"
            save_trim(path, self.state)
            previous = path.read_bytes()
            with patch("tvc_tune.os.replace", side_effect=OSError("test failure")):
                with self.assertRaises(OSError):
                    save_trim(path, State(20, -15, 1520, 1485, 1500, 900, 2100))
            self.assertEqual(path.read_bytes(), previous)
            self.assertEqual(list(Path(directory).iterdir()), [path])


if __name__ == "__main__":
    unittest.main()
