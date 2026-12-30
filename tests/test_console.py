"""Console tests using a simulated serial port and actual Tk widgets."""

import csv
from pathlib import Path
import tempfile
import tkinter as tk
import unittest
from unittest.mock import patch

import MeArm_AutoPad as app


class SerialLink:
    port = "SIM"

    def __init__(self):
        self.sent = []
        self.rx = bytearray()
        self.closed = False

    @property
    def in_waiting(self):
        return len(self.rx)

    def write(self, frame):
        assert not self.closed
        self.sent.append(frame)
        return len(frame)

    def read(self, count):
        data = bytes(self.rx[:count])
        del self.rx[:count]
        return data

    def close(self):
        self.closed = True

    def state(self, mode, pose, event, progress=0):
        fields = ["@MEARM", "1", mode, *map(str, pose), str(progress), "28", event]
        self.rx.extend((",".join(fields) + "\r\n").encode("ascii"))


def pad(base=0, arm=0, stop=False):
    return (base, arm, 0.0, 0.0), stop, False


class ConsoleTest(unittest.TestCase):
    def setUp(self):
        self.link = SerialLink()
        self.motion = app.IntegratedMotion()
        self.motion.connect(self.link, 0)

    def confirm_board(self, mode="IDLE", pose=app.HOME):
        self.motion.receive(1)
        self.link.state(mode, pose, "STATUS")
        self.motion.receive(1.1)

    def test_handshake_never_sends_angles_to_an_old_board(self):
        self.link.rx.extend(b"1:auto 2:step 3:stop\n")
        self.motion.receive(1)
        self.motion.select("pad")
        self.motion.propose(0, 100, 2)
        self.motion.flush(2)
        self.assertEqual(self.link.sent, [b"@HELLO\n"])
        self.assertFalse(self.motion.verified)
        self.motion.receive(17)
        self.assertTrue(self.link.closed)
        self.assertTrue(all(line == b"@HELLO\n" for line in self.link.sent))

    @patch("MeArm_AutoPad.time.monotonic", return_value=2)
    def test_auto_handoff_waits_and_rebases_the_first_move(self, _clock):
        self.confirm_board("AUTO", (77, 80, 42, 70))
        self.motion.select("pad")
        self.assertEqual(self.link.sent[-1], b"@HAND\n")
        for mode, current, event in (
            ("AUTO", (77, 80, 42, 70), "POINT_DONE"),
            ("RETURNING", (77, 80, 42, 70), "RETURNING"),
        ):
            self.link.state(mode, current, event)
            self.motion.receive(3)
            self.motion.tick(3.1, set(), pad(.9), True, False)
            self.motion.flush(3.1)
        self.assertEqual(self.link.sent, [b"@HELLO\n", b"@HAND\n"])
        self.link.state("HAND", app.HOME, "HAND_READY")
        self.motion.receive(4)
        self.motion.tick(4.1, set(), pad(.9), True, False)
        self.motion.flush(4.1)
        self.assertEqual(self.link.sent[-1], b"@HAND\n")
        self.motion.tick(4.2, set(), pad(), True, False)
        self.motion.tick(4.3, set(), pad(.9, .4), True, False)
        self.motion.flush(4.3)
        self.assertEqual(self.link.sent[-1], b"@MOVE,91,64,25,20\n")
        self.assertEqual(self.motion.pose, app.HOME)
        self.motion.tick(4.4, set(), pad(.9, stop=True), True, False)
        self.assertEqual(self.link.sent[-1], b"@HOLD\n")
        self.link.state("HAND", (91, 64, 25, 20), "HOLD")
        self.motion.receive(4.5)
        self.assertEqual(self.motion.pose, (91, 64, 25, 20))
        self.assertTrue(self.motion.paused)

    @patch("MeArm_AutoPad.time.monotonic", return_value=2)
    def test_pad_disconnect_holds_and_board_reset_rechecks_handshake(self, _clock):
        self.confirm_board()
        self.motion.select("pad")
        self.link.state("HAND", app.HOME, "HAND_READY")
        self.motion.receive(3)
        self.motion.tick(3, set(), pad(), True, False)
        self.motion.tick(3.1, set(), pad(.95), True, False)
        self.motion.flush(3.1)
        self.motion.tick(3.2, set(), None, True, False)
        self.assertEqual(self.link.sent[-1], b"@HOLD\n")
        self.link.state("IDLE", app.HOME, "BOOT")
        self.motion.receive(3.3)
        self.assertFalse(self.motion.verified)
        self.assertTrue(self.motion.paused)
        self.assertEqual(self.link.sent[-1], b"@HELLO\n")

    @patch("MeArm_AutoPad.time.monotonic", return_value=2)
    def test_a_pose_outside_manual_limits_does_not_cause_a_jump(self, _clock):
        self.confirm_board("IDLE", app.ROUTES["A"])
        self.motion.select("manual")
        self.link.state("HAND", app.ROUTES["A"], "HAND_READY")
        self.motion.receive(3)
        self.motion.limits[1] = (59, 69)
        self.motion.propose(1, 46, 3.1)
        self.motion.flush(3.1)
        self.assertEqual(self.link.sent[-1], b"@HAND\n")
        self.assertIn("超出人工限位", self.motion.note)
        self.assertEqual(self.motion.return_route(), "A")

    @patch("MeArm_AutoPad.time.monotonic", return_value=2)
    def test_return_finishes_idle_and_does_not_start_the_trajectory(self, _clock):
        self.confirm_board("IDLE", app.ROUTES["B"])
        self.motion.select("manual")
        self.link.state("HAND", app.ROUTES["B"], "HAND_READY")
        self.motion.receive(3)
        self.assertEqual(self.motion.return_route(), "B")
        self.assertFalse(self.motion.can_start)
        self.motion.automatic_command("@HOME,B", "home", "returning")
        self.link.state("RETURNING", app.ROUTES["B"], "RETURNING")
        self.motion.receive(4)
        self.assertFalse(self.motion.can_start)
        self.link.state("IDLE", app.HOME, "HOME_DONE")
        self.motion.receive(5)
        self.assertTrue(self.motion.can_start)
        self.assertEqual(self.link.sent[-1], b"@HOME,B\n")

    def test_preview_widgets_and_both_exports(self):
        root = tk.Tk()
        root.withdraw()
        try:
            window = app.IntegratedWindow(root)
            root.update_idletasks()
            window.active_window = True
            window.sliders[0].set(94)
            window.update()
            self.assertEqual(window.motion.pose, (94, 64, 25, 20))
            window.save_point()
            with tempfile.TemporaryDirectory(dir=".") as dirname:
                csv_file = Path(dirname) / "points.csv"
                txt_file = Path(dirname) / "points.txt"
                app.original.export_points(csv_file, window.points, "csv")
                app.original.export_points(txt_file, window.points, "txt")
                with csv_file.open(encoding="utf-8-sig", newline="") as stream:
                    self.assertEqual(list(csv.reader(stream))[1], ["94", "64", "25", "20"])
                self.assertIn("{94, 64, 25, 20}", txt_file.read_text(encoding="utf-8"))
            self.assertTrue(window.home_button.instate(("disabled",)))
        finally:
            root.destroy()


if __name__ == "__main__":
    unittest.main()
