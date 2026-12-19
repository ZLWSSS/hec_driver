import unittest
from unittest.mock import patch

from gamepad import EVENT, ZERO, Pad, run
from chassis import load_config
from pathlib import Path


def event(kind, number, value):
    return EVENT.pack(0, value, kind, number)


CENTER = b"".join(event(0x82, i, 0) for i in (0, 1, 3)) + event(0x81, 1, 0)
LB = event(1, 4, 1)
RELEASE = event(1, 4, 0)
FORWARD = event(2, 1, -32767)


class TestPad(unittest.TestCase):
    def test_initial_press_and_off_center(self):
        pad = Pad()
        pad.update(CENTER + event(0x81, 4, 1) + FORWARD)
        self.assertEqual(pad.command(), ZERO)
        pad.update(RELEASE + LB)
        self.assertFalse(pad.armed)

    def test_axes_deadzone_and_ramp(self):
        for i, axis in enumerate((1, 0, 3)):
            pad = Pad(cfg=load_config(Path(__file__).with_name("config.json"), preview=True))
            pad.update(CENTER + LB + event(2, axis, -2000))
            self.assertEqual(pad.command(), ZERO)
            pad.update(event(2, axis, -32767))
            self.assertEqual(pad.command()[i], pad.step[i])
            for _ in range(60):
                cmd = pad.command()
            self.assertEqual(cmd[i], pad.yaw[0] if i == 2 else pad.linear[0])
            pad.update(event(1, 5, 1))
            self.assertGreater(pad.command()[i], cmd[i])
            pad.update(RELEASE)
            self.assertEqual(pad.command(), ZERO)

    def test_stop_requires_rearm(self):
        pad = Pad()
        pad.update(CENTER + LB + FORWARD)
        self.assertGreater(pad.command()[0], 0)
        pad.update(event(1, 1, 1) + event(1, 1, 0))
        self.assertEqual(pad.command(), ZERO)
        pad.update(RELEASE + event(2, 1, 0) + LB + FORWARD)
        self.assertGreater(pad.command()[0], 0)

    def test_disconnect(self):
        sent = []
        with patch("gamepad.os.read", side_effect=[CENTER, LB + FORWARD, b""]), \
                patch("gamepad.time.sleep"), patch("builtins.print"):
            with self.assertRaises(OSError):
                run(0, Pad(), sent.append)
        self.assertEqual(sent, [(Pad().step[0], 0., 0.), ZERO])
