import struct
import unittest
import json
import math
from unittest.mock import mock_open, patch
from chassis import MAGIC, TURN, WheelSolver, checksum, load_config, pack, solve, unpack

cfg = dict(wheelbase_m=0.6, track_m=0.5, diameter_m=0.1397,
           drive_ratio=1, max_rpm=5, wheels=[[0,-17000,17000,1,1]]*4)


class TestChassis(unittest.TestCase):
    def test_lateral_boundary_and_reverse(self):
        limits = dict(cfg, wheels=[[0,-16384,16384,1,1]]*4)
        for side in (-1, 1):
            angles = [side*16384]*4
            for degree, direction in [(89,1), (90.1,1), (93,1), (-89,-1), (-90,-1)]:
                a = math.radians(side*degree)
                result = solve((math.cos(a), math.sin(a), 0), angles, limits)
                for angle, rpm in result:
                    self.assertTrue(16000 < angle*side <= 16384)
                    self.assertGreater(rpm*direction, 0)

    def test_confirm_crossing_and_keep_limits(self):
        limits = dict(cfg, wheels=[[0,-16384,16384,1,1]]*4,
                      steer_max_deg_s=180, filter_tau_s=.06)
        solver = WheelSolver(limits)
        angles = [16384]*4
        for n in range(90):
            cmd = (0,1,0) if n == 4 else (-.2,1,0)
            result = solver.step(cmd, angles, n*.02)
            a, speed = result[0]
            if n < 10:
                self.assertEqual(a, 16384)
                if n != 4:
                    self.assertEqual(speed, 0)
            self.assertLessEqual(abs(a-angles[0]), TURN*.01+1)
            self.assertLessEqual(abs(a), 16384)
            angles = [p for p,_ in result]
        self.assertAlmostEqual(a*360/TURN, -78.69, places=1)
        self.assertLess(speed, 0)

    def test_rectangular_spin(self):
        limits = dict(cfg, wheelbase_m=.610, track_m=.330)
        spin = solve((0,0,1), [0]*4, limits)
        for (angle, _), sign in zip(spin, [-1,1,1,-1]):
            self.assertAlmostEqual(angle*360/TURN, sign*math.degrees(math.atan2(610,330)), places=2)

    def test_steer_rate_both_loops(self):
        for hz in (50, 500):
            solver = WheelSolver(dict(cfg, steer_max_deg_s=30, filter_tau_s=.15))
            angles = [0]*4
            for n in range(hz*5+1):
                targets = solver.step((0,1,0), angles, n/hz)
                new = [a for a, _ in targets]
                self.assertLessEqual(abs(new[0]-angles[0]), 30*TURN/360/hz+1)
                angles = new
                if n == hz:
                    self.assertAlmostEqual(abs(angles[0])*360/TURN, 30, places=2)
            self.assertEqual(abs(angles[0]), 16384)
            self.assertEqual(solver.step((0,0,0), angles, 5.02), [(a,0) for a in angles])

    def test_unfiltered_drive_and_steer_reset(self):
        solver = WheelSolver(dict(cfg, steer_max_deg_s=30, filter_tau_s=.15))
        for i, vx in enumerate([1, .01, -1, 0]):
            cmd = (vx,0,0)
            self.assertEqual(solver.step(cmd, [0]*4, i/100), solve(cmd, [0]*4, cfg))
        solver.reset()
        self.assertEqual(solver.step((1,0,0), [1000]*4, 5)[0][0], 1000)
        self.assertLessEqual(1000-solver.step((1,0,0), [1000]*4, 6)[0][0], 274)

    def test_preview_only_limits(self):
        data = dict(cfg, wheels=[[None,None,None,1,1]]*4)
        with patch("builtins.open", mock_open(read_data=json.dumps(data))):
            self.assertEqual(load_config("example", True)["wheels"][0], [0,-16384,16384,1,1])
            with self.assertRaises(ValueError):
                load_config("example")

    def test_single_stationary_wheel(self):
        # Rotate about FL. Only that wheel has a zero velocity vector.
        result = solve((0.25,-0.30,1), [123,0,16384,0], cfg)
        self.assertEqual(result[0], (123,0))
        self.assertTrue(all(speed for _, speed in result[1:]))

    def test_forward_reverse(self):
        for sign in (1, -1):
            self.assertEqual(solve((sign,0,0), [0]*4, cfg), [(0,sign*5592)]*4)

    def test_lateral(self):
        self.assertEqual(solve((0,1,0), [16384]*4, cfg), [(16384,5592)]*4)

    def test_rotate(self):
        result = solve((0,0,1), [0]*4, cfg)
        self.assertEqual([r > 0 for a,r in result], [False,True,False,True])
        self.assertEqual([a > 0 for a,r in result], [False,True,True,False])

    def test_limits_and_idle(self):
        angles = [100,0,-200,30]
        narrow = dict(cfg, wheels=[[0,-500,500,1,1]]*4)
        for cmd in [(0,1,0), (0,0,0)]:
            self.assertEqual(solve(cmd, angles, narrow), [(a,0) for a in angles])

    def test_packets(self):
        cmd = pack(42, True, [(1,-2),(3,4),(-5,6),(7,8)])
        self.assertEqual((len(cmd), checksum(cmd)), (376,0))
        self.assertEqual(struct.unpack_from("<II4i",cmd,124), (42,1,-5,6,7,8))
        self.assertEqual(struct.unpack_from("<I",cmd,244)[0], MAGIC)
        buf = bytearray(512)
        for i, offset in enumerate((0,168)):
            struct.pack_into("<II8i", buf, offset, MAGIC,42,2*i,-1,3,1,2*i+1,6,3,1)
            struct.pack_into("<I",buf,offset+72,checksum(buf[offset:offset+72]))
        struct.pack_into("<I",buf,504,MAGIC)
        struct.pack_into("<I",buf,508,checksum(buf))
        self.assertEqual(unpack(buf)[0], (0,1,2,3))
        buf[8] ^= 1
        self.assertIsNone(unpack(buf))
