"""NUC controller preview. Publishes only SWERVE_PREVIEW. Never opens USB."""
import argparse
import errno
import math
import os
import time
import lcm
from chassis import TURN, RPM_RAW, load_config, WheelSolver
from gamepad import Pad, PERIOD
from wheel_preview_t import wheel_preview_t


def frame(solver, angles, pad, seq, now):
    cfg = solver.cfg
    m = wheel_preview_t()
    m.seq, m.armed = seq, int(pad.armed)
    m.length, m.width = cfg["wheelbase_m"], cfg["track_m"]
    m.vx, m.vy, m.wz = pad.command()
    targets = solver.step((m.vx, m.vy, m.wz), angles, now)
    for i, (angle, raw) in enumerate(targets):
        zero, _, _, steer, drive = cfg["wheels"][i]
        angles[i] = angle
        m.angle[i] = (angle - zero) * steer * math.tau / TURN
        m.rpm[i] = raw * drive / (RPM_RAW * cfg["drive_ratio"])
    return m


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--device", default="/dev/input/js0")
    parser.add_argument("--config", default="config.json")
    parser.add_argument("--axes", type=int, nargs=3, default=(1, 0, 3))
    parser.add_argument("--buttons", type=int, nargs=3, default=(4, 5, 1))
    args = parser.parse_args()
    cfg = load_config(args.config, preview=True)
    solver = WheelSolver(cfg)
    angles = [w[0] for w in cfg["wheels"]]
    bus = lcm.LCM("udpm://239.255.76.68:17668?ttl=1")
    seq = 0
    while True:
        try:
            with open(args.device, "rb", buffering=0) as js:
                pad = Pad(args.axes, args.buttons, cfg)
                solver.reset()
                os.set_blocking(js.fileno(), False)
                tick = time.monotonic()
                while True:
                    data = js.read(2048)
                    if data == b"":
                        break
                    if data:
                        pad.update(data)
                    seq += 1
                    msg = frame(solver, angles, pad, seq, time.monotonic())
                    bus.publish("SWERVE_PREVIEW", msg.encode())
                    tick = max(tick + PERIOD, time.monotonic())
                    time.sleep(max(0, tick - time.monotonic()))
        except OSError as exc:
            if exc.errno not in (errno.ENOENT, errno.ENODEV, errno.EIO):
                raise
        time.sleep(1)


if __name__ == "__main__":
    main()
