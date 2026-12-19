"""Linux joydev -> CHASSIS_CMD. Preview locally unless --send is given."""
import argparse
import json
import math
import os
import struct
import time
from pathlib import Path

PERIOD = 0.02
ZERO = (0., 0., 0.)
EVENT = struct.Struct("=IhBB")  # js_event: timestamp, value, type, number


def shape(raw):
    x = min(1., max(0., (abs(raw) / 32767 - 0.08) / 0.92))
    return -math.copysign((x + x**3) / 2, raw)


class Pad:
    def __init__(self, axes=(1, 0, 3), buttons=(4, 5, 1), cfg=None):
        if cfg is None:
            with open(Path(__file__).with_name("config.json")) as f:
                cfg = json.load(f)
        speed = math.pi * cfg["diameter_m"] * cfg["max_rpm"] / (60 * cfg["drive_ratio"])
        self.linear = (speed * cfg["normal_fraction"], speed)
        radius = math.hypot(cfg["wheelbase_m"], cfg["track_m"]) / 2
        self.yaw = tuple(min(w, speed/radius) for w in cfg["yaw_rad_s"])
        self.step = (min(speed*4, 2.5)*PERIOD,)*2 + (4*PERIOD,)
        self.axes = axes
        self.lb, self.rb, self.stop = buttons
        self.values, self.buttons = {}, {}
        self.armed = False
        self.velocity = ZERO

    def update(self, data):
        for _, value, kind, number in EVENT.iter_unpack(data):
            if kind & 2:
                self.values[number] = value
            elif kind & 1:
                self.buttons[number] = bool(value)
                if number == self.stop and value or number == self.lb and not value:
                    self.armed = False
                    self.velocity = ZERO
                elif number == self.lb and value and not (kind & 0x80):
                    # Require a new press with centered sticks, including after B.
                    self.armed = self.buttons.get(self.stop) is False and all(
                        i in self.values and shape(self.values[i]) == 0 for i in self.axes)

    def command(self):
        if not self.armed:
            return ZERO
        x, y, w = (shape(self.values[i]) for i in self.axes)
        gear = int(self.buttons.get(self.rb, False))
        speed, yaw = self.linear[gear], self.yaw[gear]
        scale = speed / max(1., math.hypot(x, y))
        goal = (x * scale, y * scale, w * yaw)
        self.velocity = tuple(old + max(-step, min(step, new - old))
                              for old, new, step in zip(self.velocity, goal, self.step))
        return self.velocity


def run(fd, pad, publish=None):
    tick = display = time.monotonic()
    started = False
    try:
        while True:
            try:
                data = os.read(fd, EVENT.size * 256)
                if not data:
                    raise OSError("gamepad disconnected")
                pad.update(data)
            except BlockingIOError:
                pass
            cmd = pad.command()
            now = time.monotonic()
            if publish and (started or pad.armed):
                started = True
                publish(cmd)
            if now >= display:
                print("armed", pad.armed, "vx vy wz", *(round(v, 3) for v in cmd),
                      "axes", pad.values, "pressed", [i for i,v in pad.buttons.items() if v],
                      flush=True)
                display = now + 0.2
            tick = max(tick + PERIOD, now)
            time.sleep(max(0., tick - time.monotonic()))
    finally:
        if started:
            publish(ZERO)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--device", default="/dev/input/js0")
    parser.add_argument("--config", default=Path(__file__).with_name("config.json"))
    parser.add_argument("--axes", nargs=3, type=int, default=(1, 0, 3), metavar=("LY","LX","RX"))
    parser.add_argument("--buttons", nargs=3, type=int, default=(4, 5, 1), metavar=("LB","RB","B"))
    parser.add_argument("--send", action="store_true", help="publish at 50 Hz after first LB press")
    args = parser.parse_args()
    publish = None
    if args.send:
        import lcm
        from chassis_cmd_t import chassis_cmd_t
        lc = lcm.LCM()
        msg = chassis_cmd_t()

        def publish(cmd):
            msg.vx, msg.vy, msg.wz = cmd
            lc.publish("CHASSIS_CMD", msg.encode())

    print("CHASSIS_CMD 50 Hz" if publish else "Preview only", args.device)
    try:
        with open(args.config) as f:
            cfg = json.load(f)
        with open(args.device, "rb", buffering=0) as dev:
            os.set_blocking(dev.fileno(), False)
            run(dev.fileno(), Pad(args.axes, args.buttons, cfg), publish)
    except KeyboardInterrupt:
        pass
    except OSError as exc:
        raise SystemExit(f"{args.device}: {exc}") from exc


if __name__ == "__main__":
    main()
