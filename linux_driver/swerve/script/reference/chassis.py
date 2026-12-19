"""Four wheels in FL, FR, RL, RR order. No arguments = read only."""
import argparse
import json
import math
import struct
import time
from functools import reduce
from operator import xor

MAGIC = 0x31525753
TURN = 65536
RPM_RAW = 512 * 4096 / 1875


def solve(cmd, angles, cfg, previous=None):
    vx, vy, wz = cmd
    stop = [(a, 0) for a in angles]
    out = []
    for i, (actual, wheel) in enumerate(zip(angles, cfg["wheels"])):
        zero, low, high, steer, drive = wheel
        x = cfg["wheelbase_m"] * (0.5 if i < 2 else -0.5)
        y = cfg["track_m"] * (0.5 if i % 2 == 0 else -0.5)
        u, v = vx - wz*y, vy + wz*x
        speed = math.hypot(u, v)
        if not low <= actual <= high or not math.isfinite(speed):
            return stop
        if speed < 1e-6:
            out.append((actual, 0))
            continue
        # Position is already on the gearbox output (manual V2.1 §9.2.5).
        base = zero + steer * round(math.atan2(v, u) * TURN / math.tau)
        choices = [(base + k * (TURN//2), -1 if k % 2 else 1)
                   for k in range(-3, 4) if low <= base + k * (TURN//2) <= high]
        if not choices:
            return stop
        ref = actual if previous is None else previous[i]
        goal, sign = min(choices, key=lambda p: (abs(p[0] - actual), abs(p[0] - ref)))
        # Near a hard stop, keep the same end of the steering axis. The
        # opposite rolling direction gives an equivalent heading modulo 180°.
        desired = goal
        margin = cfg.get("limit_margin_deg", 4) * TURN / 360
        if abs(goal - ref) > TURN/4:
            alt = goal + (TURN//2 if ref > goal else -TURN//2)
            if low - margin <= alt <= high + margin and abs(alt - ref) < abs(goal - ref):
                desired, sign = alt, -sign
                goal = min(high, max(low, alt))
        rpm = speed * 60 / (math.pi * cfg["diameter_m"]) * cfg["drive_ratio"]
        align = max(0, math.cos((desired - actual) * math.tau / TURN))
        out.append((goal, drive * sign * rpm * align))
    scale = cfg["max_rpm"] / max(cfg["max_rpm"], *(abs(r) for _, r in out))
    return [(a, round(r * scale * RPM_RAW)) for a, r in out]


class WheelSolver:
    """Filter steering only. Drive speed planning belongs to the caller."""
    def __init__(self, cfg):
        self.cfg = cfg
        self.rate = cfg["steer_max_deg_s"] * TURN / 360
        self.tau = cfg["filter_tau_s"]
        self.reset()

    def reset(self):
        self.last = None
        self.pending = [None] * 4

    def step(self, cmd, angles, now):
        if self.last is None:
            self.positions = list(angles)
            self.goals = list(angles)
            self.last = now
        # Never catch up a long scheduling pause with a single large step.
        dt = min(0.05, max(0., now - self.last))
        self.last = now
        alpha = -math.expm1(-dt / self.tau)
        limit = self.rate * dt
        out = []
        for i, (goal, speed) in enumerate(solve(cmd, angles, self.cfg, self.goals)):
            # A joystick crossing the lateral axis can briefly request the
            # other end stop. Confirm large moves with zero rolling speed.
            if abs(goal - self.goals[i]) > TURN/3 and abs(goal - angles[i]) > TURN/3:
                if self.pending[i] is None:
                    self.pending[i] = now
                if now - self.pending[i] < self.cfg.get("flip_confirm_s", .10):
                    out.append((round(self.positions[i]), 0))
                    continue
            self.pending[i] = None
            self.goals[i] = goal
            # The mechanical axis cannot wrap across its end stops.
            change = alpha * (goal - self.positions[i])
            self.positions[i] += max(-limit, min(limit, change))
            out.append((round(self.positions[i]), speed))
        return out


def checksum(buf):
    return reduce(xor, struct.unpack(f"<{len(buf)//4}I", buf))


def pack(seq, enable, targets):
    buf = bytearray(376)
    for chip in range(2):
        offset = 124 * chip
        a, b = targets[2*chip:2*chip+2]
        struct.pack_into("<II4i", buf, offset, seq, enable, *a, *b)
        struct.pack_into("<I", buf, offset+120, MAGIC)
    struct.pack_into("<I", buf, 372, checksum(buf))
    return buf


def unpack(buf):
    if len(buf) != 512 or checksum(buf) or struct.unpack_from("<I", buf, 504)[0] != MAGIC:
        return None
    rows = []
    for offset in (0, 168):
        if checksum(buf[offset:offset+76]) or struct.unpack_from("<I", buf, offset)[0] != MAGIC:
            return None
        rows.extend(struct.unpack_from("<4i", buf, offset+j) for j in (8, 24))
    return list(zip(*rows))


def load_config(path, preview=False):
    with open(path) as f:
        cfg = json.load(f)
    cfg.setdefault("steer_max_deg_s", 180)
    cfg.setdefault("filter_tau_s", 0.06)
    if not 0 <= cfg.get("limit_margin_deg", 4) <= 10 or not 0 <= cfg.get("flip_confirm_s", .10) <= 1:
        raise ValueError("check limit_margin_deg and flip_confirm_s")
    if preview:
        cfg["max_rpm"] = cfg.get("preview_max_rpm", cfg["max_rpm"])
    for key in ("wheelbase_m", "track_m", "diameter_m", "drive_ratio", "max_rpm",
                "steer_max_deg_s", "filter_tau_s"):
        if not cfg[key] or not 0 < cfg[key] < math.inf:
            raise ValueError(key)
    if len(cfg["wheels"]) != 4:
        raise ValueError("expected FL FR RL RR")
    for wheel in cfg["wheels"]:
        if preview and wheel[:3] == [None, None, None]:
            wheel[:3] = [0, -16384, 16384]
        zero, lo, hi, steer, drive = wheel
        if not (all(type(n) is int for n in (zero, lo, hi)) and
                -32768 <= lo < zero < hi <= 32767 and steer in (-1, 1) and drive in (-1, 1)):
            raise ValueError("calibrate wheel zero, limits and signs before --drive")
    return cfg


def describe(targets, cfg):
    result = []
    for name, (inc, raw), wheel in zip(("FL","FR","RL","RR"), targets, cfg["wheels"]):
        degrees = (inc - wheel[0]) * wheel[3] * 360 / TURN
        result.append(f"{name} {degrees:+6.1f}deg {raw/RPM_RAW:+5.2f}rpm")
    return " | ".join(result)


def main():
    parser = argparse.ArgumentParser()
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument("--drive", metavar="CONFIG")
    mode.add_argument("--preview", metavar="CONFIG", help="LCM only, simulate rate-limited steering")
    args = parser.parse_args()
    path = args.preview or args.drive
    cfg = load_config(path, bool(args.preview)) if path else None
    import lcm
    from chassis_cmd_t import chassis_cmd_t
    from chassis_state_t import chassis_state_t

    lc = lcm.LCM()
    cmd, received = (0, 0, 0), -1

    def on_cmd(channel, data):
        nonlocal cmd, received
        m = chassis_cmd_t.decode(data)
        cmd, received = (m.vx, m.vy, m.wz), time.monotonic()

    if cfg:
        solver = WheelSolver(cfg)
        lc.subscribe("CHASSIS_CMD", on_cmd).set_queue_capacity(1)
    if args.preview:
        print("Preview only, no USB. Uncalibrated wheels use zero 0 and +/-90 degrees.")
        angles = [w[0] for w in cfg["wheels"]]
        display = 0
        while True:
            lc.handle_timeout(20)
            now = time.monotonic()
            motion = cmd if now - received < 0.2 else (0, 0, 0)
            targets = solver.step(motion, angles, now)
            angles = [angle for angle, _ in targets]
            if now >= display:
                print(describe(targets, cfg), flush=True)
                display = now + 0.1

    import usb.core
    import usb.util
    dev = usb.core.find(idVendor=0x1111, idProduct=0x2222)
    if dev is None:
        raise SystemExit("Beast USB2CAN not found")
    detached = dev.is_kernel_driver_active(0)
    if detached:
        dev.detach_kernel_driver(0)
    state = chassis_state_t()
    targets = [(0, 0)] * 4
    samples, fresh = [0]*4, [-1]*4
    seq, publish, display, enable = 0, 0, 0, False
    try:
        usb.util.claim_interface(dev, 0)
        while True:
            lc.handle_timeout(0)
            now = time.monotonic()
            if now - received >= 0.2 or now - min(fresh) >= 0.1:
                enable = False
                if cfg:
                    solver.reset()
            seq = (seq + 1) & 0xffffffff
            dev.write(0x01, pack(seq, enable, targets), 50)
            try:
                buf = dev.read(0x81, 512, 20)
                rows = unpack(buf)
            except usb.core.USBTimeoutError:
                rows = None
            if not rows:
                continue
            state.angle_inc, state.speed_raw, state.samples, state.ready = rows
            now = time.monotonic()
            for i, count in enumerate(state.samples):
                if count != samples[i]:
                    samples[i], fresh[i] = count, now
            if now >= publish:
                lc.publish("CHASSIS_STATE", state.encode())
                publish = now + 0.01
            if now >= display:
                print("angle, speed, samples, ready", rows, flush=True)
                if cfg:
                    held = [struct.unpack_from("<I", buf, i)[0] for i in (40,44,208,212)]
                    print(describe(targets, cfg), "hold", held, flush=True)
                display = now + 0.5
            if cfg and now - received < 0.2 and now - min(fresh) < 0.1:
                if all(state.ready):
                    targets = solver.step(cmd, state.angle_inc, now)
                else:
                    solver.reset()
                    targets = [(a, 0) for a in state.angle_inc]
                enable = True
            else:
                enable = False
    finally:
        usb.util.dispose_resources(dev)
        if detached:
            dev.attach_kernel_driver(0)


if __name__ == "__main__":
    main()
