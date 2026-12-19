"""Read-only link check. No LCM or motors required."""
import secrets
import struct
import sys
import time
import usb.core
import usb.util
from chassis import MAGIC, checksum, pack


def run(count):
    if not 10 <= count <= 1000000:
        raise SystemExit("expected 10..1000000 writes")
    dev = usb.core.find(idVendor=0x1111, idProduct=0x2222)
    if dev is None:
        raise SystemExit("1111:2222 missing")
    detach = dev.is_kernel_driver_active(0)
    if detach:
        dev.detach_kernel_driver(0)
    seen = [set(), set()]
    wrong_slot = 0
    timeouts = bad = 0
    lag = [[], []]
    try:
        usb.util.claim_interface(dev, 0)
        start = time.monotonic()
        base = secrets.randbelow(0x70000000) + 1
        for n in range(count):
            seq = base + n
            cmd = pack(seq, False, [(0, 0)]*4)
            # Separate sequence ranges distinguish SPI3 from SPI1.
            struct.pack_into("<I", cmd, 124, seq ^ 0x80000000)
            struct.pack_into("<I", cmd, 372, checksum(cmd[:372]))
            dev.write(1, cmd, 100)
            try:
                buf = dev.read(0x81, 512, 20)
            except usb.core.USBTimeoutError:
                timeouts += 1
                continue
            if len(buf) != 512 or checksum(buf) or struct.unpack_from("<I", buf, 504)[0] != MAGIC:
                bad += 1
                continue
            for i, offset in enumerate((0, 168)):
                block = buf[offset:offset+76]
                if not any(block):
                    continue
                magic, echo = struct.unpack_from("<II", block)
                if checksum(block) or magic != MAGIC:
                    bad += 1
                elif base <= (echo & 0x7fffffff) <= seq:
                    if echo >> 31 != i:
                        wrong_slot += 1
                    else:
                        seen[i].add(echo)
                        lag[i].append(seq - (echo & 0x7fffffff))
        print("last SPI3/SPI1", hex(seq), hex(seq ^ 0x80000000), "wrong slot", wrong_slot)
        print("writes", count, "seconds", round(time.monotonic()-start, 3),
              "timeouts", timeouts, "bad", bad)
        for name, replies, unique in zip(("SPI3", "SPI1"), lag, seen):
            print(name, "matches", len(replies), "distinct", len(unique),
                  "lag in writes", (min(replies), max(replies)) if replies else "-")
    finally:
        usb.util.dispose_resources(dev)
        if detach:
            dev.attach_kernel_driver(0)
    if wrong_slot or bad or max(map(len, seen)) < count * 0.9:
        raise SystemExit(1)


if __name__ == "__main__":
    run(int(sys.argv[1]) if len(sys.argv) > 1 else 1000)
