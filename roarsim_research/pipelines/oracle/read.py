import struct
import sys
from pathlib import Path

MAGIC = 0x53535A4D
WHEELS4 = 544
RAYCAST = 96
QUERY = 160


def vehicles(data, at, count):
    out = []
    for _ in range(count):
        pointer, kind = struct.unpack_from("<QI", data, at)
        at += 12
        state = struct.unpack_from("<13f", data, at)
        at += 52
        (nb4,) = struct.unpack_from("<I", data, at)
        at += 4
        wheels = data[at:at + nb4 * WHEELS4]
        at += nb4 * WHEELS4
        hits = []
        for _ in range(nb4):
            (has,) = struct.unpack_from("<I", data, at)
            at += 4
            hits.append(data[at:at + 4 * RAYCAST] if has else b"")
            at += 4 * RAYCAST if has else 0
        (drive_bytes,) = struct.unpack_from("<I", data, at)
        at += 4
        drive = data[at:at + drive_bytes]
        at += drive_bytes
        inputs = struct.unpack_from("<7f", data, at)
        at += 28
        component = struct.unpack_from("<16f", data, at)
        at += 64
        drag = struct.unpack_from("<4f", data, at)
        at += 16
        (nb_results,) = struct.unpack_from("<I", data, at)
        at += 4
        results = data[at:at + nb_results * QUERY]
        at += nb_results * QUERY
        out.append({"pointer": pointer, "type": kind, "pose": state[:7], "linear": state[7:10], "angular": state[10:13],
                    "wheels4": wheels, "hits": hits, "drive": drive, "inputs": inputs, "component": component, "drag": drag, "results": results})
    return out, at


def records(path):
    data = Path(path).read_bytes()
    at = 0
    while at + 36 <= len(data):
        magic, call, phase, dt, gx, gy, gz, count = struct.unpack_from("<3I4fI", data, at)
        assert magic == MAGIC, (at, hex(magic))
        at += 32
        try:
            cars, at = vehicles(data, at, count)
        except struct.error:
            return
        yield {"call": call, "phase": phase, "dt": dt, "gravity": (gx, gy, gz), "vehicles": cars}


def drive_fields(drive):
    analog = struct.unpack_from("<16f", drive, 0)
    use_auto, up, down = struct.unpack_from("<3?", drive, 64)
    current, target, = struct.unpack_from("<2I", drive, 68)
    engine, switch, autobox = struct.unpack_from("<3f", drive, 76)
    return {"analog": analog[:5], "auto": use_auto, "current": current, "target": target, "engine": engine, "switch": switch, "autobox": autobox}


if __name__ == "__main__":
    for index, record in enumerate(records(sys.argv[1])):
        if index >= int(sys.argv[2]) if len(sys.argv) > 2 else 4:
            break
        car = record["vehicles"][0]
        print(record["call"], record["phase"], record["dt"], car["pose"], car["linear"], drive_fields(car["drive"]))
