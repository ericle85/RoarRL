import math
import struct
import subprocess
import sys

executable, scene, setup, friction, spawn_path = sys.argv[1:]
process = subprocess.Popen([executable, scene, setup, friction], stdin=subprocess.PIPE, stdout=subprocess.PIPE)
process.stdin.write(open(spawn_path, "rb").read())
process.stdin.flush()


def send(control):
    process.stdin.write(struct.pack("<5f", *control, 0.0, 0.0))
    process.stdin.flush()
    data = process.stdout.read(52)
    assert len(data) == 52
    return struct.unpack("<13f", data)


process.stdout.read(52)
states = [send((0.0, 0.0, 0.0)) for _ in range(20)] + [send((1.0, 1.0, 0.0)) for _ in range(400)]
impulses = [math.dist(state[9:12], (0, 0, 0)) for state in states]
assert all(value == 0 for value in impulses[:20]), impulses[:20]
hits = [(tick, value) for tick, value in enumerate(impulses) if value > 0]
assert hits, "no wall contact"
print(f"first hit tick={hits[0][0]} peak={max(impulses):.1f} contact_ticks={len(hits)}")
process.stdin.close()
assert process.wait() == 0
