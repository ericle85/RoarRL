import math
import struct
import subprocess
import sys

executable, scene, setup, friction, spawn_path = sys.argv[1:]
spawn = open(spawn_path, "rb").read()
controls = [(0.2, 0.8, 0.0)] * 500 + [(-0.4, 0.0, 0.5)] * 100


def start():
    process = subprocess.Popen([executable, scene, setup, friction], stdin=subprocess.PIPE, stdout=subprocess.PIPE)
    process.stdin.write(spawn)
    process.stdin.flush()
    return process


def state(process):
    data = process.stdout.read(84)
    assert len(data) == 84
    return struct.unpack("<21f", data)


def send(process, control):
    process.stdin.write(struct.pack("<5f", *control, 0.0, 0.0))
    process.stdin.flush()
    return state(process)


process = start()
initial = state(process)
expected = [send(process, control) for control in controls]
for _ in range(2):
    assert send(process, (math.nan, 0.0, 0.0)) == initial
    actual = [send(process, control) for control in controls]
    for index, (a, b) in enumerate(zip(actual, expected)):
        assert a == b, (index, a, b)
process.stdin.close()
assert process.wait() == 0
