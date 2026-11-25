import math
import struct
import subprocess
import sys

from sim_client import Sim

executable, scene, setup, friction, spawn = sys.argv[1:]
process = subprocess.Popen([executable, scene, setup, friction], stdin=subprocess.PIPE, stdout=subprocess.PIPE)
with open(spawn, 'rb') as file:
    process.stdin.write(file.read())
process.stdin.flush()
sim = Sim(executable, scene, setup, friction, spawn)


def read():
    data = process.stdout.read(84)
    assert len(data) == 84
    return struct.unpack('<21f', data)


def command(control, args=()):
    process.stdin.write(struct.pack(f'<{5 + len(args)}f', *control, *args))
    process.stdin.flush()
    return read()


assert sim.state == read()
for index in range(300):
    control = (0.3 if index % 60 < 30 else -0.2, 0.8, 0.0, 0.0, 0.0)
    sim.frame(*control)
    assert sim.state == command(control), index
sim.reset()
assert sim.state == command((math.nan, 0, 0, 0, 0))
location, rotation = (-280.0, -612.0, 4.0), (0.0, 30.0, 0.0)
sim.teleport(location, rotation)
assert sim.state == command((math.nan, 1, 0, 0, 0), (*location, *rotation))
for velocity, angular in [((10, 5, 0), False), ((1, 2, 3), True)]:
    (sim.set_angular_velocity if angular else sim.set_linear_velocity)(velocity)
    assert sim.state == command((math.nan, 3 if angular else 2, 0, 0, 0), velocity)
sim.close()
process.stdin.close()
assert process.wait() == 0

first = Sim(executable, scene, setup, friction, spawn)
second = Sim(executable, scene, setup, friction, spawn)
initial = second.state
first.frame(0, 1, 0)
assert second.state == initial
first.close()
for _ in range(20):
    second.frame(0, 1, 0)
second.close()
for _ in range(3):
    repeat = Sim(executable, scene, setup, friction, spawn)
    repeat.frame(0, 1, 0)
    repeat.close()
try:
    second.frame(0, 1, 0)
    raise AssertionError('closed simulator accepted a frame')
except RuntimeError:
    pass
