import sys

from sim_client import Sim


sim = Sim(*sys.argv[1:])
for location, rotator, velocity in [
    ((-280.0, -612.0, 4.0), (0.0, 30.0, 0.0), (10.0, 5.0, 0.0)),
    ((-800.0, 200.0, 8.0), (0.0, -90.0, 0.0), (-3.0, 20.0, 1.0)),
    ((300.0, 900.0, 6.0), (0.0, 170.0, 0.0), (0.0, -12.0, 0.0)),
]:
    sim.spawn(location, rotator, velocity)
    assert all(abs(a - b) < 0.0001 for a, b in zip(sim.state[:3], location))
    assert all(abs(a - b) < 0.0001 for a, b in zip(sim.state[6:9], velocity))
    sim.frame(0.0, 0.0, 0.0)
    assert sim.state[:3] != location
try:
    sim.spawn((1.0, 2.0), (0.0, 0.0, 0.0))
    assert False
except ValueError:
    pass
sim.process.stdin.close()
assert sim.process.wait() == 0
