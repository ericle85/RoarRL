from math import isclose

from control_timing import fixed_step_schedule, smooth_controls


assert isclose(smooth_controls({}, {"throttle": 1, "steer": 1}, 0, 0.05)["throttle"], 0.3)
assert isclose(smooth_controls({"ue_steer": 0.5, "steer": 0.5}, {"steer": -1}, 0, 0.1)["steer"], 0.0)
assert isclose(smooth_controls({}, {"steer": 1}, 20 / 3.6, 0.1)["steer"], 0.225)
assert fixed_step_schedule(0.05) == (1, 5)

try:
    fixed_step_schedule(0.05, physics_dt=0.03)
except ValueError:
    pass
else:
    raise AssertionError("non-divisor physics timestep accepted")
