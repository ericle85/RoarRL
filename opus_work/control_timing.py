from math import isfinite


def _positive(current, target, rise, fall, dt):
    return min(current + rise * dt, target) if current < target else max(current - fall * dt, target)


def _signed(current, target, rise, fall, dt):
    if target == 0:
        return max(current - fall * dt, 0) if current > 0 else min(current + fall * dt, 0)
    if current < target:
        return min(current + (fall if current < 0 else rise) * dt, target)
    return max(current - (fall if current > 0 else rise) * dt, target)


def _ue_interp(current, target, rise, fall, dt):
    delta = target - current
    increasing_magnitude = ((delta > 0) == (current > 0)) or (delta != 0 and current == 0)
    rate = rise if increasing_magnitude else fall
    return min(current + rate * dt, target) if delta > 0 else max(current - rate * dt, target)


def _curve(points, speed):
    if speed <= points[0][0]:
        return points[0][1]
    for (x0, y0), (x1, y1) in zip(points, points[1:]):
        if speed <= x1:
            return y0 + (y1 - y0) * (speed - x0) / (x1 - x0)
    return points[-1][1]


def smooth_controls(state, controls, speed_m_s, dt, rates=None, steering_curve=((0.0, 1.0), (20.0, 0.9), (60.0, 0.8), (120.0, 0.7))):
    if dt < 0 or not isfinite(dt) or speed_m_s < 0 or not isfinite(speed_m_s):
        raise ValueError("dt and speed must be finite and nonnegative")
    if not steering_curve or any(b[0] <= a[0] for a, b in zip(steering_curve, steering_curve[1:])):
        raise ValueError("steering curve speeds must be strictly increasing")
    normalized = {key: min(1.0, max(0.0, float(controls.get(key, 0.0)))) for key in ("throttle", "brake", "handbrake")}
    rates = rates or {"throttle": (6.0, 10.0), "brake": (6.0, 10.0), "handbrake": (12.0, 12.0), "steer": (2.5, 5.0)}
    normalized["steer"] = min(1.0, max(-1.0, float(controls.get("steer", 0.0))))
    ue_values = {key: _ue_interp(float(state.get("ue_" + key, 0.0)), target, *rates[key], dt) for key, target in normalized.items()}
    steer_target = ue_values["steer"] * _curve(steering_curve, speed_m_s * 3.6)
    result = {"ue_" + key: value for key, value in ue_values.items()}
    result.update({key: _positive(float(state.get(key, 0.0)), ue_values[key], *rates[key], dt) for key in ("throttle", "brake", "handbrake")})
    result["steer"] = _signed(float(state.get("steer", 0.0)), steer_target, *rates["steer"], dt)
    return result


def fixed_step_schedule(frame_dt, control_dt=0.05, physics_dt=0.01):
    if not all(isfinite(value) and value > 0 for value in (frame_dt, control_dt, physics_dt)):
        raise ValueError("timesteps must be finite and positive")
    count = round(control_dt / physics_dt)
    if count < 1 or abs(count * physics_dt - control_dt) > 1e-9:
        raise ValueError("physics_dt must divide control_dt")
    return round(frame_dt / control_dt), count
