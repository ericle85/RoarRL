import csv
import math
import sys
from pathlib import Path

import carla


def controls(name, step):
    if name == "accelerate_half":
        return carla.VehicleControl(throttle=0.5)
    if name == "accelerate_full":
        return carla.VehicleControl(throttle=1.0)
    if name == "brake_half":
        return carla.VehicleControl(throttle=1.0) if step < 100 else carla.VehicleControl(brake=0.5)
    if name == "brake_full":
        return carla.VehicleControl(throttle=1.0) if step < 100 else carla.VehicleControl(brake=1.0)
    steer = {"left_small": -0.1, "right_small": 0.1, "left_large": -0.2, "right_large": 0.2}[name]
    return carla.VehicleControl(throttle=0.5, steer=steer if step >= 60 else 0.0)


def state(vehicle):
    transform = vehicle.get_transform()
    velocity = vehicle.get_velocity()
    yaw = math.radians(transform.rotation.yaw)
    return {
        "x": transform.location.x,
        "y": transform.location.y,
        "yaw": yaw,
        "speed": math.hypot(velocity.x, velocity.y),
    }


def main():
    client = carla.Client("127.0.0.1", int(sys.argv[1]) if len(sys.argv) > 1 else 2000)
    client.set_timeout(20.0)
    world = client.get_world()
    original = world.get_settings()
    settings = world.get_settings()
    settings.synchronous_mode = True
    settings.fixed_delta_seconds = 0.05
    names = ("accelerate_half", "accelerate_full", "brake_half", "brake_full", "left_small", "right_small", "left_large", "right_large")
    rows = []
    try:
        world.apply_settings(settings)
        blueprint = world.get_blueprint_library().find("vehicle.tesla.model3")
        spawn = world.get_map().get_spawn_points()[0]
        for name in names:
            vehicle = world.try_spawn_actor(blueprint, spawn)
            if vehicle is None:
                raise RuntimeError(f"Could not spawn vehicle for {name}")
            try:
                for _ in range(30):
                    world.tick()
                for step in range(180):
                    before = state(vehicle)
                    control = controls(name, step)
                    vehicle.apply_control(control)
                    world.tick()
                    after = state(vehicle)
                    rows.append({"episode": name, "step": step, "dt": 0.05, **before,
                                 "throttle": control.throttle, "brake": control.brake, "steer": control.steer,
                                 **{f"next_{key}": value for key, value in after.items()}})
                print(f"Collected {name}", flush=True)
            finally:
                vehicle.destroy()
    finally:
        world.apply_settings(original)
    if len(rows) != len(names) * 180:
        raise RuntimeError("Incomplete trajectories")
    output = Path(__file__).resolve().parent / (sys.argv[2] if len(sys.argv) > 2 else "trajectories.csv")
    with output.open("w", newline="", encoding="utf-8") as stream:
        writer = csv.DictWriter(stream, fieldnames=rows[0].keys())
        writer.writeheader()
        writer.writerows(rows)
    print(f"Saved {len(rows)} transitions to {output}")


if __name__ == "__main__":
    main()
