import json
from pathlib import Path

import carla


def vector(value):
    return {name: getattr(value, name) for name in ("x", "y", "z") if hasattr(value, name)}


def properties(value, names):
    return {name: getattr(value, name) for name in names}


def main():
    client = carla.Client("127.0.0.1", 2000)
    client.set_timeout(20.0)
    world = client.get_world()
    road_map = world.get_map()
    opendrive = road_map.to_opendrive()
    if not opendrive or "<OpenDRIVE" not in opendrive:
        raise ValueError("Simulator returned invalid OpenDRIVE data")
    blueprint = world.get_blueprint_library().find("vehicle.tesla.model3")
    spawn = road_map.get_spawn_points()[0]
    vehicle = world.try_spawn_actor(blueprint, spawn)
    if vehicle is None:
        raise RuntimeError("Could not spawn a Tesla at the first spawn point")
    try:
        physics = vehicle.get_physics_control()
        data = properties(physics, (
            "mass", "drag_coefficient", "max_rpm", "moi", "damping_rate_full_throttle",
            "damping_rate_zero_throttle_clutch_engaged", "damping_rate_zero_throttle_clutch_disengaged",
            "use_gear_autobox", "gear_switch_time", "clutch_strength", "final_ratio",
            "use_sweep_wheel_collision",
        ))
        data["center_of_mass"] = vector(physics.center_of_mass)
        data["torque_curve"] = [vector(point) for point in physics.torque_curve]
        data["steering_curve"] = [vector(point) for point in physics.steering_curve]
        data["forward_gears"] = [properties(gear, ("ratio", "down_ratio", "up_ratio")) for gear in physics.forward_gears]
        wheel_fields = (
            "tire_friction", "damping_rate", "max_steer_angle", "radius", "max_brake_torque",
            "max_handbrake_torque", "lat_stiff_max_load", "lat_stiff_value", "long_stiff_value",
        )
        data["wheels"] = [properties(wheel, wheel_fields) for wheel in physics.wheels]
        if data["mass"] <= 0 or len(data["wheels"]) != 4:
            raise ValueError("Simulator returned invalid vehicle physics")
        output = Path(__file__).resolve().parent
        (output / "monza.xodr").write_text(opendrive, encoding="utf-8")
        (output / "tesla_model3_physics.json").write_text(json.dumps(data, indent=2) + "\n", encoding="utf-8")
        print(f"Saved {road_map.name}, {len(opendrive)} OpenDRIVE characters, and Tesla physics to {output}")
    finally:
        vehicle.destroy()


if __name__ == "__main__":
    main()
