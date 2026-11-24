import json
import time
from pathlib import Path

import carla

client = carla.Client("127.0.0.1", 2023)
client.set_timeout(20.0)
world = client.get_world()
previous = world.get_settings()
settings = world.get_settings()
settings.synchronous_mode = True
settings.fixed_delta_seconds = 0.05
world.apply_settings(settings)
blueprint = world.get_blueprint_library().find("vehicle.tesla.model3")
vehicle = world.try_spawn_actor(blueprint, world.get_map().get_spawn_points()[0])
if vehicle is None:
    world.apply_settings(previous)
    raise RuntimeError("Tesla spawn failed")
vehicle.apply_control(carla.VehicleControl(throttle=0.5))
for _ in range(70):
    frame = world.tick(20.0)
snapshot = world.get_snapshot()
physics = vehicle.get_physics_control()
capture = {
    "port": 2023,
    "synchronous_mode": settings.synchronous_mode,
    "fixed_delta_seconds": settings.fixed_delta_seconds,
    "frame_returned_by_tick": frame,
    "snapshot_frame": snapshot.frame,
    "elapsed_seconds": snapshot.timestamp.elapsed_seconds,
    "delta_seconds": snapshot.timestamp.delta_seconds,
    "actor_id": vehicle.id,
    "transform": {
        "location_m": [vehicle.get_transform().location.x, vehicle.get_transform().location.y, vehicle.get_transform().location.z],
        "rotation_deg": [vehicle.get_transform().rotation.pitch, vehicle.get_transform().rotation.yaw, vehicle.get_transform().rotation.roll],
    },
    "mass_kg": physics.mass,
    "center_of_mass_m": [physics.center_of_mass.x, physics.center_of_mass.y, physics.center_of_mass.z],
    "engine_moi": physics.moi,
    "wheel_values": [
        {
            "radius_api": wheel.radius,
            "max_steer_angle_deg": wheel.max_steer_angle,
            "damping_rate_api": wheel.damping_rate,
            "max_brake_torque_api": wheel.max_brake_torque,
            "lat_stiff_max_load": wheel.lat_stiff_max_load,
            "lat_stiff_value": wheel.lat_stiff_value,
            "long_stiff_value": wheel.long_stiff_value,
            "tire_friction_api": wheel.tire_friction,
        }
        for wheel in physics.wheels
    ],
}
Path(r"Z:\Users\ericle\reverseROAR\opus_work\friction_behavior\api_capture.json").write_text(json.dumps(capture, indent=2) + "\n", encoding="utf-8")
print(json.dumps(capture), flush=True)
try:
    marker = Path(r"Z:\Users\ericle\reverseROAR\opus_work\friction_behavior\done")
    deadline = time.time() + 300
    while not marker.exists() and time.time() < deadline:
        time.sleep(0.1)
finally:
    vehicle.destroy()
    world.apply_settings(previous)
