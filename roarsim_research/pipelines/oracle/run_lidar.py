import os
import struct
import sys

port = int(sys.argv[1])
out_path = sys.argv[2]
max_frames = int(sys.argv[3]) if len(sys.argv) > 3 else 2500
root = os.path.abspath(os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..", ".."))
code = os.path.join(root, "ROAR_Competition", "competition_code")
sys.path[:0] = [os.path.join(root, "ROAR_PY", "roar_py_core"), os.path.join(root, "ROAR_PY", "roar_py_carla"), code]
os.chdir(code)

import carla

log = open(out_path, "wb")
state = {"frames": 0}


def record(measurement):
    if state["frames"] >= max_frames:
        return
    t = measurement.transform
    counts = [measurement.get_point_count(c) for c in range(measurement.channels)]
    log.write(struct.pack("<qIf6f", measurement.frame, measurement.channels, measurement.horizontal_angle,
                          t.location.x, t.location.y, t.location.z, t.rotation.pitch, t.rotation.yaw, t.rotation.roll))
    log.write(struct.pack(f"<{len(counts)}I", *counts))
    log.write(bytes(measurement.raw_data))
    state["frames"] += 1
    if state["frames"] % 250 == 0:
        log.flush()


def attach_lidar(world, vehicle):
    blueprint = world.carla_world.get_blueprint_library().find("sensor.lidar.ray_cast")
    for key, value in {"channels": 32, "range": 100.0, "points_per_second": 56000, "rotation_frequency": 10.0,
                       "upper_fov": 10.0, "lower_fov": -30.0, "horizontal_fov": 360.0, "atmosphere_attenuation_rate": 0.004,
                       "dropoff_general_rate": 0.0, "dropoff_intensity_limit": 0.0, "dropoff_zero_intensity": 0.0,
                       "noise_stddev": 0.0, "noise_seed": 0, "sensor_tick": 0.0}.items():
        blueprint.set_attribute(key, str(value))
    sensor = world.carla_world.spawn_actor(blueprint, carla.Transform(carla.Location(z=2.0)), attach_to=vehicle._base_actor)
    sensor.listen(record)
    return sensor


path = "competition_runner.py"
source = open(path).read()
start = source.index("    camera = vehicle.attach_camera_sensor(")
end = source.index("    location_sensor =", start)
source = source[:start] + "    camera = None\n    lidar = attach_lidar(world, vehicle)\n" + source[end:]
source = source.replace("    assert camera is not None\n", "")
client = "carla.Client('127.0.0.1', 2000)"
assert source.count(client) == 1
source = source.replace(client, f"carla.Client('127.0.0.1', {port})")
try:
    exec(compile(source, path, "exec"), {"__name__": "__main__", "__file__": path, "attach_lidar": attach_lidar})
finally:
    log.close()
    print(f"lidar frames {state['frames']}")
