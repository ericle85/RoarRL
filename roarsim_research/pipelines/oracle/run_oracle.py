import csv
import os
import sys

port = int(sys.argv[1])
out_path = sys.argv[2]
root = os.path.abspath(os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..", ".."))
code = os.path.join(root, "ROAR_Competition", "competition_code")
sys.path[:0] = [os.path.join(root, "ROAR_PY", "roar_py_core"), os.path.join(root, "ROAR_PY", "roar_py_carla"), code]
os.chdir(code)

import submission
from roar_py_carla.actors.carla_vehicle import RoarPyCarlaVehicle

log = open(out_path, "w", newline="")
writer = csv.writer(log)
writer.writerow(["tick", "x", "y", "z", "roll", "pitch", "yaw", "vx", "vy", "vz", "throttle", "steer", "brake", "hand_brake", "reverse"])
state = {"tick": 0, "obs": None}
original_step = submission.RoarCompetitionSolution.step
original_translate = RoarPyCarlaVehicle.translate_action_to_carla_vehicle_control


async def logged_step(self):
    state["obs"] = [*self.location_sensor.get_last_gym_observation(), *self.rpy_sensor.get_last_gym_observation(),
                    *self.velocity_sensor.get_last_gym_observation()]
    return await original_step(self)


def logged_translate(is_autogear, action):
    control = original_translate(is_autogear, action)
    obs = state["obs"] or [float("nan")] * 9
    writer.writerow([state["tick"], *map(repr, map(float, obs)), repr(control.throttle), repr(control.steer), repr(control.brake),
                     int(control.hand_brake), int(control.reverse)])
    state["tick"] += 1
    if state["tick"] % 500 == 0:
        log.flush()
    return control


submission.RoarCompetitionSolution.step = logged_step
RoarPyCarlaVehicle.translate_action_to_carla_vehicle_control = staticmethod(logged_translate)

path = "competition_runner.py"
source = open(path).read()
start = source.index("    camera = vehicle.attach_camera_sensor(")
end = source.index("    location_sensor =", start)
source = source[:start] + "    camera = None\n" + source[end:]
source = source.replace("    assert camera is not None\n", "")
client = "carla.Client('127.0.0.1', 2000)"
assert source.count(client) == 1
source = source.replace(client, f"carla.Client('127.0.0.1', {port})")
try:
    exec(compile(source, path, "exec"), {"__name__": "__main__", "__file__": path})
finally:
    log.close()
