import asyncio
import csv
import os
import sys

import numpy as np

port = int(sys.argv[1])
out_path = sys.argv[2]
ticks = int(sys.argv[3]) if len(sys.argv) > 3 else 1200
root = os.path.abspath(os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..", ".."))
code = os.path.join(root, "ROAR_Competition", "competition_code")
sys.path[:0] = [os.path.join(root, "ROAR_PY", "roar_py_core"), os.path.join(root, "ROAR_PY", "roar_py_carla"), code]
os.chdir(code)

import carla
import roar_py_carla
from infrastructure import RoarCompetitionAgentWrapper

straight = {"throttle": 1.0, "steer": 0.0, "brake": 0.0, "hand_brake": 0.0, "reverse": 0, "target_gear": 1}


async def main():
    client = carla.Client("127.0.0.1", port)
    client.set_timeout(5.0)
    world = roar_py_carla.RoarPyCarlaInstance(client).world
    world.set_control_steps(0.05, 0.005)
    world.set_asynchronous(False)
    waypoints = world.maneuverable_waypoints
    vehicle = world.spawn_vehicle("vehicle.tesla.model3", waypoints[0].location + np.array([0, 0, 1]), waypoints[0].roll_pitch_yaw, True)
    location = vehicle.attach_location_in_world_sensor()
    velocity = vehicle.attach_velocimeter_sensor()
    rpy = vehicle.attach_roll_pitch_yaw_sensor()
    collision = vehicle.attach_collision_sensor(np.zeros(3), np.zeros(3))
    agent = RoarCompetitionAgentWrapper(vehicle)
    for _ in range(20):
        await world.step()
    with open(out_path, "w", newline="") as log:
        writer = csv.writer(log)
        writer.writerow(["tick", "x", "y", "z", "roll", "pitch", "yaw", "vx", "vy", "vz", "ix", "iy", "iz", "other"])
        for tick in range(ticks):
            await vehicle.receive_observation()
            hit = collision.get_last_observation()
            other = getattr(hit.other_actor, "name", None) if hit.other_actor is not None else ""
            writer.writerow([tick, *map(repr, map(float, [*location.get_last_gym_observation(), *rpy.get_last_gym_observation(),
                                                           *velocity.get_last_gym_observation(), *hit.impulse_normal])), other])
            await agent.apply_action(straight)
            await world.step()
    vehicle.close()


asyncio.run(main())
