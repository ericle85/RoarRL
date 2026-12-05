import asyncio
import os
import sys

import numpy as np

root = os.path.abspath(os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", ".."))
code = os.path.join(root, "ROAR_Competition", "competition_code")
sys.path[:0] = [os.path.join(root, "ROAR_PY", "roar_py_core"), os.path.join(root, "ROAR_PY", "roar_py_carla"), code]
os.chdir(code)

import carla
import roar_py_carla

STRAIGHT = 2436


def action(throttle=0.0, brake=0.0, reverse=0, hand_brake=0.0):
    return {"throttle": throttle, "steer": 0.0, "brake": brake, "hand_brake": hand_brake, "reverse": reverse}


VARIANTS = [
    ("brake", action(brake=1.0)),
    ("reverse+throttle", action(throttle=1.0, reverse=1)),
    ("reverse+throttle+brake", action(throttle=1.0, brake=1.0, reverse=1)),
    ("brake+handbrake", action(brake=1.0, hand_brake=1.0)),
    ("handbrake", action(hand_brake=1.0)),
    ("coast", action()),
]


async def main():
    client = carla.Client("127.0.0.1", 2000)
    client.set_timeout(5.0)
    world = roar_py_carla.RoarPyCarlaInstance(client).world
    world.set_control_steps(0.05, 0.005)
    world.set_asynchronous(False)
    waypoint = world.maneuverable_waypoints[STRAIGHT]
    vehicle = world.spawn_vehicle("vehicle.tesla.model3", waypoint.location + np.array([0, 0, 0.5]), waypoint.roll_pitch_yaw, True)
    yaw = waypoint.roll_pitch_yaw[2]

    async def apply(control):
        await vehicle.apply_action(control)
        client.apply_batch_sync([])
        await world.step()

    for name, control in VARIANTS:
        vehicle.set_transform(waypoint.location + np.array([0, 0, 0.5]), waypoint.roll_pitch_yaw)
        vehicle.set_linear_3d_velocity(np.zeros(3))
        vehicle.set_angular_velocity(np.zeros(3))
        for _ in range(20):
            await apply(action())
        vehicle.set_linear_3d_velocity(62.0 * np.array([np.cos(yaw), np.sin(yaw), 0.0]))
        for t in range(40):
            await apply(action(throttle=1.0, reverse=int(t == 0)))
        start = vehicle.get_3d_location().copy()
        result = None
        for t in range(400):
            if np.linalg.norm(vehicle.get_linear_3d_velocity()) < 20:
                result = (round(float(np.linalg.norm(vehicle.get_3d_location() - start)), 2), round(t * 0.05, 2))
                break
            await apply(control)
        print("62->20 m/s", name, *(result or ("never",)), flush=True)
    vehicle.close()


asyncio.run(main())
