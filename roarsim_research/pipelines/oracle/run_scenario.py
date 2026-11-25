import asyncio
import csv
import os
import sys

import numpy as np

port = int(sys.argv[1])
scenario = sys.argv[2]
out_path = sys.argv[3]
start = int(sys.argv[4]) if len(sys.argv) > 4 else None
root = os.path.abspath(os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..", ".."))
code = os.path.join(root, "ROAR_Competition", "competition_code")
sys.path[:0] = [os.path.join(root, "ROAR_PY", "roar_py_core"), os.path.join(root, "ROAR_PY", "roar_py_carla"), code]
os.chdir(code)

import carla
import roar_py_carla
from roar_py_carla.utils.convert_coordinate import transform_to_carla
from infrastructure import RoarCompetitionAgentWrapper


def action(throttle=0.0, steer=0.0, brake=0.0, reverse=0, hand_brake=0.0):
    return {"throttle": throttle, "steer": steer, "brake": brake, "hand_brake": hand_brake, "reverse": reverse, "target_gear": 1}


scenarios = {
    "straight": [(1200, action(throttle=1.0))],
    "reverse": [(60, action(throttle=1.0)), (110, action(throttle=1.0, reverse=1)), (40, action(brake=1.0, reverse=1)),
                (100, action(throttle=0.5, steer=0.5, reverse=1)), (40, action(brake=1.0, reverse=1)), (100, action(throttle=1.0, steer=-0.3)),
                (60, action(brake=1.0))],
    "handbrake": [(100, action(throttle=1.0)), (25, action(throttle=1.0, steer=0.4, hand_brake=1.0)), (40, action(throttle=1.0, steer=-0.2)),
                  (30, action(hand_brake=1.0)), (20, action()), (40, action(throttle=0.6, hand_brake=1.0)), (60, action(brake=1.0, hand_brake=1.0))],
    "respawn": [(190, action(throttle=1.0)), (1, "respawn"), (80, action(throttle=1.0, steer=0.1)), (1, "respawn"),
                (60, action(throttle=0.5, steer=-0.3, hand_brake=1.0)), (1, "respawn"), (40, action(brake=1.0))],
    "respawn_rest": [(10, action()), (1, "respawn"), (60, action(throttle=1.0))],
    "respawn_moving": [(40, action(throttle=1.0)), (1, "respawn"), (40, action(throttle=1.0))],
    "respawn_stopped": [(40, action(throttle=1.0)), (40, action(brake=1.0)), (1, "respawn"), (40, action(throttle=1.0))],
    "section": [(1, "respawn"), (400, action(throttle=1.0))],
}
schedule = [step for count, step in scenarios[scenario] for _ in range(count)]
schedule = [entry for step in schedule for entry in (["respawn"] + ["hold"] * 19 if step == "respawn" else [step])]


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
        writer.writerow(["tick", "x", "y", "z", "roll", "pitch", "yaw", "vx", "vy", "vz", "ix", "iy", "iz",
                         "throttle", "steer", "brake", "reverse", "hand_brake", "gear", "event", "tx", "ty", "tz", "tpitch", "tyaw", "troll", "synchronized"])
        respawn_location = vehicle.get_3d_location().copy()
        respawn_rpy = vehicle.get_roll_pitch_yaw().copy()
        if start is not None:
            respawn_location, respawn_rpy = waypoints[start].location + np.array([0, 0, 1]), waypoints[start].roll_pitch_yaw
        target = transform_to_carla(respawn_location, respawn_rpy)
        pose = [target.location.x, target.location.y, target.location.z, target.rotation.pitch, target.rotation.yaw, target.rotation.roll]
        applied = action()
        for tick, step in enumerate(schedule):
            await vehicle.receive_observation()
            gear = vehicle._base_actor.get_control().gear
            event = step if isinstance(step, str) else ""
            applied = applied if event else step
            writer.writerow([tick, *map(repr, map(float, [*location.get_last_gym_observation(), *rpy.get_last_gym_observation(),
                                                           *velocity.get_last_gym_observation(), *collision.get_last_observation().impulse_normal])),
                             applied["throttle"], applied["steer"], applied["brake"], applied["reverse"], applied["hand_brake"], gear, event,
                             *(map(repr, pose) if event == "respawn" else [""] * 6), 1])
            if event == "respawn":
                vehicle.set_transform(respawn_location, respawn_rpy)
                vehicle.set_linear_3d_velocity(np.zeros(3))
                vehicle.set_angular_velocity(np.zeros(3))
            elif not event:
                await agent.apply_action(step)
            if event != "hold":
                client.apply_batch_sync([])
            await world.step()
    vehicle.close()


asyncio.run(main())
