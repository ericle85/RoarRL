import asyncio
import csv
import importlib.util
import math
import sys
from pathlib import Path

import carla
import numpy as np
import roar_py_carla
from competition_runner import RoarCompetitionRule


def state(vehicle):
    transform = vehicle._base_actor.get_transform()
    velocity = vehicle._base_actor.get_velocity()
    return {"x": transform.location.x, "y": transform.location.y,
            "yaw": math.radians(transform.rotation.yaw), "speed": math.hypot(velocity.x, velocity.y)}


async def main():
    spec = importlib.util.spec_from_file_location("original_submission", sys.argv[1])
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    client = carla.Client("127.0.0.1", 2000)
    client.set_timeout(20.0)
    native_world = client.get_world()
    settings = native_world.get_settings()
    instance = roar_py_carla.RoarPyCarlaInstance(client)
    world = instance.world
    vehicle = None
    rows = []
    try:
        world.set_control_steps(0.05, 0.005)
        world.set_asynchronous(False)
        waypoints = world.maneuverable_waypoints
        vehicle = world.spawn_vehicle("vehicle.tesla.model3", waypoints[0].location + np.array([0, 0, 1]),
                                      waypoints[0].roll_pitch_yaw, True)
        if vehicle is None:
            raise RuntimeError("Could not spawn baseline vehicle")
        location = vehicle.attach_location_in_world_sensor()
        velocity = vehicle.attach_velocimeter_sensor()
        rotation = vehicle.attach_roll_pitch_yaw_sensor()
        collision = vehicle.attach_collision_sensor(np.zeros(3), np.zeros(3))
        solution = module.RoarCompetitionSolution(waypoints, vehicle, None, location, velocity, rotation, None, collision)
        rule = RoarCompetitionRule(waypoints.copy(), vehicle, world)
        for _ in range(20):
            await world.step()
        rule.initialize_race()
        await vehicle.receive_observation()
        await solution.initialize()
        status = "step_limit"
        for step in range(12000):
            await vehicle.receive_observation()
            await rule.tick()
            impulse = float(np.linalg.norm(collision.get_last_observation().impulse_normal))
            if impulse > 100:
                status = f"collision ({impulse:.1f})"
                break
            if rule.lap_finished():
                status = "lap_finished"
                break
            before = state(vehicle)
            control = await solution.step()
            await world.step()
            after = state(vehicle)
            rows.append({"episode": "baseline", "step": step, "dt": 0.05, **before,
                         "throttle": float(control["throttle"]), "brake": float(control["brake"]),
                         "steer": float(control["steer"]),
                         **{f"next_{key}": value for key, value in after.items()}})
        if not rows:
            raise RuntimeError(f"No transitions recorded: {status}")
        output = Path(__file__).resolve().parent / "baseline_trajectory.csv"
        with output.open("w", newline="", encoding="utf-8") as stream:
            writer = csv.DictWriter(stream, fieldnames=rows[0].keys())
            writer.writeheader()
            writer.writerows(rows)
        print(f"{status}: {len(rows)} steps, {len(rows) * 0.05:.2f} simulated seconds, {rule.furthest_waypoints_index}/{len(waypoints)} waypoints; saved {output}")
    finally:
        if vehicle is not None:
            vehicle.close()
        native_world.apply_settings(settings)


if __name__ == "__main__":
    asyncio.run(main())
