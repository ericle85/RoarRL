import json
import os
import sys
import numpy as np

port = int(sys.argv[1])
root = os.path.abspath(os.path.join(os.path.dirname(__file__), "../.."))
code = os.path.join(root, "ROAR_Competition", "competition_code")
sys.path[:0] = [os.path.join(root, "ROAR_PY", "roar_py_core"), os.path.join(root, "ROAR_PY", "roar_py_carla"), code]
os.chdir(code)
source = "import os\nimport json\nroot = " + repr(root) + "\n" + open("competition_runner.py").read()
source = source.replace("    camera = vehicle.attach_camera_sensor(", "    camera = vehicle.attach_camera_sensor(")
start = source.index("    camera = vehicle.attach_camera_sensor(")
end = source.index("    location_sensor =", start)
source = source[:start] + "    camera = None\n" + source[end:]
source = source.replace("    assert camera is not None\n", "")
source = source.replace("rule = RoarCompetitionRule(waypoints * 3,vehicle,world) # 3 laps", "rule = RoarCompetitionRule(waypoints,vehicle,world)")
source = source.replace("    for _ in range(20):\n        await world.step()", "    trace = []\n    events = []\n    for _ in range(20):\n        await world.step()")
source = source.replace("            await rule.respawn()", "            events.append({\"type\": \"respawn\", \"sim_time\": world.last_tick_elapsed_seconds, \"impulse\": collision_impulse_norm, \"location\": vehicle.get_3d_location().tolist()})\n            await rule.respawn()")
source = source.replace("        await solution.step()\n        await world.step()", "        await solution.step()\n        await world.step()\n        loc = vehicle.get_3d_location()\n        rpy = vehicle.get_roll_pitch_yaw()\n        vel = vehicle.get_linear_3d_velocity()\n        idx = min(rule.furthest_waypoints_index, len(rule.waypoints) - 1)\n        trace.append({\"tick\": len(trace), \"sim_time\": world.last_tick_elapsed_seconds, \"x\": float(loc[0]), \"y\": float(loc[1]), \"z\": float(loc[2]), \"roll\": float(rpy[0]), \"pitch\": float(rpy[1]), \"yaw\": float(rpy[2]), \"vx\": float(vel[0]), \"vy\": float(vel[1]), \"vz\": float(vel[2]), \"speed\": float(np.linalg.norm(vel)), \"waypoint_index\": int(rule.furthest_waypoints_index), \"waypoint_z\": float(rule.waypoints[idx].location[2]), \"collision_impulse\": float(collision_impulse_norm)})")
source = source.replace('    print("end of the loop")', '    print("end of the loop")\n    with open(os.path.join(root, "opus_work", "height_run", "height_trace.json"), "w") as f:\n        json.dump({"ticks": trace, "events": events, "lap_waypoints": len(waypoints), "ticks_completed": len(trace)}, f)')
client = "carla.Client('127.0.0.1', 2000)"
assert source.count(client) == 1
source = source.replace(client, f"carla.Client('127.0.0.1', {port})")
exec(compile(source, "competition_runner.py", "exec"), {"__name__": "__main__", "__file__": "competition_runner.py"})
