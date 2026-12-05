import os
import sys

port = int(sys.argv[1]) if len(sys.argv) > 1 else 2000
root = os.path.abspath(os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", ".."))
code = os.path.abspath(sys.argv[2]) if len(sys.argv) > 2 else os.path.join(root, "ROAR_Competition", "competition_code")
sys.path[:0] = [os.path.join(root, "ROAR_PY", "roar_py_core"), os.path.join(root, "ROAR_PY", "roar_py_carla"), code]
os.chdir(code)
path = "competition_runner.py"
source = open(path).read()
start = source.index("    camera = vehicle.attach_camera_sensor(")
end = source.index("    location_sensor =", start)
source = source[:start] + "    camera = None\n" + source[end:]
source = source.replace("    assert camera is not None\n", "")
client = "carla.Client('127.0.0.1', 2000)"
assert source.count(client) == 1
source = source.replace(client, f"carla.Client('127.0.0.1', {port})")
respawn = "        self.vehicle.set_angular_velocity(np.zeros(3))\n"
assert source.count(respawn) == 1
source = source.replace(respawn, respawn + "        self.world.carla_instance.carla_client.apply_batch_sync([])\n")
step = "        await solution.step()\n"
assert source.count(step) == 1
source = source.replace(step, step + "        world.carla_instance.carla_client.apply_batch_sync([])\n")
source = source.replace("enable_visualization=True", "enable_visualization=False")
if os.environ.get("ROAR_SHADOW"):
    import submission
    submission.start_shadow = lambda: os.environ["ROAR_SHADOW"]
exec(compile(source, path, "exec"), {"__name__": "__main__", "__file__": path})
