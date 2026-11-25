import math
import struct
import subprocess


class Sim:
    def __init__(self, executable, scene, setup, friction, spawn_path):
        self.process = subprocess.Popen([executable, scene, setup, friction], stdin=subprocess.PIPE, stdout=subprocess.PIPE)
        with open(spawn_path, "rb") as spawn:
            self.process.stdin.write(spawn.read())
        self.process.stdin.flush()
        self.read()

    def read(self):
        data = self.process.stdout.read(84)
        if len(data) != 84:
            raise RuntimeError("closed_loop stopped")
        self.state = struct.unpack("<21f", data)

    def send(self, control, *args):
        self.process.stdin.write(struct.pack(f"<{5 + len(args)}f", *control, *args))
        self.process.stdin.flush()
        self.read()

    def reset(self):
        self.send((float("nan"), 0.0, 0.0, 0.0, 0.0))

    def teleport(self, location, rotator):
        location = self.vector(location)
        rotator = self.vector(rotator)
        self.send((float("nan"), 1.0, 0.0, 0.0, 0.0), *location, *rotator)

    def set_linear_velocity(self, velocity):
        velocity = self.vector(velocity)
        self.send((float("nan"), 2.0, 0.0, 0.0, 0.0), *velocity)

    def set_angular_velocity(self, velocity):
        velocity = self.vector(velocity)
        self.send((float("nan"), 3.0, 0.0, 0.0, 0.0), *velocity)

    @staticmethod
    def vector(values):
        values = tuple(values)
        if len(values) != 3 or not all(math.isfinite(value) for value in values):
            raise ValueError("expected three finite values")
        return values

    def spawn(self, location, rotator, velocity=(0.0, 0.0, 0.0)):
        location, rotator, velocity = map(self.vector, (location, rotator, velocity))
        self.reset()
        self.teleport(location, rotator)
        self.set_linear_velocity(velocity)

    def close(self):
        self.process.stdin.close()
        if self.process.wait():
            raise RuntimeError("closed_loop failed")

    def frame(self, steer, throttle, brake, reverse=False, hand_brake=False):
        self.send((steer, throttle, brake, float(reverse), float(hand_brake)))
