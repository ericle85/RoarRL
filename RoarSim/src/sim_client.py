import ctypes
import math
import os
import struct
import sys


class Sim:
    def __init__(self, executable, scene, setup, friction, spawn_path):
        extension = 'dylib' if sys.platform == 'darwin' else 'so'
        library = (os.path.join(os.path.dirname(executable), f'libroarsim.{extension}')
                   if os.path.basename(executable) == 'closed_loop' else executable)
        self.library = ctypes.CDLL(library)
        pointer = ctypes.c_void_p
        floats = ctypes.POINTER(ctypes.c_float)
        self.library.roarsim_create.argtypes = [ctypes.c_char_p, ctypes.c_char_p, ctypes.c_char_p, floats]
        self.library.roarsim_create.restype = pointer
        self.library.roarsim_destroy.argtypes = [pointer]
        self.library.roarsim_state.argtypes = [pointer, floats]
        self.library.roarsim_reset.argtypes = [pointer]
        self.library.roarsim_frame.argtypes = [pointer, floats]
        self.library.roarsim_teleport.argtypes = [pointer, floats, floats]
        self.library.roarsim_velocity.argtypes = [pointer, floats, ctypes.c_bool]
        for name in ("destroy", "state", "reset", "frame", "teleport", "velocity"):
            getattr(self.library, f"roarsim_{name}").restype = None
        for path in (scene, setup, friction):
            if not os.path.isfile(path) or os.path.getsize(path) == 0:
                raise ValueError(f'missing or empty simulator input: {path}')
        with open(spawn_path, 'rb') as file:
            spawn = file.read()
        if len(spawn) != 64:
            raise ValueError('spawn must contain 16 floats')
        self.handle = self.library.roarsim_create(os.fsencode(scene), os.fsencode(setup), os.fsencode(friction),
                                                  (ctypes.c_float * 16)(*struct.unpack('<16f', spawn)))
        if not self.handle:
            raise RuntimeError('simulator initialization failed')
        self.read()

    def check_open(self):
        if not self.handle:
            raise RuntimeError('simulator is closed')

    def read(self):
        self.check_open()
        state = (ctypes.c_float * 21)()
        self.library.roarsim_state(self.handle, state)
        self.state = tuple(state)

    def reset(self):
        self.check_open()
        self.library.roarsim_reset(self.handle)
        self.read()

    def teleport(self, location, rotator):
        self.check_open()
        self.library.roarsim_teleport(self.handle, self.vector(location), self.vector(rotator))
        self.read()

    def set_linear_velocity(self, velocity):
        self.check_open()
        self.library.roarsim_velocity(self.handle, self.vector(velocity), False)
        self.read()

    def set_angular_velocity(self, velocity):
        self.check_open()
        self.library.roarsim_velocity(self.handle, self.vector(velocity), True)
        self.read()

    @staticmethod
    def vector(values):
        values = tuple(values)
        if len(values) != 3 or not all(math.isfinite(value) for value in values):
            raise ValueError('expected three finite values')
        return (ctypes.c_float * 3)(*values)

    def spawn(self, location, rotator, velocity=(0.0, 0.0, 0.0)):
        location, rotator, velocity = map(self.vector, (location, rotator, velocity))
        self.reset()
        self.teleport(location, rotator)
        self.set_linear_velocity(velocity)

    def close(self):
        if self.handle:
            self.library.roarsim_destroy(self.handle)
            self.handle = None

    def frame(self, steer, throttle, brake, reverse=False, hand_brake=False):
        self.check_open()
        control = (ctypes.c_float * 5)(steer, throttle, brake, reverse, hand_brake)
        self.library.roarsim_frame(self.handle, control)
        self.read()
