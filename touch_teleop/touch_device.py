"""ctypes wrapper around haptics/libtouch_shim.so (OpenHaptics, 1 kHz servo loop in C)."""
import ctypes
import os

import numpy as np

_LIB = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "haptics", "libtouch_shim.so")


class TouchDevice:
    """Touch / Touch X. Device frame: x right, y up, z towards the user."""

    def __init__(self):
        if not os.path.exists(_LIB):
            raise FileNotFoundError(f"{_LIB} not found; run haptics/build.sh first")
        L = self._lib = ctypes.CDLL(os.path.abspath(_LIB))
        L.touch_get_state.argtypes = [ctypes.POINTER(ctypes.c_double)]
        L.touch_set_force.argtypes = [ctypes.c_double] * 3
        L.touch_enable_force.argtypes = [ctypes.c_int]
        L.touch_last_error_message.restype = ctypes.c_char_p
        self._T = (ctypes.c_double * 16)()

    def start(self):
        if self._lib.touch_start() != 0:
            raise RuntimeError("Touch X failed to start: " + self._lib.touch_last_error_message().decode())

    def stop(self):
        self._lib.touch_enable_force(0)
        self._lib.touch_stop()

    def read(self):
        """Returns (4x4 stylus pose in metres, button bitmask)."""
        buttons = self._lib.touch_get_state(self._T)
        T = np.array(self._T[:]).reshape(4, 4).T   # column-major -> row-major
        T[:3, 3] *= 1e-3                           # mm -> m
        return T, buttons

    def set_force(self, f):
        """Force in the device frame (N); filtered and capped in the servo loop."""
        self._lib.touch_set_force(float(f[0]), float(f[1]), float(f[2]))

    def enable_force(self, enabled: bool):
        self._lib.touch_enable_force(1 if enabled else 0)
