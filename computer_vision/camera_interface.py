"""Acquire Kinect v1 RGB frames through libfreenect sync."""

import ctypes as C
import numpy as np

lib = C.CDLL("libfreenect_sync.so")

lib.freenect_sync_get_video.argtypes = [
    C.POINTER(C.c_void_p),
    C.POINTER(C.c_uint32),
    C.c_int,
    C.c_int
]

lib.freenect_sync_get_video.restype = C.c_int
lib.freenect_sync_stop.argtypes = []
lib.freenect_sync_stop.restype = None

def sync_get_video(index: int = 0) -> tuple[np.ndarray, int] | None:
    """Return a copied 640 × 480 RGB frame and device timestamp, or None."""
    data = C.c_void_p()
    timestamp = C.c_uint32()

    result = lib.freenect_sync_get_video(
        C.byref(data),
        C.byref(timestamp),
        index,
        0
    )

    if result != 0 or not data.value:
        return None

    buffer = C.cast(
        data,
        C.POINTER(C.c_uint8)
    )

    # The driver owns the buffer and can reuse it after the next capture.
    rgb = np.ctypeslib.as_array(
        buffer,
        shape=(480 * 640 * 3,)
    ).reshape(480, 640, 3).copy()

    return rgb, timestamp.value


def sync_stop():
    lib.freenect_sync_stop()
