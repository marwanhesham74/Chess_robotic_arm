"""Apply gamma and optional luminance-only CLAHE to OpenCV frames."""

import cv2
import numpy as np


def enhance(frame: np.ndarray, gamma: float, clahe_enabled: bool,
            clahe: cv2.CLAHE) -> np.ndarray:
    """Return an enhanced BGR frame without changing its pixel coordinates."""
    gamma = max(0.1, gamma)

    lut = np.array([
        min(255, round(255 * ((i / 255) ** (1 / gamma))))
        for i in range(256)
    ], dtype=np.uint8)

    frame = cv2.LUT(frame, lut)

    if clahe_enabled:
        lab = cv2.cvtColor(frame, cv2.COLOR_BGR2LAB)
        l, a, b = cv2.split(lab)
        l = clahe.apply(l)

        frame = cv2.cvtColor(
            cv2.merge((l, a, b)),
            cv2.COLOR_LAB2BGR
        )

    return frame
