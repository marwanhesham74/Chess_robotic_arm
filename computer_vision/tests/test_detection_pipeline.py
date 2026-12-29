"""Regression checks for preprocessing and temporal classification."""

import unittest

import cv2
import numpy as np

from computer_vision.detection_stabilizer import MIN_HITS, ChessStabilizer
from computer_vision.preprocessing import enhance


class DetectionPipelineTests(unittest.TestCase):
    def test_neutral_gamma_preserves_pixels(self):
        frame = np.arange(256, dtype=np.uint8).reshape(1, 256, 1)
        frame = np.repeat(frame, 3, axis=2)
        clahe = cv2.createCLAHE(clipLimit=1.5, tileGridSize=(8, 8))
        np.testing.assert_array_equal(enhance(frame, 1.0, False, clahe), frame)

    def test_confirmation_deduplication_and_missing_frame(self):
        tracker = ChessStabilizer()
        box = (20, 20, 40, 40)
        detections = [(box, "white-king", 0.9), (box, "white-queen", 0.5)]

        for _ in range(MIN_HITS - 1):
            self.assertEqual(tracker.update(detections), [])
        tracks = tracker.update(detections)
        self.assertEqual(len(tracks), 1)
        self.assertEqual(tracks[0].label, "white-king")
        self.assertEqual(tracker.update([]), [])
        self.assertEqual(tracker.update(detections)[0].id, tracks[0].id)
