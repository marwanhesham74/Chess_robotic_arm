"""Headless desktop checks that do not start a motion backend."""

import os
import unittest
from unittest.mock import patch

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")

from PyQt5 import QtTest, QtWidgets
from PyQt5.QtCore import QPoint, Qt

from planar_scara_test.chess_game_gui import Window


class IdleWorker:
    """Expose worker signals and record startup without executing ROS work."""

    class Signal:
        def connect(self, callback):
            pass

    active = False

    def __init__(self, parent):
        self.completed = self.Signal()
        self.failed = self.Signal()
        self.message = self.Signal()
        self.started = False

    def start(self):
        self.started = True

    def shutdown(self):
        pass

    def wait(self, timeout_ms):
        return True


class LocalNode:
    """Provide ROS entities used by the constructor without sending commands."""

    def select(self, square):
        self.selected = square

    def create_publisher(self, *args):
        return object()

    def create_subscription(self, *args):
        return object()


class DesktopStartupTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.app = QtWidgets.QApplication.instance() or QtWidgets.QApplication([])

    def test_starts_idle_and_maps_flipped_board_clicks(self):

        with patch("planar_scara_test.chess_game_gui.MotionWorker", IdleWorker):
            window = Window(LocalNode())

        window.ros_timer.stop()
        self.addCleanup(window.close)
        self.assertEqual(window.windowTitle(), "Dual SCARA Robotic Chess System")
        self.assertEqual(window.execution.currentText(), "Game Only")
        self.assertFalse(window.running)
        self.assertFalse(window.busy)
        self.assertFalse(window.board_view.interactive)
        self.assertFalse(window.manual_panel.isEnabled())

        window.mode.setCurrentText("Manual Test")
        board = window.board_view
        board.resize(360, 360)
        window.flip.setChecked(True)
        clicks = []
        board.square_clicked.connect(clicks.append)
        x, y = board.square_centre("e4")

        with patch.object(window, "manual_move") as manual_move:
            QtTest.QTest.mouseClick(board, Qt.LeftButton, pos=QPoint(round(x), round(y)))
        self.assertEqual(clicks, ["e4"])
        self.assertEqual(window.node.selected, "e4")
        self.assertEqual(window.manual_target, "e4")
        manual_move.assert_not_called()
