"""Desktop application bootstrap and shutdown."""

import os
import sys

import rclpy
from PyQt5 import QtCore, QtWidgets

from .interactive_gui import BoardNode


def main() -> int:
    """Run the Qt event loop with coordinated ROS and worker shutdown."""
    from .chess_game_gui import Window

    import signal
    from rclpy.signals import SignalHandlerOptions

    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)

    shutdown_requested = [False]

    def request_shutdown(signum, frame):
        shutdown_requested[0] = True

    signal.signal(signal.SIGINT, request_shutdown)
    signal.signal(signal.SIGTERM, request_shutdown)

    node = BoardNode()

    app = QtWidgets.QApplication(sys.argv)

    window = Window(node)

    tablet_execution = os.environ.get("INNO_TABLET_EXECUTION", "")

    tablet_modes = {"sim": "Simulation", "hardware": "Hardware"}

    if tablet_execution in tablet_modes:

        window.execution.setCurrentText(tablet_modes[tablet_execution])

        window.log("TABLET EXECUTION MODE: " + tablet_modes[tablet_execution])

    from .tablet_adapter import TabletAdapter
    window.tablet_adapter = TabletAdapter(window)
    window.show()

    shutdown_timer = QtCore.QTimer(window)

    def poll_shutdown():
        if not shutdown_requested[0]:
            return

        if window.worker.active or window.busy:
            return

        shutdown_timer.stop()
        window.ros_timer.stop()

        window.tablet_adapter.timer.stop()
        window.tablet_adapter.game_timer.stop()
        window.tablet_adapter.log_timer.stop()

        print("GUI SHUTDOWN: timers stopped", flush=True)

        if window.close():
            app.quit()
        else:
            shutdown_timer.start(100)

    shutdown_timer.timeout.connect(poll_shutdown)
    shutdown_timer.start(100)

    try:
        return app.exec_()
    finally:
        shutdown_timer.stop()
        window.ros_timer.stop()

        window.tablet_adapter.timer.stop()
        window.tablet_adapter.game_timer.stop()
        window.tablet_adapter.log_timer.stop()

        node.destroy_node()
        rclpy.try_shutdown()

        print("GUI SHUTDOWN COMPLETE", flush=True)
