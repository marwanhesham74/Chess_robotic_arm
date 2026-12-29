"""Verify framing without opening a device."""

from queue import Queue
from threading import Lock
from types import SimpleNamespace
from unittest.mock import Mock

import pytest

from scara_hardware_bridge.mega_transport import RobotChannel


def test_router_frames_and_reads_one_channel():
    transport = SimpleNamespace(
        queues={"R1": Queue(), "R2": Queue()},
        faults={"R1": False, "R2": False},
        write_lock=Lock(),
        serial=Mock(),
    )
    channel = RobotChannel(transport, "R2")
    channel.write(b"SEG 0 0 -20 250\n")
    transport.serial.write.assert_called_once_with(b"R2 SEG 0 0 -20 250\n")
    transport.queues["R1"].put(b"DONE\n")
    transport.queues["R2"].put(b"ACK\n")
    assert channel.read(2) == b"AC"
    assert channel.read(2) == b"K\n"
    assert transport.queues["R1"].get_nowait() == b"DONE\n"

    with pytest.raises(ValueError, match="Multiple"):
        channel.write(b"STOP\nRUN")
    transport.faults["R2"] = True
    with pytest.raises(RuntimeError, match="serial fault"):
        channel.write(b"RUN")
