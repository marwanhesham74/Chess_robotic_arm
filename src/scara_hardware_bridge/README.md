# ROS 2 hardware bridge

`arduino_bridge_node` hosts one node and worker per arm over a shared exclusive
Mega serial connection. `mega_transport.py` demultiplexes reply lines and
serializes writes. The bridge owns arm-specific conversion, validation,
preloading, status and service handling. It requires rclpy and pyserial.

Use the [supervised hardware startup](../../integration/README.md). The
bridge requires `SCARA_MEGA_PORT` and an acknowledged STOP from each arm.
The [protocol reference](../../integration/communication_protocol.md)
describes trajectory tokens and services. Inspect status before retrying a
motion. A disconnect or reset requires operator reinitialization. Counters
are open-loop estimates. The package-local sketches and hardware YAML are
retained for alternate tooling. The live sketches are in [firmware](../../firmware/README.md).
