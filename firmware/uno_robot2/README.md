# Arduino UNO for Robot 2

`uno_robot2.ino` receives Robot 2 commands through Mega Serial2.
The sketch uses the Arduino AVR core and the CNC Shield X/Y/Z channels. The
servo signal is D12. This controller maps 0–180 command units to 850–2200 µs
before Timer2 quantization. Keep the robot-specific sketch paired with its arm.

Compile from the repository root with
`arduino-cli compile --fqbn arduino:avr:uno firmware/uno_robot2`.

See the [firmware reference](../README.md) for trajectory validation, timer
configuration, replies and stop behavior. See the [wiring reference](../../docs/hardware/wiring.md)
for the shield map and independent supply considerations. If enable is
rejected, verify the physical HOME workflow and check host logs for the
preceding fault. A completed move confirms pulse counts only.
