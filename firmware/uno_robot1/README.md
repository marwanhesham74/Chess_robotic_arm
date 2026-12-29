# Arduino UNO for Robot 1

`uno_robot1.ino` receives Robot 1 commands through Mega Serial1.
The sketch uses the Arduino AVR core and the CNC Shield X/Y/Z channels. The
servo signal is D12. This controller maps 0–180 command units to 1000–2200 µs
before Timer2 quantization. Keep the robot-specific sketch paired with its arm.

Compile from the repository root with
`arduino-cli compile --fqbn arduino:avr:uno firmware/uno_robot1`.

See the [firmware reference](../README.md) for trajectory validation, timer
configuration, replies and stop behavior. See the [wiring reference](../../docs/hardware/wiring.md)
for the shield map and independent supply considerations. If enable is
rejected, verify the physical HOME workflow and check host logs for the
preceding fault. A completed move confirms pulse counts only.
