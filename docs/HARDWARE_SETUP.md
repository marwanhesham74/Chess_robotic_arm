# Hardware setup

Arduino UNO, CNC Shield V3, A4988, NEMA17, 16:1 gearing, 200 motor steps/revolution, full stepping: 3200 joint steps/revolution (8.8889 steps/degree). J2 X STEP/DIR = D2/D5; J3 Y = D3/D6; enable D8 active LOW. Baud 115200. Verify driver current and coil wiring with power removed. Do not change microstepping during calibration.

Active firmware: src/scara_hardware_bridge/firmware/scara_angle_controller/scara_angle_controller.ino. Timer1 10 kHz; 128 segments; configured maximum 300 pulses/s. Target 30 degrees/s corresponds to 266.67 pulses/s.

```bash
arduino-cli compile --fqbn arduino:avr:uno src/scara_hardware_bridge/firmware/scara_angle_controller
arduino-cli upload --fqbn arduino:avr:uno -p /dev/serial/by-id/usb-Arduino__www.arduino.cc__0043_24238313635351910130-if00 src/scara_hardware_bridge/firmware/scara_angle_controller
ros2 run scara_hardware_bridge arduino_bridge_node
```

Default bridge startup must be reviewed for dry-run parameters before connecting. Manually place the mechanism at the confirmed home, then explicitly call /arduino/set_home and /arduino/enable (std_srvs/srv/Trigger). Stop using /arduino/stop and the independent physical emergency stop.

Protocol: SET_HOME, ENABLE, DISABLE, STOP, STATUS, BEGIN count, SEG x_steps y_steps duration_ms, RUN; responses ACK, DONE, FAULT. Targets are absolute relative to calibrated home. Model J2 converts as model degrees minus 90; J3 is unchanged. Model software limits J2 ±145°, J3 ±155° correspond to hardware J2 -235..55°, J3 ±155°. Verify physical travel before using expanded limits.

DONE is not encoder feedback. Backlash, lost steps, USB disconnects and resets can invalidate calibration. Software does not repair electrical USB faults. Disconnect motor power for software tests.
