# Embedded controllers

| Controller | Sketch | Responsibility |
| --- | --- | --- |
| [Mega router](mega_router/) | `mega_router.ino` | Routes framed serial traffic between the laptop and two hardware UARTs |
| [Robot 1 UNO](uno_robot1/) | `uno_robot1.ino` | Validates trajectories and generates motor pulses and gripper PWM |
| [Robot 2 UNO](uno_robot2/) | `uno_robot2.ino` | Same controller design with Robot 2 servo pulse calibration |

The active sketches live in this directory. The sketches under
`src/scara_hardware_bridge/firmware/` are earlier controller implementations.
For connections and commissioning constraints, see the [wiring reference](../docs/hardware/wiring.md).

## Compile

Install the `arduino:avr` board core through Arduino CLI. The reference build
uses version 1.8.8. From the repository root:

```bash
arduino-cli compile --fqbn arduino:avr:mega firmware/mega_router
arduino-cli compile --fqbn arduino:avr:uno firmware/uno_robot1
arduino-cli compile --fqbn arduino:avr:uno firmware/uno_robot2
```

## UNO motion execution

At startup D8 is HIGH, STEP outputs are LOW, and both compare interrupts
are disabled. After the physical reference is verified, `SET_HOME` clears the
X/Y/Z counters. `ENABLE` asserts the active-low D8 output. Each `SEG` contains
three absolute HOME-relative signed 16-bit step targets and an unsigned 16-bit
duration in milliseconds. A buffer holds up to 128 segments.

The parser checks a segment against either the preceding target or the current
counters. X and Y use 2,560 steps per revolution. Bounds use the rounded
step equivalents of −235° to 55° for X and −155° to 155° for Y. Z uses
80 steps/cm and accepts −761 to 0 steps. Segments are 1 to 60,000 ms.
X and Y each allow 300 steps/s and Z allows 160 steps/s. Horizontal motion
requires both endpoints at Z = 0.

`RUN` starts a fully loaded buffer. Timer1 uses CTC mode, a prescaler of 8
and OCR1A = 199, yielding 10 kHz at 16 MHz. A per-axis integer accumulator
spreads pulses over the segment's ticks. If multiple axes step in a tick, their
STEP pins are raised before a common 4 µs delay. The ISR updates a counter
for each emitted pulse and loads the next segment on schedule. The main loop
checks final counters and sends `DONE`. These open-loop counters cannot
detect lost steps or confirm physical position.

## Gripper

`GRIP angle` maps an integer from 0 to 180 to the controller's pulse range.
Timer2 runs in normal mode at 16 µs/tick (prescaler 256 at 16 MHz). The compare
ISR schedules a high pulse, four 240-tick low intervals and a final low interval
to total 1,250 ticks per frame (20 ms). Width updates take effect at the next
high pulse. PWM starts on the first valid gripper command and continues after
motion stops. `ACK` confirms command acceptance. The servo has no position
feedback in this interface.

## Protocol and stop behavior

| Command | UNO reply | Effect |
| --- | --- | --- |
| `SET_HOME` | `ACK` | Zero counters while software is disabled |
| `ENABLE` | `ACK` | Require HOME and drive D8 LOW |
| `STATUS` | `ACK` | Respond while idle |
| `BEGIN count` | `ACK` | Start loading 1–128 segments |
| `SEG x y z ms` | `ACK` | Validate and append a segment |
| `RUN` | `DONE` on success | Start the timer after validating the buffer count |
| `GRIP angle` | `ACK` | Update servo pulse width |
| `STOP` or `DISABLE` | `ACK` | Stop step generation and invalidate HOME |

Invalid commands can produce `FAULT reason`. Most faults clear HOME and the
trajectory buffer through the same shutdown function. Some rejections,
including invalid gripper input, report a fault without invoking that function.
While running, any received command other than `STOP` or `DISABLE` faults the
trajectory as busy. An oversized UNO input line produces `FAULT BUFFER`.

**STOP is a software stop.** The shutdown function leaves D8 and Timer2 PWM
unchanged, so drivers and servo may stay energized. A lost serial link does
not independently stop an active buffer. These sketches do not read physical
limit switches or implement a controller-side communication watchdog.
Document and verify the installation's independent power isolation before
commissioning. See the [system integration guide](../integration/) for host
supervision and recovery.
