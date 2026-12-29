# Arduino Mega UART router

`mega_router.ino` uses the Arduino AVR core for an Arduino Mega 2560.
It opens USB serial, Serial1 and Serial2 at 115200 baud using default 8N1 framing.
On USB startup it sends `MEGA READY`.

The router consumes newline-terminated lines, skipping CR. It strips
`R1 ` or `R2 ` before passing the remaining command to Serial1 or Serial2.
It adds the matching prefix to each UNO reply. `PING` returns `MEGA PONG`
from the Mega itself. `STOP_ALL` sends `STOP` to both UNOs in order.
Unknown USB commands produce `MEGA ERROR INVALID COMMAND`.
Each stream has a 160-byte line buffer including its terminator. Overlong
lines are discarded through the next newline. Routing is sequential polling
and provides no shared clock or hardware stop line.

Compile with `arduino-cli compile --fqbn arduino:avr:mega firmware/mega_router`
from the repository root. If the Mega answers PING but a UNO does not respond,
check RX/TX crossover, common ground, serial port selection and UNO power.
See the [wiring reference](../../docs/hardware/wiring.md) for pin assignments.
