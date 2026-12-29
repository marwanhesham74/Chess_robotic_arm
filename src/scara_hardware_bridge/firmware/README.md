The existing firmware accepts newline-terminated relative `X<degrees>` and `Y<degrees>` commands and replies `Done`. It is blocking and sequential, so it cannot reproduce synchronized MoveIt motion. The bridge defaults to dry-run and never opens a serial port automatically.

Future synchronized protocol proposal: `TRAJ robot1 N`, timestamped absolute J2/J3 step rows, `COMMIT`, `ACK <index>`, `DONE`, and `ABORT`. This is not implemented or sent to hardware.
