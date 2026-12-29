# Tablet application — Humble 0.8.5 RC2

Updated 0.8.5 web application. Native shell is unchanged; see the root README for signing and installation. See ../README.md for setup and test steps. Historical Humble instructions are in README_HUMBLE_ORIGINAL.md; do not use their firmware pin or hardware startup instructions.

## Protocol reference transcript

Illustrative protocol conformance example for a fully commissioned simulation coordinator. This is synthetic test data, not a live hardware capture or a declaration of current capabilities.

```jsonl
{"v":2,"sid":"0123456789abcdef","type":"hello","client":"INNO_CHESS"}
{"v":2,"sid":"0123456789abcdef","type":"ready","peer":"laptop","mode":"ros"}
{"v":2,"sid":"0123456789abcdef","type":"status","nodes":{"ros":"ready","moveit":"ready","mega":"offline","uno1":"offline","uno2":"offline","camera":"unknown","engine":"ready"},"caps":["start","move","ai","pause","resume","end","stop","set_home","return_home","jog","gripper","plan","execute","sync","set_mode","plan_joints","run_joints","restart"],"exec":"sim","modes":["sim","hardware"]}
{"v":2,"sid":"0123456789abcdef","type":"joints","q":[0.125579,1.570796,0,0.125579,1.570796,0]}
{"v":2,"sid":"0123456789abcdef","type":"state","fen":"rnbqkbnr/pppppppp/8/8/8/8/PPPPPPPP/RNBQKBNR w KQkq - 0 1","synced":true,"blocked":false,"pending":null}
{"v":2,"sid":"0123456789abcdef","type":"ping"}
{"v":2,"sid":"0123456789abcdef","type":"cmd","id":1,"op":"start","fen":"rnbqkbnr/pppppppp/8/8/8/8/PPPPPPPP/RNBQKBNR w KQkq - 0 1","roles":["You","AI"],"level":"medium","minutes":0}
{"v":2,"sid":"0123456789abcdef","type":"ack","id":1}
{"v":2,"sid":"0123456789abcdef","type":"done","id":1,"fen":"rnbqkbnr/pppppppp/8/8/8/8/PPPPPPPP/RNBQKBNR w KQkq - 0 1","verified":true}
{"v":2,"sid":"0123456789abcdef","type":"cmd","id":2,"op":"move","arm":1,"uci":"e2e4","fen":"rnbqkbnr/pppppppp/8/8/8/8/PPPPPPPP/RNBQKBNR w KQkq - 0 1"}
{"v":2,"sid":"0123456789abcdef","type":"ack","id":2}
{"v":2,"sid":"0123456789abcdef","type":"done","id":2,"uci":"e2e4","fen":"rnbqkbnr/pppppppp/8/8/4P3/8/PPPP1PPP/RNBQKBNR b KQkq - 0 1","verified":true}
{"v":2,"sid":"0123456789abcdef","type":"state","fen":"rnbqkbnr/pppppppp/8/8/4P3/8/PPPP1PPP/RNBQKBNR b KQkq - 0 1","synced":true,"blocked":false,"pending":null}
```

## Restart and HOME recovery

Restart is currently supported in Simulation only.

The tablet sends a confirmed restart request.
The laptop executes the existing HOME sequence.
The tablet does not generate joint motion.

The board resets only after both arms reach HOME
and the laptop verifies the initial FEN.

Actual capabilities depend on laptop readiness.
The protocol transcript is illustrative.

## 0.8.5 lifecycle extension (compatible JSON v2)
Status may include lifecycle: idle, starting, active, closing, unknown. Idle means no
known workcell launch/graph, not physical hardware safety. Idle and closing discard
old joint/board telemetry. After HOME verification the shutdown progress carries
phase="closing"; STOP is still available before HOME confirmation. Simulation
closing ignores additional STOP because no further motion is commanded.
End on an owned session returns verified initial FEN only after HOME/idle and
process teardown are verified. ACK is not completion. AI proposal comes from
pending_move in the ROS board state and is highlighted without committing.
Progress renews the 180 s inactivity timeout but the total request cap is 15 min.
Native GRIP ACK is a command acknowledgment, never a physical servo measurement.

## Browser compatibility client

This optional browser client is separate from the Qt desktop. Run
`npm ci`, `npm test` and `npm run build` in this directory. The ROS-side
transport is installed with `planar_scara_test`; after sourcing the workspace
overlay, run `python3 -m planar_scara_test.tablet_transport.adb_listener --help`
for TCP listener options. The protocol and ROS command handling remain
available for existing clients.
