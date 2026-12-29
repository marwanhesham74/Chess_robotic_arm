# System integration

The desktop starts idle and uses the ROS executor and motion worker when the
operator selects an operation. Stockfish and chess rules produce game intent.
The worker runs MoveIt planning and execution. Hardware mode additionally
requires the separately supervised bridge. The tabletop camera has a
standalone workflow described in [computer vision](../../computer_vision/README.md).

## Commissioned workcell startup

1. Verify the [wiring](../../firmware/wiring/wiring.md), motor and servo supplies,
   physical stop provisions and a clear work envelope.
2. Start the domain-42 desktop and mock digital twin with
   `source ./src/scripts/integration_env.sh` followed by
   `ros2 launch planar_scara_test chess_game.launch.py`.
3. Check controller readiness. Use
   `./src/scara_hardware_bridge/scripts/launch_hardware.sh --discover-only` to verify the registered
   Mega is visible. The supervisor matches USB VID/PID and the registered serial
   identity in `bridge_supervisor.py`. Review that identity when commissioning
   a replacement controller.
4. Start `./src/scara_hardware_bridge/scripts/launch_hardware.sh` in a separate terminal. Wait for
   both startup STOP acknowledgments and the connection-ready status.
5. Follow the desktop hardware initialization and physical HOME confirmation
   workflow. SET_HOME registers the pose, then ENABLE arms motion. Confirm the
   physical pose with the workcell procedure before acknowledging the prompt.
6. Keep the operator at the station during hardware execution. STOP on
   unexpected motion, and isolate actuator power as the workcell requires.

```mermaid
sequenceDiagram
    participant O as Operator
    participant D as Desktop and mock controllers
    participant S as Supervisor
    participant B as Bridge
    participant U as Mega and both UNOs
    O->>D: Start control station
    O->>S: Start hardware supervisor
    S->>B: Start after registered USB discovery
    B->>U: STOP per arm
    U-->>B: ACK per arm
    B-->>S: BRIDGE_CONNECTION_READY
    O->>D: Verify physical HOME and initialize
    D->>B: SET_HOME then ENABLE services
    B->>U: Forward requests per arm
```

## Game execution and synchronization

```mermaid
sequenceDiagram
    participant G as Chess game
    participant W as Motion worker
    participant M as MoveIt and mock controllers
    participant B as Hardware bridge
    participant U as Mega and selected UNO
    G->>W: Legal move and piece operations
    W->>M: Plan and check state validity
    W->>B: prepare_trajectory with operation token
    B->>U: BEGIN and SEG records
    U-->>B: ACK for each record
    B-->>W: READY with token
    W->>M: ExecuteTrajectory goal
    M-->>W: Goal accepted
    W->>B: start_trajectory with token
    B->>U: RUN
    par Mock execution
        M-->>W: Action result
    and Physical execution
        U-->>B: DONE
        B-->>W: DONE with token
    end
    W-->>G: Motion result
```

Each pick-and-place operates as clearance travel, checked descent, gripper
close, lift, transfer, checked descent, gripper open and retract. The exact
motion path depends on the operation and profile. Combined mode observes both
completion paths. Starting after goal acceptance is coordination at software
level, with scheduler and serial latency.

## Fault, recovery and shutdown

```mermaid
sequenceDiagram
    participant U as Serial transport
    participant B as Bridge
    participant S as Supervisor
    participant O as Operator
    U-->>B: Reset, timeout or transport fault
    B->>B: Cancel and invalidate software HOME
    B-->>S: Fault or process exit
    S->>S: Stop child and retry registered device
    S-->>O: Connection restored, HOME required
    O->>O: Inspect workcell and verify physical pose
    O->>B: Reinitialize from verified HOME
    O->>S: Stop supervisor after securing workcell
    S->>B: SIGINT with bounded escalation
    B->>U: Best-effort STOP and close
```

A recovered connection requires a fresh physical HOME check. Pending motion is
discarded. A USB disconnect can prevent STOP from reaching an executing UNO.
Software STOP stops pulse generation on receipt and invalidates the UNO home
state. Driver enable and servo PWM can remain active. Use the workcell's
independent power isolation when required. Physical link-loss behavior and
commissioning timing still require bench verification.
