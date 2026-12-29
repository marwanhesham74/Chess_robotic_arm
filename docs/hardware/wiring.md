# Controller and actuator wiring

These tables combine the active sketch pin assignments with the standard
Arduino Mega 2560 and UNO UART mappings. Verify installed board and shield
revisions, harness labels, and continuity before applying power. No as-built
voltage or current measurements are recorded here.

## Signal connections

| Link | Source output | Destination input |
| --- | --- | --- |
| Laptop ↔ Mega | USB | Mega USB serial |
| Mega → Robot 1 | TX1 / D18 | UNO 1 RX / D0 |
| Robot 1 → Mega | UNO 1 TX / D1 | Mega RX1 / D19 |
| Mega → Robot 2 | TX2 / D16 | UNO 2 RX / D0 |
| Robot 2 → Mega | UNO 2 TX / D1 | Mega RX2 / D17 |
| Signal reference | Mega GND | Both UNO GND connections |

Use the UNO hardware UART at 115200 baud, default 8N1. Avoid driving D0 from
multiple transmitters, including while using a local programming/serial link.
Verify voltage compatibility if replacing any Arduino with a different board.

| Function on each UNO | STEP | DIR | Enable / auxiliary |
| --- | --- | --- | --- |
| X / shoulder | D2 | D5 | D8 active LOW |
| Y / elbow | D3 | D6 | D8 active LOW |
| Z / vertical | D4 | D7 | D8 active LOW |
| Servo gripper | — | — | D12 PWM and common ground |

Connect each motor's winding pairs to its matching CNC Shield driver output.
Identify winding pairs and the driver's orientation from the actual motor and
driver documentation. Confirm the shield routes D12 to the intended servo
signal connection and that no other accessory drives that pin.

```mermaid
flowchart LR
    PC[Laptop] <-->|USB| M[Mega 2560]
    M <-->|Serial1 TX18 RX19| U1[Robot 1 UNO RX0 TX1]
    M <-->|Serial2 TX16 RX17| U2[Robot 2 UNO RX0 TX1]
    U1 -->|STEP DIR and EN| C1[Robot 1 CNC Shield V3]
    U2 -->|STEP DIR and EN| C2[Robot 2 CNC Shield V3]
    C1 --> A1[Robot 1 X Y Z motors]
    C2 --> A2[Robot 2 X Y Z motors]
    U1 -->|D12 PWM| S1[Robot 1 gripper]
    U2 -->|D12 PWM| S2[Robot 2 gripper]
```

## Power and commissioning

| Circuit | Connection to confirm on the installation |
| --- | --- |
| Logic power | Verify Mega USB and UNO logic supply arrangements and avoid backfeeding between USB and external sources. |
| Motor power | Feed the CNC Shield motor-power input from the installed motor supply. Confirm voltage range, polarity, current capacity and driver current limits against the actual hardware. |
| Servo power | Use a regulated supply suitable for the installed servo and its peak load. D12 carries signal only. Connect servo ground to the signal reference. |
| Common ground | Establish a common reference for UART and servo signals, and route high-current returns to minimize voltage drop in logic grounds. |
| Power isolation | Verify the installed independent isolation mechanism before enabling motion. Software STOP leaves driver enable and gripper PWM unchanged. |

Servo load transients can pull down shared supplies and reset controllers.
If communication becomes intermittent, check ground continuity, logic rail
voltage under load, UART crossover and routing relative to motor power wiring.
Verify cable strain relief and inspect for loose shield or motor connectors with
power isolated. Keep motor and servo current paths away from serial signal
wiring where practical.

The installed power-supply ratings, driver models, shield jumpers,
servo models, wiring colors and independent isolation details require physical
confirmation. The firmware enforces position bounds using step counters and
does not read endstop inputs.
