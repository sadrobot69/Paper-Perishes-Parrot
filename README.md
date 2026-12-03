# Paper-Perishes-Parrot

This project uses three Arduino UNO R3 boards with Seeed CAN-BUS Shields and
MCP2515 controllers to study spoofing on Classical CAN and the Parrot defense
proposed by Dagan and Wool.

The bus runs at 500 kbit/s with standard 11-bit identifiers and eight-byte data
frames. Node B acts as a distance sensor and publishes on `0x120`. Node A acts
as a simulated motor, replies on `0x220`, and selects RUN or STOP from the
received distance. Node C is the attacker.

## CAN bus and Parrot

Controller Area Network (CAN) is a serial broadcast bus used by electronic
control units to exchange short messages. Frames identify the type of data, but
not the node that sent them, so a compromised node can impersonate another ECU.

[Parrot, by Tsvika Dagan and Avishai Wool](https://85c6e2e3-099c-4499-b7e5-046bb17abf53.filesusr.com/ugd/5dd4a3_b1dbdba0bd594f629e6ec6954369d064.pdf),
is a software-only anti-spoofing defense. When an ECU detects another node using
one of its identifiers, it sends defensive frames designed to collide with the
attacker and raise its error counter until it enters BUS-OFF.

## Repository contents

The repository contains five independent firmware scenarios:

```text
attack/
defense/
attack-DoS-zeros/
attack-one-shot-reset/
attack-bait-and-strike/
```

Each directory contains:

```text
A.ino           simulated motor
B.ino           legitimate sensor and, when applicable, Parrot
C.ino           attacker for that scenario
NodeConfig.h    selects the node compiled for the current board
Protocol.h      shared application protocol
*.ino           Arduino sketch entry point
```

## Scenarios

### `attack`

Basic spoofing without Parrot. C sends valid `0x120` SENSOR frames with a false
distance of 10 cm. A cannot distinguish C from B, accepts the value, and enters
STOP.

### `defense`

Parrot is enabled in B. When B sees another node using `0x120`, it sends
zero-filled Dmessages. Repeated collisions and retransmissions increase C's
Transmit Error Counter until C reaches BUS-OFF. The first spoofed frame may
still be accepted because Parrot reacts after observing it.

### `attack-DoS-zeros`

C copies Parrot's all-zero Dmessage. Identical frames do not create the bit
difference required by Parrot, so C's TEC stays low. The repeated zero frames
keep A in its fail-safe STOP state and can saturate the bus and receive buffers.

### `attack-one-shot-reset`

C enables MCP2515 One-Shot mode so a failed spoof is not automatically retried.
It also resets the controller before TEC reaches the BUS-OFF threshold. The
reset clears the error counters, restores One-Shot mode, and allows C to resume
intermittent spoofing.

### `attack-bait-and-strike`

C first sends a valid spoof to activate Parrot. After detecting B's defensive
pulse, C answers with a volley of zero frames using a smaller DLC. The DLC-bit
disagreement raises B's TEC and repeatedly forces the protected sensor into
BUS-OFF.

## Flashing the firmware

Install the Arduino IDE, the Arduino AVR board package, and the
`Seeed_Arduino_CAN` library. The shields are configured for CS on D9 and a
16 MHz MCP2515 crystal.

1. Choose one scenario and use that same directory for all three boards.
2. Open its entry sketch in the Arduino IDE:
   - `attack/attack.ino`
   - `defense/defense.ino`
   - `attack-DoS-zeros/attack-DoS-zeros.ino`
   - `attack-one-shot-reset/attack-one-shot-reset.ino`
   - `attack-bait-and-strike/attack-bait-and-strike.ino`
3. In `NodeConfig.h`, select the firmware for the board being programmed:

   ```cpp
   #define ACTIVE_NODE NODE_A  // NODE_A, NODE_B, or NODE_C
   ```

4. Select **Arduino UNO** and the correct serial port, then compile and upload.
5. Repeat the process with `NODE_B` and `NODE_C` for the other two boards.
6. Open the Serial Monitors at 115200 baud.

Do not open `A.ino`, `B.ino`, or `C.ino` as separate sketches. Arduino compiles
them together through the scenario's entry sketch.

For `attack`, `defense`, `attack-DoS-zeros`, and `attack-one-shot-reset`, send
`a` to C to start or stop the periodic attack and `1` to send one frame. The
One-Shot defense bypass is enabled by default and can be toggled with `b`.
`attack-bait-and-strike` starts its bait cycle automatically after boot.

Common serial commands are `h` for help, `s` for statistics, and `r` to
reinitialize the CAN controller.

## Physical connection

Connect CANH, CANL, and GND between the three nodes. Place one 120-ohm
termination resistor at each end of the bus. The boards may use separate power
supplies, but their 5 V rails should not be connected together.
