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

This is the unprotected spoofing scenario. C creates a syntactically valid
`0x120` SENSOR frame with a false distance of 10 cm. Because Classical CAN
identifies the message but does not authenticate its sender, A cannot
distinguish this frame from one produced by B. A therefore accepts it and
enters STOP. A later legitimate sample from B can change the motor state again.

![Unprotected CAN spoofing flow](docs/diagrams/spoofing.svg)

*C impersonates B successfully because the receiver only sees the CAN
identifier and payload.*

### `defense`

Parrot is enabled only in B, the legitimate owner of `0x120`. When B receives a
frame carrying its own identifier, it interprets it as a possible
impersonation and sends zero-filled defensive messages, called Dmessages. A
conventional attacker retransmits after each collision, so the resulting error
sequence raises C's Transmit Error Counter (TEC) until the MCP2515 enters
BUS-OFF and disconnects itself from the bus.

The defense is reactive: B must observe the suspicious frame before responding.
For this reason, the first forged distance can reach A, but the following
attempts eventually disable C and normal B-to-A communication can resume.

![Parrot defensive flow](docs/diagrams/parrot-defense.svg)

*The first spoof may pass; the defensive collision and retransmission sequence
then drives the attacker toward BUS-OFF.*

### `attack-DoS-zeros`

C copies the all-zero payload used by Parrot and repeatedly sends it with
identifier `0x120` and DLC 8. When B replies with the same Dmessage, both nodes
place the same bits on the bus. There is therefore no payload disagreement to
create the collision on which the original defense relies, and C's TEC remains
low instead of progressing toward BUS-OFF.

These frames are valid at CAN level but invalid for the application protocol.
A logs `ZERO_DATA`, remains in its fail-safe STOP state, and may report receive
buffer overflows when the traffic becomes too intense. The result is a denial
of service rather than a believable false sensor measurement.

![Zero-payload denial-of-service flow](docs/diagrams/zero-dos.svg)

*Matching zero payloads avoid the intended Parrot collision while repeated
traffic prevents normal operation.*

### `attack-one-shot-reset`

C enables the MCP2515 One-Shot mode, so each failed spoof is attempted only once
instead of being retransmitted automatically. This prevents the rapid
retransmission cascade that normally makes Parrot increase the attacker's TEC.
C also monitors its error state and reinitializes the controller before the
counter reaches the BUS-OFF threshold.

After the reset, the firmware restores the 500 kbit/s configuration and
One-Shot mode, then resumes the attack. This produces short interruptions rather
than permanent isolation: C repeatedly returns to the error-active state and
continues injecting false 10 cm samples.

![One-Shot and controller-reset bypass](docs/diagrams/one-shot-reset.svg)

*One-Shot removes the retry snowball, while controller reinitialization clears
the accumulated error state before BUS-OFF.*

### `attack-bait-and-strike`

This attack turns Parrot's reaction against the protected node. C first sends a
valid spoofed measurement as bait. When C detects B's all-zero defensive pulse,
it immediately starts the strike: a short volley of zero frames using the same
identifier but DLC 7 instead of B's DLC 8.

The disagreement in the DLC field makes B detect errors while transmitting its
defensive frames. Repeating the bait-and-strike cycle increases B's TEC and can
force the legitimate sensor into BUS-OFF, leaving short recovery windows in
which C remains able to spoof. Unlike the two previous bypasses, this scenario
actively redirects the error-confinement mechanism against the defender.

![Bait-and-Strike flow](docs/diagrams/bait-and-strike.svg)

*C deliberately triggers Parrot and then uses a DLC mismatch to make the
defender accumulate transmit errors.*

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
