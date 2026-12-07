# reference

Vendor documents for the chassis, kept in the repository rather than in a chat
thread or a shared drive. A wire colour or a CAN scaling factor that only exists
in someone's downloads folder is a fact the project does not actually have.

| File | What it is |
|---|---|
| [`can-communication-protocol.pdf`](can-communication-protocol.pdf) | The chassis CAN protocol: BMS, motor controller, display, multimedia and charger messages, plus the fault-code tables. J1939-style, 250 kbps. |
| [`vehicle-wiring-diagram.pdf`](vehicle-wiring-diagram.pdf) | The chassis harness: Tank Main Board, Motor Board, left/right motor throttle and direction lines, the 485 display bus, and where CAN and 12 V run. |

Nothing in the repository reads the chassis CAN bus at the moment (the CAN driver
was removed 2026-12-05: not in use). The PDFs stay as the reference for when it is.
One thing to know then: the protocol uses PDU2-range PF values while still treating
PS as a destination address, which is not what J1939 says — follow the vendor,
because that is what the vehicle actually transmits.
