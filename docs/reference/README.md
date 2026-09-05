# reference

Vendor documents for the chassis, kept in the repository rather than in a chat
thread or a shared drive. A wire colour or a CAN scaling factor that only exists
in someone's downloads folder is a fact the project does not actually have.

| File | What it is |
|---|---|
| [`can-communication-protocol.pdf`](can-communication-protocol.pdf) | The chassis CAN protocol: BMS, motor controller, display, multimedia and charger messages, plus the fault-code tables. J1939-style, 250 kbps. |
| [`vehicle-wiring-diagram.pdf`](vehicle-wiring-diagram.pdf) | The chassis harness: Tank Main Board, Motor Board, left/right motor throttle and direction lines, the 485 display bus, and where CAN and 12 V run. |

The parts this repository implements are transcribed into code and documented
where they are used:

* CAN message decoding — [`ugv_can`](../../ugv/src/low_level/modules/ugv_can/)
* Track odometry from the sprocket — [`ugv_track_odometry`](../../ugv/src/low_level/modules/ugv_track_odometry/) and [`docs/odometry.md`](../odometry.md)

**The PDFs are the authority.** Where this repository and a vendor document
disagree, the document is right and the code has a bug — with one exception,
noted in `ugv_can/protocol.hpp`: the protocol uses PDU2-range PF values while
still treating PS as a destination address, which is not what J1939 says. The
decoder follows the vendor, because that is what the vehicle actually transmits.
