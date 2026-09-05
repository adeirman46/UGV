# ugv_can

The chassis CAN protocol, decoded. Raw frames in, physical quantities out.

Source of truth: [`docs/reference/can-communication-protocol.pdf`](../../../../../docs/reference/can-communication-protocol.pdf).
Where this module and that PDF disagree, the PDF is right and this has a bug.

```
250 kbps · CAN 2.0B · 29-bit J1939 identifiers · Intel (little-endian) byte order
```

## Use it

```cpp
#include "ugv_can/messages.hpp"
using namespace ugv::can;

Frame f = /* from your driver */;

McuStatus1 m;
if (decode_mcu_status1(f, m)) {
    // m.motor_speed_rpm — the number odometry starts from
    // m.gear            — the sign it needs
}
```

Every decoder returns `false` when the frame is not that message, or is short. A
decoder that filled in what fit would hand back a struct that is partly this
message and partly whatever was in memory.

## What is covered

| PGN | ID | Period | Carries |
|---|---|---|---|
| `0x0FF28` | `0x18FF28F4` | 100 ms | SOC, pack current, pack voltage, fault level |
| `0x0FE28` | `0x18FE28F4` | 100 ms | cell voltage/temperature extremes, discharge limit |
| `0x0C800`+ | `0x18C828F4` | 500 ms | every cell voltage, 4 per frame, paged |
| `0x0B400`+ | `0x18B428F4` | 500 ms | every temperature probe, 8 per frame, paged |
| `0x00600` | `0x1806E5F4` | 1 s | BMS → charger request |
| `0x0FF50` | `0x18FF50E5` | 1 s | charger feedback + 8 fault bits |
| `0x0F560` | `0x18F560EF` | 50 ms | **gear, motor rpm, odometer, road speed** |
| `0x0FA60` | `0x18FA60EF` | 50 ms | battery voltage, motor current, both temperatures |
| `0x0FF50` | `0x18FF5028` | 1 s | multimedia user mode |

## Four things that will bite

### 1. Two messages share a PGN

`0x18FF5028` (multimedia) and `0x18FF50E5` (charger) **both** decode to PGN
`0x0FF50`. They differ only in source address. A decoder dispatching on PGN alone
feeds charger voltages into the user-mode field and never notices.

Everything here keys on **(PGN, SA)**.

### 2. The charger message is documented twice, with opposite byte order

Section 1.7 lists BYTE1 as the **high** byte of output voltage. Section 5, the
same `0x18FF50E5`, lists BYTE1 as the **low** byte. They cannot both be right.

This module follows section 5 and the document's own global *"Fill Format:
Intel"*. `charger_feedback_is_plausible()` exists to catch it if that is wrong on
your vehicle — swapped, 60.0 V decodes as 2252.2 V, which no charger produces.

```cpp
if (decode_charger_feedback(f, cf) && !charger_feedback_is_plausible(cf)) {
    // the byte order is the other one
}
```

### 3. The paged messages walk their PGN

PF is *part of* the PGN, and for the cell-voltage and temperature messages PF
counts up one per page. Page 0 is PGN `0x0C800`; page 3 is `0x0CB00`.

Matching against a single constant accepts **only page 0** — silently dropping
every cell past the fourth and every probe past the eighth, on a pack that may
have forty of them. These match on the PF *range* instead.

### 4. Pack current is offset, so charging is negative

```
current_A = raw · 0.1 − 500        raw 5000 = 0 A
```

Drop the offset and a 50 A charge reads as a 450 A discharge — a plausible number
that drives a state-of-charge estimate the wrong way.

## Two motors, one documented controller

The vendor document describes a single MCU at `0xEF`. This vehicle has left and
right drives. Either they use different source addresses or only an aggregate is
published — a question for the live bus, not the document.

`decode_mcu_status1/2` therefore accept **any** source address, and `Id::sa`
keeps the results apart. Both cases work unchanged.

## Tested without hardware

No `<Arduino.h>`, no heap, no exceptions. The same translation units compile into
the firmware and into
[`tests/test_ugv_can`](../../tests/test_ugv_can/test_ugv_can.cpp), which drives
every decoder with bytes whose meaning is known — including each trap above.

```bash
./scripts/ugv.sh test
```

That is the point of it being a module rather than firmware: when the vehicle
arrives, the untested part is the wire, not the software.

## Wiring

FDCAN1 on **PB8/PB9**, isolated transceiver, and remove the module's 120 Ω
terminator — see [docs/canbus.md](../../../../../docs/canbus.md).
