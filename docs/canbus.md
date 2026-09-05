# Connecting the G474 to the chassis CAN bus

## First, the voltage question

**CAN is not a 3.3 V, 5 V or 12 V logic bus.** It is a *differential* pair, and
that is fixed by ISO 11898 — which the vendor protocol names explicitly.

| state | CAN_H | CAN_L | difference |
|---|---|---|---|
| recessive (logical 1) | ≈ 2.5 V | ≈ 2.5 V | ≈ 0 V |
| dominant (logical 0) | ≈ 3.5 V | ≈ 1.5 V | ≈ 2 V |

The receiver reads the **difference**, not either wire against ground. That is
exactly why CAN survives on a vehicle full of motor noise, and it is why there is
no "CAN voltage" to pick.

What *does* have a voltage is the **transceiver**, on two separate sides:

| | |
|---|---|
| bus side | fixed by ISO 11898, above. Not yours to choose. |
| logic side (TXD/RXD to the G474) | **must be 3.3 V** |
| supply | 3.3 V or 5 V depending on the part |

So the question to ask a module is *"what are its TXD/RXD levels"*, and the
answer must be 3.3 V.

### The 12 V in the connector

The chassis CAN connector is five wires:

```
12V   GND   CL   CH   EN
```

The `12V` is **node power** — it feeds whatever you plug in. It is not the
signal. `CL`/`CH` are CAN_L and CAN_H. `EN` is an enable line.

> The wiring diagram calls for a **seven-core shielded cable**, with the shield
> tied to ground at one point only. The protocol requires shielded twisted pair
> (0.5 mm, flame-retardant) with `CAN_H`, `CAN_L` and `CAN_SHLD`.

---

## Isolation is not optional here

Straight from the protocol document:

> *"All nodes are isolated by optocouplers; the power supply must also be
> isolated."*

> *"The designed ECU shall operate within a 130 V DC voltage range and function
> properly under external vehicle power supplies such as 220 V AC or 750 V
> fast-charging voltages."*

This vehicle has a traction battery (the BMS reports a 0–1000 V field) and a
750 V fast-charge path. A **non-isolated** transceiver bonds your Nucleo's ground
to the vehicle's ground. When those two grounds differ — and on a vehicle they
do — the difference flows through your USB cable, your laptop, and you.

Use an isolated transceiver on the vehicle. A non-isolated one is fine on a bench
with a signal generator, and nowhere else.

---

## What to buy

### Recommended — isolated, self-powered

| Part | Why |
|---|---|
| **ADM3053** (Analog Devices) | Isolated transceiver **with an integrated isolated DC-DC**. One 3.3 V or 5 V supply in, fully isolated bus side, nothing else needed. This is the least you can get wrong. |
| **ISO1042** (TI) | Isolated transceiver, ±70 V bus fault protection. Needs its own isolated supply on the bus side — pair it with a B0505S-1W or similar. |

### Adequate — not isolated, bench only

| Part | Note |
|---|---|
| **SN65HVD230** (Waveshare "CAN Board") | Native **3.3 V** — supply and logic both. Connects straight to the G474 with no level shifting. The most common module for STM32, and the right cheap choice. |
| **TJA1051T/3** | 5 V supply with a separate **VIO** pin — tie VIO to 3.3 V and the logic side is safe. The `/3` suffix matters; plain `TJA1051T` has no VIO. |

### Avoid

**MCP2551, TJA1050, SN65HVD230 clones without the 3.3 V marking.** These drive
RXD to 5 V. Do not wire a 5 V RXD into the G474 without checking that pin's 5 V
tolerance in the datasheet — and even where it is tolerant, a 3.3 V part removes
the question.

---

## The trap that will cost you an afternoon

**Almost every cheap CAN module has a 120 Ω terminating resistor soldered on.**

The protocol says:

> *"The terminal resistor (120 Ω) is installed at both ends of the network cable
> and is temporarily mounted on the MCU and instrument."*

The bus **already has its two terminators**. Adding a third puts 40 Ω across the
pair instead of 60 Ω, the dominant level collapses, and the bus either errors
constantly or stops entirely — with no message anywhere saying why.

**Remove the resistor, or cut the jumper, before connecting to the vehicle.**
Check with a multimeter across CAN_H and CAN_L on an unpowered module: it should
read open, not 120 Ω.

---

## Wiring to the Nucleo-G474RE

FDCAN1, on pins that are free in [`pinout.hpp`](../ugv/src/low_level/modules/ugv_board/include/ugv_board/pinout.hpp)
and both on the Arduino header:

| G474 | FDCAN1 | Nucleo header | to transceiver |
|---|---|---|---|
| **PB8** | FDCAN1_RX | D15 | RXD |
| **PB9** | FDCAN1_TX | D14 | TXD |
| 3V3 | — | 3V3 | VCC *(3.3 V parts)* |
| GND | — | GND | GND |

Then to the vehicle, from the transceiver's **isolated** side:

```
transceiver CANH  ──►  CH
transceiver CANL  ──►  CL
                       GND    (isolated side ground)
                       12V    (node power, if the module takes it)
                       EN     (see below)
```

> **`EN`** is an enable line on the chassis connector. Leave it unconnected on
> first contact and see whether the bus talks; the vehicle's own nodes work
> without you asserting anything. Only chase it if the bus is silent.

The alternative pin pair is PA11/PA12, which also carries FDCAN1 — but those are
the G474's USB pins, so PB8/PB9 keeps that option open for nothing.

---

## Before the vehicle exists

You do not need the chassis, or a transceiver, to build against this protocol.
[`ugv_can`](../ugv/src/low_level/modules/ugv_can/) is pure arithmetic over a byte
array, with no `<Arduino.h>` and no driver, so the decoders run on a laptop:

```bash
./scripts/ugv.sh test           # test_ugv_can, against the vendor's own numbers
```

That is the whole reason it is a separate module rather than firmware. Every
scaling factor, every offset, the byte order, the shared PGN and the paging are
already covered — so when hardware does arrive, the part that is untested is the
wire, not the software.

## When it does arrive

1. **Watch the bus before writing to it.** The vehicle transmits continuously;
   receiving is passive and cannot break anything.
2. **250 kbps**, exactly. A wrong bitrate is not a garbled message — it is total
   silence, which reads identically to a broken cable.
3. Check `charger_feedback_is_plausible()` on the first charger frame you see.
   The vendor document specifies that message's byte order **twice, in opposite
   directions**; that function is what tells you which one your vehicle uses.
4. Expect **two** motor controllers. The document describes one at 0xEF; this
   vehicle has left and right drives. The decoder accepts any source address and
   keeps them apart — see [odometry.md](odometry.md).
