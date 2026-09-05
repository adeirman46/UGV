/*!
 * @file  j1939.hpp
 * @brief The 29-bit identifier this chassis uses, taken apart.
 *
 * The vendor protocol is SAE J1939 over CAN 2.0B at 250 kbps
 * (docs/reference/can-communication-protocol.pdf). Every message ID in that
 * document is one of these:
 *
 *     28    26 25 24 23      16 15       8 7        0
 *     +-------+--+--+----------+----------+----------+
 *     |   P   | R|DP|    PF    |    PS    |    SA    |
 *     +-------+--+--+----------+----------+----------+
 *        3     1  1      8          8          8
 *
 * ── The one thing worth knowing about PF ────────────────────────────────────
 *
 * PF decides what PS MEANS, and getting that backwards is how a decoder ends up
 * filtering on a destination address that is not one:
 *
 *   PF <  240 (PDU1)  PS is a DESTINATION ADDRESS. The message is addressed.
 *   PF >= 240 (PDU2)  PS is a GROUP EXTENSION. The message is a broadcast, and
 *                     PS is part of the parameter group number, not a node.
 *
 * This chassis uses both. `0x18C828F4` (cell voltages) is PDU1 addressed to the
 * display at 0x28; `0x18FF28F4` (BMS status) is PDU2, and its 0x28 is a group
 * extension that merely happens to share the display's number. The vendor
 * document lists a "receiving party" for both, which for the PDU2 messages is
 * intent rather than addressing — everything on the bus receives them.
 *
 * ── PGN ──────────────────────────────────────────────────────────────────────
 *
 * The Parameter Group Number identifies WHAT a message is, independently of who
 * sent it. Matching on PGN rather than on the whole ID is what lets one decoder
 * handle a second motor controller at a different source address without a
 * change — which matters here, because this vehicle has two motors and the
 * vendor document describes one controller.
 */
#ifndef UGV_CAN_J1939_HPP
#define UGV_CAN_J1939_HPP

#include <stdint.h>

namespace ugv {
namespace can {

//! One CAN frame, as it comes off any driver worth using.
struct Frame
{
    uint32_t id = 0;          //!< 29-bit identifier, WITHOUT the extended flag
    uint8_t  data[8] = {0};
    uint8_t  dlc = 0;         //!< 0..8
    bool     extended = true; //!< every message in this protocol is 29-bit
    uint32_t stamp_ms = 0;    //!< when the frame was received, by the receiver
};

//! The identifier's fields.
struct Id
{
    uint8_t  priority = 0;    //!< 0 highest .. 7 lowest
    bool     data_page = false;
    uint8_t  pf = 0;          //!< PDU format
    uint8_t  ps = 0;          //!< destination address (PDU1) or group extension (PDU2)
    uint8_t  sa = 0;          //!< source address — WHICH node sent this
    uint32_t pgn = 0;         //!< parameter group number: WHAT this message is

    //! PDU1: addressed, and `ps` is the destination.
    bool addressed() const { return pf < 240; }
    //! Destination, or 0xFF (the J1939 global address) for a broadcast.
    uint8_t destination() const { return addressed() ? ps : 0xFF; }
};

//! Split a 29-bit identifier. Never fails: every bit pattern is a valid ID.
Id decode_id(uint32_t id);

//! Rebuild an identifier. `ps` is ignored for PDU2 PGNs, where the group
//! extension already lives in the PGN.
uint32_t encode_id(uint8_t priority, uint32_t pgn, uint8_t sa, uint8_t ps = 0);

/*! The PGN alone, for matching regardless of sender or destination.
 *
 *  For PDU1 the destination is EXCLUDED — that is the point. A cell-voltage
 *  message addressed to the display and the same message addressed to us are the
 *  same parameter group, and a decoder that matched the whole ID would see two
 *  unrelated messages. */
uint32_t pgn_of(uint32_t id);

}  // namespace can
}  // namespace ugv

#endif  // UGV_CAN_J1939_HPP
