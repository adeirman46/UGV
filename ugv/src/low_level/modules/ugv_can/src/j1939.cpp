#include "ugv_can/j1939.hpp"

namespace ugv {
namespace can {

Id decode_id(uint32_t id)
{
    Id out;
    out.priority  = static_cast<uint8_t>((id >> 26) & 0x07u);
    out.data_page = ((id >> 24) & 0x01u) != 0;
    out.pf        = static_cast<uint8_t>((id >> 16) & 0xFFu);
    out.ps        = static_cast<uint8_t>((id >> 8) & 0xFFu);
    out.sa        = static_cast<uint8_t>(id & 0xFFu);

    // PDU1: the destination is NOT part of the parameter group, so it is masked
    // out. PDU2: the group extension IS part of it, so it stays.
    const uint32_t dp = (id >> 24) & 0x01u;
    if (out.pf < 240) {
        out.pgn = (dp << 16) | (static_cast<uint32_t>(out.pf) << 8);
    } else {
        out.pgn = (dp << 16) | (static_cast<uint32_t>(out.pf) << 8) | out.ps;
    }
    return out;
}

uint32_t encode_id(uint8_t priority, uint32_t pgn, uint8_t sa, uint8_t ps)
{
    const uint32_t dp = (pgn >> 16) & 0x01u;
    const uint8_t  pf = static_cast<uint8_t>((pgn >> 8) & 0xFFu);
    // For PDU2 the group extension is already in the PGN's low byte and the
    // caller's `ps` is meaningless; taking it from the PGN is what makes
    // encode(decode(x)) == x.
    const uint8_t  ge = (pf < 240) ? ps : static_cast<uint8_t>(pgn & 0xFFu);

    return (static_cast<uint32_t>(priority & 0x07u) << 26) |
           (dp << 24) |
           (static_cast<uint32_t>(pf) << 16) |
           (static_cast<uint32_t>(ge) << 8) |
           static_cast<uint32_t>(sa);
}

uint32_t pgn_of(uint32_t id)
{
    return decode_id(id).pgn;
}

}  // namespace can
}  // namespace ugv
