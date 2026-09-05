#include "status.hpp"

namespace ugv {
namespace hub {

const char* name_of(FilterState s)
{
    switch (s) {
        case FilterState::kBoot:        return "boot";
        case FilterState::kWaitingGnss: return "waiting-gnss";
        case FilterState::kRunning:     return "running";
        case FilterState::kDegraded:    return "degraded";
        default:                        return "unknown";
    }
}

}  // namespace hub
}  // namespace ugv
