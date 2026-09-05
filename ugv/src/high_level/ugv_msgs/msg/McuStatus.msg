# Health of the low-level board, decoded from one $UGVSTA sentence.
#
# This is the message to look at when the vehicle will not move. Every field
# answers a question that is otherwise asked with a logic analyser.

std_msgs/Header header

string  protocol_version      # e.g. "1.0" — the bridge refuses a major it does not know
string  firmware_githash      # what is actually flashed, not what was committed

float32 imu_hz                # MEASURED, not configured. 0.0 = the filter is
                              # running on GNSS alone: the position is still
                              # correct but steps once a second and has no
                              # heading at a standstill.
uint32  imu_bad_frames        # cumulative since boot; a rising rate is a cable

float32 gnss_hz
uint8   gnss_quality          # GGA digit: 0 none, 1 GPS, 2 DGPS, 4 RTK FIX, 5 RTK FLOAT

uint8 FILTER_BOOT=0
uint8 FILTER_WAITING_GNSS=1
uint8 FILTER_RUNNING=2
uint8 FILTER_DEGRADED=3       # position valid, inertial half missing
uint8   filter_state

bool    estop                 # true = the board is holding the vehicle stopped

uint8 ESTOP_NONE=0
uint8 ESTOP_HOST=1            # something on this computer asked for it
uint8 ESTOP_RC=2              # the safety operator's radio
uint8 ESTOP_LINK_TIMEOUT=3    # THIS COMPUTER stopped commanding — see cmd_age_ms
uint8 ESTOP_MCU=4             # the board found its own fault
uint8   estop_source

uint32  cmd_age_ms            # since the last ACCEPTED command. 4294967295 = never.
float32 battery_volts         # NaN when the board has no battery sense
uint32  loop_max_ms           # worst single main-loop iteration in the last
                              # second. This is the E-STOP LATENCY FLOOR: if the
                              # slowest pass is 40 ms, a stop can be acted on up
                              # to 40 ms after it arrives.
                              #
                              # It replaced a CPU percentage in protocol 1.1. On
                              # a bare-metal super-loop that percentage is always
                              # ~100% — it read 99% on a healthy board and 90% on
                              # a starved one, so it could not distinguish them.
