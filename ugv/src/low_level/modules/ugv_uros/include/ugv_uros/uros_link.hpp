/*!
 * @file  uros_link.hpp
 * @brief micro-ROS on the vehicle, next to the ASCII protocol rather than
 *        instead of it.
 *
 * ── Two links, on two wires, at the same time ───────────────────────────────
 *
 *   USART2  PA2/PA3    -> ST-LINK VCP  /dev/ttyACM0   $UGV... ASCII
 *   UART4   PC10/PC11  -> USB-serial   /dev/ttyUSB0   micro-ROS XRCE-DDS
 *
 * micro-ROS is the integration: real ROS 2 topics, services and actions, with
 * real message types, so a node on the host subscribes to `/ugv/imu/data` and
 * neither end knows a microcontroller is involved.
 *
 * The ASCII line is what you debug the integration WITH. micro-ROS needs an
 * AGENT running on the host; with no agent the board publishes nothing and
 * offers no way to ask why. `cat /dev/ttyACM0` needs no agent, no discovery and
 * no ROS at all — which is why the dashboard and both GUIs keep working on a
 * machine where ROS is broken, absent, or simply not started yet.
 *
 * ── The agent is not always there, and that is normal ───────────────────────
 *
 * A vehicle powers up before its computer does. A computer reboots while the
 * vehicle is running. Neither is a fault, so this is a state machine rather
 * than an init function:
 *
 *     kWaitingAgent  ping, twice a second, forever
 *          |  agent answers
 *     kAvailable     create node, publishers, subscribers, services
 *          |  created
 *     kConnected     spin; ping occasionally to notice a silent death
 *          |  agent stops answering
 *     kDisconnected  destroy everything, go back to waiting
 *
 * DESTROYING ON DISCONNECT IS NOT OPTIONAL. micro-ROS entities hold slots in a
 * fixed-size pool sized at compile time; leaking them across a reconnect means
 * the third or fourth agent restart silently fails to create a publisher, and
 * the vehicle comes back with only some of its topics.
 *
 * ── Adding a topic ──────────────────────────────────────────────────────────
 *
 * micro-ROS has NO RUNTIME TYPE DISCOVERY: every message type is compiled in.
 * Adding one is therefore two lines here and a rebuild — see `add_publisher`.
 * Custom types from `ugv_msgs` are built in the same way; the mechanism is
 * described in docs/microros.md.
 */
#ifndef UGV_UROS_LINK_HPP
#define UGV_UROS_LINK_HPP

#include <stdint.h>

namespace ugv {
namespace uros {

//! Where the link is. Reported in `$UGVSTA` so the ASCII side can say whether
//! the ROS side is up — one line that answers "why is my topic missing".
enum class State : uint8_t
{
    kWaitingAgent = 0,   //!< no agent has answered yet
    kAvailable,          //!< agent answered; entities not yet created
    kConnected,          //!< publishing
    kDisconnected,       //!< agent went away; tearing down before retrying
};

const char* state_name(State s);

/*! Counters worth reporting. Every one of these has been the answer to "the
 *  topic is there but nothing arrives" at least once. */
struct Stats
{
    uint32_t published = 0;
    uint32_t publish_failed = 0;
    uint32_t cmd_received = 0;
    uint32_t estop_received = 0;
    uint32_t reconnects = 0;
    uint32_t entity_create_failed = 0;
};

/*! What the firmware hands to micro-ROS each cycle.
 *
 *  A plain struct rather than a pile of setters: the caller fills what it has
 *  and the link publishes what is marked valid. A field that was never written
 *  is never published, so a missing sensor produces a missing topic rather than
 *  a topic full of zeros — which is the failure that looks like data. */
struct Sample
{
    // IMU — sensor_msgs/Imu
    bool   have_imu = false;
    double ax = 0, ay = 0, az = 0;         //!< m/s^2, REP-103 body frame
    double gx = 0, gy = 0, gz = 0;         //!< rad/s
    double qw = 1, qx = 0, qy = 0, qz = 0; //!< orientation

    // GNSS — sensor_msgs/NavSatFix
    bool   have_fix = false;
    double lat = 0, lon = 0, alt = 0;      //!< degrees, degrees, metres
    double fix_accuracy_m = 0;             //!< 1-sigma horizontal
    uint8_t fix_quality = 0;               //!< NMEA quality digit

    // Fused solution — nav_msgs/Odometry
    bool   have_odom = false;
    double odom_lat = 0, odom_lon = 0;
    double speed_mps = 0;
    double heading_rad = 0;
    double sigma_m = 0;

    uint32_t stamp_ms = 0;                 //!< board uptime at sampling
};

/*! What the board reports about itself, once a second.
 *
 *  Published as diagnostic_msgs/DiagnosticArray so rqt_runtime_monitor and
 *  `ros2 topic echo /diagnostics` read it with no custom type — the same field
 *  set the old `$UGVSTA` line carried. */
struct Status
{
    double   imu_hz = 0.0;
    uint32_t imu_bad = 0;
    double   gnss_hz = 0.0;
    uint8_t  gnss_quality = 0;
    const char* filter = "boot";
    bool     estop = false;
    const char* estop_src = "none";
    uint32_t cmd_age_ms = 0;
    uint32_t loop_max_ms = 0;
    const char* firmware = "dev";
};

/*! Commands arriving FROM ROS 2. Read by the firmware's control path.
 *
 *  Mirrors the ASCII command path exactly, including its timeout: a `cmd_age_ms`
 *  that grows past the firmware's budget stops the vehicle whichever link the
 *  command came in on. A host that crashes and an agent that dies look identical
 *  from here, and both must stop it. */
struct Command
{
    double   linear_x = 0.0;      //!< m/s
    double   angular_z = 0.0;     //!< rad/s
    uint32_t stamp_ms = 0;        //!< board uptime when it arrived
    bool     estop = false;
    uint32_t estop_stamp_ms = 0;
};

/*!
 * @brief The micro-ROS side of the vehicle.
 *
 * Non-blocking. `spin()` is called from the main loop and never waits on the
 * network — a link that blocks is a link that can stop the e-stop from being
 * serviced, which is the one thing this firmware may not do.
 */
class Link
{
public:
    /*!
     * @param serial  the UART the agent is on — UART4 here, NOT the ST-LINK
     *                port. Sharing one wire with the ASCII protocol would mean
     *                XRCE-DDS framing interleaved with `$UGV` lines, and each
     *                parser treating the other's bytes as corruption.
     * @param node_name    ROS 2 node name, e.g. "ugv_mcu"
     * @param namespace_   e.g. "/ugv"
     */
    Link(void* serial, const char* node_name, const char* namespace_);

    //! Call once, after the UART is open.
    void begin(uint32_t baud);

    /*!
     * Advance the state machine and publish `s`.
     *
     * @param now_ms  millis()
     * @return the current state, so the caller can report it.
     */
    State spin(const Sample& s, uint32_t now_ms);

    //! The most recent command from ROS 2. Valid whatever the state — a stale
    //! one is the caller's problem to time out.
    const Command& command() const { return cmd_; }

    /*! A one-line event, published on `/ugv/events` as std_msgs/String.
     *
     *  Boot banners, sensor discoveries, faults — the things that are not a
     *  measurement but that you need to have seen. Dropped silently when the
     *  agent is not connected: an event nobody can receive is not worth blocking
     *  the loop for, and the important ones repeat.
     *
     *  The string is COPIED into a fixed buffer. Callers pass stack buffers. */
    void event(const char* text);

    //! Board health, published on `/diagnostics` at 1 Hz. Call as often as you
    //! like; it rate-limits itself.
    void status(const Status& st, uint32_t now_ms);

    State state() const { return state_; }
    const Stats& stats() const { return stats_; }

    //! True when a Trigger service asked the odometry to be reset. Cleared by
    //! reading it, so the caller cannot miss one or act on it twice.
    bool take_reset_request();

    /* Called from the micro-ROS callbacks. Public because rclc's callbacks are
     * plain C function pointers with nowhere to carry a `this`. Not for the
     * firmware to call. */
    void on_command(double linear_x, double angular_z, uint32_t now_ms);
    void on_estop(bool asserted, uint32_t now_ms);
    void on_reset_request();

private:
    bool create_entities();
    void destroy_entities();
    bool agent_reachable(uint32_t timeout_ms, uint8_t attempts);
    void publish(const Sample& s);

    void*    serial_;
    const char* node_name_;
    const char* namespace_;

    State    state_ = State::kWaitingAgent;
    Stats    stats_;
    Command  cmd_;
    bool     reset_requested_ = false;

    uint32_t next_ping_ms_ = 0;
    uint32_t next_publish_ms_ = 0;
    uint32_t next_status_ms_ = 0;

    void* impl_ = nullptr;   //!< rcl handles, kept out of this header
};

//! Publish period. 25 Hz matches the ASCII side and the IMU's own rate; faster
//! would only resend the same sample under a new timestamp.
const uint32_t kPublishPeriodMs = 40;

//! How often to ping while connected. A silent agent is only noticed by asking.
const uint32_t kPingPeriodMs = 1000;

//! And while waiting. Twice a second: fast enough that a vehicle powered up
//! before its computer joins promptly, slow enough to be free.
const uint32_t kWaitPingPeriodMs = 500;

}  // namespace uros
}  // namespace ugv

#endif  // UGV_UROS_LINK_HPP
