#include "ugv_uros/uros_link.hpp"

/* Only the projects that depend on micro_ros_platformio can compile this.
 *
 * PlatformIO hands every directory under modules/ to every environment, so the
 * bring-up firmwares (gnss_rtk, imu, diag_uart_probe) — which have no micro-ROS
 * dependency — would otherwise try to include <micro_ros_platformio.h> and fail
 * on a header they never asked for. */
#if __has_include(<micro_ros_platformio.h>)

#include <Arduino.h>
#include <math.h>
#include <string.h>

#include <micro_ros_platformio.h>
#include <rcl/rcl.h>
#include <rclc/rclc.h>
#include <rclc/executor.h>
#include <rmw_microros/rmw_microros.h>

#include <diagnostic_msgs/msg/diagnostic_array.h>
#include <geometry_msgs/msg/twist.h>
#include <nav_msgs/msg/odometry.h>
#include <sensor_msgs/msg/imu.h>
#include <sensor_msgs/msg/nav_sat_fix.h>
#include <std_msgs/msg/bool.h>
#include <std_msgs/msg/string.h>
#include <std_srvs/srv/trigger.h>

namespace ugv {
namespace uros {

namespace {

/*! Assign a string field WITHOUT allocating.
 *
 *  rosidl string fields are {data, size, capacity}. Pointing them at a static
 *  literal costs nothing and cannot fail; micro_ros_string_utilities_set()
 *  allocates, and an allocation that fails inside a publish on a part with
 *  128 KB of RAM is a fault with no good handling.
 *
 *  Safe because every string here is a compile-time constant that outlives the
 *  message. It would NOT be safe for anything built at runtime. */
void set_static(rosidl_runtime_c__String& s, const char* literal)
{
    s.data = const_cast<char*>(literal);
    s.size = strlen(literal);
    s.capacity = s.size + 1;
}

//! Everything rcl owns, in one place, so create and destroy cannot drift apart.
struct Impl
{
    rclc_support_t   support;
    rcl_allocator_t  allocator;
    rcl_node_t       node;
    rclc_executor_t  executor;

    rcl_publisher_t  pub_imu;
    rcl_publisher_t  pub_fix;
    rcl_publisher_t  pub_odom;
    rcl_publisher_t  pub_event;
    rcl_publisher_t  pub_diag;

    rcl_subscription_t sub_cmd;
    rcl_subscription_t sub_estop;
    rcl_service_t      srv_reset;

    sensor_msgs__msg__Imu         msg_imu;
    sensor_msgs__msg__NavSatFix   msg_fix;
    nav_msgs__msg__Odometry       msg_odom;
    std_msgs__msg__String         msg_event;
    diagnostic_msgs__msg__DiagnosticArray msg_diag;

    /* Fixed storage for the two messages that carry text.
     *
     * micro-ROS will not allocate for you, and a publisher that needs the heap
     * on a 128 KB part is a publisher that eventually fails at the worst moment.
     * Everything below is sized once, here, and never grows. */
    char event_text[120];
    diagnostic_msgs__msg__DiagnosticStatus diag_status[1];
    diagnostic_msgs__msg__KeyValue         diag_values[8];
    char diag_keys[8][20];
    char diag_vals[8][24];
    char diag_message[48];
    geometry_msgs__msg__Twist     msg_cmd;
    std_msgs__msg__Bool           msg_estop;
    std_srvs__srv__Trigger_Request  req_reset;
    std_srvs__srv__Trigger_Response res_reset;
};

//! The callbacks are C function pointers with no user-data slot in rclc's
//! simplest form, so the active Link is reachable through a file-scope pointer.
//! One micro-ROS link per firmware — there is one UART and one agent.
//!
//! Named cb_* and not on_*: an unqualified `&on_estop` written inside this
//! namespace resolves to Link::on_estop, the MEMBER, and the compiler then
//! reports a pointer-to-member conversion failure that says nothing about the
//! name collision that caused it.
Link* g_link = nullptr;
Impl  g_impl;

}  // namespace

const char* state_name(State s)
{
    switch (s) {
        case State::kWaitingAgent: return "waiting-agent";
        case State::kAvailable:    return "available";
        case State::kConnected:    return "connected";
        case State::kDisconnected: return "disconnected";
        default:                   return "unknown";
    }
}

// ── Callbacks ───────────────────────────────────────────────────────────────

namespace {

void cb_cmd_vel(const void* msgin)
{
    const auto* m = static_cast<const geometry_msgs__msg__Twist*>(msgin);
    if (g_link == nullptr) return;
    // Written through the Link so the timestamp is taken HERE, at arrival —
    // not when the main loop next looks. The difference is the age the command
    // timeout measures, and taking it late makes every command look fresher
    // than it is.
    g_link->on_command(m->linear.x, m->angular.z, millis());
}

void cb_estop(const void* msgin)
{
    const auto* m = static_cast<const std_msgs__msg__Bool*>(msgin);
    if (g_link == nullptr) return;
    g_link->on_estop(m->data, millis());
}

void cb_reset(const void* req, void* res)
{
    (void)req;
    auto* r = static_cast<std_srvs__srv__Trigger_Response*>(res);
    if (g_link != nullptr) g_link->on_reset_request();
    r->success = true;
    set_static(r->message, "odometry reset");
}

}  // namespace

// ── Link ────────────────────────────────────────────────────────────────────

Link::Link(void* serial, const char* node_name, const char* namespace_)
    : serial_(serial), node_name_(node_name), namespace_(namespace_)
{
    impl_ = &g_impl;
    g_link = this;
}

void Link::begin(uint32_t baud)
{
    auto* port = static_cast<HardwareSerial*>(serial_);
    port->begin(baud);
    set_microros_serial_transports(*port);
    state_ = State::kWaitingAgent;
}

void Link::on_command(double linear_x, double angular_z, uint32_t now_ms)
{
    cmd_.linear_x = linear_x;
    cmd_.angular_z = angular_z;
    cmd_.stamp_ms = now_ms;
    ++stats_.cmd_received;
}

void Link::on_estop(bool asserted, uint32_t now_ms)
{
    cmd_.estop = asserted;
    cmd_.estop_stamp_ms = now_ms;
    ++stats_.estop_received;
}

void Link::on_reset_request()
{
    reset_requested_ = true;
}

bool Link::take_reset_request()
{
    const bool r = reset_requested_;
    reset_requested_ = false;
    return r;
}

bool Link::agent_reachable(uint32_t timeout_ms, uint8_t attempts)
{
    return rmw_uros_ping_agent(timeout_ms, attempts) == RMW_RET_OK;
}

bool Link::create_entities()
{
    Impl& I = g_impl;
    I.allocator = rcl_get_default_allocator();

    if (rclc_support_init(&I.support, 0, nullptr, &I.allocator) != RCL_RET_OK) {
        return false;
    }
    if (rclc_node_init_default(&I.node, node_name_, namespace_, &I.support)
            != RCL_RET_OK) {
        return false;
    }

    // BEST EFFORT for the sensor streams. Sensor data is a sampled signal: if a
    // sample cannot get through, the right thing is to drop it and send the next
    // one, not to retransmit a stale reading over a serial link with metres of
    // wire and no bandwidth to spare.
    if (rclc_publisher_init_best_effort(
            &I.pub_imu, &I.node,
            ROSIDL_GET_MSG_TYPE_SUPPORT(sensor_msgs, msg, Imu),
            "imu/data") != RCL_RET_OK) return false;

    if (rclc_publisher_init_best_effort(
            &I.pub_fix, &I.node,
            ROSIDL_GET_MSG_TYPE_SUPPORT(sensor_msgs, msg, NavSatFix),
            "gnss/fix") != RCL_RET_OK) return false;

    if (rclc_publisher_init_best_effort(
            &I.pub_odom, &I.node,
            ROSIDL_GET_MSG_TYPE_SUPPORT(nav_msgs, msg, Odometry),
            "odom/fused") != RCL_RET_OK) return false;

    // RELIABLE for commands and the e-stop. A dropped velocity command is a
    // vehicle that keeps its last one; a dropped e-stop is worse. These are
    // events, not samples, and the difference decides the QoS.
    if (rclc_subscription_init_default(
            &I.sub_cmd, &I.node,
            ROSIDL_GET_MSG_TYPE_SUPPORT(geometry_msgs, msg, Twist),
            // ABSOLUTE. Everything else here is relative and lands under the
            // node's /ugv namespace, but the velocity command is the one topic
            // the rest of the stack expects at the ROOT — Nav2, teleop and every
            // ROS tutorial publish /cmd_vel. The ASCII bridge remaps to the same
            // place, so a consumer cannot tell which link is driving the vehicle.
            "/cmd_vel") != RCL_RET_OK) return false;

    if (rclc_subscription_init_default(
            &I.sub_estop, &I.node,
            ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Bool),
            "estop") != RCL_RET_OK) return false;

    // Events and diagnostics are RELIABLE. They are not samples: a dropped boot
    // banner or a dropped fault line is information that never comes again, and
    // both are rare enough that reliability costs nothing.
    if (rclc_publisher_init_default(
            &I.pub_event, &I.node,
            ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, String),
            "events") != RCL_RET_OK) return false;

    if (rclc_publisher_init_default(
            &I.pub_diag, &I.node,
            ROSIDL_GET_MSG_TYPE_SUPPORT(diagnostic_msgs, msg, DiagnosticArray),
            // ABSOLUTE: /diagnostics is where every ROS 2 tool looks. Under the
            // node's namespace it would be /ugv/diagnostics and rqt would not
            // find it.
            "/diagnostics") != RCL_RET_OK) return false;

    if (rclc_service_init_default(
            &I.srv_reset, &I.node,
            ROSIDL_GET_SRV_TYPE_SUPPORT(std_srvs, srv, Trigger),
            "reset_odometry") != RCL_RET_OK) return false;

    // Three handles: two subscriptions and a service. The executor's size is
    // fixed at init and adding a fourth without raising this fails at ADD time,
    // not at build time.
    if (rclc_executor_init(&I.executor, &I.support.context, 3, &I.allocator)
            != RCL_RET_OK) return false;

    rclc_executor_add_subscription(&I.executor, &I.sub_cmd, &I.msg_cmd,
                                   &cb_cmd_vel, ON_NEW_DATA);
    rclc_executor_add_subscription(&I.executor, &I.sub_estop, &I.msg_estop,
                                   &cb_estop, ON_NEW_DATA);
    rclc_executor_add_service(&I.executor, &I.srv_reset, &I.req_reset,
                              &I.res_reset, &cb_reset);

    // Frame ids, once. REP-105 names: the IMU and the fix are measured in the
    // body frame, the odometry is expressed in `odom`.
    set_static(I.msg_imu.header.frame_id, "base_link");
    set_static(I.msg_fix.header.frame_id, "base_link");
    set_static(I.msg_odom.header.frame_id, "odom");
    set_static(I.msg_odom.child_frame_id, "base_link");

    // Point the text messages at their fixed buffers, once.
    I.msg_event.data.data = I.event_text;
    I.msg_event.data.size = 0;
    I.msg_event.data.capacity = sizeof(I.event_text);

    I.msg_diag.status.data = I.diag_status;
    I.msg_diag.status.size = 1;
    I.msg_diag.status.capacity = 1;
    I.diag_status[0].values.data = I.diag_values;
    I.diag_status[0].values.size = 0;
    I.diag_status[0].values.capacity = 8;
    for (int i = 0; i < 8; ++i) {
        I.diag_values[i].key.data = I.diag_keys[i];
        I.diag_values[i].key.capacity = sizeof(I.diag_keys[i]);
        I.diag_values[i].key.size = 0;
        I.diag_values[i].value.data = I.diag_vals[i];
        I.diag_values[i].value.capacity = sizeof(I.diag_vals[i]);
        I.diag_values[i].value.size = 0;
    }
    set_static(I.msg_diag.header.frame_id, "base_link");
    I.diag_status[0].name.data = const_cast<char*>("ugv_mcu");
    I.diag_status[0].name.size = 7;
    I.diag_status[0].name.capacity = 8;
    I.diag_status[0].hardware_id.data = const_cast<char*>("nucleo-g474re");
    I.diag_status[0].hardware_id.size = 13;
    I.diag_status[0].hardware_id.capacity = 14;
    I.diag_status[0].message.data = I.diag_message;
    I.diag_status[0].message.size = 0;
    I.diag_status[0].message.capacity = sizeof(I.diag_message);

    return true;
}

void Link::destroy_entities()
{
    Impl& I = g_impl;

    // Stop the agent retrying during teardown. Without this each destroy blocks
    // for the full session timeout against an agent that is already gone, and a
    // reconnect that should take a second takes half a minute.
    //
    // Through the public accessor: rcl_context_impl_t is an OPAQUE type, and
    // reaching into `context.impl->rmw_context` does not compile against a
    // release build of rcl where the struct is only forward-declared.
    rmw_context_t* ctx = rcl_context_get_rmw_context(&I.support.context);
    if (ctx != nullptr) {
        (void)rmw_uros_set_context_entity_destroy_session_timeout(ctx, 0);
    }

    rcl_publisher_fini(&I.pub_imu, &I.node);
    rcl_publisher_fini(&I.pub_fix, &I.node);
    rcl_publisher_fini(&I.pub_odom, &I.node);
    rcl_publisher_fini(&I.pub_event, &I.node);
    rcl_publisher_fini(&I.pub_diag, &I.node);
    rcl_subscription_fini(&I.sub_cmd, &I.node);
    rcl_subscription_fini(&I.sub_estop, &I.node);
    rcl_service_fini(&I.srv_reset, &I.node);
    rclc_executor_fini(&I.executor);
    rcl_node_fini(&I.node);
    rclc_support_fini(&I.support);
}

void Link::publish(const Sample& s)
{
    Impl& I = g_impl;

    // One clock for all three messages in a cycle, so anything correlating them
    // sees a consistent instant rather than three that differ by the time the
    // serialiser took.
    const int64_t ns = rmw_uros_epoch_nanos();
    const int32_t sec = static_cast<int32_t>(ns / 1000000000LL);
    const uint32_t nsec = static_cast<uint32_t>(ns % 1000000000LL);

    if (s.have_imu) {
        I.msg_imu.header.stamp.sec = sec;
        I.msg_imu.header.stamp.nanosec = nsec;
        I.msg_imu.linear_acceleration.x = s.ax;
        I.msg_imu.linear_acceleration.y = s.ay;
        I.msg_imu.linear_acceleration.z = s.az;
        I.msg_imu.angular_velocity.x = s.gx;
        I.msg_imu.angular_velocity.y = s.gy;
        I.msg_imu.angular_velocity.z = s.gz;
        I.msg_imu.orientation.w = s.qw;
        I.msg_imu.orientation.x = s.qx;
        I.msg_imu.orientation.y = s.qy;
        I.msg_imu.orientation.z = s.qz;
        if (rcl_publish(&I.pub_imu, &I.msg_imu, nullptr) == RCL_RET_OK) {
            ++stats_.published;
        } else {
            ++stats_.publish_failed;
        }
    }

    if (s.have_fix) {
        I.msg_fix.header.stamp.sec = sec;
        I.msg_fix.header.stamp.nanosec = nsec;
        I.msg_fix.latitude = s.lat;
        I.msg_fix.longitude = s.lon;
        I.msg_fix.altitude = s.alt;
        // STATUS_NO_FIX for quality 0. A NavSatFix carrying a position with
        // status NO_FIX is honest; one carrying zeros with status FIX is not,
        // and every consumer believes the status field.
        I.msg_fix.status.status = (s.fix_quality == 0)
            ? sensor_msgs__msg__NavSatStatus__STATUS_NO_FIX
            : sensor_msgs__msg__NavSatStatus__STATUS_FIX;
        I.msg_fix.status.service = sensor_msgs__msg__NavSatStatus__SERVICE_GPS;
        // Diagonal covariance from the receiver's own accuracy. Vertical is
        // roughly twice horizontal for GNSS; saying so beats leaving it zero,
        // which means UNKNOWN and makes a filter trust it completely.
        const double var = s.fix_accuracy_m * s.fix_accuracy_m;
        for (int i = 0; i < 9; ++i) I.msg_fix.position_covariance[i] = 0.0;
        I.msg_fix.position_covariance[0] = var;
        I.msg_fix.position_covariance[4] = var;
        I.msg_fix.position_covariance[8] = var * 4.0;
        I.msg_fix.position_covariance_type =
            sensor_msgs__msg__NavSatFix__COVARIANCE_TYPE_DIAGONAL_KNOWN;
        if (rcl_publish(&I.pub_fix, &I.msg_fix, nullptr) == RCL_RET_OK) {
            ++stats_.published;
        } else {
            ++stats_.publish_failed;
        }
    }

    if (s.have_odom) {
        I.msg_odom.header.stamp.sec = sec;
        I.msg_odom.header.stamp.nanosec = nsec;
        I.msg_odom.twist.twist.linear.x = s.speed_mps;
        const double half = s.heading_rad * 0.5;
        I.msg_odom.pose.pose.orientation.w = cos(half);
        I.msg_odom.pose.pose.orientation.z = sin(half);
        I.msg_odom.pose.pose.orientation.x = 0.0;
        I.msg_odom.pose.pose.orientation.y = 0.0;
        // The filter's own sigma, published as covariance. This is the number
        // that lets a consumer weight the estimate instead of trusting it, and
        // it is the whole reason the fused solution is worth more than the fix.
        const double var = s.sigma_m * s.sigma_m;
        for (int i = 0; i < 36; ++i) I.msg_odom.pose.covariance[i] = 0.0;
        I.msg_odom.pose.covariance[0] = var;
        I.msg_odom.pose.covariance[7] = var;
        if (rcl_publish(&I.pub_odom, &I.msg_odom, nullptr) == RCL_RET_OK) {
            ++stats_.published;
        } else {
            ++stats_.publish_failed;
        }
    }
}

void Link::event(const char* text)
{
    // Dropped when there is no agent. An event nobody can receive is not worth
    // blocking the loop for, and the ones that matter repeat.
    if (state_ != State::kConnected) return;

    Impl& I = g_impl;
    const size_t n = strnlen(text, sizeof(I.event_text) - 1);
    memcpy(I.event_text, text, n);
    I.event_text[n] = '\0';
    I.msg_event.data.size = n;
    if (rcl_publish(&I.pub_event, &I.msg_event, nullptr) != RCL_RET_OK) {
        ++stats_.publish_failed;
    }
}

namespace {

//! Copy into a rosidl string with a FIXED capacity, truncating rather than
//! overflowing. A key or value longer than its buffer is a diagnostic that
//! corrupts the heap, which is a worse bug than a truncated label.
void set_bounded(rosidl_runtime_c__String& s, const char* text)
{
    const size_t cap = s.capacity > 0 ? s.capacity - 1 : 0;
    const size_t n = strnlen(text, cap);
    memcpy(s.data, text, n);
    s.data[n] = '\0';
    s.size = n;
}

void add_kv(Impl& I, const char* key, const char* value)
{
    if (I.diag_status[0].values.size >= 8) return;
    const size_t i = I.diag_status[0].values.size;
    set_bounded(I.diag_values[i].key, key);
    set_bounded(I.diag_values[i].value, value);
    I.diag_status[0].values.size = i + 1;
}

}  // namespace

void Link::status(const Status& st, uint32_t now_ms)
{
    if (state_ != State::kConnected) return;
    if (static_cast<int32_t>(now_ms - next_status_ms_) < 0) return;
    next_status_ms_ = now_ms + 1000;

    Impl& I = g_impl;
    const int64_t ns = rmw_uros_epoch_nanos();
    I.msg_diag.header.stamp.sec = static_cast<int32_t>(ns / 1000000000LL);
    I.msg_diag.header.stamp.nanosec = static_cast<uint32_t>(ns % 1000000000LL);

    // ERROR when the e-stop is latched or the filter has no inertial half; WARN
    // while it is still waiting for a fix. A consumer that only reads `level`
    // gets the right answer without parsing any of the strings.
    if (st.estop) {
        I.diag_status[0].level = diagnostic_msgs__msg__DiagnosticStatus__ERROR;
        set_bounded(I.diag_status[0].message, "E-STOP LATCHED");
    } else if (strcmp(st.filter, "running") == 0) {
        I.diag_status[0].level = diagnostic_msgs__msg__DiagnosticStatus__OK;
        set_bounded(I.diag_status[0].message, "running");
    } else {
        I.diag_status[0].level = diagnostic_msgs__msg__DiagnosticStatus__WARN;
        set_bounded(I.diag_status[0].message, st.filter);
    }

    char buf[24];
    I.diag_status[0].values.size = 0;
    snprintf(buf, sizeof(buf), "%.1f", st.imu_hz);       add_kv(I, "imu_hz", buf);
    snprintf(buf, sizeof(buf), "%lu",
             static_cast<unsigned long>(st.imu_bad));    add_kv(I, "imu_bad", buf);
    snprintf(buf, sizeof(buf), "%.1f", st.gnss_hz);      add_kv(I, "gnss_hz", buf);
    snprintf(buf, sizeof(buf), "%u", st.gnss_quality);   add_kv(I, "gnss_quality", buf);
    add_kv(I, "filter", st.filter);
    add_kv(I, "estop_src", st.estop_src);
    snprintf(buf, sizeof(buf), "%lu",
             static_cast<unsigned long>(st.loop_max_ms)); add_kv(I, "loop_max_ms", buf);
    add_kv(I, "firmware", st.firmware);

    if (rcl_publish(&I.pub_diag, &I.msg_diag, nullptr) != RCL_RET_OK) {
        ++stats_.publish_failed;
    }
}

State Link::spin(const Sample& s, uint32_t now_ms)
{
    switch (state_) {
    case State::kWaitingAgent:
        if (static_cast<int32_t>(now_ms - next_ping_ms_) >= 0) {
            next_ping_ms_ = now_ms + kWaitPingPeriodMs;
            // One attempt, short timeout. This runs in the main loop next to the
            // e-stop; a long blocking ping here would delay a stop command by as
            // long as the timeout.
            if (agent_reachable(100, 1)) state_ = State::kAvailable;
        }
        break;

    case State::kAvailable:
        if (create_entities()) {
            state_ = State::kConnected;
            next_publish_ms_ = now_ms;
            next_ping_ms_ = now_ms + kPingPeriodMs;
        } else {
            // Partial creation leaves slots taken in a fixed-size pool. Tear
            // down what did get made before trying again, or the third attempt
            // fails for lack of room rather than for lack of an agent.
            ++stats_.entity_create_failed;
            destroy_entities();
            state_ = State::kWaitingAgent;
        }
        break;

    case State::kConnected:
        if (static_cast<int32_t>(now_ms - next_ping_ms_) >= 0) {
            next_ping_ms_ = now_ms + kPingPeriodMs;
            if (!agent_reachable(200, 2)) {
                state_ = State::kDisconnected;
                break;
            }
        }
        if (static_cast<int32_t>(now_ms - next_publish_ms_) >= 0) {
            next_publish_ms_ = now_ms + kPublishPeriodMs;
            publish(s);
        }
        // Non-blocking: service whatever has arrived and return immediately.
        rclc_executor_spin_some(&g_impl.executor, 0);
        break;

    case State::kDisconnected:
        destroy_entities();
        ++stats_.reconnects;
        state_ = State::kWaitingAgent;
        next_ping_ms_ = now_ms + kWaitPingPeriodMs;
        break;
    }
    return state_;
}

}  // namespace uros
}  // namespace ugv

#endif  // UGV_ENABLE_UROS
