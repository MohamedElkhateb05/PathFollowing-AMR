/**
 * MCT443s Autonomous Mobile Robot — micro-ROS ESP32 Low-Level Firmware (Arduino IDE)
 *
 * Talks DIRECTLY to ROS 2 Jazzy on Raspberry Pi via micro-ros-agent (USB serial 115200):
 *   Publishes (BEST_EFFORT, matching PathFollowing-AMR qos_profile_sensor_data):
 *     - /joint_states     (sensor_msgs/msg/JointState : left_wheel_joint, right_wheel_joint)
 *     - /imu/data         (sensor_msgs/msg/Imu        : Kalman-filtered yaw & gyro z, accel)
 *     - /ultrasonic/left  (sensor_msgs/msg/Range      : Kalman-filtered HC-SR04 left)
 *     - /ultrasonic/right (sensor_msgs/msg/Range      : Kalman-filtered HC-SR04 right)
 *   Subscribes (RELIABLE, matching base_driver):
 *     - /wheel_cmd/left   (std_msgs/msg/Float64       : target wheel speed [rad/s])
 *     - /wheel_cmd/right  (std_msgs/msg/Float64       : target wheel speed [rad/s])
 *
 * Low-level real-time loops on ESP32:
 *   - 100 Hz 4x quadrature encoders + 2-state [theta, omega] WheelKalmanFilter (L & R)
 *   - 100 Hz MPU6050/MPU9250 I2C IMU + 2-state [psi, gyro_bias] HeadingKalmanFilter
 *   - 100 Hz closed-loop PID + Feedforward DC motor velocity control
 *   - Alternating non-blocking interrupt-driven dual HC-SR04 + 1D RangeKalmanFilter
 *   - Automatic micro-ROS agent ping/reconnect + clock sync (rmw_uros_sync_session)
 *   - 300 ms hardware watchdog stops motors if Pi or micro-ros-agent disconnects
 *
 * Arduino IDE Setup:
 *   1. Board Manager: install "esp32" by Espressif Systems (v2.0.17 recommended for micro_ros_arduino).
 *   2. Library Manager -> Add .ZIP Library: micro_ros_arduino (Jazzy release from github.com/micro-ROS/micro_ros_arduino).
 *   3. Select Board: "ESP32 Dev Module", edit config.h for your pins/wheel specs, and Upload!
 *   4. On Raspberry Pi: run micro-ros-agent serial --dev /dev/ttyUSB0 -b 115200
 */
#include <Arduino.h>
#include <math.h>
#include <string.h>

#include <micro_ros_arduino.h>
#include <rcl/rcl.h>
#include <rcl/error_handling.h>
#include <rclc/rclc.h>
#include <rclc/executor.h>
#include <rmw_microros/rmw_microros.h>
#include <rosidl_runtime_c/string_functions.h>

#include <builtin_interfaces/msg/time.h>
#include <std_msgs/msg/float64.h>
#include <sensor_msgs/msg/joint_state.h>
#include <sensor_msgs/msg/imu.h>
#include <sensor_msgs/msg/range.h>

#include "config.h"
#include "kalman_filters.h"
#include "imu_mpu6050.h"
#include "motor_pid.h"
#include "ultrasonic_hcsr04.h"

// ==================== Low-Level Hardware Objects =====================
static MotorChannel g_motor_left(PIN_L_PWM, PIN_L_IN1, PIN_L_IN2, 0, 1, LEFT_MOTOR_SIGN);
static MotorChannel g_motor_right(PIN_R_PWM, PIN_R_IN1, PIN_R_IN2, 2, 3, RIGHT_MOTOR_SIGN);
static WheelKalmanFilter g_kf_left;
static WheelKalmanFilter g_kf_right;
static HeadingKalmanFilter g_kf_heading;
static ImuMpu6050 g_imu;
static DualUltrasonic g_ultrasonic;

static float g_target_wl = 0.0f;
static float g_target_wr = 0.0f;
static uint32_t g_last_cmd_l_ms = 0;
static uint32_t g_last_cmd_r_ms = 0;
static bool g_cmd_fresh = false;

static float g_prev_enc_l = 0.0f;
static float g_prev_enc_r = 0.0f;
static float g_enc_yaw = 0.0f;

static uint32_t g_last_ctrl_us = 0;
static uint32_t g_next_pub_ms = 0;
static uint8_t  g_pub_slot = 0;
static uint32_t g_last_led_ms = 0;
static int64_t  g_epoch_base_ns = 0;
static uint32_t g_epoch_base_us = 0;
static bool     g_epoch_synced = false;

// ==================== micro-ROS Entities & Static Buffers ============
enum AgentState {
  WAITING_AGENT,
  AGENT_AVAILABLE,
  AGENT_CONNECTED,
  AGENT_DISCONNECTED
};
static AgentState g_agent_state = WAITING_AGENT;

static rcl_allocator_t g_allocator;
static rclc_support_t g_support;
static rcl_node_t g_node;
static rclc_executor_t g_executor;

static rcl_publisher_t g_pub_joints;
static rcl_publisher_t g_pub_imu;
static rcl_publisher_t g_pub_us_l;
static rcl_publisher_t g_pub_us_r;
static rcl_subscription_t g_sub_cmd_l;
static rcl_subscription_t g_sub_cmd_r;

static std_msgs__msg__Float64 g_msg_cmd_l;
static std_msgs__msg__Float64 g_msg_cmd_r;
static sensor_msgs__msg__JointState g_msg_joints;
static sensor_msgs__msg__Imu g_msg_imu;
static sensor_msgs__msg__Range g_msg_us_l;
static sensor_msgs__msg__Range g_msg_us_r;

// Static storage for JointState arrays (no dynamic malloc inside loop!)
static rosidl_runtime_c__String g_joint_names[2];
static char g_name_left_buf[]  = "left_wheel_joint";
static char g_name_right_buf[] = "right_wheel_joint";
static double g_joint_pos[2]   = {0.0, 0.0};
static double g_joint_vel[2]   = {0.0, 0.0};
static char g_frame_joints[]   = "base_link";
static char g_frame_imu[]      = "imu_link";
static char g_frame_us_l[]     = "ultrasonic_left_link";
static char g_frame_us_r[]     = "ultrasonic_right_link";

#define RCCHECK_BOOL(fn) { rcl_ret_t rc = (fn); if (rc != RCL_RET_OK) return false; }

// ---- Fill ROS 2 header timestamp synced with Raspberry Pi / laptop clock ----
// NOTE: On ESP32 micro_ros_arduino, rmw_uros_epoch_nanos() only increments in 1-second steps
// (frozen sub-second nanoseconds), which causes dt==0 in base_driver and stale checks in
// obstacle_detector. Anchor epoch time once after sync and advance smoothly with micros()!
static void syncEpochAnchor() {
  int64_t ns = rmw_uros_epoch_nanos();
  if (ns > 0) {
    g_epoch_base_ns = ns;
    g_epoch_base_us = micros();
    g_epoch_synced = true;
  }
}

static void fillStamp(builtin_interfaces__msg__Time &stamp) {
  if (g_epoch_synced) {
    uint32_t now_us = micros();
    uint32_t dt_us = (uint32_t)(now_us - g_epoch_base_us);
    g_epoch_base_ns += (int64_t)dt_us * 1000LL;
    g_epoch_base_us = now_us;
    stamp.sec = (int32_t)(g_epoch_base_ns / 1000000000LL);
    stamp.nanosec = (uint32_t)(g_epoch_base_ns % 1000000000LL);
  } else {
    uint32_t ms = millis();
    stamp.sec = (int32_t)(ms / 1000UL);
    stamp.nanosec = (uint32_t)((ms % 1000UL) * 1000000UL);
  }
}

// ---- micro-ROS Subscriber Callbacks ----
static void onWheelCmdLeft(const void *msgin) {
  const auto *msg = (const std_msgs__msg__Float64 *)msgin;
  g_target_wl = constrain((float)msg->data, -MAX_WHEEL_RAD_S, MAX_WHEEL_RAD_S);
  g_last_cmd_l_ms = millis();
}

static void onWheelCmdRight(const void *msgin) {
  const auto *msg = (const std_msgs__msg__Float64 *)msgin;
  g_target_wr = constrain((float)msg->data, -MAX_WHEEL_RAD_S, MAX_WHEEL_RAD_S);
  g_last_cmd_r_ms = millis();
}

// ---- Pre-populate static ROS message buffers ----
static void initStaticMessages() {
  memset(&g_msg_joints, 0, sizeof(g_msg_joints));
  g_msg_joints.header.frame_id.data = g_frame_joints;
  g_msg_joints.header.frame_id.size = strlen(g_frame_joints);
  g_msg_joints.header.frame_id.capacity = sizeof(g_frame_joints);
  g_joint_names[0].data = g_name_left_buf;
  g_joint_names[0].size = strlen(g_name_left_buf);
  g_joint_names[0].capacity = sizeof(g_name_left_buf);
  g_joint_names[1].data = g_name_right_buf;
  g_joint_names[1].size = strlen(g_name_right_buf);
  g_joint_names[1].capacity = sizeof(g_name_right_buf);

  g_msg_joints.name.data = g_joint_names;
  g_msg_joints.name.size = 2;
  g_msg_joints.name.capacity = 2;
  g_msg_joints.position.data = g_joint_pos;
  g_msg_joints.position.size = 2;
  g_msg_joints.position.capacity = 2;
  g_msg_joints.velocity.data = g_joint_vel;
  g_msg_joints.velocity.size = 2;
  g_msg_joints.velocity.capacity = 2;

  memset(&g_msg_imu, 0, sizeof(g_msg_imu));
  g_msg_imu.header.frame_id.data = g_frame_imu;
  g_msg_imu.header.frame_id.size = strlen(g_frame_imu);
  g_msg_imu.header.frame_id.capacity = sizeof(g_frame_imu);
  g_msg_imu.orientation_covariance[0] = -1.0;
  g_msg_imu.angular_velocity_covariance[8] = 4e-5;

  memset(&g_msg_us_l, 0, sizeof(g_msg_us_l));
  g_msg_us_l.header.frame_id.data = g_frame_us_l;
  g_msg_us_l.header.frame_id.size = strlen(g_frame_us_l);
  g_msg_us_l.header.frame_id.capacity = sizeof(g_frame_us_l);
  g_msg_us_l.radiation_type = sensor_msgs__msg__Range__ULTRASOUND;
  g_msg_us_l.field_of_view = 0.42f;
  g_msg_us_l.min_range = US_MIN_RANGE_M;
  g_msg_us_l.max_range = US_MAX_RANGE_M;

  memset(&g_msg_us_r, 0, sizeof(g_msg_us_r));
  g_msg_us_r.header.frame_id.data = g_frame_us_r;
  g_msg_us_r.header.frame_id.size = strlen(g_frame_us_r);
  g_msg_us_r.header.frame_id.capacity = sizeof(g_frame_us_r);
  g_msg_us_r.radiation_type = sensor_msgs__msg__Range__ULTRASOUND;
  g_msg_us_r.field_of_view = 0.42f;
  g_msg_us_r.min_range = US_MIN_RANGE_M;
  g_msg_us_r.max_range = US_MAX_RANGE_M;
}

static bool createEntities() {
  memset(&g_support, 0, sizeof(g_support));
  g_node = rcl_get_zero_initialized_node();
  g_pub_joints = rcl_get_zero_initialized_publisher();
  g_pub_imu = rcl_get_zero_initialized_publisher();
  g_pub_us_l = rcl_get_zero_initialized_publisher();
  g_pub_us_r = rcl_get_zero_initialized_publisher();
  g_sub_cmd_l = rcl_get_zero_initialized_subscription();
  g_sub_cmd_r = rcl_get_zero_initialized_subscription();
  g_executor = rclc_executor_get_zero_initialized_executor();

  g_allocator = rcl_get_default_allocator();
  RCCHECK_BOOL(rclc_support_init(&g_support, 0, NULL, &g_allocator));
  RCCHECK_BOOL(rclc_node_init_default(&g_node, "esp32_amr_controller", "", &g_support));

  // Sensor publishers use BEST_EFFORT to match qos_profile_sensor_data in PathFollowing-AMR
  RCCHECK_BOOL(rclc_publisher_init_best_effort(
      &g_pub_joints, &g_node, ROSIDL_GET_MSG_TYPE_SUPPORT(sensor_msgs, msg, JointState), "/joint_states"));
  RCCHECK_BOOL(rclc_publisher_init_best_effort(
      &g_pub_imu, &g_node, ROSIDL_GET_MSG_TYPE_SUPPORT(sensor_msgs, msg, Imu), "/imu/data"));
  RCCHECK_BOOL(rclc_publisher_init_best_effort(
      &g_pub_us_l, &g_node, ROSIDL_GET_MSG_TYPE_SUPPORT(sensor_msgs, msg, Range), "/ultrasonic/left"));
  RCCHECK_BOOL(rclc_publisher_init_best_effort(
      &g_pub_us_r, &g_node, ROSIDL_GET_MSG_TYPE_SUPPORT(sensor_msgs, msg, Range), "/ultrasonic/right"));

  // Command subscribers use RELIABLE to match base_driver /wheel_cmd/{left,right}
  RCCHECK_BOOL(rclc_subscription_init_default(
      &g_sub_cmd_l, &g_node, ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Float64), "/wheel_cmd/left"));
  RCCHECK_BOOL(rclc_subscription_init_default(
      &g_sub_cmd_r, &g_node, ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Float64), "/wheel_cmd/right"));

  RCCHECK_BOOL(rclc_executor_init(&g_executor, &g_support.context, 2, &g_allocator));
  RCCHECK_BOOL(rclc_executor_add_subscription(
      &g_executor, &g_sub_cmd_l, &g_msg_cmd_l, &onWheelCmdLeft, ON_NEW_DATA));
  RCCHECK_BOOL(rclc_executor_add_subscription(
      &g_executor, &g_sub_cmd_r, &g_msg_cmd_r, &onWheelCmdRight, ON_NEW_DATA));

  // Sync ESP32 clock to Raspberry Pi / laptop epoch time and anchor microsecond clock
  g_epoch_synced = false;
  rmw_uros_sync_session(1000);
  syncEpochAnchor();
  g_pub_slot = 0;
  g_next_pub_ms = millis();
  return true;
}

static void destroyEntities() {
  rmw_context_t *rmw_context = rcl_context_get_rmw_context(&g_support.context);
  if (rmw_context != NULL) {
    (void)rmw_uros_set_context_entity_destroy_session_timeout(rmw_context, 0);
  }

  (void)rcl_publisher_fini(&g_pub_joints, &g_node);
  (void)rcl_publisher_fini(&g_pub_imu, &g_node);
  (void)rcl_publisher_fini(&g_pub_us_l, &g_node);
  (void)rcl_publisher_fini(&g_pub_us_r, &g_node);
  (void)rcl_subscription_fini(&g_sub_cmd_l, &g_node);
  (void)rcl_subscription_fini(&g_sub_cmd_r, &g_node);
  (void)rclc_executor_fini(&g_executor);
  (void)rcl_node_fini(&g_node);
  (void)rclc_support_fini(&g_support);
}

static float wireRangeToRos(float val) {
  if (val <= -1.5f) return NAN;
  if (val < 0.0f) return INFINITY;
  return val;
}

// ==================== Real-Time 100 Hz Control & Kalman Step =========
static void runControlStep(float dt) {
  // 1. Quadrature encoders + 2-state [theta, omega] wheel Kalman filters
  float enc_l = 0.0f, enc_r = 0.0f;
  encodersReadRad(enc_l, enc_r);
  g_kf_left.update(enc_l, dt);
  g_kf_right.update(enc_r, dt);

  float dl = enc_l - g_prev_enc_l;
  float dr = enc_r - g_prev_enc_r;
  g_prev_enc_l = enc_l;
  g_prev_enc_r = enc_r;
  float dyaw_enc = (WHEEL_RADIUS_M * (dr - dl)) / WHEEL_TRACK_M;
  g_enc_yaw += dyaw_enc;

  // 2. Check command freshness watchdog (300 ms)
  uint32_t now_ms = millis();
  bool l_ok = (now_ms - g_last_cmd_l_ms) <= CMD_WATCHDOG_MS;
  bool r_ok = (now_ms - g_last_cmd_r_ms) <= CMD_WATCHDOG_MS;
  g_cmd_fresh = (g_agent_state == AGENT_CONNECTED) && l_ok && r_ok;

  // 3. IMU + 2-state [psi, gyro_bias] Heading Kalman filter
  // Standstill ZUPT requires: zero wheel ticks, zero wheel command (even in WAIT_READY),
  // AND gyro rate near current bias (<0.015 rad/s ~ 0.86 deg/s) so hand-rotation isn't absorbed as bias.
  bool cmd_zero = (!g_cmd_fresh) || (fabsf(g_target_wl) < 0.05f && fabsf(g_target_wr) < 0.05f);
  if (g_imu.read()) {
    bool still = (fabsf(dl) + fabsf(dr) < 1e-4f) && cmd_zero &&
                 (fabsf(g_imu.gz - g_kf_heading.bias) < 0.015f);
    if (still) {
      g_kf_heading.updateStandstill(g_imu.gz, dt);
    } else {
      g_kf_heading.predictFromGyro(g_imu.gz, dt);
      g_kf_heading.updateWithEncoderYaw(g_enc_yaw);
    }
  } else {
    g_kf_heading.psi = g_enc_yaw;
    g_kf_heading.rate_filtered = (dt > 1e-5f) ? (dyaw_enc / dt) : 0.0f;
  }

  // 4. Closed-loop PID + Feedforward DC motor control
  if (g_cmd_fresh) {
    g_motor_left.updateSpeed(g_target_wl, g_kf_left.omega, dt);
    g_motor_right.updateSpeed(g_target_wr, g_kf_right.omega, dt);
  } else {
    g_target_wl = 0.0f;
    g_target_wr = 0.0f;
    g_motor_left.stop();
    g_motor_right.stop();
  }
}

// Staggered round-robin telemetry scheduler for 115200 baud (~11.5 KB/s max).
// Publishing Imu (340 B) + JointState (120 B) + 2x Range (60 B) at 50 Hz requires ~25 KB/s (>220% overload!).
// Staggering 1 packet per slot across an 80 ms cycle (12.5 Hz each) uses ~7.2 KB/s (63% load) with zero bursts:
//   Slot 0 -> /joint_states     (~120 B, wait 20 ms)
//   Slot 1 -> /imu/data         (~340 B, wait 40 ms)
//   Slot 2 -> /ultrasonic/left  (~60 B,  wait 10 ms)
//   Slot 3 -> /ultrasonic/right (~60 B,  wait 10 ms)
// Total = 80 ms (12.5 Hz) -> well inside base_driver (200 ms) and behavior/obstacle (400 ms) timeouts,
// while the internal PID + Kalman loops still run at a full 100 Hz on the ESP32.
static void publishRosTelemetry() {
  uint32_t now_ms = millis();
  if ((int32_t)(now_ms - g_next_pub_ms) < 0) {
    return;
  }

  // If initial boot sync failed, retry at most once every 2 s until epoch anchor is locked
  static uint32_t last_resync_ms = 0;
  if (!g_epoch_synced && (uint32_t)(now_ms - last_resync_ms) >= 2000UL) {
    last_resync_ms = now_ms;
    rmw_uros_sync_session(100);
    syncEpochAnchor();
  }

  builtin_interfaces__msg__Time stamp;
  fillStamp(stamp);

  switch (g_pub_slot) {
    case 0:
      g_msg_joints.header.stamp = stamp;
      g_joint_pos[0] = (double)g_kf_left.theta;
      g_joint_pos[1] = (double)g_kf_right.theta;
      g_joint_vel[0] = (double)g_kf_left.omega;
      g_joint_vel[1] = (double)g_kf_right.omega;
      (void)rcl_publish(&g_pub_joints, &g_msg_joints, NULL);
      g_next_pub_ms = now_ms + 20UL;
      g_pub_slot = 1;
      break;

    case 1:
      if (g_imu.ok) {
        g_msg_imu.header.stamp = stamp;
        g_msg_imu.orientation.z = sin(0.5 * (double)g_kf_heading.psi);
        g_msg_imu.orientation.w = cos(0.5 * (double)g_kf_heading.psi);
        g_msg_imu.angular_velocity.z = (double)g_kf_heading.rate_filtered;
        g_msg_imu.linear_acceleration.x = (double)g_imu.ax;
        g_msg_imu.linear_acceleration.y = (double)g_imu.ay;
        g_msg_imu.linear_acceleration.z = (double)g_imu.az;
        (void)rcl_publish(&g_pub_imu, &g_msg_imu, NULL);
        g_next_pub_ms = now_ms + 40UL;
      } else {
        g_next_pub_ms = now_ms + 10UL;
      }
      g_pub_slot = 2;
      break;

    case 2:
      g_msg_us_l.header.stamp = stamp;
      g_msg_us_l.range = wireRangeToRos(g_ultrasonic.kf_left.value);
      (void)rcl_publish(&g_pub_us_l, &g_msg_us_l, NULL);
      g_next_pub_ms = now_ms + 10UL;
      g_pub_slot = 3;
      break;

    default:
      g_msg_us_r.header.stamp = stamp;
      g_msg_us_r.range = wireRangeToRos(g_ultrasonic.kf_right.value);
      (void)rcl_publish(&g_pub_us_r, &g_msg_us_r, NULL);
      g_next_pub_ms = now_ms + 10UL;
      g_pub_slot = 0;
      break;
  }
}

void setup() {
  pinMode(PIN_STATUS_LED, OUTPUT);
  digitalWrite(PIN_STATUS_LED, HIGH);

  g_motor_left.begin();
  g_motor_right.begin();
  encodersBegin();
  g_ultrasonic.begin();

  // Boot IMU standstill calibration (~1.5 s: keep robot stationary on power-up!)
  (void)g_imu.begin();
  g_kf_left.reset(0.0f);
  g_kf_right.reset(0.0f);
  g_kf_heading.reset(g_imu.boot_gz_bias);

  initStaticMessages();
  Serial.setTxBufferSize(1024);
  Serial.setRxBufferSize(1024);
  set_microros_transports();  // Uses USB Serial @ 115200 baud for XRCE-DDS

  g_last_ctrl_us = micros();
  g_next_pub_ms = millis();
  digitalWrite(PIN_STATUS_LED, LOW);
}

void loop() {
  // Always keep ultrasonic trigger/echo and 100 Hz Kalman + PID running!
  g_ultrasonic.tick();
  uint32_t now_us = micros();
  constexpr uint32_t CTRL_DT_US = 1000000UL / CONTROL_LOOP_HZ;
  if ((uint32_t)(now_us - g_last_ctrl_us) >= CTRL_DT_US) {
    float dt = (float)(now_us - g_last_ctrl_us) * 1e-6f;
    g_last_ctrl_us = now_us;
    runControlStep(dt);
  }

  // micro-ROS agent connection state machine
  static uint32_t last_ping_ms = 0;
  uint32_t now_ms = millis();

  switch (g_agent_state) {
    case WAITING_AGENT:
      if ((uint32_t)(now_ms - last_ping_ms) >= 500UL) {
        last_ping_ms = now_ms;
        if (rmw_uros_ping_agent(100, 1) == RMW_RET_OK) {
          g_agent_state = AGENT_AVAILABLE;
        }
      }
      break;

    case AGENT_AVAILABLE:
      if (createEntities()) {
        g_agent_state = AGENT_CONNECTED;
      } else {
        destroyEntities();
        g_agent_state = WAITING_AGENT;
      }
      break;

    case AGENT_CONNECTED: {
      // Only ping when idle (if wheel_cmd is fresh, the agent link is already proven alive!)
      if (!g_cmd_fresh && g_pub_slot == 0 && (int32_t)(now_ms - g_next_pub_ms) >= 0 &&
          (uint32_t)(now_ms - last_ping_ms) >= 15000UL) {
        last_ping_ms = now_ms;
        if (rmw_uros_ping_agent(150, 2) != RMW_RET_OK) {
          g_agent_state = AGENT_DISCONNECTED;
          break;
        }
      }
      // CRITICAL FIX for ESP32 micro_ros_arduino:
      // Any timeout > 0 in rclc_executor_spin_some() blocks until the next 1-second clock tick (~1.1 s!),
      // dropping telemetry from 12.5 Hz to 0.22 Hz and stalling the 100 Hz PID loop!
      // Instead, only spin with timeout=0 (non-blocking) when bytes are actually waiting on Serial.
      static uint32_t rx_first_ms = 0;
      int avail = Serial.available();
      if (avail > 0) {
        if (rx_first_ms == 0) {
          rx_first_ms = now_ms;
        }
        // Wait 4 ms (or >= 48 bytes) so an entire ~32-byte XRCE frame finishes arriving at 115200 baud
        if (avail >= 48 || (uint32_t)(now_ms - rx_first_ms) >= 4UL) {
          (void)rclc_executor_spin_some(&g_executor, 0);
          for (int k = 0; k < 3 && Serial.available() >= 48; ++k) {
            (void)rclc_executor_spin_some(&g_executor, 0);
          }
          rx_first_ms = (Serial.available() > 0) ? now_ms : 0;
        }
      } else {
        rx_first_ms = 0;
      }
      publishRosTelemetry();
      break;
    }

    case AGENT_DISCONNECTED:
      g_motor_left.stop();
      g_motor_right.stop();
      destroyEntities();
      g_agent_state = WAITING_AGENT;
      break;
  }

  // Status LED: solid-fast blink when motors driving, medium blink when ROS connected, slow when waiting
  static bool led_on = false;
  uint32_t blink_ms = (g_agent_state != AGENT_CONNECTED) ? 900UL : (g_cmd_fresh ? 120UL : 400UL);
  if ((uint32_t)(now_ms - g_last_led_ms) >= blink_ms) {
    g_last_led_ms = now_ms;
    led_on = !led_on;
    digitalWrite(PIN_STATUS_LED, led_on ? HIGH : LOW);
  }
}
