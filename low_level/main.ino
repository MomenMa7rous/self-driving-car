#include <micro_ros_arduino.h>

#include <stdio.h>
#include <string.h>
#include <math.h>
#include <rcl/rcl.h>
#include <rcl/error_handling.h>
#include <rclc/rclc.h>
#include <rclc/executor.h>
#include <rmw_microros/rmw_microros.h>

#include <sensor_msgs/msg/range.h>

#include "Ultrasonic_HC_SR04.h"

// ================= CONFIG =================
#define USE_WIFI 0   // 0 = USB serial transport, 1 = WiFi (UDP)

#if USE_WIFI
  #define WIFI_SSID   "YOUR_SSID"
  #define WIFI_PASS   "YOUR_PASSWORD"
  #define AGENT_IP    "192.168.1.50"
  #define AGENT_PORT  8888
#endif

#define HAS_VARIANCE      1      // 1 for Jazzy and newer, 0 for Humble (no variance field)
#define RADIATION_TYPE    1      // matches your screenshot (1 = INFRARED). HC-SR04 is really 0 = ULTRASOUND
#define FIELD_OF_VIEW     0.26f  // rad
#define MIN_RANGE_M       0.02f
#define MAX_RANGE_M       4.0f
#define PUBLISH_PERIOD_MS 100    // 10 Hz
#define ECHO_TIMEOUT_US   26000UL

// ================= SENSOR WRAPPER =================
struct Ultrasonic {
  HC_SR04 sensor;
  const char *topic;
  char *frame_id;
  rcl_publisher_t pub;
  sensor_msgs__msg__Range msg;

  Ultrasonic(uint8_t trig, uint8_t echo, const char *t, char *frame)
    : sensor(trig, echo, ECHO_TIMEOUT_US), topic(t), frame_id(frame) {
    pub = rcl_get_zero_initialized_publisher();
    memset(&msg, 0, sizeof(msg));
  }
};

char FRAME_FRONT[] = "us_front_link";
char FRAME_LEFT[]  = "us_left_link";
char FRAME_RIGHT[] = "us_right_link";

//                 TRIG ECHO  topic       frame_id
Ultrasonic sensors[3] = {
  Ultrasonic(18, 34, "us/front", FRAME_FRONT),
  Ultrasonic(19, 35, "us/left",  FRAME_LEFT),
  Ultrasonic(23, 32, "us/right", FRAME_RIGHT),
};
const int NUM_SENSORS = 3;

// ================= micro-ROS objects =================
rclc_executor_t executor;
rclc_support_t support;
rcl_allocator_t allocator;
rcl_node_t node;
rcl_timer_t timer;

enum States { WAITING_AGENT, AGENT_AVAILABLE, AGENT_CONNECTED, AGENT_DISCONNECTED };
States state = WAITING_AGENT;

#define RCCHECK(fn) { rcl_ret_t rc = (fn); if (rc != RCL_RET_OK) { return false; } }

#define EXECUTE_EVERY_N_MS(MS, X) do { \
  static int64_t last = -1; \
  if (last == -1) { last = millis(); } \
  if ((int64_t)millis() - last > (MS)) { X; last = millis(); } \
} while (0)

// ================= Measurement =================
// Converts the library's cm reading to a REP-117 compliant range in meters
float readRangeM(Ultrasonic &s) {
  float cm = s.sensor.readDistanceCm();

  if (cm < 0.0f) return INFINITY;          // library returns -1 on timeout: nothing detected

  float m = cm / 100.0f;
  if (m < MIN_RANGE_M) return -INFINITY;   // too close
  if (m > MAX_RANGE_M) return INFINITY;    // too far
  return m;
}

void timer_callback(rcl_timer_t *t, int64_t last_call_time) {
  (void)last_call_time;
  if (t == NULL) return;

  int64_t now_ns = rmw_uros_epoch_nanos();   // synced with the agent's clock

  for (int i = 0; i < NUM_SENSORS; i++) {
    sensors[i].msg.range = readRangeM(sensors[i]);
    sensors[i].msg.header.stamp.sec = (int32_t)(now_ns / 1000000000LL);
    sensors[i].msg.header.stamp.nanosec = (uint32_t)(now_ns % 1000000000LL);
    rcl_publish(&sensors[i].pub, &sensors[i].msg, NULL);
    delay(10);   // small gap between sensors to avoid acoustic crosstalk
  }
}

// ================= Entities lifecycle =================
bool create_entities() {
  allocator = rcl_get_default_allocator();

  RCCHECK(rclc_support_init(&support, 0, NULL, &allocator));
  RCCHECK(rclc_node_init_default(&node, "esp32_ultrasonic", "", &support));

  for (int i = 0; i < NUM_SENSORS; i++) {
    RCCHECK(rclc_publisher_init_default(
      &sensors[i].pub, &node,
      ROSIDL_GET_MSG_TYPE_SUPPORT(sensor_msgs, msg, Range),
      sensors[i].topic));
  }

  RCCHECK(rclc_timer_init_default(&timer, &support,
                                  RCL_MS_TO_NS(PUBLISH_PERIOD_MS), timer_callback));
  RCCHECK(rclc_executor_init(&executor, &support.context, 1, &allocator));
  RCCHECK(rclc_executor_add_timer(&executor, &timer));

  rmw_uros_sync_session(1000);   // time sync for header stamps
  return true;
}

void destroy_entities() {
  rmw_context_t *rmw_context = rcl_context_get_rmw_context(&support.context);
  (void)rmw_uros_set_context_entity_destroy_session_timeout(rmw_context, 0);

  for (int i = 0; i < NUM_SENSORS; i++) {
    rcl_publisher_fini(&sensors[i].pub, &node);
  }
  rcl_timer_fini(&timer);
  rclc_executor_fini(&executor);
  rcl_node_fini(&node);
  rclc_support_fini(&support);
}

// ================= Arduino =================
void setup() {
#if USE_WIFI
  set_microros_wifi_transports((char *)WIFI_SSID, (char *)WIFI_PASS,
                               (char *)AGENT_IP, AGENT_PORT);
#else
  set_microros_transports();   // do NOT use Serial.print in this mode
#endif

  for (int i = 0; i < NUM_SENSORS; i++) {
    sensors[i].sensor.begin();   // your library's pin setup

    sensor_msgs__msg__Range &m = sensors[i].msg;
    m.header.frame_id.data = sensors[i].frame_id;
    m.header.frame_id.size = strlen(sensors[i].frame_id);
    m.header.frame_id.capacity = strlen(sensors[i].frame_id) + 1;
    m.radiation_type = RADIATION_TYPE;
    m.field_of_view = FIELD_OF_VIEW;
    m.min_range = MIN_RANGE_M;
    m.max_range = MAX_RANGE_M;
#if HAS_VARIANCE
    m.variance = 0.0f;
#endif
  }

  delay(2000);
  state = WAITING_AGENT;
}

void loop() {
  switch (state) {
    case WAITING_AGENT:
      EXECUTE_EVERY_N_MS(500,
        state = (RMW_RET_OK == rmw_uros_ping_agent(100, 1)) ? AGENT_AVAILABLE : WAITING_AGENT);
      break;

    case AGENT_AVAILABLE:
      if (create_entities()) {
        state = AGENT_CONNECTED;
      } else {
        destroy_entities();
        state = WAITING_AGENT;
      }
      break;

    case AGENT_CONNECTED:
      EXECUTE_EVERY_N_MS(1000,
        state = (RMW_RET_OK == rmw_uros_ping_agent(100, 1)) ? AGENT_CONNECTED : AGENT_DISCONNECTED);
      if (state == AGENT_CONNECTED) {
        rclc_executor_spin_some(&executor, RCL_MS_TO_NS(10));
      }
      break;

    case AGENT_DISCONNECTED:
      destroy_entities();
      state = WAITING_AGENT;
      break;
  }
}