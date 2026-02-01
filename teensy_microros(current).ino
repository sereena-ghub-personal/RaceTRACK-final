#include <Arduino.h>
#include <Servo.h>
#include <micro_ros_arduino.h>

#include <stdio.h>
#include <rcl/rcl.h>
#include <rcl/error_handling.h>
#include <rclc/rclc.h>
#include <rclc/executor.h>
#include <geometry_msgs/msg/twist.h>
#include <rmw_microros/rmw_microros.h> // Added for ping functions

// --- Hardware Config ---
Servo leftMotor;
Servo rightMotor;
constexpr int PIN_LEFT  = 5;
constexpr int PIN_RIGHT = 6;
constexpr int NEUTRAL_US = 1500;
constexpr int MIN_US     = 1000;
constexpr int MAX_US     = 2000;
constexpr int SCALE_US   = 400;
constexpr int LEFT_SIGN  = -1;
constexpr int RIGHT_SIGN = +1;

// --- micro-ROS Entities ---
rcl_subscription_t subscriber;
geometry_msgs__msg__Twist msg;
rclc_executor_t executor;
rclc_support_t support;
rcl_allocator_t allocator;
rcl_node_t node;

enum states {
  WAITING_AGENT,
  AGENT_AVAILABLE,
  AGENT_CONNECTED,
  AGENT_DISCONNECTED
} state;

// --- Logic Helpers ---
static int clamp_us(int us) {
  if (us < MIN_US) return MIN_US;
  if (us > MAX_US) return MAX_US;
  return us;
}

void applyVW(float v, float w) {
  float l = v + w;
  float r = v - w;
  if (l < -1) l = -1; if (l > 1) l = 1;
  if (r < -1) r = -1; if (r > 1) r = 1;

  int l_us = NEUTRAL_US + LEFT_SIGN  * (int)(l * SCALE_US);
  int r_us = NEUTRAL_US + RIGHT_SIGN * (int)(r * SCALE_US);

  leftMotor.writeMicroseconds(clamp_us(l_us));
  rightMotor.writeMicroseconds(clamp_us(r_us));
}

void subscription_callback(const void * msin) {
  const geometry_msgs__msg__Twist * msg = (const geometry_msgs__msg__Twist *)msin;
  applyVW((float)msg->linear.x, (float)msg->angular.z);
}

// --- Reconnection Logic ---
bool create_entities() {
  allocator = rcl_get_default_allocator();
  
  if (rclc_support_init(&support, 0, NULL, &allocator) != RCL_RET_OK) return false;
  if (rclc_node_init_default(&node, "teensy_bot", "", &support) != RCL_RET_OK) return false;
  if (rclc_subscription_init_default(
    &subscriber, &node, 
    ROSIDL_GET_MSG_TYPE_SUPPORT(geometry_msgs, msg, Twist), "cmd_vel") != RCL_RET_OK) return false;

  if (rclc_executor_init(&executor, &support.context, 1, &allocator) != RCL_RET_OK) return false;
  if (rclc_executor_add_subscription(&executor, &subscriber, &msg, &subscription_callback, ON_NEW_DATA) != RCL_RET_OK) return false;
  
  return true;
}

void destroy_entities() {
  // Removed the problematic rmw_send_active_event line
  // Using (void) to ignore the return values and suppress warnings
  (void) rcl_subscription_fini(&subscriber, &node);
  (void) rclc_executor_fini(&executor);
  (void) rcl_node_fini(&node);
  (void) rclc_support_fini(&support);
}

void setup() {
  set_microros_transports();
  
  leftMotor.attach(PIN_LEFT);
  rightMotor.attach(PIN_RIGHT);
  applyVW(0, 0); 

  state = WAITING_AGENT;
}

void loop() {
  switch (state) {
    case WAITING_AGENT:
      if (rmw_uros_ping_agent(100, 1) == RCL_RET_OK) {
        state = AGENT_AVAILABLE;
      }
      break;

    case AGENT_AVAILABLE:
      if (create_entities()) {
        state = AGENT_CONNECTED;
      } else {
        state = WAITING_AGENT;
        destroy_entities();
      }
      break;

    case AGENT_CONNECTED:
      if (rmw_uros_ping_agent(100, 1) != RCL_RET_OK) {
        state = AGENT_DISCONNECTED;
      } else {
        rclc_executor_spin_some(&executor, RCL_MS_TO_NS(10));
      }
      break;

    case AGENT_DISCONNECTED:
      destroy_entities();
      applyVW(0, 0); 
      state = WAITING_AGENT;
      break;
  }

  if (state != AGENT_CONNECTED) {
    delay(500); 
  }
}