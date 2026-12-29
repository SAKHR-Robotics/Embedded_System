/*
 * micro-ROS for the steering Black Pill, over USB-C. Node: steering_node
 * All arrays use the order front left, front right, rear left, rear right.
 *
 * Receives /steer_enable (std_msgs/Bool): true = work, false = motors off.
 *   Off after every start. Send true ONCE, after checking the wheels are straight.
 *   After a fault send false, then true.
 *
 * Receives /steer_cmd (std_msgs/Float32MultiArray): 4 angles in degrees, + = left.
 *   The wheels hold the last angle. Ignored while disabled.
 *
 * Sends /steer_state (std_msgs/Float32MultiArray), 21 values, 20 Hz:
 *   [0..3]   real angle (degrees)
 *   [4..7]   target angle (degrees)
 *   [8]      1 = enabled
 *   [9..12]  fault: 0 OK, 1 stuck, 2 wrong way, 3 out of range, 4 not calibrated
 *   [13..16] encoder counts since power-on
 *   [17..20] motor power (percent)
 */
#include "microros_app.h"
#include "main.h"
#include "cmsis_os.h"
#include "FreeRTOS.h"
#include "task.h"
#include "usb_device.h"
#include "usbd_def.h"
#include "steer.h"

#include <rcl/rcl.h>
#include <rcl/error_handling.h>
#include <rclc/rclc.h>
#include <rclc/executor.h>
#include <uxr/client/transport.h>
#include <rmw_microros/rmw_microros.h>
#include <std_msgs/msg/bool.h>
#include <std_msgs/msg/float32_multi_array.h>

#define STATE_PERIOD_MS 50U
#define PING_PERIOD_MS  1000U

extern USBD_HandleTypeDef hUsbDeviceFS;

/* From usb_cdc_transport.c */
bool cubemx_transport_open(struct uxrCustomTransport *transport);
bool cubemx_transport_close(struct uxrCustomTransport *transport);
size_t cubemx_transport_write(struct uxrCustomTransport *transport, const uint8_t *buf, size_t len, uint8_t *err);
size_t cubemx_transport_read(struct uxrCustomTransport *transport, uint8_t *buf, size_t len, int timeout, uint8_t *err);

/* From microros_allocators.c */
void *microros_allocate(size_t size, void *state);
void microros_deallocate(void *pointer, void *state);
void *microros_reallocate(void *pointer, size_t size, void *state);
void *microros_zero_allocate(size_t number_of_elements, size_t size_of_element, void *state);

/* For Live Expressions */
volatile bool rosConnected;
volatile uint32_t rosCmdCount;

static rcl_allocator_t allocator;
static rclc_support_t support;
static rcl_node_t node;
static rcl_subscription_t enableSub;
static rcl_subscription_t cmdSub;
static rcl_publisher_t statePub;
static rclc_executor_t executor;

#define STATE_COUNT 21
static float cmdData[WHEELS];
static float stateData[STATE_COUNT];
static std_msgs__msg__Bool enableMsg;
static std_msgs__msg__Float32MultiArray cmdMsg;
static std_msgs__msg__Float32MultiArray stateMsg;

static void set_enable(bool on)
{
#if !STEER_TEST                     /* in test mode only KEY moves the motors */
  taskENTER_CRITICAL();
  Steer_Enable(on);
  taskEXIT_CRITICAL();
#else
  (void)on;
#endif
}

static void enable_callback(const void *msgin)
{
  set_enable(((const std_msgs__msg__Bool *)msgin)->data);
}

static void cmd_callback(const void *msgin)
{
  const std_msgs__msg__Float32MultiArray *m = msgin;
  if (m->data.size != WHEELS) return;
#if !STEER_TEST
  taskENTER_CRITICAL();
  Steer_SetAngles(m->data.data);
  taskEXIT_CRITICAL();
#endif
  rosCmdCount++;
}

static void publish_state(void)
{
  taskENTER_CRITICAL();
  for (int i = 0; i < WHEELS; i++) {
    stateData[i]      = wheel[i].angle;
    stateData[4 + i]  = wheel[i].target;
    stateData[9 + i]  = wheel[i].fault;
    stateData[13 + i] = wheel[i].count;
    stateData[17 + i] = wheel[i].pwm;
  }
  stateData[8] = steerEnabled ? 1.0f : 0.0f;
  taskEXIT_CRITICAL();
  if (rcl_publish(&statePub, &stateMsg, NULL) != RCL_RET_OK) rcl_reset_error();
}

static bool create_entities(void)
{
  /* Start from clean handles so that a failed attempt can be retried */
  support  = (rclc_support_t){0};
  node     = rcl_get_zero_initialized_node();
  enableSub = rcl_get_zero_initialized_subscription();
  cmdSub   = rcl_get_zero_initialized_subscription();
  statePub = rcl_get_zero_initialized_publisher();
  executor = rclc_executor_get_zero_initialized_executor();

  const rosidl_message_type_support_t *type =
      ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Float32MultiArray);

  if (rclc_support_init(&support, 0, NULL, &allocator) != RCL_RET_OK) return false;
  if (rclc_node_init_default(&node, "steering_node", "", &support) != RCL_RET_OK) return false;
  if (rclc_subscription_init_default(&enableSub, &node,
        ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Bool), "steer_enable") != RCL_RET_OK) return false;
  if (rclc_subscription_init_default(&cmdSub, &node, type, "steer_cmd") != RCL_RET_OK) return false;
  if (rclc_publisher_init_best_effort(&statePub, &node, type, "steer_state") != RCL_RET_OK) return false;
  if (rclc_executor_init(&executor, &support.context, 2, &allocator) != RCL_RET_OK) return false;
  if (rclc_executor_add_subscription(&executor, &enableSub, &enableMsg,
                                     &enable_callback, ON_NEW_DATA) != RCL_RET_OK) return false;
  return rclc_executor_add_subscription(&executor, &cmdSub, &cmdMsg,
                                        &cmd_callback, ON_NEW_DATA) == RCL_RET_OK;
}

static void destroy_entities(void)
{
  /* The agent is gone, so don't wait for it to confirm */
  rmw_context_t *ctx = rcl_context_get_rmw_context(&support.context);
  if (ctx != NULL) (void)rmw_uros_set_context_entity_destroy_session_timeout(ctx, 0);
  rcl_ret_t rc = rclc_executor_fini(&executor);
  rc = rcl_publisher_fini(&statePub, &node);
  rc = rcl_subscription_fini(&cmdSub, &node);
  rc = rcl_subscription_fini(&enableSub, &node);
  rc = rcl_node_fini(&node);
  rc = rclc_support_fini(&support);
  (void)rc;
  rcl_reset_error();
}

void microros_app_run(void)
{
  cmdMsg.data.data       = cmdData;
  cmdMsg.data.capacity   = WHEELS;
  stateMsg.data.data     = stateData;
  stateMsg.data.size     = STATE_COUNT;
  stateMsg.data.capacity = STATE_COUNT;

  /* Wait until the computer has set up the USB port */
  while (hUsbDeviceFS.dev_state != USBD_STATE_CONFIGURED) osDelay(100);

  rmw_uros_set_custom_transport(true, NULL,
    cubemx_transport_open, cubemx_transport_close,
    cubemx_transport_write, cubemx_transport_read);

  rcl_allocator_t a = rcutils_get_zero_initialized_allocator();
  a.allocate      = microros_allocate;
  a.deallocate    = microros_deallocate;
  a.reallocate    = microros_reallocate;
  a.zero_allocate = microros_zero_allocate;
  if (!rcutils_set_default_allocator(&a)) Error_Handler();
  allocator = rcl_get_default_allocator();

  for (;;) {
    /* 1. Wait for the agent on the computer */
    while (rmw_uros_ping_agent(100, 1) != RMW_RET_OK) osDelay(500);

    /* 2. Connected: receive commands and send the state */
    set_enable(false);
    if (create_entities()) {
      rosConnected = true;
      uint32_t tState = HAL_GetTick(), tPing = tState;
      for (;;) {
        (void)rclc_executor_spin_some(&executor, RCL_MS_TO_NS(5));
        uint32_t now = HAL_GetTick();
        if (now - tState >= STATE_PERIOD_MS) {
          tState = now;
          publish_state();
        }
        if (now - tPing >= PING_PERIOD_MS) {
          tPing = now;
          if (rmw_uros_ping_agent(100, 3) != RMW_RET_OK) break;
        }
        osDelay(1);
      }
    }

    /* 3. Agent lost: motors off until a new enable */
    set_enable(false);
    rosConnected = false;
    destroy_entities();
    osDelay(500);
  }
}
