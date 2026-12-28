/*
 * micro-ROS for the rover Black Pill, over USB-C.
 *
 * Receives /wheel_cmd   (std_msgs/Float32MultiArray), 4 values, RPM:
 *   [front left, front right, rear left, rear right]
 *   Send it all the time (50 Hz). If it stops for 0.2 s the motors stop.
 * Receives /drive/arm (std_msgs/Bool, reliable): true arms, false disarms.
 *   Start disarmed. After a stop or rejected arm, send false then true.
 *   Send the first command within 5 s. Zero RPM never changes authorization.
 *
 * Sends    /wheel_state (std_msgs/Float32MultiArray), 24 values, 10 Hz:
 *   [0..3]   real speed FL, FR, RL, RR (RPM)
 *   [4..5]   battery voltage front board, rear board (V)
 *   [6..9]   motor error FL, FR, RL, RR (0 = OK)
 *   [10..11] front board online, rear board online (1 = yes)
 *   [12..13] board temperature front, rear (deg C)
 *   [14..17] hall sensor ticks FL, FR, RL, RR (about 90 per wheel turn)
 *   [18..21] battery-side motor current FL, FR, RL, RR (A)
 *   [22]     1 = armed, 0 = disarmed
 *   [23]     peak command gap in ms since first speed packet of last ARM
 */
#include "microros_app.h"
#include "main.h"
#include "cmsis_os.h"
#include "FreeRTOS.h"
#include "task.h"
#include "usb_device.h"
#include "usbd_def.h"
#include "hover.h"

#include <rcl/rcl.h>
#include <rcl/error_handling.h>
#include <rclc/rclc.h>
#include <rclc/executor.h>
#include <uxr/client/transport.h>
#include <rmw_microros/rmw_microros.h>
#include <std_msgs/msg/float32_multi_array.h>
#include <std_msgs/msg/bool.h>

#define STATE_PERIOD_MS 100U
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
volatile float rosCmd[4];

static rcl_allocator_t allocator;
static rclc_support_t support;
static rcl_node_t node;
static rcl_subscription_t cmdSub;
static rcl_subscription_t armSub;
static std_msgs__msg__Bool armMsg;
static rcl_publisher_t statePub;
static rclc_executor_t executor;

static float cmdData[4];
#define STATE_COUNT 24
static float stateData[STATE_COUNT];
static std_msgs__msg__Float32MultiArray cmdMsg;
static std_msgs__msg__Float32MultiArray stateMsg;

static void arm_callback(const void *msgin)
{
  const std_msgs__msg__Bool *msg = msgin;
  taskENTER_CRITICAL();
  Drive_RequestArm(msg->data);
  taskEXIT_CRITICAL();
}

static void cmd_callback(const void *msgin)
{
  const std_msgs__msg__Float32MultiArray *m = msgin;
  if (m->data.size != 4) return;
  const float *d = m->data.data;

  /* motorTask must never see a half-written command */
  taskENTER_CRITICAL();
  Drive_SetRPM(d[0], d[1], d[2], d[3]);
  taskEXIT_CRITICAL();

  for (int i = 0; i < 4; i++) rosCmd[i] = d[i];
  rosCmdCount++;
}

static void publish_state(void)
{
  stateData[0]  = front.rpmL;
  stateData[1]  = front.rpmR;
  stateData[2]  = rear.rpmL;
  stateData[3]  = rear.rpmR;
  stateData[4]  = front.volts;
  stateData[5]  = rear.volts;
  stateData[6]  = front.errL;
  stateData[7]  = front.errR;
  stateData[8]  = rear.errL;
  stateData[9]  = rear.errR;
  stateData[10] = Hover_Online(&front) ? 1.0f : 0.0f;
  stateData[11] = Hover_Online(&rear) ? 1.0f : 0.0f;
  stateData[12] = front.tempC;
  stateData[13] = rear.tempC;
  stateData[14] = front.ticksL;
  stateData[15] = front.ticksR;
  stateData[16] = rear.ticksL;
  stateData[17] = rear.ticksR;
  stateData[18] = front.ampsL;
  stateData[19] = front.ampsR;
  stateData[20] = rear.ampsL;
  stateData[21] = rear.ampsR;
  stateData[22] = Drive_Unlocked() ? 1.0f : 0.0f;
  stateData[23] = (float)Drive_MaxGapMs();
  if (rcl_publish(&statePub, &stateMsg, NULL) != RCL_RET_OK) rcl_reset_error();
}

static bool create_entities(void)
{
  /* Start from clean handles so that a failed attempt can be retried */
  support  = (rclc_support_t){0};
  node     = rcl_get_zero_initialized_node();
  armSub   = rcl_get_zero_initialized_subscription();
  cmdSub   = rcl_get_zero_initialized_subscription();
  statePub = rcl_get_zero_initialized_publisher();
  executor = rclc_executor_get_zero_initialized_executor();

  const rosidl_message_type_support_t *type =
      ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Float32MultiArray);

  if (rclc_support_init(&support, 0, NULL, &allocator) != RCL_RET_OK) return false;
  if (rclc_node_init_default(&node, "blackpill", "", &support) != RCL_RET_OK) return false;
  if (rclc_subscription_init_best_effort(&cmdSub, &node, type, "wheel_cmd") != RCL_RET_OK) return false;
  if (rclc_subscription_init_default(&armSub, &node,
      ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Bool), "drive/arm") != RCL_RET_OK) return false;
  if (rclc_publisher_init_best_effort(&statePub, &node, type, "wheel_state") != RCL_RET_OK) return false;
  if (rclc_executor_init(&executor, &support.context, 2, &allocator) != RCL_RET_OK) return false;
  // Process pending speed data before ARM so it cannot become the first target.
  if (rclc_executor_add_subscription(&executor, &cmdSub, &cmdMsg,
                                     &cmd_callback, ON_NEW_DATA) != RCL_RET_OK) return false;
  return rclc_executor_add_subscription(&executor, &armSub, &armMsg,
                                        &arm_callback, ON_NEW_DATA) == RCL_RET_OK;
}

static void destroy_entities(void)
{
  /* The agent is gone, so don't wait for it to confirm */
  rmw_context_t *ctx = rcl_context_get_rmw_context(&support.context);
  if (ctx != NULL) (void)rmw_uros_set_context_entity_destroy_session_timeout(ctx, 0);
  rcl_ret_t rc = rclc_executor_fini(&executor);
  rc = rcl_publisher_fini(&statePub, &node);
  rc = rcl_subscription_fini(&armSub, &node);
  rc = rcl_subscription_fini(&cmdSub, &node);
  rc = rcl_node_fini(&node);
  rc = rclc_support_fini(&support);
  (void)rc;
  rcl_reset_error();
}

void microros_app_run(void)
{
  cmdMsg.data.data       = cmdData;
  cmdMsg.data.capacity   = 4;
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
    Drive_Lock();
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

    /* 3. Agent lost: stop and require explicit rearming */
    Drive_Lock();
    rosConnected = false;
    destroy_entities();
    osDelay(500);
  }
}
