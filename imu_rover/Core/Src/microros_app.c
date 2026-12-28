/*
 * micro-ROS for the IMU Black Pill, over USB-C. Node: imu_node
 *
 * Sends /imu/data (sensor_msgs/Imu), 50 Hz, best effort, frame "imu_link":
 *   orientation          quaternion from the BNO055 fusion
 *   angular_velocity     rad/s
 *   linear_acceleration  m/s^2, gravity included
 *   Only sent while the sensor is answering.
 *
 * Sends /imu/calibration (std_msgs/UInt8MultiArray), 1 Hz:
 *   [system, gyro, accelerometer, magnetometer], 0 = none, 3 = fully calibrated
 */
#include "microros_app.h"
#include "main.h"
#include "cmsis_os.h"
#include "FreeRTOS.h"
#include "task.h"
#include "usb_device.h"
#include "usbd_def.h"
#include "bno055.h"

#include <rcl/rcl.h>
#include <rcl/error_handling.h>
#include <rclc/rclc.h>
#include <uxr/client/transport.h>
#include <rmw_microros/rmw_microros.h>
#include <sensor_msgs/msg/imu.h>
#include <std_msgs/msg/u_int8_multi_array.h>

#define IMU_PERIOD_MS   20U
#define CAL_PERIOD_MS   1000U
#define PING_PERIOD_MS  1000U
#define SYNC_PERIOD_MS  30000U
#define MAX_AGE_MS      100U      /* don't send readings older than this */

#define DEG_TO_RAD      0.017453292519943295

extern USBD_HandleTypeDef hUsbDeviceFS;

/* From main.c, written by imuTask */
extern volatile BNO055_Data imu;
extern volatile uint32_t imuSampleTick;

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
volatile uint32_t rosImuCount;      /* readings sent */
volatile uint32_t rosErrorCount;    /* failed sends */

static rcl_allocator_t allocator;
static rclc_support_t support;
static rcl_node_t node;
static rcl_publisher_t imuPub;
static rcl_publisher_t calPub;

static char frameId[] = "imu_link";
static uint8_t calData[4];
static sensor_msgs__msg__Imu imuMsg;
static std_msgs__msg__UInt8MultiArray calMsg;

static void send(rcl_publisher_t *pub, const void *msg, volatile uint32_t *count)
{
  if (rcl_publish(pub, msg, NULL) == RCL_RET_OK) {
    if (count != NULL) (*count)++;
  } else {
    rosErrorCount++;
    rcl_reset_error();
  }
}

/* Copy of the newest reading. Returns false if there is no fresh one. */
static bool get_reading(BNO055_Data *d, uint32_t *age_ms)
{
  taskENTER_CRITICAL();
  *d = imu;
  *age_ms = HAL_GetTick() - imuSampleTick;
  taskEXIT_CRITICAL();
  return d->connected && d->read_count > 0 && *age_ms <= MAX_AGE_MS;
}

static void publish_imu(void)
{
  BNO055_Data d;
  uint32_t age;
  if (!get_reading(&d, &age)) return;

  /* The quaternion is all zeros until the sensor's fusion has started */
  float norm2 = d.qw * d.qw + d.qx * d.qx + d.qy * d.qy + d.qz * d.qz;
  if (norm2 < 0.9f || norm2 > 1.1f) return;

  int64_t stamp = rmw_uros_epoch_nanos() - (int64_t)age * 1000000LL;
  imuMsg.header.stamp.sec     = (int32_t)(stamp / 1000000000LL);
  imuMsg.header.stamp.nanosec = (uint32_t)(stamp % 1000000000LL);

  imuMsg.orientation.w = d.qw;
  imuMsg.orientation.x = d.qx;
  imuMsg.orientation.y = d.qy;
  imuMsg.orientation.z = d.qz;

  imuMsg.angular_velocity.x = d.gyro.x * DEG_TO_RAD;
  imuMsg.angular_velocity.y = d.gyro.y * DEG_TO_RAD;
  imuMsg.angular_velocity.z = d.gyro.z * DEG_TO_RAD;

  imuMsg.linear_acceleration.x = d.accel.x;
  imuMsg.linear_acceleration.y = d.accel.y;
  imuMsg.linear_acceleration.z = d.accel.z;

  send(&imuPub, &imuMsg, &rosImuCount);
}

static void publish_calibration(void)
{
  BNO055_Data d;
  uint32_t age;
  if (!get_reading(&d, &age)) return;

  calData[0] = d.cal_sys;
  calData[1] = d.cal_gyro;
  calData[2] = d.cal_accel;
  calData[3] = d.cal_mag;
  send(&calPub, &calMsg, NULL);
}

static void init_messages(void)
{
  imuMsg.header.frame_id.data     = frameId;
  imuMsg.header.frame_id.size     = sizeof(frameId) - 1;
  imuMsg.header.frame_id.capacity = sizeof(frameId);

  /* Estimated variances (diagonal x, y, z). Tune them on the real rover. */
  imuMsg.orientation_covariance[0] = 0.001;           /* rad^2 */
  imuMsg.orientation_covariance[4] = 0.001;
  imuMsg.orientation_covariance[8] = 0.01;            /* heading is less certain */
  for (int i = 0; i < 9; i += 4) {
    imuMsg.angular_velocity_covariance[i]    = 0.0003;  /* (rad/s)^2 */
    imuMsg.linear_acceleration_covariance[i] = 0.02;    /* (m/s^2)^2 */
  }

  calMsg.data.data     = calData;
  calMsg.data.size     = 4;
  calMsg.data.capacity = 4;
}

static bool create_entities(void)
{
  /* Start from clean handles so that a failed attempt can be retried */
  support = (rclc_support_t){0};
  node    = rcl_get_zero_initialized_node();
  imuPub  = rcl_get_zero_initialized_publisher();
  calPub  = rcl_get_zero_initialized_publisher();

  if (rclc_support_init(&support, 0, NULL, &allocator) != RCL_RET_OK) return false;
  if (rclc_node_init_default(&node, "imu_node", "", &support) != RCL_RET_OK) return false;
  if (rclc_publisher_init_best_effort(&imuPub, &node,
        ROSIDL_GET_MSG_TYPE_SUPPORT(sensor_msgs, msg, Imu), "imu/data") != RCL_RET_OK) return false;
  if (rclc_publisher_init_default(&calPub, &node,
        ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, UInt8MultiArray), "imu/calibration") != RCL_RET_OK) return false;

  /* Without the computer's clock the time stamps would be useless */
  return rmw_uros_sync_session(1000) == RMW_RET_OK && rmw_uros_epoch_synchronized();
}

static void destroy_entities(void)
{
  /* The agent is gone, so don't wait for it to confirm */
  rmw_context_t *ctx = rcl_context_get_rmw_context(&support.context);
  if (ctx != NULL) (void)rmw_uros_set_context_entity_destroy_session_timeout(ctx, 0);
  rcl_ret_t rc = rcl_publisher_fini(&calPub, &node);
  rc = rcl_publisher_fini(&imuPub, &node);
  rc = rcl_node_fini(&node);
  rc = rclc_support_fini(&support);
  (void)rc;
  rcl_reset_error();
}

void microros_app_run(void)
{
  init_messages();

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

    /* 2. Connected: send the readings */
    if (create_entities()) {
      rosConnected = true;
      uint32_t tImu = HAL_GetTick(), tCal = tImu, tPing = tImu, tSync = tImu;
      for (;;) {
        uint32_t now = HAL_GetTick();
        if (now - tImu >= IMU_PERIOD_MS) {
          /* Keep an even 50 Hz, but don't try to catch up after a long stop */
          tImu = (now - tImu >= 2 * IMU_PERIOD_MS) ? now : tImu + IMU_PERIOD_MS;
          publish_imu();
        }
        if (now - tCal >= CAL_PERIOD_MS) {
          tCal = now;
          publish_calibration();
        }
        if (now - tPing >= PING_PERIOD_MS) {
          tPing = now;
          if (rmw_uros_ping_agent(100, 3) != RMW_RET_OK) break;
        }
        if (now - tSync >= SYNC_PERIOD_MS) {
          tSync = now;
          (void)rmw_uros_sync_session(50);
        }
        osDelay(1);
      }
    }

    /* 3. Agent lost: clean up and wait for it to come back */
    rosConnected = false;
    destroy_entities();
    osDelay(500);
  }
}
