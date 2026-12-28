#ifndef BNO055_H
#define BNO055_H

#include "main.h"   /* pulls in the STM32 HAL */

typedef struct { float x, y, z; } BNO055_Vec3;

typedef struct {
    /* Angles in degrees */
    float heading;            /* 0..360    */
    float roll;               /* -90..90   */
    float pitch;              /* -180..180 */

    float qw, qx, qy, qz;     /* unit quaternion */

    BNO055_Vec3 accel;        /* m/s^2, includes gravity */
    BNO055_Vec3 linear;       /* m/s^2, gravity removed  */
    BNO055_Vec3 gravity;      /* m/s^2 */
    BNO055_Vec3 gyro;         /* deg/s */
    BNO055_Vec3 mag;          /* uT    */
    int8_t temperature;       /* deg C */

    /* Calibration: 0 = not calibrated, 3 = fully calibrated */
    uint8_t cal_sys, cal_gyro, cal_accel, cal_mag;

    /* Diagnostics */
    uint8_t  connected;       /* 1 = sensor is answering */
    uint8_t  chip_id;         /* must be 0xA0 (160) */
    uint8_t  address;         /* 0x28 (40) or 0x29 (41) */
    uint8_t  sys_status;      /* 5 = fusion running, 1 = error */
    uint8_t  sys_error;       /* 0 = no error */
    uint32_t read_count;      /* keeps increasing while reads succeed */
    uint32_t error_count;     /* total failed reads */
} BNO055_Data;

/* Blocks for about 1 s. Finds the address (0x28/0x29) by itself. */
HAL_StatusTypeDef BNO055_Init(I2C_HandleTypeDef *hi2c, volatile BNO055_Data *d);

/* Reads everything in one burst. */
HAL_StatusTypeDef BNO055_Read(I2C_HandleTypeDef *hi2c, volatile BNO055_Data *d);

#endif
