#pragma once
#include <stdbool.h>
#include <stdint.h>

/* ===================== SETTINGS: change these ===================== */

#define STEER_TEST  1        // 1 = bench test with Live Expressions + KEY, 0 = ROS

// Encoder counts for ONE full turn of the steering output shaft.
// Measure it in test mode. While it is 0, position control stays off.
#define COUNTS_PER_WHEEL_TURN  0.0f

// Order: FL, FR, RL, RR = PCB numbers 1, 2, 3, 4
#define MOTOR_SIGN  { 1, 1, 1, 1 }     // -1 if +PWM turns the wheel right
#define ENC_SIGN    { 1, 1, 1, 1 }     // -1 if the count goes down with +PWM

#define MAX_ANGLE   45.0f    // degrees, left and right
#define MAX_PWM     40.0f    // percent. Keep it low for the first tests

/* ================================================================== */

#define WHEELS 4

typedef enum {
  FAULT_NONE = 0,
  FAULT_STUCK = 1,           // power on, but the encoder does not move
  FAULT_WRONG_WAY = 2,       // moving away from the target: check the signs
  FAULT_RANGE = 3,           // angle is outside the allowed range
  FAULT_NOT_CALIBRATED = 4   // COUNTS_PER_WHEEL_TURN is still 0
} SteerFault;

typedef struct {
  // ---- watch these in Live Expressions ----
  int32_t count;             // encoder counts since power-on
  float   angle;             // degrees, + = left, 0 = position at power-on
  float   target;            // degrees
  float   pwm;               // percent, - = other direction
  uint8_t fault;             // see SteerFault
  // ---- internal ----
  uint16_t last;
  bool     moving;
  float    integral, prevAngle, rate, best;
  int32_t  stuckCount;
  uint32_t stuckMs;
} Wheel;

extern Wheel wheel[WHEELS];
extern volatile bool  steerEnabled;
extern volatile float Kp, Ki, Kd, minPwm;     // tune live

void Steer_Init(void);
void Steer_Enable(bool on);                   // false also clears the faults
void Steer_Stop(void);                        // motors off, faults stay visible
void Steer_SetAngles(const float deg[WHEELS]);
void Steer_OpenLoop(int index, float pwm);    // test only, index -1 = stop all
void Steer_Update(void);                      // call every STEER_DT_MS

#define STEER_DT_MS 5

// steer_hw.c
void     Hw_Init(void);
uint16_t Hw_Count(int i);
void     Hw_Pwm(int i, float percent);        // -100..100
