/* Position control for the four steering motors. No hardware access here. */
#include "steer.h"
#include <math.h>
#include <string.h>

#define DT            (STEER_DT_MS / 1000.0f)
#define SLEW          (200.0f * DT)   // power rises 200 % per second at most
#define STOP_ERR      0.5f            // close enough: stop
#define START_ERR     1.5f            // move again above this error
#define STUCK_MS      300
#define STUCK_COUNTS  8
#define WRONG_WAY_DEG 5.0f
#define RANGE_EXTRA   10.0f
#define I_LIMIT       15.0f           // percent

Wheel wheel[WHEELS];
volatile bool  steerEnabled;
volatile float Kp = 3.0f, Ki = 0.0f, Kd = 0.05f;
volatile float minPwm = 12.0f;        // power needed to start turning

static const int8_t motorSign[WHEELS] = MOTOR_SIGN;
static const int8_t encSign[WHEELS]   = ENC_SIGN;
static int openIndex = -1;
static float openPwm;

static float clampf(float v, float lim) {
  return v > lim ? lim : (v < -lim ? -lim : v);
}

static void resetControl(Wheel *w) {
  w->moving = false;
  w->integral = 0;
  w->pwm = 0;
  w->stuckMs = 0;
  w->stuckCount = w->count;
  w->best = fabsf(w->target - w->angle);
}

static void stopAll(void) {
  for (int i = 0; i < WHEELS; i++) {
    wheel[i].moving = false;
    wheel[i].integral = 0;
    wheel[i].pwm = 0;
    Hw_Pwm(i, 0);
  }
}

static void setFault(int i, SteerFault f) {
  wheel[i].fault = f;
  steerEnabled = false;       // one bad wheel stops all four
  openIndex = -1;
  stopAll();
}

void Steer_Init(void) {
  memset(wheel, 0, sizeof(wheel));
  steerEnabled = false;
  openIndex = -1;
  Hw_Init();
  for (int i = 0; i < WHEELS; i++) wheel[i].last = Hw_Count(i);
}

void Steer_Stop(void) {
  steerEnabled = false;
  openIndex = -1;
  stopAll();
}

void Steer_Enable(bool on) {
  if (!on) {
    Steer_Stop();
    for (int i = 0; i < WHEELS; i++) wheel[i].fault = FAULT_NONE;
    return;
  }
  if (steerEnabled) return;
  for (int i = 0; i < WHEELS; i++)
    if (wheel[i].fault) return;           // send false first
  if (COUNTS_PER_WHEEL_TURN <= 0) {
    for (int i = 0; i < WHEELS; i++) wheel[i].fault = FAULT_NOT_CALIBRATED;
    return;
  }
  openIndex = -1;
  for (int i = 0; i < WHEELS; i++) {      // hold the present position
    wheel[i].target = clampf(wheel[i].angle, MAX_ANGLE);
    resetControl(&wheel[i]);
  }
  steerEnabled = true;
}

void Steer_SetAngles(const float deg[WHEELS]) {
  if (!steerEnabled) return;
  for (int i = 0; i < WHEELS; i++)
    if (!isfinite(deg[i])) return;
  for (int i = 0; i < WHEELS; i++) {
    float t = clampf(deg[i], MAX_ANGLE);
    if (t == wheel[i].target) continue;
    wheel[i].target = t;
    wheel[i].integral = 0;
    wheel[i].best = fabsf(t - wheel[i].angle);
  }
}

void Steer_OpenLoop(int index, float pwm) {
  if (steerEnabled || index < 0 || index >= WHEELS || !isfinite(pwm)) {
    if (openIndex >= 0) stopAll();
    openIndex = -1;
    return;
  }
  if (wheel[index].fault) return;
  if (index != openIndex) {
    stopAll();
    resetControl(&wheel[index]);
  }
  openIndex = index;
  openPwm = clampf(pwm, MAX_PWM);
}

static void readEncoder(int i) {
  Wheel *w = &wheel[i];
  uint16_t now = Hw_Count(i);
  w->count += encSign[i] * (int16_t)(uint16_t)(now - w->last);
  w->last = now;
  w->angle = COUNTS_PER_WHEEL_TURN > 0
           ? w->count * 360.0f / (COUNTS_PER_WHEEL_TURN + 1e-9f) : 0;
  float r = (w->angle - w->prevAngle) / DT;
  w->prevAngle = w->angle;
  w->rate += 0.2f * (r - w->rate);
}

static float control(Wheel *w) {
  float err = w->target - w->angle, a = fabsf(err);
  if (a < STOP_ERR) w->moving = false;
  else if (a > START_ERR) w->moving = true;
  if (!w->moving) { w->integral = 0; return 0; }

  w->integral = clampf(w->integral + Ki * err * DT, I_LIMIT);
  float u = Kp * err + w->integral - Kd * w->rate;
  if (u > 0) u += minPwm; else if (u < 0) u -= minPwm;
  return clampf(u, MAX_PWM);
}

// Rises slowly, drops at once, and always passes 0 before reversing
static float slew(float now, float want) {
  if (now * want < 0) return 0;
  if (fabsf(want) <= fabsf(now)) return want;
  return now + clampf(want - now, SLEW);
}

static bool isStuck(Wheel *w) {
  int32_t d = w->count - w->stuckCount;
  if (w->pwm == 0 || d >= STUCK_COUNTS || d <= -STUCK_COUNTS) {
    w->stuckCount = w->count;
    w->stuckMs = 0;
    return false;
  }
  w->stuckMs += STEER_DT_MS;
  return w->stuckMs >= STUCK_MS;
}

void Steer_Update(void) {
  for (int i = 0; i < WHEELS; i++) readEncoder(i);

  for (int i = 0; i < WHEELS; i++) {
    Wheel *w = &wheel[i];
    float want = 0;
    if (steerEnabled) {
      float e = fabsf(w->target - w->angle);
      if (e < w->best) w->best = e;
      if (fabsf(w->angle) > MAX_ANGLE + RANGE_EXTRA) { setFault(i, FAULT_RANGE); return; }
      if (e > w->best + WRONG_WAY_DEG)               { setFault(i, FAULT_WRONG_WAY); return; }
      want = control(w);
    } else if (i == openIndex) {
      want = openPwm;
    }
    w->pwm = slew(w->pwm, want);
    if (isStuck(w)) { setFault(i, FAULT_STUCK); return; }
    Hw_Pwm(i, motorSign[i] * w->pwm);
  }
}
