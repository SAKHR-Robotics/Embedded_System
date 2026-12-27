#include "hover.h"
#include <string.h>

#define START      0xABCD
#define MAX_RPM    200.0f   // same as N_MOT_MAX in the hoverboard
#define ONLINE_MS  100      // no feedback for this long = board lost
#define CMD_MS     200      // no new speed for this long = stop
#define TICK_WRAP  9000

Hover front, rear;
static float target[4];     // FL, FR, RL, RR
static uint32_t lastCmd;
static bool armed;

void Hover_Init(Hover *h, UART_HandleTypeDef *uart) {
  memset(h, 0, sizeof(*h));
  h->uart = uart;
  HAL_UART_Receive_DMA(uart, h->rx, sizeof(h->rx));
}

bool Hover_Online(const Hover *h) {
  return h->good > 0 && HAL_GetTick() - h->lastRx < ONLINE_MS;
}

static int32_t tickDelta(int16_t now, int16_t last) {
  int32_t d = now - last;
  if (d >  TICK_WRAP / 2) d -= TICK_WRAP;
  if (d < -TICK_WRAP / 2) d += TICK_WRAP;
  return d;
}

static void handleFrame(Hover *h) {
  HoverFeedback f;
  uint16_t w[sizeof(f) / 2], x = 0;
  memcpy(w, h->frame, sizeof(w));
  for (unsigned i = 0; i < sizeof(f) / 2 - 1; i++) x ^= w[i];
  if (x != w[sizeof(f) / 2 - 1]) { h->bad++; return; }
  memcpy(&f, h->frame, sizeof(f));

  // After a lost link the counter may have restarted: take a new baseline
  if (h->hasBase && Hover_Online(h)) {
    h->ticksL += tickDelta(f.cntL, h->lastL);
    h->ticksR += tickDelta(f.cntR, h->lastR);
  }
  h->lastL = f.cntL;
  h->lastR = f.cntR;
  h->hasBase = true;
  h->rpmL  =  f.speedL;
  h->rpmR  = -f.speedR;     // right motor is mirrored
  h->volts = f.batV / 100.0f;
  h->tempC = f.temp / 10.0f;
  h->ampsL = f.curL / 100.0f;
  h->ampsR = f.curR / 100.0f;
  h->cmdL  = f.cmd1;
  h->cmdR  = f.cmd2;
  h->errL    = f.status & 0x0F;
  h->errR    = (f.status >> 4) & 0x0F;
  h->enabled = (f.status >> 8) & 1;
  h->timeout = (f.status >> 9) & 1;
  h->lastRx = HAL_GetTick();
  h->good++;
}

static void feed(Hover *h, uint8_t b) {
  if (h->idx == 0) {        // CD arrives first, then AB
    if (b == 0xCD) h->frame[h->idx++] = b;
  } else if (h->idx == 1) {
    if (b == 0xAB) h->frame[h->idx++] = b;
    else h->idx = (b == 0xCD) ? 1 : 0;
  } else {
    h->frame[h->idx++] = b;
    if (h->idx == sizeof(h->frame)) { h->idx = 0; handleFrame(h); }
  }
}

void Hover_Poll(Hover *h) {
  if (h->uart == NULL) return;
  if (h->restart) {         // recover after a UART error
    h->restart = false;
    HAL_UART_AbortReceive(h->uart);
    h->tail = 0;
    h->idx = 0;
    HAL_UART_Receive_DMA(h->uart, h->rx, sizeof(h->rx));
  }
  uint16_t head = (sizeof(h->rx) - __HAL_DMA_GET_COUNTER(h->uart->hdmarx))
                  % sizeof(h->rx);
  while (h->tail != head) {
    feed(h, h->rx[h->tail]);
    h->tail = (h->tail + 1) % sizeof(h->rx);
  }
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *u) {
  if (u == front.uart) front.restart = true;
  if (u == rear.uart)  rear.restart  = true;
}

static int16_t toCmd(float rpm) {
  if (rpm < -MAX_RPM) rpm = -MAX_RPM;
  if (rpm >  MAX_RPM) rpm =  MAX_RPM;
  return (int16_t)(rpm * 1000.0f / MAX_RPM);
}

static void sendCmd(Hover *h, float left, float right) {
  if (h->uart == NULL || h->uart->gState != HAL_UART_STATE_READY) return;
  h->tx.start = START;
  h->tx.left  = toCmd(left);
  h->tx.right = toCmd(right);
  h->tx.checksum = (uint16_t)(h->tx.start ^ h->tx.left ^ h->tx.right);
  HAL_UART_Transmit_DMA(h->uart, (uint8_t *)&h->tx, sizeof(h->tx));
}

bool Drive_Ready(void) {
#if FAKE_TEST
  return Hover_Online(&front);
#else
  return Hover_Online(&front) && Hover_Online(&rear);
#endif
}

void Drive_Arm(bool on) {
  memset(target, 0, sizeof(target));
  armed = on && Drive_Ready();
}

void Drive_SetRPM(float fl, float fr, float rl, float rr) {
  if (!(fl - fl == 0 && fr - fr == 0 && rl - rl == 0 && rr - rr == 0))
    return;                 // reject NaN and infinity
  target[0] = fl; target[1] = fr; target[2] = rl; target[3] = rr;
  lastCmd = HAL_GetTick();
}

void Drive_Update(void) {
  if (!Drive_Ready()) armed = false;   // must be armed again after a loss
  bool run = armed && HAL_GetTick() - lastCmd < CMD_MS;
  sendCmd(&front, run ? target[0] : 0, run ? target[1] : 0);
  sendCmd(&rear,  run ? target[2] : 0, run ? target[3] : 0);
}
