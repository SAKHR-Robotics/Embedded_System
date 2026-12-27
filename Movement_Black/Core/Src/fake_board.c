// Pretends to be one hoverboard. Used only for the jumper wire test.
#include "hover.h"
#include <string.h>

static UART_HandleTypeDef *port;
static uint8_t  rx[64], buf[8], n;
static uint16_t tail;
static HoverFeedback fb;
static int16_t  cmdL, cmdR;
static float    posL, posR;
static uint32_t lastCmdRx, lastTx;

void Fake_Init(UART_HandleTypeDef *uart) {
  port = uart;
  HAL_UART_Receive_DMA(port, rx, sizeof(rx));
}

static void readByte(uint8_t b) {
  if (n == 0 && b != 0xCD) return;
  if (n == 1 && b != 0xAB) { n = (b == 0xCD) ? 1 : 0; return; }
  buf[n++] = b;
  if (n < sizeof(buf)) return;
  n = 0;
  HoverCommand c;
  memcpy(&c, buf, sizeof(c));
  if (c.checksum != (uint16_t)(c.start ^ c.left ^ c.right)) return;
  cmdL = c.left;
  cmdR = c.right;
  lastCmdRx = HAL_GetTick();
}

static float wrap(float p) {
  if (p >= 9000) p -= 9000;
  if (p < 0)     p += 9000;
  return p;
}

void Fake_Update(void) {
  if (port->RxState == HAL_UART_STATE_READY) {   // stopped by an error
    tail = 0;
    n = 0;
    HAL_UART_Receive_DMA(port, rx, sizeof(rx));
  }
  uint16_t head = (sizeof(rx) - __HAL_DMA_GET_COUNTER(port->hdmarx)) % sizeof(rx);
  while (tail != head) {
    readByte(rx[tail]);
    tail = (tail + 1) % sizeof(rx);
  }

  uint32_t now = HAL_GetTick();
  uint32_t dt = now - lastTx;
  if (dt < 10 || port->gState != HAL_UART_STATE_READY) return;
  lastTx = now;
  bool lost = now - lastCmdRx > 200;
  if (lost) cmdL = cmdR = 0;                     // lost the commands: stop

  float rpmL = cmdL / 5.0f, rpmR = cmdR / 5.0f;  // 1000 = 200 RPM
  posL = wrap(posL + rpmL * 90.0f / 60000.0f * dt);
  posR = wrap(posR + rpmR * 90.0f / 60000.0f * dt);

  fb.start  = 0xABCD;
  fb.cmd1   = cmdL;
  fb.cmd2   = cmdR;
  fb.speedL = (int16_t)rpmL;
  fb.speedR = (int16_t)-rpmR;                    // mirrored, like the real board
  fb.cntL   = (int16_t)posL;
  fb.cntR   = (int16_t)posR;
  fb.batV   = 3600;                              // 36.00 V
  fb.temp   = 250;                               // 25.0 C
  fb.curL   = cmdL / 2;                          // invented current
  fb.curR   = cmdR / 2;
  fb.status = lost ? (1 << 9) : (1 << 8);
  uint16_t w[sizeof(fb) / 2], x = 0;
  memcpy(w, &fb, sizeof(w));
  for (unsigned i = 0; i < sizeof(fb) / 2 - 1; i++) x ^= w[i];
  fb.checksum = x;
  HAL_UART_Transmit_DMA(port, (uint8_t *)&fb, sizeof(fb));
}
