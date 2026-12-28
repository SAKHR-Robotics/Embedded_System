#pragma once
#include "main.h"
#include <stdbool.h>

#define FAKE_TEST 0   // 1 = jumper wire test, 0 = real hoverboards

typedef struct {
  uint16_t start;
  int16_t  cmd1, cmd2, speedR, speedL, cntR, cntL, batV, temp, curL, curR;
  uint16_t status, checksum;
} HoverFeedback;      // 26 bytes, board -> Black Pill

typedef struct {
  uint16_t start;
  int16_t  left, right;
  uint16_t checksum;
} HoverCommand;       // 8 bytes, Black Pill -> board

typedef struct {
  // ---- watch these in Live Expressions ----
  float    rpmL, rpmR;           // real wheel speed
  float    volts, tempC;         // battery voltage, board temperature
  float    ampsL, ampsR;         // battery-side current of each motor
  int16_t  cmdL, cmdR;           // command the board is using
  int32_t  ticksL, ticksR;       // about 90 per wheel turn
  uint8_t  errL, errR;           // motor error, 0 = OK
  bool     enabled;              // motors are switched on
  bool     timeout;              // board is not getting our commands
  uint32_t good, bad;            // packets received
  HoverCommand tx;               // what we send
  // ---- internal ----
  UART_HandleTypeDef *uart;
  uint8_t  rx[256];
  uint16_t tail;
  uint8_t  frame[sizeof(HoverFeedback)];
  uint8_t  idx;
  volatile bool restart;
  int16_t  lastL, lastR;
  bool     hasBase;
  uint32_t lastRx;
} Hover;

extern Hover front, rear;

void Hover_Init(Hover *h, UART_HandleTypeDef *uart);
void Hover_Poll(Hover *h);
bool Hover_Online(const Hover *h);

void Drive_Lock(void);     // local stop, require a new arm edge
void Drive_RequestArm(bool request);
bool Drive_Unlocked(void);
uint32_t Drive_MaxGapMs(void);
bool Drive_Ready(void);
void Drive_SetRPM(float fl, float fr, float rl, float rr);
void Drive_Update(void);   // call every 20 ms

void Fake_Init(UART_HandleTypeDef *uart);
void Fake_Update(void);    // call in every loop
