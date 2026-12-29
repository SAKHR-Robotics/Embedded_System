/*
 * Pins of Main Board 2 "Steering & Encoders" (Black Pill STM32F411):
 *
 *   #  wheel  encoder A / B            PWM               DIR
 *   1  FL     PA15 / PB3   TIM2        PA2  TIM9  CH1    PB12
 *   2  FR     PB4  / PB5   TIM3        PA3  TIM9  CH2    PB13
 *   3  RL     PA8  / PA9   TIM1        PB8  TIM10 CH1    PB14
 *   4  RR     PB6  / PB7   TIM4        PB9  TIM11 CH1    PB15
 *
 * TIM11 makes PWM4, so the HAL time base uses TIM5.
 * These timers are set up here and not in CubeMX.
 */
#include "steer.h"
#include "main.h"

#define PWM_TOP 4800U        // 96 MHz / 4800 = 20 kHz

static TIM_TypeDef *const enc[WHEELS] = { TIM2, TIM3, TIM1, TIM4 };
static volatile uint32_t *const duty[WHEELS] =
  { &TIM9->CCR1, &TIM9->CCR2, &TIM10->CCR1, &TIM11->CCR1 };
static const uint16_t dirPin[WHEELS] =
  { GPIO_PIN_12, GPIO_PIN_13, GPIO_PIN_14, GPIO_PIN_15 };

static void altPin(GPIO_TypeDef *port, uint32_t pins, uint32_t pull, uint32_t af) {
  GPIO_InitTypeDef g = {0};
  g.Pin = pins;
  g.Mode = GPIO_MODE_AF_PP;
  g.Pull = pull;
  g.Speed = GPIO_SPEED_FREQ_LOW;
  g.Alternate = af;
  HAL_GPIO_Init(port, &g);
}

static void encoderInit(TIM_TypeDef *t) {
  t->CR1 = 0;
  t->PSC = 0;
  t->ARR = 0xFFFF;
  // CH1 and CH2 are inputs, with a small filter against noise
  t->CCMR1 = TIM_CCMR1_CC1S_0 | TIM_CCMR1_CC2S_0
           | (10U << TIM_CCMR1_IC1F_Pos) | (10U << TIM_CCMR1_IC2F_Pos);
  t->CCER = TIM_CCER_CC1E | TIM_CCER_CC2E;
  t->SMCR = TIM_SMCR_SMS_0 | TIM_SMCR_SMS_1;   // count every edge of A and B
  t->CNT = 0;
  t->CR1 = TIM_CR1_CEN;
}

static void pwmInit(TIM_TypeDef *t, bool two) {
  t->CR1 = TIM_CR1_ARPE;
  t->PSC = 0;
  t->ARR = PWM_TOP - 1;
  t->CCR1 = 0;
  t->CCMR1 = (6U << TIM_CCMR1_OC1M_Pos) | TIM_CCMR1_OC1PE;
  t->CCER = TIM_CCER_CC1E;
  if (two) {
    t->CCR2 = 0;
    t->CCMR1 |= (6U << TIM_CCMR1_OC2M_Pos) | TIM_CCMR1_OC2PE;
    t->CCER |= TIM_CCER_CC2E;
  }
  t->EGR = TIM_EGR_UG;
  t->CR1 |= TIM_CR1_CEN;
}

void Hw_Init(void) {
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();
  __HAL_RCC_GPIOC_CLK_ENABLE();
  __HAL_RCC_TIM1_CLK_ENABLE();
  __HAL_RCC_TIM2_CLK_ENABLE();
  __HAL_RCC_TIM3_CLK_ENABLE();
  __HAL_RCC_TIM4_CLK_ENABLE();
  __HAL_RCC_TIM9_CLK_ENABLE();
  __HAL_RCC_TIM10_CLK_ENABLE();
  __HAL_RCC_TIM11_CLK_ENABLE();

  // PWM timers run at 0 % before their pins are connected
  pwmInit(TIM9, true);
  pwmInit(TIM10, false);
  pwmInit(TIM11, false);
  altPin(GPIOA, GPIO_PIN_2 | GPIO_PIN_3, GPIO_PULLDOWN, GPIO_AF3_TIM9);
  altPin(GPIOB, GPIO_PIN_8, GPIO_PULLDOWN, GPIO_AF3_TIM10);
  altPin(GPIOB, GPIO_PIN_9, GPIO_PULLDOWN, GPIO_AF3_TIM11);

  GPIO_InitTypeDef g = {0};
  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_12 | GPIO_PIN_13 | GPIO_PIN_14 | GPIO_PIN_15, GPIO_PIN_RESET);
  g.Pin = GPIO_PIN_12 | GPIO_PIN_13 | GPIO_PIN_14 | GPIO_PIN_15;
  g.Mode = GPIO_MODE_OUTPUT_PP;
  g.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOB, &g);

  HAL_GPIO_WritePin(GPIOC, GPIO_PIN_13, GPIO_PIN_SET);   // LED off
  g.Pin = GPIO_PIN_13;
  HAL_GPIO_Init(GPIOC, &g);

  g.Pin = GPIO_PIN_0;                                    // KEY button
  g.Mode = GPIO_MODE_INPUT;
  g.Pull = GPIO_PULLUP;
  HAL_GPIO_Init(GPIOA, &g);

  altPin(GPIOA, GPIO_PIN_15, GPIO_PULLUP, GPIO_AF1_TIM2);
  altPin(GPIOB, GPIO_PIN_3, GPIO_PULLUP, GPIO_AF1_TIM2);
  altPin(GPIOB, GPIO_PIN_4 | GPIO_PIN_5, GPIO_PULLUP, GPIO_AF2_TIM3);
  altPin(GPIOA, GPIO_PIN_8 | GPIO_PIN_9, GPIO_PULLUP, GPIO_AF1_TIM1);
  altPin(GPIOB, GPIO_PIN_6 | GPIO_PIN_7, GPIO_PULLUP, GPIO_AF2_TIM4);
  for (int i = 0; i < WHEELS; i++) encoderInit(enc[i]);
}

uint16_t Hw_Count(int i) { return (uint16_t)enc[i]->CNT; }

void Hw_Pwm(int i, float percent) {
  float p = percent < 0 ? -percent : percent;
  if (!(p <= 100)) p = 0;                                // also rejects NaN
  if (p > 0)
    HAL_GPIO_WritePin(GPIOB, dirPin[i], percent < 0 ? GPIO_PIN_SET : GPIO_PIN_RESET);
  *duty[i] = (uint32_t)(p * PWM_TOP / 100.0f);
}
