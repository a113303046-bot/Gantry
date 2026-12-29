/*
 * Host build from the repository root with a C11 compiler:
 * cc -std=c11 -Itests/hal -ICore/Inc tests/test_gantry.c Core/Src/stepper_motion.c
 *   Core/Src/stepper_a4988.c Core/Src/x_motor.c Core/Src/y_motor.c Core/Src/gantry_console.c
 *   Core/Src/stm32f4xx_it.c -o test_gantry
 */
#include "main.h"
#include "gantry_console.h"
#include "stepper_a4988.h"
#include "stm32f4xx_it.h"
#include "x_motor.h"
#include "y_motor.h"

#include <assert.h>
#include <stdio.h>
#include <string.h>

TIM_TypeDef timer1, timer3, timer4;
GPIO_TypeDef port_a, port_b, port_c;
UART_HandleTypeDef huart2;
uint32_t tick, mask;
static uint8_t *rx;
static char output[1024];
static uint8_t x_step_configured;
static uint8_t y_step_configured;

void HAL_GPIO_Init(GPIO_TypeDef *port, GPIO_InitTypeDef *gpio)
{
  if ((port == GPIOB) && (gpio->Pin == GPIO_PIN_6))
  {
    assert(gpio->Mode == GPIO_MODE_AF_PP && gpio->Alternate == GPIO_AF2_TIM4);
    x_step_configured = 1;
  }
  if ((port == GPIOC) && (gpio->Pin == GPIO_PIN_6))
  {
    assert(gpio->Mode == GPIO_MODE_AF_PP && gpio->Alternate == GPIO_AF2_TIM3);
    y_step_configured = 1;
  }
}

GPIO_PinState HAL_GPIO_ReadPin(GPIO_TypeDef *port, uint16_t pin)
{
  return (port->pins & pin) ? GPIO_PIN_SET : GPIO_PIN_RESET;
}

void HAL_GPIO_WritePin(GPIO_TypeDef *port, uint16_t pin, GPIO_PinState state)
{
  if (state) port->pins |= pin;
  else port->pins &= ~(uint32_t)pin;
}

HAL_StatusTypeDef HAL_UART_Receive_IT(UART_HandleTypeDef *uart, uint8_t *data, uint16_t len)
{
  assert(uart == &huart2 && len == 1U);
  rx = data;
  return HAL_OK;
}

HAL_StatusTypeDef HAL_UART_Transmit_IT(UART_HandleTypeDef *uart, uint8_t *data, uint16_t len)
{
  assert(uart == &huart2 && len < sizeof(output));
  memcpy(output, data, len);
  output[len] = '\0';
  return HAL_OK;
}

static void Send(const char *command)
{
  output[0] = '\0';
  while (*command)
  {
    *rx = (uint8_t)*command++;
    HAL_UART_RxCpltCallback(&huart2);
  }
  GantryConsole_Update();
  assert(mask == 0U);
}

static void Pulse(TIM_TypeDef *timer)
{
  assert((timer->CR1 & TIM_CR1_CEN) && (timer->DIER & TIM_DIER_CC1IE));
  assert(timer->CCR1 == (timer->ARR + 1U) / 2U);
  timer->SR = TIM_SR_CC1IF;
  if (timer == TIM4) TIM4_IRQHandler();
  else if (timer == TIM3) TIM3_IRQHandler();
  else TIM1_CC_IRQHandler();
  assert(!(timer->SR & TIM_SR_CC1IF));
  ++tick;
  Stepper_Update();
  XMotor_Update();
  YMotor_Update();
}

static void AssertIdle(void)
{
  assert(!XMotor_IsBusy() && !YMotor_IsBusy() && !Stepper_IsBusy());
  assert(!((TIM1->CR1 | TIM3->CR1 | TIM4->CR1) & TIM_CR1_CEN));
  assert(!(TIM1->CCR1 | TIM3->CCR1 | TIM4->CCR1));
}

static void Assert100Rpm(TIM_TypeDef *timer)
{
  /* 84 MHz timer clock, 200 full steps/rev and 16 microsteps/full step. */
  assert(timer->CR1 & TIM_CR1_CEN);
  assert((timer->PSC + 1U) * (timer->ARR + 1U) == 15750U);
  assert(timer->CCR1 == (timer->ARR + 1U) / 2U);
}

static void TestAxisCommands(void)
{
  Send("x");
  AssertIdle(); /* no Enter */
  Send("\r\n");
  assert(XMotor_IsBusy() && !YMotor_IsBusy() && !Stepper_IsBusy());
  assert(XMotor_GetStatus().direction == X_MOTOR_RIGHT);
  Assert100Rpm(TIM4);
  for (int i = 0; i < 100; ++i) Pulse(TIM4);
  Assert100Rpm(TIM4);
  Send(u8"停止\r\n");
  AssertIdle();
  Send("Y\n");
  assert(!XMotor_IsBusy() && YMotor_IsBusy() && !Stepper_IsBusy());
  assert(YMotor_GetStatus().direction == Y_MOTOR_FRONT);
  Assert100Rpm(TIM3);
  Send("stop\r");
  AssertIdle();
  Send("z\r");
  assert(!XMotor_IsBusy() && !YMotor_IsBusy() && Stepper_IsBusy());
  assert((TIM1->PSC + 1U) * (TIM1->ARR + 1U) == 787500U); /* 2 RPM */
  assert(HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_9) == GANTRY_UP_DIR_HIGH);
  Send("!");
  AssertIdle();

  Send(u8"X軸啟動\rY啟動\rZSTART\r");
  Assert100Rpm(TIM4);
  Assert100Rpm(TIM3);
  assert(Stepper_IsBusy());
  Send(u8"X軸停止\r");
  assert(!XMotor_IsBusy() && YMotor_IsBusy() && Stepper_IsBusy());
  Send("STOP Y\rZ STOP\r");
  AssertIdle();
  Send("START X\r");
  Assert100Rpm(TIM4);
  Send("XSTOP\r");
  AssertIdle();
  Send("X-\rY-\rZ-\r");
  assert(XMotor_GetStatus().direction == X_MOTOR_LEFT);
  assert(YMotor_GetStatus().direction == Y_MOTOR_BACK);
  assert(HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_9) != GANTRY_UP_DIR_HIGH);
  Assert100Rpm(TIM4);
  Assert100Rpm(TIM3);
  port_a.pins ^= GPIO_PIN_4 | GPIO_PIN_1;
  port_c.pins ^= GPIO_PIN_11;
  Pulse(TIM1);
  Pulse(TIM4);
  Pulse(TIM3);
  AssertIdle();
  Send("");
  assert(strstr(output, "LEFT LIMIT") && strstr(output, "BACK LIMIT") &&
         strstr(output, "BOTTOM LIMIT"));
  Send("X-\rY-\rZ-\r");
  AssertIdle();
  port_a.pins ^= GPIO_PIN_4 | GPIO_PIN_1;
  port_c.pins ^= GPIO_PIN_11;
  tick += 1000;
  Send("STATUS\r");
  AssertIdle(); /* release does not restart any motor */

  /* Slow settings still fit the 16-bit timer. A new start restores 100 RPM. */
  assert(XMotor_SetSpeed(0.31f) == HAL_OK);
  Send("XSTART\r");
  assert(TIM4->PSC == 83U && TIM4->ARR <= UINT16_MAX && TIM4->ARR > 60000U);
  Send("STOP\r");
  assert(XMotor_SetSpeed(X_START_RPM) == HAL_OK);
  Send("X START\r");
  Assert100Rpm(TIM4);
  Send("STOP\r");
  AssertIdle();
}

static void TestY(void)
{
  assert(y_step_configured && (GPIOC->pins & GPIO_PIN_5));
  assert(!YMotor_IsBusy() && TIM3->PSC == 41U && !TIM3->CCR1 && !TIM3->BDTR);
  assert(YMotor_MoveSteps(INT32_MIN) == HAL_ERROR);
  Send("YSTEP 0\rYSTEP 1.2\rYSTEP 12junk\rYSTEP 999999999999\r");
  assert(!YMotor_IsBusy() && (GPIOC->pins & GPIO_PIN_5));
  Send("ystep +1\r\n");
  Assert100Rpm(TIM3);
  assert(YMotor_IsBusy() && !XMotor_IsBusy() && !Stepper_IsBusy());
  assert(!(GPIOC->pins & GPIO_PIN_5) && (GPIOA->pins & GPIO_PIN_10));
  assert(HAL_GPIO_ReadPin(GPIOC, GPIO_PIN_8) == Y_FRONT_DIR_HIGH);
  Send("BACK\r");
  assert(strstr(output, "Y BUSY") && YMotor_GetStatus().direction == Y_MOTOR_FRONT);
  for (int i = 0; i < 16; ++i) Pulse(TIM3);
  Send("");
  assert(!YMotor_IsBusy() && !TIM3->CCR1 && !(GPIOC->pins & GPIO_PIN_5));
  assert(strstr(output, "Y MOVE COMPLETE") && strstr(output, "PULSES=16"));
  Send("YSTEP -2\r");
  assert(HAL_GPIO_ReadPin(GPIOC, GPIO_PIN_8) != Y_FRONT_DIR_HIGH);
  for (int i = 0; i < 32; ++i) Pulse(TIM3);
  assert(!YMotor_IsBusy() && YMotor_GetStatus().completed_pulses == 32U);
}

static void TestYLimits(void)
{
  Send("RIGHT\rUP\rFRONT\r");
  HAL_GPIO_WritePin(GPIOC, GPIO_PIN_10, Y_LIMIT_FRONT_PRESSED_STATE);
  Pulse(TIM3);
  Send("");
  assert(!YMotor_IsBusy() && XMotor_IsBusy() && Stepper_IsBusy());
  assert(YMotor_GetStatus().limit_hit && strstr(output, "FRONT LIMIT"));
  Send("YSTEP 1\r");
  assert(!YMotor_IsBusy() && strstr(output, "Y BLOCKED"));
  Send("BACK\rSTATUS\r");
  assert(strstr(output, "Y RUNNING DIR=BACK") && strstr(output, "FRONT(PC10)=PRESSED"));
  Pulse(TIM3);
  port_c.pins ^= GPIO_PIN_10;
  HAL_GPIO_WritePin(GPIOC, GPIO_PIN_11, Y_LIMIT_BACK_PRESSED_STATE);
  Pulse(TIM3);
  assert(!YMotor_IsBusy() && YMotor_Run(Y_MOTOR_BACK) == HAL_ERROR);
  Send("FRONT\r");
  assert(YMotor_IsBusy() && !YMotor_GetStatus().limit_hit);
  port_c.pins ^= GPIO_PIN_11;
  Send("YSTOP\r");
  assert(!YMotor_IsBusy() && XMotor_IsBusy() && Stepper_IsBusy());
  assert(!(GPIOC->pins & GPIO_PIN_5));
  Send("FRONT\r!");
  assert(!YMotor_IsBusy() && !XMotor_IsBusy() && !Stepper_IsBusy());
}

static void TestMoves(void)
{
  assert(XMotor_MoveSteps(0) == HAL_ERROR);
  assert(XMotor_MoveSteps(INT32_MIN) == HAL_ERROR);
  assert(XMotor_SetSpeed(0.0f) == HAL_ERROR);
  assert(XMotor_SetSpeed(500.0f) == HAL_ERROR);
  Send("XSTEP 0\rXSTEP -\rXSTEP 1.5\rXSTEP 1junk\rXSTEP 999999999999\r");
  assert(!XMotor_IsBusy() && (GPIOA->pins & GPIO_PIN_10));
  Send("xstep +10\r\n");
  Assert100Rpm(TIM4);
  assert(XMotor_IsBusy() && !Stepper_IsBusy());
  assert(!(GPIOA->pins & GPIO_PIN_10));
  assert(HAL_GPIO_ReadPin(GPIOC, GPIO_PIN_7) == X_RIGHT_DIR_HIGH);
  assert(XMotor_SetSpeed(1.0f) == HAL_BUSY);
  Send("LEFT\r");
  assert(strstr(output, "BUSY") && XMotor_GetStatus().direction == X_MOTOR_RIGHT);
  for (int i = 0; i < 160; ++i) Pulse(TIM4);
  assert(!XMotor_IsBusy() && TIM4->CCR1 == 0U && !(TIM4->CR1 & TIM_CR1_CEN));
  Send("");
  assert(strstr(output, "X MOVE COMPLETE") && strstr(output, "PULSES=160"));
  Send("XSTEP -1\n");
  assert(HAL_GPIO_ReadPin(GPIOC, GPIO_PIN_7) != X_RIGHT_DIR_HIGH);
  for (int i = 0; i < 16; ++i) Pulse(TIM4);
  assert(!XMotor_IsBusy() && XMotor_GetStatus().completed_pulses == 16U);
}

static void TestLimits(void)
{
  Send("UP\rRIGHT\r");
  Pulse(TIM1);
  Pulse(TIM4);
  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_0, X_LIMIT_RIGHT_PRESSED_STATE);
  Pulse(TIM4);
  assert(!XMotor_IsBusy() && Stepper_IsBusy());
  assert(XMotor_GetStatus().limit_hit && XMotor_GetStatus().completed_pulses == 2U);
  Send("");
  assert(strstr(output, "RIGHT LIMIT"));
  Send("XSTEP 1\r");
  assert(!XMotor_IsBusy() && strstr(output, "BLOCKED"));
  Send("LEFT\r");
  Pulse(TIM4);
  assert(!XMotor_GetStatus().limit_hit);
  port_b.pins ^= GPIO_PIN_0;
  port_a.pins &= ~LIMIT_TOP_Pin;
  Pulse(TIM1);
  assert(!Stepper_IsBusy() && XMotor_IsBusy());
  Send("DOWN\r");
  Pulse(TIM1);
  HAL_GPIO_WritePin(GPIOA, GPIO_PIN_4, X_LIMIT_LEFT_PRESSED_STATE);
  Pulse(TIM4);
  assert(!XMotor_IsBusy() && Stepper_IsBusy());
  assert(XMotor_Run(X_MOTOR_LEFT) == HAL_ERROR);
  Send("RIGHT\r");
  assert(XMotor_IsBusy());
  port_a.pins ^= GPIO_PIN_4;
  port_a.pins |= LIMIT_TOP_Pin;
  Send("STATUS\r");
  assert(strstr(output, "Z RUNNING DIR=DOWN PULSES=1"));
  assert(strstr(output, "X RUNNING DIR=RIGHT PULSES=0"));
}

static void TestStops(void)
{
  Send("XSTOP\r");
  assert(!XMotor_IsBusy() && Stepper_IsBusy());
  Send("RIGHT\rZSTOP\r");
  assert(XMotor_IsBusy() && !Stepper_IsBusy());
  Send("START\r!");
  assert(!XMotor_IsBusy() && !Stepper_IsBusy());
  Send("UP\rLEFT\rFRONT\rSTOP\r");
  assert(!XMotor_IsBusy() && !YMotor_IsBusy() && !Stepper_IsBusy());
  Send("RIGHT\rUP\rBACK\r");
  HAL_UART_ErrorCallback(&huart2);
  Send("");
  assert(!XMotor_IsBusy() && !YMotor_IsBusy() && !Stepper_IsBusy() && strstr(output, "UART RX error"));
  Send("\r");
  assert(Stepper_MoveAngle(-1.8f) == HAL_OK);
  for (int i = 0; i < 16; ++i) Pulse(TIM1);
  assert(!Stepper_IsBusy() && !XMotor_IsBusy());
}

static void TestIndependentTimers(void)
{
  Stepper_Telemetry_t z;
  assert(YMotor_SetSpeed(15.0f) == HAL_OK);
  Send("UP\rRIGHT\rFRONT\r");
  /* Interleave events across a tick wrap with distinct target speeds. */
  for (int i = 0; i < 5000; ++i)
  {
    Pulse(TIM1);
    Pulse(TIM4);
    Pulse(TIM3);
  }
  Stepper_GetTelemetry(&z);
  assert(z.completed_pulses == 5000U && XMotor_GetStatus().completed_pulses == 5000U);
  assert(YMotor_GetStatus().completed_pulses == 5000U);
  assert(TIM3->ARR == 2499U);
  assert(TIM1->ARR == 249U);
  Assert100Rpm(TIM4);
  Send("ZSTOP\r");
  assert(Stepper_MoveSteps(1) == HAL_OK);
  for (int i = 0; i < 15; ++i) Pulse(TIM1);
  Stepper_Stop();
  Stepper_Stop();
  Pulse(TIM1);
  Stepper_GetTelemetry(&z);
  assert(!Stepper_IsBusy() && z.completed_pulses == 16U && z.command_rpm == 0.0f);
  Pulse(TIM4);
  assert(XMotor_GetStatus().completed_pulses == 5001U);
  Send("STOP\r");
}

int main(void)
{
  port_a.pins = LIMIT_TOP_Pin | LIMIT_BOTTOM_Pin;
  HAL_GPIO_WritePin(GPIOA, GPIO_PIN_4, (GPIO_PinState)!X_LIMIT_LEFT_PRESSED_STATE);
  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_0, (GPIO_PinState)!X_LIMIT_RIGHT_PRESSED_STATE);
  HAL_GPIO_WritePin(GPIOC, GPIO_PIN_10, (GPIO_PinState)!Y_LIMIT_FRONT_PRESSED_STATE);
  HAL_GPIO_WritePin(GPIOC, GPIO_PIN_11, (GPIO_PinState)!Y_LIMIT_BACK_PRESSED_STATE);
  Stepper_Init();
  assert(Stepper_SetMicrostep(STEPPER_MICROSTEP_SIXTEENTH) == HAL_OK);
  assert(Stepper_SetStartSpeed(Z_START_RPM) == HAL_OK);
  assert(Stepper_SetSpeed(Z_TARGET_RPM) == HAL_OK);
  XMotor_Init();
  YMotor_Init();
  assert(XMotor_SetSpeed(X_START_RPM) == HAL_OK);
  assert(YMotor_SetSpeed(Y_START_RPM) == HAL_OK);
  assert(x_step_configured && (GPIOA->pins & GPIO_PIN_10));
  assert(TIM1->PSC == 41U && TIM4->PSC == 41U);
  assert(TIM1->BDTR == TIM_BDTR_MOE && TIM4->BDTR == 0U);
  assert(!XMotor_IsBusy() && !Stepper_IsBusy() && !TIM4->CCR1 && !TIM1->CCR1);
  assert(GantryConsole_Init() == HAL_OK);
  assert(strstr(output, "XSTEP") && strstr(output, "YSTEP") && strstr(output, "STATUS"));
  assert(strstr(output, "X=100 Y=100 Z=2"));
  AssertIdle();
  Send("XSTAR\rYx\rZSTEP\rXSTOPx\rX                              1\r");
  AssertIdle();
  TestY();
  TestMoves();
  TestYLimits();
  TestLimits();
  TestStops();
  TestAxisCommands();
  tick = UINT32_MAX - 400U;
  TestIndependentTimers();
  puts("PASS: boot idle, X/Y 100 RPM, Z 2-150 RPM, commands, pulse counts, limits and stops");
  return 0;
}
