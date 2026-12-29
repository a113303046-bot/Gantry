#include "stepper_a4988.h"
#include "stepper_motion.h"
#include "main.h"

#if STEPPER_DEBUG_UART_ENABLE
#include <stdio.h>
extern UART_HandleTypeDef huart2;
#endif

/* Z axis on NUCLEO-F446RE. PB3 is reused from its default SWO role. */
#define A4988_STEP_PORT GPIOA
#define A4988_STEP_PIN GPIO_PIN_8       /* D7, TIM1_CH1 */
#define A4988_DIR_PORT GPIOA
#define A4988_DIR_PIN GPIO_PIN_9        /* D8 */
#define A4988_ENABLE_PORT GPIOB
#define A4988_ENABLE_PIN GPIO_PIN_10    /* D6, active low */
#define A4988_MS1_PIN GPIO_PIN_4        /* PB4, D5 */
#define A4988_MS2_PIN GPIO_PIN_5        /* PB5, D4 */
#define A4988_MS3_PIN GPIO_PIN_3        /* PB3, D3 */

static StepperMotion z;
static const StepperHardware hardware = {
  .timer = TIM1,
  .irq = TIM1_CC_IRQn,
  .dir_port = A4988_DIR_PORT,
  .dir_pin = A4988_DIR_PIN,
  .enable_port = A4988_ENABLE_PORT,
  .enable_pin = A4988_ENABLE_PIN,
  .limit_active = Stepper_IsLimitActiveForDirection
};

#if STEPPER_DEBUG_UART_ENABLE
static char debug_tx_buffer[128];
static volatile uint8_t debug_tx_busy;
static uint32_t debug_last_ms;
static void Stepper_DebugPoll(uint32_t now_ms);
#endif

Stepper_LimitStatus_t Stepper_GetLimitStatus(uint8_t dir_high)
{
  Stepper_LimitStatus_t status;
  if ((dir_high != 0U) == (GANTRY_UP_DIR_HIGH != 0U))
  {
    status.level = HAL_GPIO_ReadPin(LIMIT_TOP_GPIO_Port, LIMIT_TOP_Pin);
    status.pressed = (status.level == LIMIT_TOP_PRESSED_STATE);
  }
  else
  {
    status.level = HAL_GPIO_ReadPin(LIMIT_BOTTOM_GPIO_Port, LIMIT_BOTTOM_Pin);
    status.pressed = (status.level == LIMIT_BOTTOM_PRESSED_STATE);
  }
  return status;
}

uint8_t Stepper_IsLimitActiveForDirection(uint8_t dir_high)
{
  return Stepper_GetLimitStatus(dir_high).pressed;
}

void Stepper_Init(void)
{
  GPIO_InitTypeDef gpio = {0};

  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();
  __HAL_RCC_TIM1_CLK_ENABLE();

  HAL_GPIO_WritePin(GPIOA, A4988_STEP_PIN | A4988_DIR_PIN, GPIO_PIN_RESET);
  HAL_GPIO_WritePin(A4988_ENABLE_PORT, A4988_ENABLE_PIN, GPIO_PIN_SET);
  HAL_GPIO_WritePin(GPIOB, A4988_MS1_PIN | A4988_MS2_PIN | A4988_MS3_PIN,
                    GPIO_PIN_RESET);

  gpio.Mode = GPIO_MODE_OUTPUT_PP;
  gpio.Pull = GPIO_NOPULL;
  gpio.Speed = GPIO_SPEED_FREQ_LOW;
  gpio.Pin = A4988_DIR_PIN;
  HAL_GPIO_Init(A4988_DIR_PORT, &gpio);

  gpio.Pin = A4988_ENABLE_PIN | A4988_MS1_PIN |
             A4988_MS2_PIN | A4988_MS3_PIN;
  HAL_GPIO_Init(GPIOB, &gpio);

  gpio.Pin = A4988_STEP_PIN;
  gpio.Mode = GPIO_MODE_AF_PP;
  gpio.Pull = GPIO_NOPULL;
  gpio.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
  gpio.Alternate = GPIO_AF1_TIM1;
  HAL_GPIO_Init(A4988_STEP_PORT, &gpio);

  StepperMotion_Init(&z, &hardware, STEPPER_MICROSTEP_FULL);

#if STEPPER_DEBUG_UART_ENABLE
  debug_tx_busy = 0U;
  debug_last_ms = HAL_GetTick();
#endif

  HAL_GPIO_WritePin(A4988_ENABLE_PORT, A4988_ENABLE_PIN, GPIO_PIN_RESET);
}

HAL_StatusTypeDef Stepper_SetStepAngleDeg(float angle_deg)
{
  if (z.motion_active != 0U)
  {
    return HAL_BUSY;
  }
  if (!StepperMotion_ValidSpeed(angle_deg, z.microstep_factor, z.target_speed_rpm))
  {
    return HAL_ERROR;
  }

  z.step_angle_deg = angle_deg;
  return HAL_OK;
}

HAL_StatusTypeDef Stepper_SetMicrostep(Stepper_Microstep_t microstep)
{
  GPIO_PinState ms1 = GPIO_PIN_RESET;
  GPIO_PinState ms2 = GPIO_PIN_RESET;
  GPIO_PinState ms3 = GPIO_PIN_RESET;

  if (z.motion_active != 0U)
  {
    return HAL_BUSY;
  }

  switch (microstep)
  {
    case STEPPER_MICROSTEP_FULL:
      break;
    case STEPPER_MICROSTEP_HALF:
      ms1 = GPIO_PIN_SET;
      break;
    case STEPPER_MICROSTEP_QUARTER:
      ms2 = GPIO_PIN_SET;
      break;
    case STEPPER_MICROSTEP_EIGHTH:
      ms1 = GPIO_PIN_SET;
      ms2 = GPIO_PIN_SET;
      break;
    case STEPPER_MICROSTEP_SIXTEENTH:
      ms1 = GPIO_PIN_SET;
      ms2 = GPIO_PIN_SET;
      ms3 = GPIO_PIN_SET;
      break;
    default:
      return HAL_ERROR;
  }

  if (!StepperMotion_ValidSpeed(z.step_angle_deg, microstep, z.target_speed_rpm))
  {
    return HAL_ERROR;
  }

  /* Change MS pins only while STEP is idle and the bridge is disabled. */
  HAL_GPIO_WritePin(A4988_ENABLE_PORT, A4988_ENABLE_PIN, GPIO_PIN_SET);
  HAL_GPIO_WritePin(GPIOB, A4988_MS1_PIN, ms1);
  HAL_GPIO_WritePin(GPIOB, A4988_MS2_PIN, ms2);
  HAL_GPIO_WritePin(GPIOB, A4988_MS3_PIN, ms3);
  z.microstep_factor = microstep;
  HAL_GPIO_WritePin(A4988_ENABLE_PORT, A4988_ENABLE_PIN, GPIO_PIN_RESET);

  return HAL_OK;
}

HAL_StatusTypeDef Stepper_SetStartSpeed(float rpm)
{
  if (z.motion_active != 0U)
  {
    return HAL_BUSY;
  }
  if (!(rpm > 0.0f) || (rpm > 10000.0f))
  {
    return HAL_ERROR;
  }

  z.start_speed_rpm = rpm;
  return HAL_OK;
}

HAL_StatusTypeDef Stepper_SetSpeed(float rpm)
{
  return StepperMotion_SetSpeed(&z, rpm);
}

HAL_StatusTypeDef Stepper_SetAcceleration(float rpm_per_second)
{
  if (z.motion_active != 0U)
  {
    return HAL_BUSY;
  }
  if (!(rpm_per_second > 0.0f) || (rpm_per_second > 100000.0f))
  {
    return HAL_ERROR;
  }

  z.max_acceleration_rpm_s = rpm_per_second;
  return HAL_OK;
}

HAL_StatusTypeDef Stepper_SetDeceleration(float rpm_per_second)
{
  if (z.motion_active != 0U)
  {
    return HAL_BUSY;
  }
  if (!(rpm_per_second > 0.0f) || (rpm_per_second > 100000.0f))
  {
    return HAL_ERROR;
  }

  z.max_deceleration_rpm_s = rpm_per_second;
  return HAL_OK;
}

HAL_StatusTypeDef Stepper_SetJerk(float rpm_per_second_squared)
{
  if (z.motion_active != 0U)
  {
    return HAL_BUSY;
  }
  if (!(rpm_per_second_squared > 0.0f) ||
      (rpm_per_second_squared > 1000000.0f))
  {
    return HAL_ERROR;
  }

  z.max_jerk_rpm_s2 = rpm_per_second_squared;
  return HAL_OK;
}

HAL_StatusTypeDef Stepper_MoveSteps(int32_t full_steps)
{
  return StepperMotion_MoveSteps(&z, full_steps, 1U);
}

HAL_StatusTypeDef Stepper_MoveAngle(float angle_deg)
{
  float magnitude_deg;
  float pulse_count_f;
  uint32_t pulses;

  if (!(angle_deg > 0.0f) && !(angle_deg < 0.0f))
  {
    return HAL_ERROR;
  }

  magnitude_deg = (angle_deg < 0.0f) ? -angle_deg : angle_deg;
  pulse_count_f = (magnitude_deg / z.step_angle_deg) * z.microstep_factor;
  if ((pulse_count_f < 0.5f) || (pulse_count_f > 4294967040.0f))
  {
    return HAL_ERROR;
  }
  pulses = (uint32_t)(pulse_count_f + 0.5f);

  return StepperMotion_Start(&z, (angle_deg > 0.0f) ? 1U : 0U, pulses);
}

HAL_StatusTypeDef Stepper_RunContinuous(uint8_t dir_high)
{
  return StepperMotion_Start(&z, dir_high, 0U);
}

void Stepper_Stop(void)
{
  StepperMotion_Stop(&z);
}

void Stepper_EmergencyStop(void)
{
  StepperMotion_EmergencyStop(&z);
}

uint8_t Stepper_IsBusy(void)
{
  return z.motion_active;
}

Stepper_State_t Stepper_GetState(void)
{
  return z.motion_state;
}

void Stepper_GetTelemetry(Stepper_Telemetry_t *telemetry)
{
  StepperMotion_GetTelemetry(&z, telemetry);
}

void Stepper_Update(void)
{
  StepperMotion_Update(&z);
#if STEPPER_DEBUG_UART_ENABLE
  Stepper_DebugPoll(HAL_GetTick());
#endif
}

void Stepper_TIM1_CC_IRQHandler(void)
{
  StepperMotion_OnPulse(&z);
}

#if STEPPER_DEBUG_UART_ENABLE
static void Stepper_DebugPoll(uint32_t now_ms)
{
  Stepper_Telemetry_t telemetry;
  uint32_t target_rpm_x10;
  uint32_t command_rpm_x10;
  int32_t acceleration_rpm_s_x10;
  int length;

  if (((now_ms - debug_last_ms) < 200U) || (debug_tx_busy != 0U))
  {
    return;
  }
  debug_last_ms = now_ms;
  Stepper_GetTelemetry(&telemetry);

  target_rpm_x10 = (uint32_t)(telemetry.target_rpm * 10.0f + 0.5f);
  command_rpm_x10 = (uint32_t)(telemetry.command_rpm * 10.0f + 0.5f);
  acceleration_rpm_s_x10 = (int32_t)(telemetry.acceleration_rpm_s * 10.0f);
  length = snprintf(debug_tx_buffer, sizeof(debug_tx_buffer),
                    "%lu,%lu,%ld,%lu,%lu,%lu,%u\r\n",
                    (unsigned long)target_rpm_x10,
                    (unsigned long)command_rpm_x10,
                    (long)acceleration_rpm_s_x10,
                    (unsigned long)telemetry.step_frequency_hz,
                    (unsigned long)telemetry.completed_pulses,
                    (unsigned long)telemetry.remaining_pulses,
                    (unsigned int)telemetry.state);
  if ((length > 0) && ((size_t)length < sizeof(debug_tx_buffer)))
  {
    debug_tx_busy = 1U;
    if (HAL_UART_Transmit_IT(&huart2, (uint8_t *)debug_tx_buffer,
                             (uint16_t)length) != HAL_OK)
    {
      debug_tx_busy = 0U;
    }
  }
}

void Stepper_UART_TxCpltCallback(UART_HandleTypeDef *huart)
{
  if ((huart != NULL) && (huart->Instance == USART2))
  {
    debug_tx_busy = 0U;
  }
}

void HAL_UART_TxCpltCallback(UART_HandleTypeDef *huart)
{
  Stepper_UART_TxCpltCallback(huart);
}
#endif
