#include "stepper_a4988.h"
#include "main.h"

#if STEPPER_DEBUG_UART_ENABLE
#include <stdio.h>
extern UART_HandleTypeDef huart2;
#endif

/* Existing NUCLEO-F446RE wiring. PB3 is reused from its default SWO role. */
#define A4988_STEP_PORT GPIOA
#define A4988_STEP_PIN GPIO_PIN_8       /* D7, TIM1_CH1 */
#define A4988_DIR_PORT GPIOA
#define A4988_DIR_PIN GPIO_PIN_9        /* D8 */
#define A4988_ENABLE_PORT GPIOB
#define A4988_ENABLE_PIN GPIO_PIN_10    /* D6, active low */
#define A4988_MS1_PIN GPIO_PIN_4        /* PB4, D5 */
#define A4988_MS2_PIN GPIO_PIN_5        /* PB5, D4 */
#define A4988_MS3_PIN GPIO_PIN_3        /* PB3, D3 */

/* SystemClock_Config: HCLK=84 MHz, APB2 divider=1, TIM1 clock=84 MHz. */
#define STEPPER_TIM1_CLOCK_HZ 84000000UL
#define STEPPER_TIMER_TICK_HZ 1000000UL
#define STEPPER_TIM1_PRESCALER ((STEPPER_TIM1_CLOCK_HZ / STEPPER_TIMER_TICK_HZ) - 1U)
#define STEPPER_MIN_PULSE_HZ 16U        /* 16-bit ARR limit at a 1 MHz tick */
#define STEPPER_MAX_PULSE_HZ 20000U
#define STEPPER_UPDATE_MAX_DT_S 0.010f

static float step_angle_deg = 1.8f;
static float microstep_factor = 1.0f;
static float start_speed_rpm = 2.0f;
static float target_speed_rpm = 30.0f;
static float max_acceleration_rpm_s = 20.0f;
static float max_deceleration_rpm_s = 20.0f;
static float max_jerk_rpm_s2 = 100.0f;

static volatile Stepper_State_t motion_state = STEPPER_STATE_IDLE;
static volatile uint8_t motion_active;
static volatile uint8_t stop_requested;
static volatile uint8_t continuous_mode;
static volatile uint8_t stop_mode;
static volatile uint32_t target_pulses;
static volatile uint32_t completed_pulses;
static volatile uint32_t stop_pulses_remaining;
static volatile uint32_t pending_period_ticks;
static volatile uint8_t pending_period_valid;
static volatile uint8_t current_dir_high;

/* Motion quantities use full-step equivalents, independent of microstep mode. */
static float current_rate_steps_s;
static float current_accel_steps_s2;
static float peak_rate_steps_s;
static uint32_t last_update_ms;

#if STEPPER_DEBUG_UART_ENABLE
static char debug_tx_buffer[128];
static volatile uint8_t debug_tx_busy;
static uint32_t debug_last_ms;
static void Stepper_DebugPoll(uint32_t now_ms);
#endif

static float Stepper_StepsPerRpm(void)
{
  return 6.0f / step_angle_deg;
}

static float Stepper_MinRateStepsPerSecond(void)
{
  return (float)STEPPER_MIN_PULSE_HZ / microstep_factor;
}

static float Stepper_StoppingDistanceSteps(void)
{
  const float steps_per_rpm = Stepper_StepsPerRpm();
  const float decel = max_deceleration_rpm_s * steps_per_rpm;
  const float jerk = max_jerk_rpm_s2 * steps_per_rpm;
  const float speed = current_rate_steps_s;
  float positive_accel = current_accel_steps_s2;
  float jerk_ramp_time;

  if (positive_accel < 0.0f)
  {
    positive_accel = 0.0f;
  }

  jerk_ramp_time = (positive_accel + decel) / jerk;

  /* Conservative jerk-aware stopping estimate, in full-step equivalents. */
  return (speed * speed) / (2.0f * decel) +
         speed * jerk_ramp_time +
         (decel * decel * decel) / (jerk * jerk) + 1.0f;
}

static float Stepper_RequiredDistance(float peak_rate,
                                      float start_rate,
                                      float accel,
                                      float decel,
                                      float jerk)
{
  float accel_distance = 0.0f;

  if (peak_rate > start_rate)
  {
    accel_distance = ((peak_rate * peak_rate) -
                      (start_rate * start_rate)) / (2.0f * accel);
  }

  return accel_distance +
         (peak_rate * peak_rate) / (2.0f * decel) +
         (peak_rate * (accel + decel) / jerk) +
         ((accel * accel * accel) + (decel * decel * decel)) /
           (jerk * jerk) +
         1.0f;
}

static float Stepper_PlanFeasiblePeak(float distance_steps,
                                      float requested_peak,
                                      float start_rate)
{
  const float steps_per_rpm = Stepper_StepsPerRpm();
  const float accel = max_acceleration_rpm_s * steps_per_rpm;
  const float decel = max_deceleration_rpm_s * steps_per_rpm;
  const float jerk = max_jerk_rpm_s2 * steps_per_rpm;
  float low = start_rate;
  float high = requested_peak;
  uint32_t iteration;

  if (high <= low)
  {
    return low;
  }

  if (Stepper_RequiredDistance(high, start_rate, accel, decel, jerk) <= distance_steps)
  {
    return high;
  }

  /* Binary search a peak that fits both jerk-limited ramps in short moves. */
  for (iteration = 0U; iteration < 24U; ++iteration)
  {
    const float middle = (low + high) * 0.5f;
    if (Stepper_RequiredDistance(middle, start_rate, accel, decel, jerk) <= distance_steps)
    {
      low = middle;
    }
    else
    {
      high = middle;
    }
  }

  return low;
}

static uint32_t Stepper_PulseHzFromRate(float rate_steps_s)
{
  float pulse_rate = rate_steps_s * microstep_factor;

  if (pulse_rate < (float)STEPPER_MIN_PULSE_HZ)
  {
    pulse_rate = (float)STEPPER_MIN_PULSE_HZ;
  }
  if (pulse_rate > (float)STEPPER_MAX_PULSE_HZ)
  {
    pulse_rate = (float)STEPPER_MAX_PULSE_HZ;
  }

  return (uint32_t)(pulse_rate + 0.5f);
}

static uint32_t Stepper_PeriodTicksFromPulseHz(uint32_t pulse_hz)
{
  uint32_t period_ticks = STEPPER_TIMER_TICK_HZ / pulse_hz;

  if (period_ticks < 4U)
  {
    period_ticks = 4U;
  }
  return period_ticks;
}

static void Stepper_ApplyPeriodFromIsr(uint32_t period_ticks)
{
  /* ARR and CCR are both preloaded; both take effect together at next update. */
  TIM1->ARR = period_ticks - 1U;
  TIM1->CCR1 = period_ticks / 2U;
}

static void Stepper_StopTimerFromIsr(void)
{
  TIM1->DIER &= ~TIM_DIER_CC1IE;
  TIM1->CR1 &= ~TIM_CR1_CEN;
  TIM1->CCR1 = 0U;
  TIM1->EGR = TIM_EGR_UG;
  TIM1->CNT = 0U;
  TIM1->SR = 0U;
  pending_period_valid = 0U;
  stop_pulses_remaining = 0U;
  continuous_mode = 0U;
  stop_mode = 0U;
  motion_active = 0U;
}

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

  /* Edge-aligned PWM1, CH1 active high, 50% duty and buffered ARR/CCR. */
  TIM1->CR1 = TIM_CR1_ARPE;
  TIM1->PSC = STEPPER_TIM1_PRESCALER;
  TIM1->ARR = 62499U;
  TIM1->CCR1 = 0U;
  TIM1->CCMR1 = TIM_CCMR1_OC1M_1 |
                TIM_CCMR1_OC1M_2 |
                TIM_CCMR1_OC1PE;
  TIM1->CCER = TIM_CCER_CC1E;
  TIM1->BDTR = TIM_BDTR_MOE;
  TIM1->DIER = 0U;
  TIM1->EGR = TIM_EGR_UG;
  TIM1->SR = 0U;

  HAL_NVIC_SetPriority(TIM1_CC_IRQn, 0U, 0U);
  HAL_NVIC_ClearPendingIRQ(TIM1_CC_IRQn);
  HAL_NVIC_EnableIRQ(TIM1_CC_IRQn);

#if STEPPER_DEBUG_UART_ENABLE
  debug_tx_busy = 0U;
  debug_last_ms = HAL_GetTick();
#endif

  target_pulses = 0U;
  completed_pulses = 0U;
  stop_pulses_remaining = 0U;
  pending_period_ticks = 0U;
  pending_period_valid = 0U;
  motion_active = 0U;
  stop_requested = 0U;
  continuous_mode = 0U;
  stop_mode = 0U;
  current_dir_high = 0U;
  motion_state = STEPPER_STATE_IDLE;
  current_rate_steps_s = 0.0f;
  current_accel_steps_s2 = 0.0f;
  last_update_ms = HAL_GetTick();

  /* Default hardware mode is full step; caller may select another while idle. */
  microstep_factor = 1.0f;
  HAL_GPIO_WritePin(A4988_ENABLE_PORT, A4988_ENABLE_PIN, GPIO_PIN_RESET);
}

HAL_StatusTypeDef Stepper_SetStepAngleDeg(float angle_deg)
{
  if (motion_active != 0U)
  {
    return HAL_BUSY;
  }
  if (!(angle_deg > 0.0f) || (angle_deg > 360.0f) ||
      ((target_speed_rpm * (6.0f / angle_deg) * microstep_factor) <
       (float)STEPPER_MIN_PULSE_HZ) ||
      ((target_speed_rpm * (6.0f / angle_deg) * microstep_factor) >
       (float)STEPPER_MAX_PULSE_HZ))
  {
    return HAL_ERROR;
  }

  step_angle_deg = angle_deg;
  return HAL_OK;
}

HAL_StatusTypeDef Stepper_SetMicrostep(Stepper_Microstep_t microstep)
{
  GPIO_PinState ms1 = GPIO_PIN_RESET;
  GPIO_PinState ms2 = GPIO_PIN_RESET;
  GPIO_PinState ms3 = GPIO_PIN_RESET;
  float factor;

  if (motion_active != 0U)
  {
    return HAL_BUSY;
  }

  switch (microstep)
  {
    case STEPPER_MICROSTEP_FULL:
      factor = 1.0f;
      break;
    case STEPPER_MICROSTEP_HALF:
      factor = 2.0f;
      ms1 = GPIO_PIN_SET;
      break;
    case STEPPER_MICROSTEP_QUARTER:
      factor = 4.0f;
      ms2 = GPIO_PIN_SET;
      break;
    case STEPPER_MICROSTEP_EIGHTH:
      factor = 8.0f;
      ms1 = GPIO_PIN_SET;
      ms2 = GPIO_PIN_SET;
      break;
    case STEPPER_MICROSTEP_SIXTEENTH:
      factor = 16.0f;
      ms1 = GPIO_PIN_SET;
      ms2 = GPIO_PIN_SET;
      ms3 = GPIO_PIN_SET;
      break;
    default:
      return HAL_ERROR;
  }

  if (((target_speed_rpm * Stepper_StepsPerRpm() * factor) <
       (float)STEPPER_MIN_PULSE_HZ) ||
      ((target_speed_rpm * Stepper_StepsPerRpm() * factor) >
       (float)STEPPER_MAX_PULSE_HZ))
  {
    return HAL_ERROR;
  }

  /* Change MS pins only while STEP is idle and the bridge is disabled. */
  HAL_GPIO_WritePin(A4988_ENABLE_PORT, A4988_ENABLE_PIN, GPIO_PIN_SET);
  HAL_GPIO_WritePin(GPIOB, A4988_MS1_PIN, ms1);
  HAL_GPIO_WritePin(GPIOB, A4988_MS2_PIN, ms2);
  HAL_GPIO_WritePin(GPIOB, A4988_MS3_PIN, ms3);
  microstep_factor = factor;
  HAL_GPIO_WritePin(A4988_ENABLE_PORT, A4988_ENABLE_PIN, GPIO_PIN_RESET);

  return HAL_OK;
}

HAL_StatusTypeDef Stepper_SetStartSpeed(float rpm)
{
  if (motion_active != 0U)
  {
    return HAL_BUSY;
  }
  if (!(rpm > 0.0f) || (rpm > 10000.0f))
  {
    return HAL_ERROR;
  }

  start_speed_rpm = rpm;
  return HAL_OK;
}

HAL_StatusTypeDef Stepper_SetSpeed(float rpm)
{
  if (motion_active != 0U)
  {
    return HAL_BUSY;
  }
  if (!(rpm > 0.0f) || (rpm > 10000.0f) ||
      ((rpm * Stepper_StepsPerRpm() * microstep_factor) <
       (float)STEPPER_MIN_PULSE_HZ) ||
      ((rpm * Stepper_StepsPerRpm() * microstep_factor) >
       (float)STEPPER_MAX_PULSE_HZ))
  {
    return HAL_ERROR;
  }

  target_speed_rpm = rpm;
  return HAL_OK;
}

HAL_StatusTypeDef Stepper_SetAcceleration(float rpm_per_second)
{
  if (motion_active != 0U)
  {
    return HAL_BUSY;
  }
  if (!(rpm_per_second > 0.0f) || (rpm_per_second > 100000.0f))
  {
    return HAL_ERROR;
  }

  max_acceleration_rpm_s = rpm_per_second;
  return HAL_OK;
}

HAL_StatusTypeDef Stepper_SetDeceleration(float rpm_per_second)
{
  if (motion_active != 0U)
  {
    return HAL_BUSY;
  }
  if (!(rpm_per_second > 0.0f) || (rpm_per_second > 100000.0f))
  {
    return HAL_ERROR;
  }

  max_deceleration_rpm_s = rpm_per_second;
  return HAL_OK;
}

HAL_StatusTypeDef Stepper_SetJerk(float rpm_per_second_squared)
{
  if (motion_active != 0U)
  {
    return HAL_BUSY;
  }
  if (!(rpm_per_second_squared > 0.0f) ||
      (rpm_per_second_squared > 1000000.0f))
  {
    return HAL_ERROR;
  }

  max_jerk_rpm_s2 = rpm_per_second_squared;
  return HAL_OK;
}

static HAL_StatusTypeDef Stepper_StartPulseMove(uint8_t dir_high,
                                                uint32_t pulses)
{
  float steps_per_rpm = Stepper_StepsPerRpm();
  float start_rate = start_speed_rpm * steps_per_rpm;
  float requested_peak = target_speed_rpm * steps_per_rpm;
  float distance_steps = (float)pulses / microstep_factor;
  float min_rate = Stepper_MinRateStepsPerSecond();
  uint32_t initial_pulse_hz;
  uint32_t period_ticks;
  uint32_t primask;

  if (motion_active != 0U)
  {
    return HAL_BUSY;
  }
  if (pulses == 0U)
  {
    return HAL_ERROR;
  }
  if (Stepper_IsLimitActiveForDirection(dir_high) != 0U)
  {
    return HAL_ERROR;
  }

  if (start_rate < min_rate)
  {
    start_rate = min_rate;
  }
  if (start_rate > requested_peak)
  {
    start_rate = requested_peak;
  }

  peak_rate_steps_s = Stepper_PlanFeasiblePeak(distance_steps,
                                               requested_peak,
                                               start_rate);
  if (peak_rate_steps_s < min_rate)
  {
    peak_rate_steps_s = min_rate;
  }
  if (start_rate > peak_rate_steps_s)
  {
    start_rate = peak_rate_steps_s;
  }
  current_rate_steps_s = start_rate;
  current_accel_steps_s2 = 0.0f;

  primask = __get_PRIMASK();
  __disable_irq();
  if (Stepper_IsLimitActiveForDirection(dir_high) != 0U)
  {
    __set_PRIMASK(primask);
    return HAL_ERROR;
  }
  target_pulses = pulses;
  completed_pulses = 0U;
  stop_pulses_remaining = 0U;
  pending_period_valid = 0U;
  stop_requested = 0U;
  continuous_mode = 0U;
  stop_mode = 0U;
  motion_state = STEPPER_STATE_ACCEL;
  current_dir_high = (dir_high != 0U) ? 1U : 0U;

  HAL_GPIO_WritePin(A4988_DIR_PORT, A4988_DIR_PIN,
                    dir_high ? GPIO_PIN_SET : GPIO_PIN_RESET);
  HAL_GPIO_WritePin(A4988_ENABLE_PORT, A4988_ENABLE_PIN, GPIO_PIN_RESET);

  initial_pulse_hz = Stepper_PulseHzFromRate(current_rate_steps_s);
  period_ticks = Stepper_PeriodTicksFromPulseHz(initial_pulse_hz);
  TIM1->CR1 &= ~TIM_CR1_CEN;
  TIM1->DIER &= ~TIM_DIER_CC1IE;
  TIM1->ARR = period_ticks - 1U;
  TIM1->CCR1 = period_ticks / 2U;
  TIM1->CNT = 0U;
  TIM1->EGR = TIM_EGR_UG;
  TIM1->SR = 0U;

  motion_active = 1U;
  last_update_ms = HAL_GetTick();
  TIM1->DIER |= TIM_DIER_CC1IE;
  TIM1->CR1 |= TIM_CR1_CEN;
  __set_PRIMASK(primask);

  return HAL_OK;
}

HAL_StatusTypeDef Stepper_MoveSteps(int32_t full_steps)
{
  uint32_t magnitude;

  if (full_steps == 0)
  {
    return HAL_ERROR;
  }
  if (full_steps < 0)
  {
    magnitude = (uint32_t)(-(full_steps + 1)) + 1U;
  }
  else
  {
    magnitude = (uint32_t)full_steps;
  }
  if (magnitude > (0xFFFFFFFFUL / (uint32_t)microstep_factor))
  {
    return HAL_ERROR;
  }

  return Stepper_StartPulseMove((full_steps > 0) ? 1U : 0U,
                                magnitude * (uint32_t)microstep_factor);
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
  pulse_count_f = (magnitude_deg / step_angle_deg) * microstep_factor;
  if ((pulse_count_f < 0.5f) || (pulse_count_f > 4294967040.0f))
  {
    return HAL_ERROR;
  }
  pulses = (uint32_t)(pulse_count_f + 0.5f);

  return Stepper_StartPulseMove((angle_deg > 0.0f) ? 1U : 0U, pulses);
}

HAL_StatusTypeDef Stepper_RunContinuous(uint8_t dir_high)
{
  const float steps_per_rpm = Stepper_StepsPerRpm();
  const float min_rate = Stepper_MinRateStepsPerSecond();
  float start_rate = start_speed_rpm * steps_per_rpm;
  uint32_t initial_pulse_hz;
  uint32_t period_ticks;
  uint32_t primask;

  if (motion_active != 0U)
  {
    return HAL_BUSY;
  }
  if (Stepper_IsLimitActiveForDirection(dir_high) != 0U)
  {
    return HAL_ERROR;
  }

  if (start_rate < min_rate)
  {
    start_rate = min_rate;
  }
  peak_rate_steps_s = target_speed_rpm * steps_per_rpm;
  if (start_rate > peak_rate_steps_s)
  {
    start_rate = peak_rate_steps_s;
  }
  current_rate_steps_s = start_rate;
  current_accel_steps_s2 = 0.0f;

  primask = __get_PRIMASK();
  __disable_irq();
  if (Stepper_IsLimitActiveForDirection(dir_high) != 0U)
  {
    __set_PRIMASK(primask);
    return HAL_ERROR;
  }
  target_pulses = 0U;
  completed_pulses = 0U;
  stop_pulses_remaining = 0U;
  pending_period_valid = 0U;
  stop_requested = 0U;
  continuous_mode = 1U;
  stop_mode = 0U;
  motion_state = STEPPER_STATE_ACCEL;
  current_dir_high = (dir_high != 0U) ? 1U : 0U;

  HAL_GPIO_WritePin(A4988_DIR_PORT, A4988_DIR_PIN,
                    dir_high ? GPIO_PIN_SET : GPIO_PIN_RESET);
  HAL_GPIO_WritePin(A4988_ENABLE_PORT, A4988_ENABLE_PIN, GPIO_PIN_RESET);

  initial_pulse_hz = Stepper_PulseHzFromRate(current_rate_steps_s);
  period_ticks = Stepper_PeriodTicksFromPulseHz(initial_pulse_hz);
  TIM1->CR1 &= ~TIM_CR1_CEN;
  TIM1->DIER &= ~TIM_DIER_CC1IE;
  TIM1->ARR = period_ticks - 1U;
  TIM1->CCR1 = period_ticks / 2U;
  TIM1->CNT = 0U;
  TIM1->EGR = TIM_EGR_UG;
  TIM1->SR = 0U;

  motion_active = 1U;
  last_update_ms = HAL_GetTick();
  TIM1->DIER |= TIM_DIER_CC1IE;
  TIM1->CR1 |= TIM_CR1_CEN;
  __set_PRIMASK(primask);

  return HAL_OK;
}

void Stepper_Stop(void)
{
  uint32_t primask;
  uint32_t stop_pulses;
  float stop_distance;
  float stop_pulse_count;

  if (motion_active == 0U)
  {
    return;
  }

  primask = __get_PRIMASK();
  __disable_irq();
  if (motion_active == 0U)
  {
    __set_PRIMASK(primask);
    return;
  }
  stop_distance = Stepper_StoppingDistanceSteps();
  stop_pulse_count = stop_distance * microstep_factor;
  if (stop_pulse_count > 4294967040.0f)
  {
    stop_pulse_count = 4294967040.0f;
  }
  stop_pulses = (uint32_t)(stop_pulse_count + 0.999f);
  if (stop_pulses == 0U)
  {
    stop_pulses = 1U;
  }
  stop_pulses_remaining = stop_pulses;
  stop_requested = 1U;
  continuous_mode = 0U;
  stop_mode = 1U;
  motion_state = STEPPER_STATE_DECEL;
  __set_PRIMASK(primask);
}

void Stepper_EmergencyStop(void)
{
  uint32_t primask = __get_PRIMASK();

  __disable_irq();
  TIM1->DIER &= ~TIM_DIER_CC1IE;
  TIM1->CR1 &= ~TIM_CR1_CEN;
  TIM1->CCR1 = 0U;
  TIM1->EGR = TIM_EGR_UG;
  TIM1->CNT = 0U;
  TIM1->SR = 0U;
  pending_period_valid = 0U;
  stop_pulses_remaining = 0U;
  motion_active = 0U;
  stop_requested = 0U;
  continuous_mode = 0U;
  stop_mode = 0U;
  motion_state = STEPPER_STATE_IDLE;
  current_rate_steps_s = 0.0f;
  current_accel_steps_s2 = 0.0f;
  __set_PRIMASK(primask);
}

uint8_t Stepper_IsBusy(void)
{
  return motion_active;
}

Stepper_State_t Stepper_GetState(void)
{
  return motion_state;
}

void Stepper_GetTelemetry(Stepper_Telemetry_t *telemetry)
{
  uint32_t done;
  uint32_t target;
  float steps_per_rpm;

  if (telemetry == NULL)
  {
    return;
  }

  done = completed_pulses;
  target = target_pulses;
  steps_per_rpm = Stepper_StepsPerRpm();
  telemetry->target_rpm = target_speed_rpm;
  telemetry->command_rpm = current_rate_steps_s / steps_per_rpm;
  telemetry->acceleration_rpm_s = current_accel_steps_s2 / steps_per_rpm;
  telemetry->step_frequency_hz = (motion_active != 0U)
                                   ? Stepper_PulseHzFromRate(current_rate_steps_s)
                                   : 0U;
  telemetry->completed_pulses = done;
  if (continuous_mode != 0U)
  {
    telemetry->remaining_pulses = 0U;
  }
  else if (stop_mode != 0U)
  {
    telemetry->remaining_pulses = stop_pulses_remaining;
  }
  else
  {
    telemetry->remaining_pulses = (target > done) ? (target - done) : 0U;
  }
  telemetry->state = motion_state;
}

void Stepper_Update(void)
{
  uint32_t now_ms;
  uint32_t elapsed_ms;
  uint32_t remaining_pulses;
  uint32_t pulse_hz;
  uint32_t period_ticks;
  float dt;
  float remaining_full_steps;
  float stopping_distance;
  float steps_per_rpm;
  float max_accel;
  float max_decel;
  float jerk;
  float desired_accel;
  float max_accel_change;
  float positive_accel;
  float projected_speed;
  float next_speed;
  float min_speed;

  now_ms = HAL_GetTick();

  if (motion_active == 0U)
  {
    motion_state = STEPPER_STATE_IDLE;
    current_rate_steps_s = 0.0f;
    current_accel_steps_s2 = 0.0f;
#if STEPPER_DEBUG_UART_ENABLE
    Stepper_DebugPoll(now_ms);
#endif
    return;
  }

  elapsed_ms = now_ms - last_update_ms;
  if (elapsed_ms == 0U)
  {
#if STEPPER_DEBUG_UART_ENABLE
    Stepper_DebugPoll(now_ms);
#endif
    return;
  }
  last_update_ms = now_ms;
  dt = (float)elapsed_ms * 0.001f;
  if (dt > STEPPER_UPDATE_MAX_DT_S)
  {
    dt = STEPPER_UPDATE_MAX_DT_S;
  }

  if (continuous_mode != 0U)
  {
    remaining_pulses = 0U;
  }
  else if (stop_mode != 0U)
  {
    remaining_pulses = stop_pulses_remaining;
  }
  else
  {
    remaining_pulses = (target_pulses > completed_pulses)
                         ? target_pulses - completed_pulses
                         : 0U;
  }
  if ((continuous_mode == 0U) && (remaining_pulses == 0U))
  {
#if STEPPER_DEBUG_UART_ENABLE
    Stepper_DebugPoll(now_ms);
#endif
    return;
  }

  steps_per_rpm = Stepper_StepsPerRpm();
  max_accel = max_acceleration_rpm_s * steps_per_rpm;
  max_decel = max_deceleration_rpm_s * steps_per_rpm;
  jerk = max_jerk_rpm_s2 * steps_per_rpm;
  min_speed = Stepper_MinRateStepsPerSecond();
  remaining_full_steps = (continuous_mode != 0U)
                           ? 0.0f
                           : (float)remaining_pulses / microstep_factor;
  stopping_distance = Stepper_StoppingDistanceSteps();

  if ((stop_requested != 0U) ||
      ((continuous_mode == 0U) &&
       (remaining_full_steps <= stopping_distance)))
  {
    motion_state = STEPPER_STATE_DECEL;
  }
  else if (motion_state == STEPPER_STATE_ACCEL)
  {
    positive_accel = (current_accel_steps_s2 > 0.0f)
                       ? current_accel_steps_s2
                       : 0.0f;
    projected_speed = current_rate_steps_s +
                      (positive_accel * positive_accel) / (2.0f * jerk);
    if (projected_speed >= peak_rate_steps_s)
    {
      motion_state = STEPPER_STATE_RUN;
    }
  }

  if (motion_state == STEPPER_STATE_ACCEL)
  {
    desired_accel = max_accel;
  }
  else if (motion_state == STEPPER_STATE_DECEL)
  {
    desired_accel = -max_decel;
  }
  else
  {
    desired_accel = 0.0f;
  }

  max_accel_change = jerk * dt;
  if (current_accel_steps_s2 < desired_accel)
  {
    current_accel_steps_s2 += max_accel_change;
    if (current_accel_steps_s2 > desired_accel)
    {
      current_accel_steps_s2 = desired_accel;
    }
  }
  else if (current_accel_steps_s2 > desired_accel)
  {
    current_accel_steps_s2 -= max_accel_change;
    if (current_accel_steps_s2 < desired_accel)
    {
      current_accel_steps_s2 = desired_accel;
    }
  }

  next_speed = current_rate_steps_s + current_accel_steps_s2 * dt;
  if ((motion_state != STEPPER_STATE_DECEL) &&
      (next_speed > peak_rate_steps_s))
  {
    next_speed = peak_rate_steps_s;
    current_accel_steps_s2 = 0.0f;
  }
  if ((motion_state == STEPPER_STATE_DECEL) && (next_speed < min_speed))
  {
    next_speed = min_speed;
    current_accel_steps_s2 = 0.0f;
  }
  if (next_speed < min_speed)
  {
    next_speed = min_speed;
  }
  current_rate_steps_s = next_speed;

  pulse_hz = Stepper_PulseHzFromRate(current_rate_steps_s);
  period_ticks = Stepper_PeriodTicksFromPulseHz(pulse_hz);
  pending_period_ticks = period_ticks;
  pending_period_valid = 1U;

#if STEPPER_DEBUG_UART_ENABLE
  Stepper_DebugPoll(now_ms);
#endif
}

void Stepper_TIM1_CC_IRQHandler(void)
{
  uint32_t period_ticks;

  if (motion_active == 0U)
  {
    return;
  }

  /* CC1 is the falling edge, so count this pulse even if it hit a limit. */
  completed_pulses++;
  if (Stepper_IsLimitActiveForDirection(current_dir_high) != 0U)
  {
    Stepper_EmergencyStop();
    return;
  }

  if (stop_mode != 0U)
  {
    if (stop_pulses_remaining > 0U)
    {
      stop_pulses_remaining--;
    }
    if (stop_pulses_remaining == 0U)
    {
      Stepper_StopTimerFromIsr();
      return;
    }
  }
  else if ((continuous_mode == 0U) &&
           (completed_pulses >= target_pulses))
  {
    Stepper_StopTimerFromIsr();
    return;
  }

  if (pending_period_valid != 0U)
  {
    period_ticks = pending_period_ticks;
    pending_period_valid = 0U;
    Stepper_ApplyPeriodFromIsr(period_ticks);
  }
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
