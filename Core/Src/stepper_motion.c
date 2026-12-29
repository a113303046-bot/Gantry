#include "stepper_motion.h"

/* APB2 /1 and APB1 /2 give TIM1, TIM3 and TIM4 an 84 MHz input clock. */
#define STEPPER_TIMER_CLOCK_HZ 84000000UL
/* 100 RPM at 3200 pulses/rev is 187.5 us per STEP, exactly 375 ticks. */
#define STEPPER_TIMER_TICK_HZ 2000000UL
#define STEPPER_PRESCALER ((STEPPER_TIMER_CLOCK_HZ / STEPPER_TIMER_TICK_HZ) - 1U)
#define STEPPER_MIN_PULSE_HZ 16U
#define STEPPER_MAX_PULSE_HZ 20000U
#define STEPPER_UPDATE_MAX_DT_S 0.010f

static float StepsPerRpm(const StepperMotion *motor)
{
  return 6.0f / motor->step_angle_deg;
}

static float MinRateStepsPerSecond(const StepperMotion *motor)
{
  return (float)STEPPER_MIN_PULSE_HZ / motor->microstep_factor;
}

static float StoppingDistanceSteps(const StepperMotion *motor)
{
  const float steps_per_rpm = StepsPerRpm(motor);
  const float decel = motor->max_deceleration_rpm_s * steps_per_rpm;
  const float jerk = motor->max_jerk_rpm_s2 * steps_per_rpm;
  const float speed = motor->current_rate_steps_s;
  float positive_accel = motor->current_accel_steps_s2;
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

static float RequiredDistance(float peak_rate,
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

static float PlanFeasiblePeak(const StepperMotion *motor, float distance_steps,
                              float requested_peak, float start_rate)
{
  const float steps_per_rpm = StepsPerRpm(motor);
  const float accel = motor->max_acceleration_rpm_s * steps_per_rpm;
  const float decel = motor->max_deceleration_rpm_s * steps_per_rpm;
  const float jerk = motor->max_jerk_rpm_s2 * steps_per_rpm;
  float low = start_rate;
  float high = requested_peak;
  uint32_t iteration;

  if (high <= low)
  {
    return low;
  }

  if (RequiredDistance(high, start_rate, accel, decel, jerk) <= distance_steps)
  {
    return high;
  }

  /* Binary search a peak that fits both jerk-limited ramps in short moves. */
  for (iteration = 0U; iteration < 24U; ++iteration)
  {
    const float middle = (low + high) * 0.5f;
    if (RequiredDistance(middle, start_rate, accel, decel, jerk) <= distance_steps)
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

static float PulseHzFromRate(const StepperMotion *motor, float rate_steps_s)
{
  float pulse_rate = rate_steps_s * motor->microstep_factor;

  if (pulse_rate < (float)STEPPER_MIN_PULSE_HZ)
  {
    pulse_rate = (float)STEPPER_MIN_PULSE_HZ;
  }
  if (pulse_rate > (float)STEPPER_MAX_PULSE_HZ)
  {
    pulse_rate = (float)STEPPER_MAX_PULSE_HZ;
  }

  return pulse_rate;
}

static uint32_t PeriodTicks(const StepperMotion *motor)
{
  float pulse_hz = PulseHzFromRate(motor, motor->current_rate_steps_s);
  return (uint32_t)((float)STEPPER_TIMER_TICK_HZ / pulse_hz + 0.5f);
}

static void ApplyPeriod(TIM_TypeDef *timer, uint32_t period_ticks)
{
  /* PSC, ARR and CCR take effect together at the next update. Use 1 MHz
     for long periods so the existing 16 Hz floor still fits a 16-bit ARR. */
  uint32_t divider = STEPPER_PRESCALER + 1U;
  if (period_ticks > 65536U)
  {
    divider *= 2U;
    period_ticks = (period_ticks + 1U) / 2U;
  }
  timer->PSC = divider - 1U;
  timer->ARR = period_ticks - 1U;
  timer->CCR1 = period_ticks / 2U;
}

/* Called from the CC1 interrupt or with interrupts masked. */
static void StopTimer(StepperMotion *motor)
{
  TIM_TypeDef *timer = motor->hw->timer;
  timer->DIER &= ~TIM_DIER_CC1IE;
  timer->CR1 &= ~TIM_CR1_CEN;
  timer->CCR1 = 0U;
  timer->EGR = TIM_EGR_UG;
  timer->CNT = 0U;
  timer->SR = 0U;
  motor->pending_period_ticks = 0U;
  motor->stop_pulses_remaining = 0U;
  motor->continuous_mode = 0U;
  motor->stop_mode = 0U;
  motor->motion_state = STEPPER_STATE_IDLE;
  motor->motion_active = 0U;
}

void StepperMotion_Init(StepperMotion *motor, const StepperHardware *hw,
                        Stepper_Microstep_t microstep)
{
  TIM_TypeDef *timer = hw->timer;
  *motor = (StepperMotion){
    .hw = hw,
    .step_angle_deg = 1.8f,
    .microstep_factor = microstep,
    .start_speed_rpm = 2.0f,
    .target_speed_rpm = 30.0f,
    .max_acceleration_rpm_s = 20.0f,
    .max_deceleration_rpm_s = 20.0f,
    .max_jerk_rpm_s2 = 100.0f
  };

  /* Edge-aligned PWM1, CH1 active high. Stay low until the first command. */
  timer->CR1 = TIM_CR1_ARPE;
  timer->PSC = STEPPER_PRESCALER;
  timer->ARR = UINT16_MAX;
  timer->CCR1 = 0U;
  timer->CCMR1 = TIM_CCMR1_OC1M_1 | TIM_CCMR1_OC1M_2 | TIM_CCMR1_OC1PE;
  timer->CCER = TIM_CCER_CC1E;
  if (timer == TIM1)
  {
    timer->BDTR = TIM_BDTR_MOE; /* Only the advanced timer has this register. */
  }
  timer->DIER = 0U;
  timer->EGR = TIM_EGR_UG;
  timer->SR = 0U;

  HAL_NVIC_SetPriority(hw->irq, 0U, 0U);
  HAL_NVIC_ClearPendingIRQ(hw->irq);
  HAL_NVIC_EnableIRQ(hw->irq);
}

void StepperMotion_InitFixed16(StepperMotion *motor, const StepperHardware *hw,
                               GPIO_TypeDef *step_port, uint16_t step_pin, uint32_t alternate)
{
  GPIO_InitTypeDef gpio = {0};
  HAL_GPIO_WritePin(hw->enable_port, hw->enable_pin, GPIO_PIN_SET);
  StepperMotion_Init(motor, hw, STEPPER_MICROSTEP_SIXTEENTH);

  /* Switch STEP from a low GPIO output to PWM only after zero duty is loaded. */
  gpio.Pin = step_pin;
  gpio.Mode = GPIO_MODE_AF_PP;
  gpio.Pull = GPIO_PULLDOWN;
  gpio.Speed = GPIO_SPEED_FREQ_LOW;
  gpio.Alternate = alternate;
  HAL_GPIO_Init(step_port, &gpio);
}

StepperSnapshot StepperMotion_Snapshot(const StepperMotion *motor)
{
  StepperSnapshot status;
  uint32_t primask = __get_PRIMASK();
  __disable_irq();
  status.busy = motor->motion_active;
  status.completed_pulses = motor->completed_pulses;
  status.limit_hit = motor->limit_hit;
  status.dir_high = motor->current_dir_high;
  __set_PRIMASK(primask);
  return status;
}

uint8_t StepperMotion_ValidSpeed(float angle_deg, uint32_t microstep, float rpm)
{
  if (!(angle_deg > 0.0f) || angle_deg > 360.0f || !(rpm > 0.0f) || rpm > 10000.0f)
  {
    return 0U;
  }
  float pulse_hz = rpm * (6.0f / angle_deg) * microstep;
  return (pulse_hz >= STEPPER_MIN_PULSE_HZ) && (pulse_hz <= STEPPER_MAX_PULSE_HZ);
}

HAL_StatusTypeDef StepperMotion_SetSpeed(StepperMotion *motor, float rpm)
{
  if (motor->motion_active)
  {
    return HAL_BUSY;
  }
  if (!StepperMotion_ValidSpeed(motor->step_angle_deg, motor->microstep_factor, rpm))
  {
    return HAL_ERROR;
  }
  motor->target_speed_rpm = rpm;
  return HAL_OK;
}

HAL_StatusTypeDef StepperMotion_Start(StepperMotion *motor, uint8_t dir_high,
                                      uint32_t pulses)
{
  const StepperHardware *hw = motor->hw;
  TIM_TypeDef *timer = hw->timer;
  float steps_per_rpm = StepsPerRpm(motor);
  float start_rate = motor->start_speed_rpm * steps_per_rpm;
  float requested_peak = motor->target_speed_rpm * steps_per_rpm;
  float distance_steps = (float)pulses / motor->microstep_factor;
  float min_rate = MinRateStepsPerSecond(motor);
  uint32_t period_ticks;
  uint32_t primask;

  if (motor->motion_active != 0U)
  {
    return HAL_BUSY;
  }
  if (hw->limit_active(dir_high) != 0U)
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

  motor->peak_rate_steps_s = (pulses == 0U)
                              ? requested_peak
                              : PlanFeasiblePeak(motor, distance_steps, requested_peak, start_rate);
  motor->current_rate_steps_s = start_rate;
  motor->current_accel_steps_s2 = 0.0f;
  period_ticks = PeriodTicks(motor);

  primask = __get_PRIMASK();
  __disable_irq();
  if (hw->limit_active(dir_high) != 0U)
  {
    __set_PRIMASK(primask);
    return HAL_ERROR;
  }
  motor->target_pulses = pulses;
  motor->completed_pulses = 0U;
  motor->stop_pulses_remaining = 0U;
  motor->pending_period_ticks = 0U;
  motor->limit_hit = 0U;
  motor->continuous_mode = (pulses == 0U);
  motor->stop_mode = 0U;
  motor->motion_state = (start_rate == motor->peak_rate_steps_s)
                        ? STEPPER_STATE_RUN : STEPPER_STATE_ACCEL;
  motor->current_dir_high = (dir_high != 0U) ? 1U : 0U;

  HAL_GPIO_WritePin(hw->dir_port, hw->dir_pin, dir_high ? GPIO_PIN_SET : GPIO_PIN_RESET);
  HAL_GPIO_WritePin(hw->enable_port, hw->enable_pin, GPIO_PIN_RESET);

  timer->CR1 &= ~TIM_CR1_CEN;
  timer->DIER &= ~TIM_DIER_CC1IE;
  ApplyPeriod(timer, period_ticks);
  timer->CNT = 0U;
  timer->EGR = TIM_EGR_UG;
  timer->SR = 0U;

  motor->motion_active = 1U;
  motor->last_update_ms = HAL_GetTick();
  timer->DIER |= TIM_DIER_CC1IE;
  timer->CR1 |= TIM_CR1_CEN;
  __set_PRIMASK(primask);

  return HAL_OK;
}

HAL_StatusTypeDef StepperMotion_MoveSteps(StepperMotion *motor, int32_t full_steps,
                                          uint8_t positive_dir_high)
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
  if (magnitude > (UINT32_MAX / motor->microstep_factor))
  {
    return HAL_ERROR;
  }

  uint8_t dir_high = (full_steps > 0) ? positive_dir_high : !positive_dir_high;
  return StepperMotion_Start(motor, dir_high, magnitude * motor->microstep_factor);
}

void StepperMotion_Stop(StepperMotion *motor)
{
  uint32_t primask;
  uint32_t stop_pulses;
  float stop_distance;
  float stop_pulse_count;

  if ((motor->motion_active == 0U) || (motor->stop_mode != 0U))
  {
    return;
  }

  /* Keep the other axes' compare interrupts live while calculating the ramp. */
  stop_distance = StoppingDistanceSteps(motor);
  stop_pulse_count = stop_distance * motor->microstep_factor;
  if (stop_pulse_count > 4294967040.0f)
  {
    stop_pulse_count = 4294967040.0f;
  }
  stop_pulses = (uint32_t)(stop_pulse_count + 0.999f);
  if (stop_pulses == 0U)
  {
    stop_pulses = 1U;
  }
  primask = __get_PRIMASK();
  __disable_irq();
  if (motor->motion_active == 0U)
  {
    __set_PRIMASK(primask);
    return;
  }
  /* A decelerating stop must not extend a finite move past its target. */
  if (!motor->continuous_mode)
  {
    uint32_t remaining = motor->target_pulses - motor->completed_pulses;
    if (stop_pulses > remaining)
    {
      stop_pulses = remaining;
    }
  }
  motor->stop_pulses_remaining = stop_pulses;
  motor->continuous_mode = 0U;
  motor->stop_mode = 1U;
  motor->motion_state = STEPPER_STATE_DECEL;
  __set_PRIMASK(primask);
}

void StepperMotion_EmergencyStop(StepperMotion *motor)
{
  uint32_t primask = __get_PRIMASK();

  __disable_irq();
  StopTimer(motor);
  motor->current_rate_steps_s = 0.0f;
  motor->current_accel_steps_s2 = 0.0f;
  __set_PRIMASK(primask);
}

void StepperMotion_GetTelemetry(const StepperMotion *motor, Stepper_Telemetry_t *telemetry)
{
  uint32_t done;
  uint32_t target;
  float steps_per_rpm;

  if (telemetry == NULL)
  {
    return;
  }

  done = motor->completed_pulses;
  target = motor->target_pulses;
  steps_per_rpm = StepsPerRpm(motor);
  telemetry->target_rpm = motor->target_speed_rpm;
  telemetry->completed_pulses = done;
  if (!motor->motion_active)
  {
    telemetry->state = STEPPER_STATE_IDLE;
    telemetry->command_rpm = 0.0f;
    telemetry->acceleration_rpm_s = 0.0f;
    telemetry->step_frequency_hz = 0U;
    telemetry->remaining_pulses = 0U;
    return;
  }
  telemetry->command_rpm = motor->current_rate_steps_s / steps_per_rpm;
  telemetry->acceleration_rpm_s = motor->current_accel_steps_s2 / steps_per_rpm;
  telemetry->step_frequency_hz = (uint32_t)(PulseHzFromRate(motor, motor->current_rate_steps_s) + 0.5f);
  if (motor->continuous_mode != 0U)
  {
    telemetry->remaining_pulses = 0U;
  }
  else if (motor->stop_mode != 0U)
  {
    telemetry->remaining_pulses = motor->stop_pulses_remaining;
  }
  else
  {
    telemetry->remaining_pulses = (target > done) ? (target - done) : 0U;
  }
  telemetry->state = motor->motion_state;
}

void StepperMotion_Update(StepperMotion *motor)
{
  uint32_t now_ms;
  uint32_t elapsed_ms;
  uint32_t remaining_pulses;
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

  if (motor->motion_active == 0U)
  {
    motor->motion_state = STEPPER_STATE_IDLE;
    motor->current_rate_steps_s = 0.0f;
    motor->current_accel_steps_s2 = 0.0f;
    return;
  }

  elapsed_ms = now_ms - motor->last_update_ms;
  if (elapsed_ms == 0U)
  {
    return;
  }
  motor->last_update_ms = now_ms;
  /* Constant-speed runs need no period changes. CC1 keeps checking limits. */
  if (motor->continuous_mode && (motor->motion_state == STEPPER_STATE_RUN) &&
      (motor->current_accel_steps_s2 == 0.0f))
  {
    return;
  }
  dt = (float)elapsed_ms * 0.001f;
  if (dt > STEPPER_UPDATE_MAX_DT_S)
  {
    dt = STEPPER_UPDATE_MAX_DT_S;
  }

  if (motor->continuous_mode != 0U)
  {
    remaining_pulses = 0U;
  }
  else if (motor->stop_mode != 0U)
  {
    remaining_pulses = motor->stop_pulses_remaining;
  }
  else
  {
    remaining_pulses = (motor->target_pulses > motor->completed_pulses)
                         ? motor->target_pulses - motor->completed_pulses
                         : 0U;
  }
  if ((motor->continuous_mode == 0U) && (remaining_pulses == 0U))
  {
    return;
  }

  steps_per_rpm = StepsPerRpm(motor);
  max_accel = motor->max_acceleration_rpm_s * steps_per_rpm;
  max_decel = motor->max_deceleration_rpm_s * steps_per_rpm;
  jerk = motor->max_jerk_rpm_s2 * steps_per_rpm;
  min_speed = MinRateStepsPerSecond(motor);
  remaining_full_steps = (motor->continuous_mode != 0U)
                           ? 0.0f
                           : (float)remaining_pulses / motor->microstep_factor;
  stopping_distance = StoppingDistanceSteps(motor);

  if ((motor->stop_mode != 0U) ||
      ((motor->continuous_mode == 0U) &&
       (remaining_full_steps <= stopping_distance)))
  {
    motor->motion_state = STEPPER_STATE_DECEL;
  }
  else if (motor->motion_state == STEPPER_STATE_ACCEL)
  {
    positive_accel = (motor->current_accel_steps_s2 > 0.0f)
                       ? motor->current_accel_steps_s2
                       : 0.0f;
    projected_speed = motor->current_rate_steps_s +
                      (positive_accel * positive_accel) / (2.0f * jerk);
    if (projected_speed >= motor->peak_rate_steps_s)
    {
      motor->motion_state = STEPPER_STATE_RUN;
    }
  }

  if (motor->motion_state == STEPPER_STATE_ACCEL)
  {
    desired_accel = max_accel;
  }
  else if (motor->motion_state == STEPPER_STATE_DECEL)
  {
    desired_accel = -max_decel;
  }
  else
  {
    desired_accel = 0.0f;
  }

  max_accel_change = jerk * dt;
  if (motor->current_accel_steps_s2 < desired_accel)
  {
    motor->current_accel_steps_s2 += max_accel_change;
    if (motor->current_accel_steps_s2 > desired_accel)
    {
      motor->current_accel_steps_s2 = desired_accel;
    }
  }
  else if (motor->current_accel_steps_s2 > desired_accel)
  {
    motor->current_accel_steps_s2 -= max_accel_change;
    if (motor->current_accel_steps_s2 < desired_accel)
    {
      motor->current_accel_steps_s2 = desired_accel;
    }
  }

  next_speed = motor->current_rate_steps_s + motor->current_accel_steps_s2 * dt;
  if ((motor->motion_state != STEPPER_STATE_DECEL) &&
      (next_speed > motor->peak_rate_steps_s))
  {
    next_speed = motor->peak_rate_steps_s;
    motor->current_accel_steps_s2 = 0.0f;
  }
  if ((motor->motion_state == STEPPER_STATE_DECEL) && (next_speed < min_speed))
  {
    next_speed = min_speed;
    motor->current_accel_steps_s2 = 0.0f;
  }
  if (next_speed < min_speed)
  {
    next_speed = min_speed;
  }
  motor->current_rate_steps_s = next_speed;

  motor->pending_period_ticks = PeriodTicks(motor);
}

void StepperMotion_OnPulse(StepperMotion *motor)
{
  uint32_t period_ticks;

  if (motor->motion_active == 0U)
  {
    return;
  }

  /* CC1 is the falling edge, so count this pulse even if it hit a limit. */
  motor->completed_pulses++;
  if (motor->hw->limit_active(motor->current_dir_high) != 0U)
  {
    motor->limit_hit = 1U;
    StopTimer(motor);
    return;
  }

  if (motor->stop_mode != 0U)
  {
    if (motor->stop_pulses_remaining > 0U)
    {
      motor->stop_pulses_remaining--;
    }
    if (motor->stop_pulses_remaining == 0U)
    {
      StopTimer(motor);
      return;
    }
  }
  else if ((motor->continuous_mode == 0U) &&
           (motor->completed_pulses >= motor->target_pulses))
  {
    StopTimer(motor);
    return;
  }

  period_ticks = motor->pending_period_ticks;
  if (period_ticks != 0U)
  {
    motor->pending_period_ticks = 0U;
    ApplyPeriod(motor->hw->timer, period_ticks);
  }
}
