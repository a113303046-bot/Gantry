#ifndef STEPPER_MOTION_H
#define STEPPER_MOTION_H

/* Internal motion engine shared by the A4988 axis modules. */
#include "stepper_a4988.h"

typedef struct
{
  TIM_TypeDef *timer;  /* Channel 1, 84 MHz timer clock */
  IRQn_Type irq;
  GPIO_TypeDef *dir_port;
  uint16_t dir_pin;
  GPIO_TypeDef *enable_port;
  uint16_t enable_pin;
  uint8_t (*limit_active)(uint8_t dir_high);
} StepperHardware;

typedef struct
{
  const StepperHardware *hw;
  float step_angle_deg;
  uint32_t microstep_factor;
  float start_speed_rpm;
  float target_speed_rpm;
  float max_acceleration_rpm_s;
  float max_deceleration_rpm_s;
  float max_jerk_rpm_s2;

  /* Foreground planner and CC1 interrupt share only this axis's state. */
  volatile Stepper_State_t motion_state;
  volatile uint8_t motion_active;
  volatile uint8_t continuous_mode;
  volatile uint8_t stop_mode;
  volatile uint8_t current_dir_high;
  volatile uint8_t limit_hit;
  volatile uint32_t target_pulses;
  volatile uint32_t completed_pulses;
  volatile uint32_t stop_pulses_remaining;
  volatile uint32_t pending_period_ticks; /* zero means no change */

  /* Rates use full-step equivalents, independent of microstep mode. */
  float current_rate_steps_s;
  float current_accel_steps_s2;
  float peak_rate_steps_s;
  uint32_t last_update_ms;
} StepperMotion;

typedef struct
{
  uint32_t completed_pulses;
  uint8_t busy;
  uint8_t limit_hit;
  uint8_t dir_high;
} StepperSnapshot;

void StepperMotion_Init(StepperMotion *motor, const StepperHardware *hw,
                        Stepper_Microstep_t microstep);
/* X and Y have their MS1, MS2 and MS3 pins tied to VDD. */
void StepperMotion_InitFixed16(StepperMotion *motor, const StepperHardware *hw,
                               GPIO_TypeDef *step_port, uint16_t step_pin, uint32_t alternate);
StepperSnapshot StepperMotion_Snapshot(const StepperMotion *motor);
uint8_t StepperMotion_ValidSpeed(float angle_deg, uint32_t microstep, float rpm);
HAL_StatusTypeDef StepperMotion_SetSpeed(StepperMotion *motor, float rpm);
HAL_StatusTypeDef StepperMotion_MoveSteps(StepperMotion *motor, int32_t full_steps,
                                          uint8_t positive_dir_high);
/* Only the continuous run entry points pass a zero pulse count. */
HAL_StatusTypeDef StepperMotion_Start(StepperMotion *motor, uint8_t dir_high,
                                      uint32_t pulses);
void StepperMotion_Stop(StepperMotion *motor);
void StepperMotion_EmergencyStop(StepperMotion *motor);
void StepperMotion_GetTelemetry(const StepperMotion *motor, Stepper_Telemetry_t *telemetry);
void StepperMotion_Update(StepperMotion *motor);
void StepperMotion_OnPulse(StepperMotion *motor);

#endif /* STEPPER_MOTION_H */
