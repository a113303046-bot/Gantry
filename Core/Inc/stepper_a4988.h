#ifndef STEPPER_A4988_H
#define STEPPER_A4988_H

#include "stm32f4xx_hal.h"

/* Set to 1 to enable asynchronous USART2 CSV telemetry. */
#ifndef STEPPER_DEBUG_UART_ENABLE
#define STEPPER_DEBUG_UART_ENABLE 0U
#endif

typedef enum
{
  STEPPER_MICROSTEP_FULL = 1U,
  STEPPER_MICROSTEP_HALF = 2U,
  STEPPER_MICROSTEP_QUARTER = 4U,
  STEPPER_MICROSTEP_EIGHTH = 8U,
  STEPPER_MICROSTEP_SIXTEENTH = 16U
} Stepper_Microstep_t;

typedef enum
{
  STEPPER_STATE_IDLE = 0U,
  STEPPER_STATE_ACCEL,
  STEPPER_STATE_RUN,
  STEPPER_STATE_DECEL
} Stepper_State_t;

typedef struct
{
  float target_rpm;
  float command_rpm;
  float acceleration_rpm_s;
  uint32_t step_frequency_hz;
  uint32_t completed_pulses;
  uint32_t remaining_pulses;
  Stepper_State_t state;
} Stepper_Telemetry_t;

typedef struct
{
  GPIO_PinState level;
  uint8_t pressed;
} Stepper_LimitStatus_t;

void Stepper_Init(void);
HAL_StatusTypeDef Stepper_SetStepAngleDeg(float angle_deg);
HAL_StatusTypeDef Stepper_SetMicrostep(Stepper_Microstep_t microstep);
HAL_StatusTypeDef Stepper_SetStartSpeed(float rpm);
HAL_StatusTypeDef Stepper_SetSpeed(float rpm);
HAL_StatusTypeDef Stepper_SetAcceleration(float rpm_per_second);
HAL_StatusTypeDef Stepper_SetDeceleration(float rpm_per_second);
HAL_StatusTypeDef Stepper_SetJerk(float rpm_per_second_squared);
HAL_StatusTypeDef Stepper_MoveAngle(float angle_deg);
HAL_StatusTypeDef Stepper_MoveSteps(int32_t full_steps);
HAL_StatusTypeDef Stepper_RunContinuous(uint8_t dir_high);
void Stepper_Stop(void);
void Stepper_EmergencyStop(void);
/* Raw level and decoded state from the same GPIO sample. */
Stepper_LimitStatus_t Stepper_GetLimitStatus(uint8_t dir_high);
/* Returns 1 when the active end switch blocks this DIR level. */
uint8_t Stepper_IsLimitActiveForDirection(uint8_t dir_high);
uint8_t Stepper_IsBusy(void);
Stepper_State_t Stepper_GetState(void);
void Stepper_GetTelemetry(Stepper_Telemetry_t *telemetry);
void Stepper_Update(void);
void Stepper_TIM1_CC_IRQHandler(void);

#if STEPPER_DEBUG_UART_ENABLE
void Stepper_UART_TxCpltCallback(UART_HandleTypeDef *huart);
#endif

#endif /* STEPPER_A4988_H */
