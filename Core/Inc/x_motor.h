#ifndef X_MOTOR_H
#define X_MOTOR_H

#include "stm32f4xx_hal.h"

typedef enum
{
  X_MOTOR_LEFT,
  X_MOTOR_RIGHT
} XMotor_Direction;

typedef struct
{
  XMotor_Direction direction;
  uint32_t completed_pulses;
  uint8_t busy;
  uint8_t limit_hit; /* Latched until the next successful start. */
  uint8_t left_pressed;
  uint8_t right_pressed;
} XMotor_Status;

/* Call after MX_GPIO_Init(). No movement or holding current at boot. */
void XMotor_Init(void);
HAL_StatusTypeDef XMotor_SetSpeed(float rpm);
HAL_StatusTypeDef XMotor_Run(XMotor_Direction direction);
/* Signed full steps, positive right and negative left. One full step = 16 pulses. */
HAL_StatusTypeDef XMotor_MoveSteps(int32_t full_steps);
/* Stop STEP immediately, retaining holding torque after a move. */
void XMotor_Stop(void);
uint8_t XMotor_IsBusy(void);
XMotor_Status XMotor_GetStatus(void);
void XMotor_Update(void);
void XMotor_TIM4_IRQHandler(void);

#endif /* X_MOTOR_H */
