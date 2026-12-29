#ifndef Y_MOTOR_H
#define Y_MOTOR_H

#include "stm32f4xx_hal.h"

typedef enum
{
  Y_MOTOR_BACK,
  Y_MOTOR_FRONT
} YMotor_Direction;

typedef struct
{
  YMotor_Direction direction;
  uint32_t completed_pulses;
  uint8_t busy;
  uint8_t limit_hit; /* Latched until the next successful start. */
  uint8_t back_pressed;
  uint8_t front_pressed;
} YMotor_Status;

/* Call after MX_GPIO_Init(). No movement or holding current at boot. */
void YMotor_Init(void);
HAL_StatusTypeDef YMotor_SetSpeed(float rpm);
HAL_StatusTypeDef YMotor_Run(YMotor_Direction direction);
/* Signed full steps, positive front and negative back. One full step = 16 pulses. */
HAL_StatusTypeDef YMotor_MoveSteps(int32_t full_steps);
/* Stop STEP immediately, retaining holding torque after a move. */
void YMotor_Stop(void);
uint8_t YMotor_IsBusy(void);
YMotor_Status YMotor_GetStatus(void);
void YMotor_Update(void);
void YMotor_TIM3_IRQHandler(void);

#endif /* Y_MOTOR_H */
