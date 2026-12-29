#include "x_motor.h"
#include "main.h"
#include "stepper_motion.h"

static StepperMotion x;

static uint8_t LeftPressed(void)
{
  return HAL_GPIO_ReadPin(X_LIMIT_LEFT_GPIO_Port, X_LIMIT_LEFT_Pin) ==
         X_LIMIT_LEFT_PRESSED_STATE;
}

static uint8_t RightPressed(void)
{
  return HAL_GPIO_ReadPin(X_LIMIT_RIGHT_GPIO_Port, X_LIMIT_RIGHT_Pin) ==
         X_LIMIT_RIGHT_PRESSED_STATE;
}

static uint8_t LimitActive(uint8_t dir_high)
{
  return (dir_high == X_RIGHT_DIR_HIGH) ? RightPressed() : LeftPressed();
}

static const StepperHardware hardware = {
  .timer = TIM4,
  .irq = TIM4_IRQn,
  .dir_port = X_DIR_GPIO_Port,
  .dir_pin = X_DIR_Pin,
  .enable_port = X_ENABLE_GPIO_Port,
  .enable_pin = X_ENABLE_Pin,
  .limit_active = LimitActive
};

void XMotor_Init(void)
{
  __HAL_RCC_TIM4_CLK_ENABLE();
  StepperMotion_InitFixed16(&x, &hardware, X_STEP_GPIO_Port, X_STEP_Pin, GPIO_AF2_TIM4);
  x.start_speed_rpm = X_START_RPM;
  x.current_dir_high = X_RIGHT_DIR_HIGH;
}

HAL_StatusTypeDef XMotor_SetSpeed(float rpm)
{
  return StepperMotion_SetSpeed(&x, rpm);
}

HAL_StatusTypeDef XMotor_Run(XMotor_Direction direction)
{
  if ((direction != X_MOTOR_LEFT) && (direction != X_MOTOR_RIGHT))
  {
    return HAL_ERROR;
  }
  uint8_t dir_high = (direction == X_MOTOR_RIGHT) ? X_RIGHT_DIR_HIGH : !X_RIGHT_DIR_HIGH;
  return StepperMotion_Start(&x, dir_high, 0U);
}

HAL_StatusTypeDef XMotor_MoveSteps(int32_t full_steps)
{
  return StepperMotion_MoveSteps(&x, full_steps, X_RIGHT_DIR_HIGH);
}

void XMotor_Stop(void)
{
  StepperMotion_EmergencyStop(&x);
}

uint8_t XMotor_IsBusy(void)
{
  return x.motion_active;
}

XMotor_Status XMotor_GetStatus(void)
{
  XMotor_Status status;
  StepperSnapshot snapshot = StepperMotion_Snapshot(&x);
  status.busy = snapshot.busy;
  status.completed_pulses = snapshot.completed_pulses;
  status.limit_hit = snapshot.limit_hit;
  status.direction = (snapshot.dir_high == X_RIGHT_DIR_HIGH) ? X_MOTOR_RIGHT : X_MOTOR_LEFT;
  status.left_pressed = LeftPressed();
  status.right_pressed = RightPressed();
  return status;
}

void XMotor_Update(void)
{
  StepperMotion_Update(&x);
}

void XMotor_TIM4_IRQHandler(void)
{
  StepperMotion_OnPulse(&x);
}
