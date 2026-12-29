#include "y_motor.h"
#include "main.h"
#include "stepper_motion.h"

static StepperMotion y;

static uint8_t BackPressed(void)
{
  return HAL_GPIO_ReadPin(Y_LIMIT_BACK_GPIO_Port, Y_LIMIT_BACK_Pin) ==
         Y_LIMIT_BACK_PRESSED_STATE;
}

static uint8_t FrontPressed(void)
{
  return HAL_GPIO_ReadPin(Y_LIMIT_FRONT_GPIO_Port, Y_LIMIT_FRONT_Pin) ==
         Y_LIMIT_FRONT_PRESSED_STATE;
}

static uint8_t LimitActive(uint8_t dir_high)
{
  return (dir_high == Y_FRONT_DIR_HIGH) ? FrontPressed() : BackPressed();
}

/* NUCLEO-F446RE CN10-2 DIR, CN10-4 STEP, CN10-6 ENABLE. */
static const StepperHardware hardware = {
  .timer = TIM3,
  .irq = TIM3_IRQn,
  .dir_port = Y_DIR_GPIO_Port,
  .dir_pin = Y_DIR_Pin,
  .enable_port = Y_ENABLE_GPIO_Port,
  .enable_pin = Y_ENABLE_Pin,
  .limit_active = LimitActive
};

void YMotor_Init(void)
{
  __HAL_RCC_TIM3_CLK_ENABLE();
  StepperMotion_InitFixed16(&y, &hardware, Y_STEP_GPIO_Port, Y_STEP_Pin, GPIO_AF2_TIM3);
  y.start_speed_rpm = Y_START_RPM;
  y.current_dir_high = Y_FRONT_DIR_HIGH;
}

HAL_StatusTypeDef YMotor_SetSpeed(float rpm)
{
  return StepperMotion_SetSpeed(&y, rpm);
}

HAL_StatusTypeDef YMotor_Run(YMotor_Direction direction)
{
  if ((direction != Y_MOTOR_BACK) && (direction != Y_MOTOR_FRONT))
  {
    return HAL_ERROR;
  }
  uint8_t dir_high = (direction == Y_MOTOR_FRONT) ? Y_FRONT_DIR_HIGH : !Y_FRONT_DIR_HIGH;
  return StepperMotion_Start(&y, dir_high, 0U);
}

HAL_StatusTypeDef YMotor_MoveSteps(int32_t full_steps)
{
  return StepperMotion_MoveSteps(&y, full_steps, Y_FRONT_DIR_HIGH);
}

void YMotor_Stop(void)
{
  StepperMotion_EmergencyStop(&y);
}

uint8_t YMotor_IsBusy(void)
{
  return y.motion_active;
}

YMotor_Status YMotor_GetStatus(void)
{
  YMotor_Status status;
  StepperSnapshot snapshot = StepperMotion_Snapshot(&y);
  status.busy = snapshot.busy;
  status.completed_pulses = snapshot.completed_pulses;
  status.limit_hit = snapshot.limit_hit;
  status.direction = (snapshot.dir_high == Y_FRONT_DIR_HIGH) ? Y_MOTOR_FRONT : Y_MOTOR_BACK;
  status.back_pressed = BackPressed();
  status.front_pressed = FrontPressed();
  return status;
}

void YMotor_Update(void)
{
  StepperMotion_Update(&y);
}

void YMotor_TIM3_IRQHandler(void)
{
  StepperMotion_OnPulse(&y);
}
