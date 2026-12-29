#include "gantry_console.h"
#include "main.h"
#include "stepper_a4988.h"
#include "x_motor.h"
#include "y_motor.h"

#include <errno.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define GANTRY_DOWN_DIR_HIGH ((uint8_t)!GANTRY_UP_DIR_HIGH)
#define LIMIT_REPORT_STABLE_MS 5U

extern UART_HandleTypeDef huart2;

static const char help[] =
  "Enter X, Y or Z to start. Stop before reversing.\r\n"
  "X / X-       RIGHT / LEFT\r\n"
  "Y / Y-       FRONT / BACK\r\n"
  "Z / Z-       UP / DOWN\r\n"
  "START        Run Z in last direction (default UP)\r\n"
  "XSTEP n      Move X in full steps (+right, -left)\r\n"
  "YSTEP n      Move Y in full steps (+front, -back)\r\n"
  "XSTOP / YSTOP / ZSTOP   Stop one axis\r\n"
  "STOP         Stop all axes, or press ! without Enter\r\n"
  "STATUS       Show all axes, pulse counts and limits\r\n"
  "HELP         Show commands\r\n";

/* USART2 produces bytes. Only the main loop interprets commands. */
static uint8_t rx_byte;
static volatile uint8_t rx_queue[128];
static volatile uint8_t rx_head;
static volatile uint8_t rx_tail;
static volatile uint8_t rx_fault;

/* HAL owns the previous buffer until the next transmit can start. */
static uint8_t tx_buffer[2][768];
static uint8_t tx_index;
static uint16_t tx_length;

static char line[32];
static size_t line_length;
static uint8_t discard_line;
static uint8_t last_dir = GANTRY_UP_DIR_HIGH;
static uint8_t awaiting_limit;
static uint8_t awaiting_x;
static uint8_t awaiting_y;

/* Diagnostic history only. The motor always checks the live input. */
typedef struct
{
  Stepper_LimitStatus_t sample;
  uint32_t edges;
  uint32_t changed_at;
} LimitHistory;

static LimitHistory top_limit;
static LimitHistory bottom_limit;
static uint32_t last_sample_ms;

static void Write(const char *text)
{
  size_t length = strlen(text);
  if (length <= sizeof(tx_buffer[0]) - tx_length)
  {
    memcpy(&tx_buffer[tx_index][tx_length], text, length);
    tx_length += (uint16_t)length;
  }
}

static void FlushOutput(void)
{
  if ((tx_length != 0U) &&
      (HAL_UART_Transmit_IT(&huart2, tx_buffer[tx_index], tx_length) == HAL_OK))
  {
    tx_index ^= 1U;
    tx_length = 0U;
  }
}

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
  if ((huart != &huart2) || (huart->ErrorCode != HAL_UART_ERROR_NONE))
  {
    /* HAL calls the error callback next for a damaged byte. */
    return;
  }

  uint8_t next = (rx_head + 1U) % sizeof(rx_queue);
  if (next == rx_tail)
  {
    rx_fault = 1U;
  }
  else
  {
    rx_queue[rx_head] = rx_byte;
    rx_head = next;
  }
  (void)HAL_UART_Receive_IT(huart, &rx_byte, 1U);
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
  if (huart == &huart2)
  {
    rx_fault = 1U;
    __HAL_UART_CLEAR_OREFLAG(huart);
    if (huart->RxState == HAL_UART_STATE_READY)
    {
      (void)HAL_UART_Receive_IT(huart, &rx_byte, 1U);
    }
  }
}

static void SampleLimit(LimitHistory *history, uint8_t dir, uint32_t now)
{
  Stepper_LimitStatus_t current = Stepper_GetLimitStatus(dir);
  if (current.level != history->sample.level)
  {
    history->edges++;
    history->changed_at = now;
  }
  history->sample = current;
}

static void SampleLimits(uint32_t now)
{
  SampleLimit(&top_limit, GANTRY_UP_DIR_HIGH, now);
  SampleLimit(&bottom_limit, GANTRY_DOWN_DIR_HIGH, now);
  last_sample_ms = now;
}

static void ShowLimit(const char *name, const LimitHistory *history)
{
  char text[80];
  const uint32_t age = last_sample_ms - history->changed_at;
  const char *state = history->sample.pressed ? "PRESSED" : "RELEASED";

  /* Do not present a single unstable sample as a confirmed button press. */
  snprintf(text, sizeof(text), "%s=%s RAW=%u EDGES=%lu STABLE_MS=%lu\r\n",
           name, age < LIMIT_REPORT_STABLE_MS ? "CHANGING" : state,
           (unsigned int)history->sample.level,
           (unsigned long)history->edges, (unsigned long)age);
  Write(text);
}

static void ShowLimits(void)
{
  ShowLimit("TOP(PA0)", &top_limit);
  ShowLimit("BOTTOM(PA1)", &bottom_limit);
}

static void ShowXStatus(XMotor_Status x)
{
  char text[112];
  snprintf(text, sizeof(text),
           "X %s DIR=%s PULSES=%lu\r\nLEFT(PA4)=%s RIGHT(PB0)=%s\r\n",
           x.busy ? "RUNNING" : "STOPPED",
           x.direction == X_MOTOR_RIGHT ? "RIGHT" : "LEFT",
           (unsigned long)x.completed_pulses,
           x.left_pressed ? "PRESSED" : "RELEASED",
           x.right_pressed ? "PRESSED" : "RELEASED");
  Write(text);
}

static void ShowYStatus(YMotor_Status y)
{
  char text[112];
  snprintf(text, sizeof(text),
           "Y %s DIR=%s PULSES=%lu\r\nFRONT(PC10)=%s BACK(PC11)=%s\r\n",
           y.busy ? "RUNNING" : "STOPPED",
           y.direction == Y_MOTOR_FRONT ? "FRONT" : "BACK",
           (unsigned long)y.completed_pulses,
           y.front_pressed ? "PRESSED" : "RELEASED",
           y.back_pressed ? "PRESSED" : "RELEASED");
  Write(text);
}

static void ShowStatus(void)
{
  Stepper_Telemetry_t telemetry;
  char status[48];

  SampleLimits(HAL_GetTick());
  Stepper_GetTelemetry(&telemetry);
  snprintf(status, sizeof(status), "Z %s DIR=%s PULSES=%lu\r\n",
           Stepper_IsBusy() ? "RUNNING" : "STOPPED",
           last_dir == GANTRY_UP_DIR_HIGH ? "UP" : "DOWN",
           (unsigned long)telemetry.completed_pulses);
  Write(status);
  ShowLimits();
  ShowXStatus(XMotor_GetStatus());
  ShowYStatus(YMotor_GetStatus());
}

static void Run(uint8_t dir)
{
  HAL_StatusTypeDef result = Stepper_RunContinuous(dir);
  if (result == HAL_BUSY)
  {
    Write("Z BUSY. Send ZSTOP first.\r\n");
  }
  else if (result != HAL_OK)
  {
    const uint8_t up = (dir == GANTRY_UP_DIR_HIGH);
    const LimitHistory *limit = up ? &top_limit : &bottom_limit;
    SampleLimits(HAL_GetTick());
    if (!limit->sample.pressed ||
        ((last_sample_ms - limit->changed_at) < LIMIT_REPORT_STABLE_MS))
    {
      Write(up ? "BLOCKED PA0 changed at start. Check STATUS.\r\n"
               : "BLOCKED PA1 changed at start. Check STATUS.\r\n");
    }
    else
    {
      Write(up ? "BLOCKED TOP LIMIT (PA0)\r\n" : "BLOCKED BOTTOM LIMIT (PA1)\r\n");
    }
    ShowLimits();
  }
  else
  {
    last_dir = dir;
    awaiting_limit = 1U;
    Write(dir == GANTRY_UP_DIR_HIGH ? "OK UP\r\n" : "OK DOWN\r\n");
  }
}

static void ReportXYStart(char axis, HAL_StatusTypeDef result)
{
  if (result == HAL_BUSY)
  {
    Write(axis == 'X' ? "X BUSY. Send XSTOP first.\r\n" : "Y BUSY. Send YSTOP first.\r\n");
  }
  else if (result != HAL_OK)
  {
    if (axis == 'X')
    {
      Write("X BLOCKED. Check limits or step count.\r\n");
      ShowXStatus(XMotor_GetStatus());
    }
    else
    {
      Write("Y BLOCKED. Check limits or step count.\r\n");
      ShowYStatus(YMotor_GetStatus());
    }
  }
  else if (axis == 'X')
  {
    awaiting_x = 1U;
    Write(XMotor_GetStatus().direction == X_MOTOR_RIGHT ? "OK RIGHT\r\n" : "OK LEFT\r\n");
  }
  else
  {
    awaiting_y = 1U;
    Write(YMotor_GetStatus().direction == Y_MOTOR_FRONT ? "OK FRONT\r\n" : "OK BACK\r\n");
  }
}

static void MoveXYSteps(char axis, const char *argument)
{
  char *end;
  errno = 0;
  long steps = strtol(argument, &end, 10);
  if ((errno == ERANGE) || (*end != '\0') || (steps == 0) ||
      (steps > INT32_MAX) || (steps < INT32_MIN))
  {
    Write("Use XSTEP or YSTEP with nonzero whole steps.\r\n");
    return;
  }
  ReportXYStart(axis, axis == 'X' ? XMotor_MoveSteps((int32_t)steps)
                                 : YMotor_MoveSteps((int32_t)steps));
}

static void Stop(void)
{
  Stepper_EmergencyStop();
  XMotor_Stop();
  YMotor_Stop();
  awaiting_limit = 0U;
  awaiting_x = 0U;
  awaiting_y = 0U;
  Write("OK STOPPED\r\n");
}

/* Match complete commands only. XSTOP and partial XSTEP lines must never start X. */
static const char *AxisAlias(const char *command)
{
  char axis = command[0];
  const char *action = command + 1;
  if ((strncmp(command, "START ", 6U) == 0) && command[6] && !command[7])
  {
    axis = command[6];
    action = "START";
  }
  else if ((strncmp(command, "STOP ", 5U) == 0) && command[5] && !command[6])
  {
    axis = command[5];
    action = "STOP";
  }
  if ((axis != 'X') && (axis != 'Y') && (axis != 'Z'))
  {
    return command;
  }
  while (*action == ' ')
  {
    action++;
  }
  if ((strcmp(action, "STOP") == 0) || (strcmp(action, u8"停止") == 0) ||
      (strcmp(action, u8"軸停止") == 0))
  {
    return axis == 'X' ? "XSTOP" : axis == 'Y' ? "YSTOP" : "ZSTOP";
  }
  if ((*action == '\0') || (strcmp(action, "+") == 0) ||
      (strcmp(action, "START") == 0) || (strcmp(action, u8"啟動") == 0) ||
      (strcmp(action, u8"軸啟動") == 0))
  {
    return axis == 'X' ? "RIGHT" : axis == 'Y' ? "FRONT" : "UP";
  }
  if (strcmp(action, "-") == 0)
  {
    return axis == 'X' ? "LEFT" : axis == 'Y' ? "BACK" : "DOWN";
  }
  return command;
}

static void Execute(char *input)
{
  while (*input == ' ')
  {
    input++;
  }
  for (char *p = input; *p != '\0'; p++)
  {
    if ((*p >= 'a') && (*p <= 'z'))
    {
      *p -= 'a' - 'A';
    }
  }

  const char *command = AxisAlias(input);
  if ((strcmp(command, "STOP") == 0) || (strcmp(command, u8"停止") == 0))
  {
    Stop();
  }
  else if (strcmp(command, "XSTOP") == 0)
  {
    XMotor_Stop();
    awaiting_x = 0U;
    Write("OK X STOPPED\r\n");
  }
  else if (strcmp(command, "YSTOP") == 0)
  {
    YMotor_Stop();
    awaiting_y = 0U;
    Write("OK Y STOPPED\r\n");
  }
  else if (strcmp(command, "ZSTOP") == 0)
  {
    Stepper_EmergencyStop();
    awaiting_limit = 0U;
    Write("OK Z STOPPED\r\n");
  }
  else if (strcmp(command, "LEFT") == 0)
  {
    ReportXYStart('X', XMotor_Run(X_MOTOR_LEFT));
  }
  else if (strcmp(command, "RIGHT") == 0)
  {
    ReportXYStart('X', XMotor_Run(X_MOTOR_RIGHT));
  }
  else if (strcmp(command, "FRONT") == 0)
  {
    ReportXYStart('Y', YMotor_Run(Y_MOTOR_FRONT));
  }
  else if (strcmp(command, "BACK") == 0)
  {
    ReportXYStart('Y', YMotor_Run(Y_MOTOR_BACK));
  }
  else if ((strncmp(command, "XSTEP ", 6U) == 0) || (strncmp(command, "YSTEP ", 6U) == 0))
  {
    MoveXYSteps(command[0], command + 6);
  }
  else if (strcmp(command, "UP") == 0)
  {
    Run(GANTRY_UP_DIR_HIGH);
  }
  else if (strcmp(command, "DOWN") == 0)
  {
    Run(GANTRY_DOWN_DIR_HIGH);
  }
  else if (strcmp(command, "START") == 0)
  {
    Run(last_dir);
  }
  else if (strcmp(command, "STATUS") == 0)
  {
    ShowStatus();
  }
  else if (strcmp(command, "HELP") == 0)
  {
    Write(help);
  }
  else if (*command != '\0')
  {
    Write("Unknown command. Type HELP.\r\n");
  }
}

static void ReadByte(uint8_t byte)
{
  if (byte == '!')
  {
    Write("\r\n");
    Stop();
    line_length = 0U;
    discard_line = 0U;
    Write("> ");
  }
  else if ((byte == '\r') || (byte == '\n'))
  {
    if ((line_length == 0U) && !discard_line)
    {
      return;  /* Also ignore the LF after a CR. */
    }
    Write("\r\n");
    if (discard_line)
    {
      Write("Invalid input. Line discarded.\r\n");
    }
    else
    {
      while ((line_length > 0U) && (line[line_length - 1U] == ' '))
      {
        line_length--;
      }
      line[line_length] = '\0';
      Execute(line);
    }
    line_length = 0U;
    discard_line = 0U;
    Write("> ");
  }
  else if (!discard_line)
  {
    if ((byte == '\b') || (byte == 0x7fU))
    {
      if (line_length > 0U)
      {
        line_length--;
        Write("\b \b");
      }
    }
    /* Keep UTF-8 bytes intact for the exact Chinese commands in Execute(). */
    else if ((byte >= ' ') && (line_length < sizeof(line) - 1U))
    {
      line[line_length++] = (char)byte;
      const char echo[] = {(char)byte, '\0'};
      Write(echo);
    }
    else
    {
      /* Never interpret a truncated line as a valid motion command. */
      discard_line = 1U;
    }
  }
}

HAL_StatusTypeDef GantryConsole_Init(void)
{
  top_limit.sample = Stepper_GetLimitStatus(GANTRY_UP_DIR_HIGH);
  bottom_limit.sample = Stepper_GetLimitStatus(GANTRY_DOWN_DIR_HIGH);
  last_sample_ms = HAL_GetTick();
  top_limit.changed_at = last_sample_ms;
  bottom_limit.changed_at = last_sample_ms;

  __HAL_UART_CLEAR_OREFLAG(&huart2);
  if (HAL_UART_Receive_IT(&huart2, &rx_byte, 1U) != HAL_OK)
  {
    return HAL_ERROR;
  }
  char startup[96];
  snprintf(startup, sizeof(startup),
           "\r\nGantry ready. STOPPED\r\nStart RPM: X=%u Y=%u Z=%u (Z target=%u)\r\n",
           X_START_RPM, Y_START_RPM, Z_START_RPM, Z_TARGET_RPM);
  Write(startup);
  Write(help);
  Write("> ");
  FlushOutput();
  return HAL_OK;
}

void GantryConsole_Update(void)
{
  const uint32_t now = HAL_GetTick();
  if (now != last_sample_ms)
  {
    SampleLimits(now);
  }

  if (rx_fault)
  {
    /* A missing byte could have been part of STOP. Resync at a newline. */
    rx_tail = rx_head;
    rx_fault = 0U;
    line_length = 0U;
    discard_line = 1U;
    Write("\r\nUART RX error. ");
    Stop();
    Write("Press Enter to clear input.\r\n");
  }

  uint8_t report_x = awaiting_x && !XMotor_IsBusy();
  uint8_t report_y = awaiting_y && !YMotor_IsBusy();
  uint8_t report_z = awaiting_limit && !Stepper_IsBusy();
  if (report_x)
  {
    XMotor_Status x = XMotor_GetStatus();
    awaiting_x = 0U;
    if (x.limit_hit)
    {
      Write(x.direction == X_MOTOR_RIGHT ? "\r\nX STOPPED AT RIGHT LIMIT (PB0)\r\n"
                                         : "\r\nX STOPPED AT LEFT LIMIT (PA4)\r\n");
    }
    else
    {
      Write("\r\nX MOVE COMPLETE\r\n");
    }
    if (!report_z)
    {
      ShowXStatus(x);
    }
  }
  if (report_y)
  {
    YMotor_Status y = YMotor_GetStatus();
    awaiting_y = 0U;
    if (y.limit_hit)
    {
      Write(y.direction == Y_MOTOR_FRONT ? "\r\nY STOPPED AT FRONT LIMIT (PC10)\r\n"
                                         : "\r\nY STOPPED AT BACK LIMIT (PC11)\r\n");
    }
    else
    {
      Write("\r\nY MOVE COMPLETE\r\n");
    }
    if (!report_z)
    {
      ShowYStatus(y);
    }
  }
  if (report_z)
  {
    awaiting_limit = 0U;
    Write(last_dir == GANTRY_UP_DIR_HIGH ? "\r\nSTOPPED AT TOP LIMIT (PA0)\r\n"
                                         : "\r\nSTOPPED AT BOTTOM LIMIT (PA1)\r\n");
    ShowStatus();
  }
  if (report_x || report_y || report_z)
  {
    Write("> ");
    line[line_length] = '\0';
    Write(line);
  }

  /* Bound each pass so serial input cannot starve Stepper_Update(). */
  const uint8_t end = rx_head;
  while ((rx_tail != end) && !rx_fault)
  {
    uint8_t byte = rx_queue[rx_tail];
    rx_tail = (rx_tail + 1U) % sizeof(rx_queue);
    ReadByte(byte);
  }
  FlushOutput();
}
