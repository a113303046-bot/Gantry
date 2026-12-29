#include "gantry_console.h"
#include "main.h"
#include "stepper_a4988.h"

#include <stdio.h>
#include <string.h>

#define GANTRY_DOWN_DIR_HIGH ((uint8_t)!GANTRY_UP_DIR_HIGH)
#define LIMIT_REPORT_STABLE_MS 5U

extern UART_HandleTypeDef huart2;

static const char help[] =
  "UP / DOWN    Start moving (STOP before reversing)\r\n"
  "START        Run in last direction (default UP)\r\n"
  "STOP         Stop pulses immediately, or press ! without Enter\r\n"
  "STATUS       Show motion, STEP count and raw limit inputs\r\n"
  "HELP         Show commands\r\n";

/* USART2 produces bytes. Only the main loop interprets commands. */
static uint8_t rx_byte;
static volatile uint8_t rx_queue[128];
static volatile uint8_t rx_head;
static volatile uint8_t rx_tail;
static volatile uint8_t rx_fault;

/* HAL owns the previous buffer until the next transmit can start. */
static uint8_t tx_buffer[2][512];
static uint8_t tx_index;
static uint16_t tx_length;

static char line[32];
static size_t line_length;
static uint8_t discard_line;
static uint8_t last_dir = GANTRY_UP_DIR_HIGH;
static uint8_t awaiting_limit;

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

static void ShowStatus(void)
{
  Stepper_Telemetry_t telemetry;
  char status[48];

  SampleLimits(HAL_GetTick());
  Stepper_GetTelemetry(&telemetry);
  snprintf(status, sizeof(status), "%s DIR=%s PULSES=%lu\r\n",
           Stepper_IsBusy() ? "RUNNING" : "STOPPED",
           last_dir == GANTRY_UP_DIR_HIGH ? "UP" : "DOWN",
           (unsigned long)telemetry.completed_pulses);
  Write(status);
  ShowLimits();
}

static void Run(uint8_t dir)
{
  HAL_StatusTypeDef result = Stepper_RunContinuous(dir);
  if (result == HAL_BUSY)
  {
    Write("BUSY. Send STOP first.\r\n");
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

static void Stop(void)
{
  Stepper_EmergencyStop();
  awaiting_limit = 0U;
  Write("OK STOPPED\r\n");
}

static void Execute(char *command)
{
  while (*command == ' ')
  {
    command++;
  }
  for (char *p = command; *p != '\0'; p++)
  {
    if ((*p >= 'a') && (*p <= 'z'))
    {
      *p -= 'a' - 'A';
    }
  }

  if (strcmp(command, "STOP") == 0)
  {
    Stop();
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
    else if ((byte >= ' ') && (byte <= '~') && (line_length < sizeof(line) - 1U))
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
  Write("\r\nGantry ready. STOPPED\r\n");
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

  if (awaiting_limit && !Stepper_IsBusy())
  {
    awaiting_limit = 0U;
    Write(last_dir == GANTRY_UP_DIR_HIGH ? "\r\nSTOPPED AT TOP LIMIT (PA0)\r\n"
                                         : "\r\nSTOPPED AT BOTTOM LIMIT (PA1)\r\n");
    ShowStatus();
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
