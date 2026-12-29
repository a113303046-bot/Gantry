#ifndef TEST_HAL_H
#define TEST_HAL_H

/* Host-only stand-ins. Tests drive CC1 events and USART bytes explicitly. */
#include <stddef.h>
#include <stdint.h>

typedef enum { HAL_OK, HAL_ERROR, HAL_BUSY } HAL_StatusTypeDef;
typedef enum { GPIO_PIN_RESET, GPIO_PIN_SET } GPIO_PinState;
typedef enum { TIM1_CC_IRQn, TIM3_IRQn, TIM4_IRQn } IRQn_Type;
typedef struct { uint32_t pins; } GPIO_TypeDef;
typedef struct { uint32_t Pin, Mode, Pull, Speed, Alternate; } GPIO_InitTypeDef;
typedef struct { uint32_t ErrorCode, RxState; } UART_HandleTypeDef;
typedef struct {
  uint32_t CR1, PSC, ARR, CCR1, CCMR1, CCER, BDTR, DIER, EGR, SR, CNT;
} TIM_TypeDef;

extern TIM_TypeDef timer1, timer3, timer4;
extern GPIO_TypeDef port_a, port_b, port_c;
extern uint32_t tick, mask;
#define TIM1 (&timer1)
#define TIM3 (&timer3)
#define TIM4 (&timer4)
#define GPIOA (&port_a)
#define GPIOB (&port_b)
#define GPIOC (&port_c)
#define GPIO_PIN_0 (1U << 0)
#define GPIO_PIN_1 (1U << 1)
#define GPIO_PIN_3 (1U << 3)
#define GPIO_PIN_4 (1U << 4)
#define GPIO_PIN_5 (1U << 5)
#define GPIO_PIN_6 (1U << 6)
#define GPIO_PIN_7 (1U << 7)
#define GPIO_PIN_8 (1U << 8)
#define GPIO_PIN_9 (1U << 9)
#define GPIO_PIN_10 (1U << 10)
#define GPIO_PIN_11 (1U << 11)
#define GPIO_MODE_OUTPUT_PP 1U
#define GPIO_MODE_AF_PP 2U
#define GPIO_NOPULL 0U
#define GPIO_PULLDOWN 2U
#define GPIO_SPEED_FREQ_LOW 0U
#define GPIO_SPEED_FREQ_VERY_HIGH 3U
#define GPIO_AF1_TIM1 1U
#define GPIO_AF2_TIM3 2U
#define GPIO_AF2_TIM4 2U
#define TIM_CR1_CEN 1U
#define TIM_CR1_ARPE 128U
#define TIM_CCMR1_OC1M_1 32U
#define TIM_CCMR1_OC1M_2 64U
#define TIM_CCMR1_OC1PE 8U
#define TIM_CCER_CC1E 1U
#define TIM_BDTR_MOE 32768U
#define TIM_SR_CC1IF 2U
#define TIM_DIER_CC1IE 2U
#define TIM_EGR_UG 1U
#define HAL_UART_ERROR_NONE 0U
#define HAL_UART_STATE_READY 0U
#define __HAL_RCC_GPIOA_CLK_ENABLE() ((void)0)
#define __HAL_RCC_GPIOB_CLK_ENABLE() ((void)0)
#define __HAL_RCC_TIM1_CLK_ENABLE() ((void)0)
#define __HAL_RCC_TIM3_CLK_ENABLE() ((void)0)
#define __HAL_RCC_TIM4_CLK_ENABLE() ((void)0)
#define __HAL_UART_CLEAR_OREFLAG(h) ((void)(h))
#define HAL_NVIC_SetPriority(i, p, s) ((void)(i))
#define HAL_NVIC_ClearPendingIRQ(i) ((void)(i))
#define HAL_NVIC_EnableIRQ(i) ((void)(i))
#define HAL_GetTick() tick
#define HAL_IncTick() (++tick)
#define __get_PRIMASK() mask
#define __disable_irq() (mask = 1U)
#define __set_PRIMASK(value) (mask = (value))
#define HAL_UART_IRQHandler(h) ((void)(h))

void HAL_GPIO_Init(GPIO_TypeDef *, GPIO_InitTypeDef *);
GPIO_PinState HAL_GPIO_ReadPin(GPIO_TypeDef *, uint16_t);
void HAL_GPIO_WritePin(GPIO_TypeDef *, uint16_t, GPIO_PinState);
HAL_StatusTypeDef HAL_UART_Transmit_IT(UART_HandleTypeDef *, uint8_t *, uint16_t);
HAL_StatusTypeDef HAL_UART_Receive_IT(UART_HandleTypeDef *, uint8_t *, uint16_t);
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *);
void HAL_UART_ErrorCallback(UART_HandleTypeDef *);

#endif
