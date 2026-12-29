#ifndef GANTRY_CONSOLE_H
#define GANTRY_CONSOLE_H

#include "stm32f4xx_hal.h"

HAL_StatusTypeDef GantryConsole_Init(void);
void GantryConsole_Update(void);

#endif /* GANTRY_CONSOLE_H */
