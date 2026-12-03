#ifndef __VOFA_H
#define __VOFA_H

#include "main.h"

typedef union
{
  float fdata;
  unsigned long ldata;
}FloatLongType;

extern uint8_t Vofa_data[8];

void VOFA_Send_Message(UART_HandleTypeDef *huart);

#endif


