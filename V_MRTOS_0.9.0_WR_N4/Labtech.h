#ifndef LABTECH_H
#define LABTECH_H

#include <Arduino.h>
#include <ModbusMaster.h>
#include "handleRS485.h"

typedef struct WTMltech_s
{
  char* name;
  uint16_t address;
  DataType type;
} WTMltech_t;


extern WTMltech_t Labtech_register_details[MAX_LTECH_REGISTERS];

extern volatile float* wtm_ltech_value;

void readWTMLTECH();

#endif