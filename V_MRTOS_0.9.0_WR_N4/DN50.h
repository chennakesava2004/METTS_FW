#ifndef DN50_H
#define DN50_H

#include <Arduino.h>
#include <ModbusMaster.h>
#include "handleRS485.h"

typedef struct {
  const char* name;
  uint16_t address;
  DataType type;
} WTMltechdn50_t;

extern WTMltechdn50_t Labtechdn50_register_details[MAX_LTECH_REGISTERS];

extern volatile float* wtm_ltechdn50_value;

void readWTMLTECHDN50();

#endif