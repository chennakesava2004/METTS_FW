#ifndef SUNSTAR_H
#define SUNSTAR_H

#include <Arduino.h>
#include <ModbusMaster.h>
#include "handleRS485.h"


#define MAX_SUNSTAR_REGISTERS 3


typedef struct Sunstar_s 
{
  char* name;
  uint16_t address;
  char* reg_param;
  int scaling_factor;
  DataType type;
} Sunstar_t;

extern Sunstar_t Sunstar_register_details[MAX_SUNSTAR_REGISTERS];

typedef struct elm_max_slaves_array_s 
{
   volatile float elm_reg_val[MAX_SUNSTAR_REGISTERS];
} elm_max_slaves_array_t;

extern elm_max_slaves_array_t elm_max_slaves_array[MAX_SLAVES];

extern volatile float* elm_value;

void initSunstarSimulation();
void readSunstar();


#endif