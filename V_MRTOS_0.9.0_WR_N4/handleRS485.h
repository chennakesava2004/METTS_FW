#ifndef RS485HANDLER_H
#define RS485HANDLER_H

#include <Arduino.h>
#include <ModbusMaster.h>

#define MAX_SLAVES 50
#define MAX_AMAX_REGISTERS 3
#define MAX_LTECH_REGISTERS 2
#define MAX_LTECHDN50_REGISTERS 2
#define MAX_EFEX_REGISTERS 3

#define RX_PIN 16        //18
#define TX_PIN 17        //17
#define DE_PIN 27        //6
#define RE_PIN 26        //7

enum DataType {FLOAT_INV, INT, BIG_ENDIAN_TYPE, FLOAT_TYPE, BIG_ENDIAN_TYPE_DN50};
enum DeviceType {ENTRAK, ACCUMAX, SUNSTAR, LABTECH, EFEX, LABTECHDN50};

typedef struct wtm_max_slaves_array_s 
{
  volatile float wtm_amax_reg_val[MAX_AMAX_REGISTERS];
  volatile float wtm_ltech_reg_val[MAX_LTECH_REGISTERS];
  volatile float wtm_ltechdn50_reg_val[MAX_LTECHDN50_REGISTERS];
  volatile float wtm_efex_reg_val[MAX_EFEX_REGISTERS];
} wtm_max_slaves_array_t;

typedef struct MeterConfig_s 
{
   String meterType;
   uint32_t slaveID[MAX_SLAVES];
} MeterConfig_t;

typedef struct error_counter_s {
  int aws_connect_fail;
  int wifi_connect_fail;
  uint32_t elm_read_fail[MAX_SLAVES];
  uint32_t wtmamax_read_fail[MAX_SLAVES];
  uint32_t wtmltech_read_fail[MAX_SLAVES];
  uint32_t wtmltechdn50_read_fail[MAX_SLAVES];
  uint32_t wtmefex_read_fail[MAX_SLAVES];
} error_counter_t;

extern MeterConfig_t sunstarConfig;
extern MeterConfig_t accumaxConfig;
extern MeterConfig_t labtechConfig;
extern MeterConfig_t labtechdn50Config;
extern MeterConfig_t efexConfig;
extern error_counter_t error_counter;
extern wtm_max_slaves_array_t wtm_max_slaves_array[MAX_SLAVES];

extern const String DEBUG;
extern const String INFO;
extern const String ERROR;

extern int defaultDelay;
extern int delayAWS;
extern int delayRS485;

extern const int AWS_DELAY_ADDR;
extern const int RS485_DELAY_ADDR;

extern volatile float* etrak_value;

extern ModbusMaster node;

float readModbus(const char* reg_name, uint16_t address, uint8_t slave_index, uint8_t bytes, DataType type, DeviceType Device, uint8_t slaveid);
float handleFloatInverse(const char* register_name);
float readAccumax(uint16_t reg1, uint16_t reg2);
// float readEfexcuflow(uint16_t cumflow1, uint16_t cumflow2);
// uint32_t readEfexinstflow(uint32_t instflow);
// uint16_t handleEFEXRegcuflow(const char* register_name);
// uint32_t handleEFEXReginstflow(const char* register_name);
float handleInstantaneousFlow(const char* register_name, uint8_t slaveid); 
float handleCumulativeFlow(const char* register_name, uint8_t slaveid); 
uint32_t handleInt();
uint16_t handleBigEndian(const char* register_name);
float handleBigEndiandn50(const char* register_name);
uint16_t sendResultType(DeviceType Dev, uint16_t reg_address, uint8_t reg_bytes);
void handleErrorcount(DeviceType dev, uint8_t index);
void initializeModbus(uint8_t deviceid);
void pretransmission();
void posttransmission();
void logMessage(const String& level, const char* format, ...);
void mst_nb_delay(uint32_t ms);

#endif
