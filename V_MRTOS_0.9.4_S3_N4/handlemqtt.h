#ifndef HANDLEMQTT_H
#define HANDLEMQTT_H

#include <Arduino.h> 
#include <ModbusMaster.h>
#include <PubSubClient.h>
#include <WiFi.h>
#include <HTTPClient.h>
#include <EEPROM.h>
#include <Update.h>
#include <ArduinoJson.h>
#include "freeRTOS\freeRTOS.h"
#include "freeRTOS\task.h"
#include "freertos\semphr.h"


#define MAX_SLAVES 50

// -------- Server_Base Flag --------
extern bool server_base_flag[MAX_SLAVES + 1];

extern SemaphoreHandle_t rs485Semaphore;


#define RELAY_PIN 26

#define ELM_RELAY_ON 0XA1B9
#define ELM_RELAY_OFF 0XA1BA

#define WTMamax_RELAY_ON 0xAAAA
#define WTMamax_RELAY_OFF 0xFFFF

#define WTMltech_RELAY_ON 0xAAAA
#define WTMltech_RELAY_OFF 0xFFFF

#define BALANCE_REGISTER 0xA1B5
#define CLEAR_BALANCE_REGISTER 0xA1BF

#define DAILY_CHARGE_REGISTER 0xA1B6

#define Happy_Hour_OFFSET 0xA1C8
#define Happy_Day_OFFSET 0xA1C7

#define EB_Terrif_OFFSET 0xA1B4
#define DG_Terrif_OFFSET 0xA1B3

#define ELM_DEFAULT_RELAY 0xA1BB

#define SLAVE_ID_OFFSET 0xA1CB

#define FACTORY_RESET_OFFSET 0x0085

extern TaskHandle_t sendToAWSTaskHandle;
extern TaskHandle_t rs485_rwTaskHandle;
extern TaskHandle_t rs485_WTM_rwTaskHandle;
extern TaskHandle_t wifiReconnectTaskHandle;

//Consol log levels
extern const String DEBUG;
extern const String INFO;
extern const String ERROR;

extern const int AWS_DELAY_ADDR;
extern const int RS485_DELAY_ADDR;

extern int defaultDelay;
extern int delayAWS;
extern int delayRS485;

extern String aws_pubtopic;
extern const char* pubTopicPath;
extern String aws_handshaketopic;

extern ModbusMaster node;
extern PubSubClient client;

extern bool relaystatus;

//ENUMs for mqtt handling
enum Commandtype { RELAY_CONTROL, FIRMWARE_UPDATE, RECHARGE_BALANCE, DAILY_CHARGE, CLEAR_BALANCE, FACTORY_RESET, POLLING_INTERVAL, DEVICE_STATUS, Happy_Hour, CLEAR_HAPPYHOUR, Happy_Day, EB_Terrif, DG_Terrif, Slave_ID, EB_Load_Setting, DG_Load_Setting, UNKNOWN_COMMAND};
enum Action {RESTART_DEVICE, RELAY_ON_HIGH, RELAY_ON_LOW, RELAY_OFF_HIGH, RELAY_OFF_LOW, RELAY_ON, RELAY_OFF, RELAY_DEFAULT, LOAD_STATUS, GW_RELAY_STATUS, RELAY_STATUS, UNKNOWN_ACTION};
enum Devicetype {GW_WIFI, ELM, WTM, UNKNOWN_DEVICE};

void messageHandler(String message);
void handleGWRelay(Action action);
void clearBalance(uint8_t deviceID, const String& vendor);
void factoryReset(uint8_t deviceID, const String& vendor);
void rechargeBalance(uint8_t deviceID, uint16_t amount, const String& vendor);
void dailycharge(uint8_t deviceID, uint16_t amount, const String& vendor);
void happyhour(uint8_t, uint8_t, uint8_t, const String&);
void clearhappyhour(uint8_t deviceID, const String& vendor);
void happyday(uint8_t, uint32_t, const String&);
void ebterrif(uint8_t deviceID, uint16_t money, const String& vendor);
void dgterrif(uint8_t deviceID, uint16_t paisa, const String& vendor);
void slaveid(uint8_t deviceID, uint16_t newslaveid, const String& vendor);
void handleELMrelay(uint8_t deviceID, const String& vendor, Action action);
void handleWTMrelay(uint8_t deviceID, const String& vendor, Action action);
void performOTA(const String& URL);
void checkELMstatus(uint8_t deviceID, const String& vendor, Action action);
void checkWTMload(uint8_t deviceID, const String& vendor, Action action);
void setpolldelay(int delayAWS, int delayRS485);
void buildELMStatusPayload(JsonDocument& doc, bool load, bool success);
void buildWTMStatusPayload(JsonDocument& doc, const String& vendor, bool load, bool success);
void buildclearbalancepayload(JsonDocument& doc, bool success);
void buildFactoryResetPayload(JsonDocument& doc, bool success);
void buildclearhappyhourpayload(JsonDocument& doc, bool success);
void buildrechargepayload(JsonDocument& doc, bool success, uint32_t balance);
void buildhappyhourpayload(JsonDocument& doc, bool success);
void buildhappydaypayload(JsonDocument& doc, bool success);
void buildebterrifpayload(JsonDocument& doc, bool success);
void buildDailyRechargePayload(JsonDocument& doc, bool success);
void builddgterrifpayload(JsonDocument& doc, bool success);
void buildSlaveIDPayload(JsonDocument& doc, bool success);
void buildgwrelaypayload(JsonDocument& doc, bool success);
void buildDeviceRelaypayload(JsonDocument& doc, const String& devicetype, const String& vendor, uint8_t deviceID, bool success);
void pretransmission();
void posttransmission();
void logMessage(const String& level, const char* format, ...);
void deleteTasks();
void restartESP();
String readFile(const char* path);
void checkgwrelaystatus();
void buildgwrelaystatuspayload(JsonDocument& doc, bool success);
void buildrestartpayload(bool success);
void defaultpayload(bool success);
void elmLoadstatus(JsonDocument& doc);
void elmRelaystatus(JsonDocument& doc, uint8_t deviceID);
void buildelmrelaystatuspayload(JsonDocument& doc, bool success);
void buildotaupdatepayload(JsonDocument& doc, bool success);
void buildpolldelay(bool success);
void initServerBaseFlag();
void saveServerBaseFlag(uint8_t slaveID, bool value);

void elmRelaystatus_single(JsonDocument& doc, uint8_t deviceID);
void elmRelaystatus_multi(JsonDocument& doc, uint8_t deviceID);
void publishHandshakePayload(JsonDocument& doc, uint8_t slave_id);

void publishRelayStatusDefault(uint8_t deviceID, bool success);


bool handleEBLoad(uint8_t deviceID, uint16_t load, const String& vendor);
bool handleDGLoad(uint8_t deviceID, uint16_t load, const String& vendor);
void buildEBLoadPayload(JsonDocument& doc, bool success);
void buildDGLoadPayload(JsonDocument& doc, bool success);

#endif 
