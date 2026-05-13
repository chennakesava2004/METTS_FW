#include <Arduino.h>
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "handlemqtt.h"

// bool server_base_flag = true;

// bool server_base_flag[MAX_SLAVES + 1] = {1};

// #define EEPROM_SERVER_BASE_ADDR  0x30   // safe unused address

bool relaystatus;

volatile bool isSinglePhaseMeter = false;   // Default → Two Phase Logic

const int EEPROM_SIZE = 512;

Commandtype getcommandtype(const String& type) {
  if (type == "RELAY_CONTROL") return RELAY_CONTROL;
  if (type == "FIRMWARE_UPDATE") return FIRMWARE_UPDATE;
  if (type == "RECHARGE_BALANCE") return RECHARGE_BALANCE;
  if (type == "DAILY_CHARGE") return DAILY_CHARGE;
  if (type == "CLEAR_BALANCE") return CLEAR_BALANCE;
  if (type == "POLLING_INTERVAL") return POLLING_INTERVAL;
  if (type == "DEVICE_STATUS") return DEVICE_STATUS;
  if(type == "Happy_Hour") return Happy_Hour;
  if (type == "CLEAR_HAPPYHOUR") return CLEAR_HAPPYHOUR;
  if(type == "Happy_Day") return Happy_Day;
  if(type == "EB_Terrif") return EB_Terrif;
  if(type == "DG_Terrif") return DG_Terrif;
  if(type == "Slave_ID") return Slave_ID;
  if(type == "FACTORY_RESET") return FACTORY_RESET;
  if (type == "EB_Load_Setting") return EB_Load_Setting;
  if (type == "DG_Load_Setting") return DG_Load_Setting;
  return UNKNOWN_COMMAND;
}

Action getAction(const String& action) {
  if (action == "RELAY_ON_HIGH") return RELAY_ON_HIGH;
  if (action == "RELAY_OFF_HIGH") return RELAY_OFF_HIGH;
  if (action == "RELAY_ON_LOW") return RELAY_ON_LOW;
  if (action == "RELAY_OFF_LOW") return RELAY_OFF_LOW;
  if (action == "RELAY_ON") return RELAY_ON;
  if (action == "RELAY_OFF") return RELAY_OFF;
  if(action == "RELAY_DEFAULT") return RELAY_DEFAULT;
  if (action == "LOAD_STATUS") return LOAD_STATUS;
  if (action == "GW_RELAY_STATUS") return GW_RELAY_STATUS;
  if (action == "RELAY_STATUS") return RELAY_STATUS;
  return UNKNOWN_ACTION;
}

Devicetype getDevicetype(const String& type) {
  if (type == "GW_WiFi") return GW_WIFI;
  if (type == "ELM") return ELM;
  if (type == "WTM") return WTM;
  return UNKNOWN_DEVICE;
}

typedef void (*GWRelayHandle)(Action);
typedef void (*DeviceRelayHandle)(uint8_t, const String&, Action);
typedef void (*BalanceHandle)(uint8_t, const String&);
typedef void (*RechargeHandle)(uint8_t, uint16_t, const String&);
typedef void (*DailychargeHandle)(uint8_t, uint16_t, const String&);
typedef void (*UpdateHandle)(const String&);
typedef void (*DelayHandle)(int, int);
typedef void (*DeviceHandle)(uint8_t, const String&, Action);
typedef void(*HourHandle)(uint8_t, uint8_t, uint8_t, const String&);
typedef void (*ClearHandle)(uint8_t, const String&);
typedef void (*FactoryHandle)(uint8_t, const String&);
typedef void(*DayHandle)(uint8_t, uint32_t, const String&);
typedef void(*EBTerrifHandle)(uint8_t, uint16_t, const String&);
typedef void(*DGTerrifHandle)(uint8_t, uint16_t, const String&);
typedef void(*SlaveHandle)(uint8_t, uint16_t, const String&);

GWRelayHandle gwrelayhandle[] = { handleGWRelay };
DeviceRelayHandle devicerelayhandle[] = { handleELMrelay, handleWTMrelay };
BalanceHandle handlebalance[] = { clearBalance };
RechargeHandle handlerecharge = { rechargeBalance }; 
DailychargeHandle handledailycharge = { dailycharge }; 
UpdateHandle otaupdate[] = { performOTA };
DelayHandle polldelay[] = { setpolldelay };
DeviceHandle checkstatus[] = { checkELMstatus, checkWTMload };
HourHandle handleHour = {happyhour};
ClearHandle handleClear[] = { clearhappyhour };
FactoryHandle handleFactory[] = {factoryReset};
DayHandle handleDay = {happyday};
EBTerrifHandle handleEBTerrif = {ebterrif};
DGTerrifHandle handleDGTerrif = {dgterrif};
SlaveHandle handleSlave = {slaveid};


// Handle incoming messages
void messageHandler(String message) {
  if (xSemaphoreTake(rs485Semaphore, pdMS_TO_TICKS(10000)) == pdTRUE){
  StaticJsonDocument<512> cmnd;

  DeserializationError error = deserializeJson(cmnd, message);

  if (error) {
    logMessage(ERROR, "Could not parse JSON");
    return;
  }

  JsonArray commands = cmnd["MSW_GW_CMD"].as<JsonArray>();

  for (JsonObject cmd : commands) {
    String serialno = cmd["Serial_no"];
    String commandtype = cmd["Command"];
    String actionstr = cmd["Action"];
    String devicetypestr = cmd["Device_type"];
    String vendor = cmd["Vendor"];
    uint8_t deviceID = cmd["Device_ID"].as<uint8_t>();
    String URL = cmd["URL"];
    uint16_t amount = cmd["Amount"];
    uint16_t charge = cmd["Amount_Pisa"];
    uint8_t starthour = cmd["Start_Hour"];
    uint8_t endhour = cmd["End_Hour"];
    uint32_t time = cmd["Time"];
    uint16_t money = cmd["Money"];
    uint16_t paisa = cmd["Paisa"];
    uint16_t newslaveid = cmd["New_Slave_ID"];
    int delayAWS = cmd["AWS_Interval"];
    int delayRS485 = cmd["RS485_Interval"];

    uint16_t eb_load = 0;
    uint16_t dg_load = 0;

    if (cmd.containsKey("EBLoad")) {
        if (cmd["EBLoad"].is<const char*>()) {
            eb_load = String(cmd["EBLoad"].as<const char*>()).toInt();
        } else {
            eb_load = cmd["EBLoad"].as<uint16_t>();
        }
    }

    if (cmd.containsKey("DGLoad")) {
        if (cmd["DGLoad"].is<const char*>()) {
            dg_load = String(cmd["DGLoad"].as<const char*>()).toInt();
        } else {
            dg_load = cmd["DGLoad"].as<uint16_t>();
        }
    }
        
    String mac_address = WiFi.macAddress();

    if (serialno == mac_address) {
      // logMessage(INFO, "Device verified, performing actions..");
    } else {
      logMessage(ERROR, "Device not verified, cannot perform actions");
      defaultpayload(false);
      continue;
    }

  // -------- SERVER_BASE FLAG HANDLING --------
  // if (cmd.containsKey("Server_Base"))
  // {
  //     // bool newFlag = cmd["Server_Base"];

  //     // saveServerBaseFlag(newFlag);

  //     bool newFlag = cmd["Server_Base"];
  //     saveServerBaseFlag(deviceID, newFlag);

  //     // StaticJsonDocument<128> doc;
  //     // doc["Server_Base"] = server_base_flag;
  //     // doc["success"] = true;

  //     // char buf[128];
  //     // serializeJson(doc, buf);
  //     // String handshakeTopic = aws_pubtopic + "/handshake";
  //     // client.publish(handshakeTopic.c_str(), buf);

  //     StaticJsonDocument<128> doc;
  //     doc["Device_ID"] = deviceID;
  //     doc["Server_Base"] = server_base_flag[deviceID];
  //     doc["success"] = true;

  //     char buf[128];
  //     serializeJson(doc, buf);

  //     client.publish(aws_handshaketopic.c_str(), buf);


  //     xSemaphoreGive(rs485Semaphore);   // 🔐 critical
  //     return;
  // }

    Commandtype cmdtype = getcommandtype(commandtype);
    Action action = getAction(actionstr);
    Devicetype devicetype = getDevicetype(devicetypestr);

    if (actionstr == "RESTART_DEVICE") {
      logMessage(INFO, "Restarting Gateway..");
      buildrestartpayload(true);
      delay(2000);
      ESP.restart();
      buildrestartpayload(false);
      continue;
    } else if (actionstr == "GW_RELAY_STATUS") {
      checkgwrelaystatus();
      continue;
    }

    if (actionstr == "CLEAR_EEPROM"){
      logMessage(INFO, "Restarting Gateway..");
      buildrestartpayload(true);
      delay(2000);
      Serial.println("Clearing EEPROM...");

      for (int i = 0; i < EEPROM_SIZE; i++) {
        EEPROM.write(i, 0);  
      }

      EEPROM.commit();
  
      Serial.println("EEPROM cleared successfully!");
      buildrestartpayload(false);
      delay(2000);
      ESP.restart();
      continue;
    }

    switch (cmdtype) {
      case RELAY_CONTROL:
        switch (devicetype) {
          case GW_WIFI:
            gwrelayhandle[0](action);
            break;
          case ELM:
            devicerelayhandle[0](deviceID, vendor, action);
            break;
          case WTM:
            devicerelayhandle[1](deviceID, vendor, action);
            break;
          case UNKNOWN_DEVICE:
          default:
            logMessage(ERROR, "Unknown device type");
            break;
        }
        break;

      case FIRMWARE_UPDATE:
        otaupdate[0](URL);
        break;

      case RECHARGE_BALANCE:
        handlerecharge[0](deviceID, amount, vendor);
        break;

      case DAILY_CHARGE:
        handledailycharge[0](deviceID, charge, vendor);
        break;

      case Happy_Hour:
         handleHour[0](deviceID, starthour, endhour, vendor);
         break;
      
      case Happy_Day:
         handleDay[0](deviceID, time, vendor);
         break;

      case CLEAR_HAPPYHOUR:
         handleClear[0](deviceID, vendor);
         break;

      case EB_Terrif:
         handleEBTerrif[0](deviceID, money, vendor);
         break;

      case DG_Terrif:
         handleDGTerrif[0](deviceID, paisa, vendor);
         break;

      case Slave_ID:
          handleSlave[0](deviceID, newslaveid, vendor);
          break;

      case EB_Load_Setting:
          handleEBLoad(deviceID, eb_load, vendor);
          break;

      case DG_Load_Setting:
          handleDGLoad(deviceID, dg_load, vendor);
          break;

      case CLEAR_BALANCE:
        handlebalance[0](deviceID, vendor);
        break;

      case FACTORY_RESET:
        handleFactory[0](deviceID, vendor);
        break;

      case POLLING_INTERVAL:
        polldelay[0](delayAWS, delayRS485);
        break;

      case DEVICE_STATUS:
        switch (devicetype) {
          case ELM:
            checkstatus[0](deviceID, vendor, action);
            break;

          case WTM:
            checkstatus[1](deviceID, vendor, action);
            break;

          default:
            logMessage(ERROR, "Device type not supported for this action");
            break;
        }

        break;

      case UNKNOWN_COMMAND:
      default:
        logMessage(ERROR, "Unknown command type");
        break;
    }
  }
  xSemaphoreGive(rs485Semaphore); // Release
  }
  else {
      logMessage(ERROR, "Failed to get RS485 semaphore in messageHandler");
  }
}


bool handleEBLoad(uint8_t deviceID, uint16_t load, const String& vendor)
{
  StaticJsonDocument<200> doc;

  if (vendor != "Sunstar") {
    logMessage(ERROR, "EB Load: Unsupported vendor");
    defaultpayload(false);
    return false;
  }

  uint16_t value = (load >> 8) | (load << 8);   // 🔥 BYTE SWAP

  node.begin(deviceID, Serial2);
  node.preTransmission(pretransmission);
  node.postTransmission(posttransmission);

  uint8_t result = node.writeSingleRegister(0xA1B2, value);

  if (result == node.ku8MBSuccess) {
    logMessage(INFO, "EB Load set: Device %u → %u", deviceID, value);
    buildEBLoadPayload(doc, true);
  } else {
    logMessage(ERROR, "EB Load set failed for Device %u", deviceID);
    buildEBLoadPayload(doc, false);
  }

  String payload;
  serializeJson(doc, payload);
  client.publish(aws_handshaketopic.c_str(), payload.c_str());

  return (result == node.ku8MBSuccess);
}

bool handleDGLoad(uint8_t deviceID, uint16_t load, const String& vendor)
{
  StaticJsonDocument<200> doc;

  if (vendor != "Sunstar") {
    logMessage(ERROR, "DG Load: Unsupported vendor");
    defaultpayload(false);
    return false;
  }

  uint16_t value = (load >> 8) | (load << 8);

  node.begin(deviceID, Serial2);
  node.preTransmission(pretransmission);
  node.postTransmission(posttransmission);

  uint8_t result = node.writeSingleRegister(0xA1B1, value);

  if (result == node.ku8MBSuccess) {
    logMessage(INFO, "DG Load set: Device %u → %u", deviceID, value);
    buildDGLoadPayload(doc, true);
  } else {
    logMessage(ERROR, "DG Load set failed for Device %u", deviceID);
    buildDGLoadPayload(doc, false);
  }

  String payload;
  serializeJson(doc, payload);
  client.publish(aws_handshaketopic.c_str(), payload.c_str());

  return (result == node.ku8MBSuccess);
}

void buildEBLoadPayload(JsonDocument& doc, bool success)
{
  JsonObject status = doc.createNestedArray("EB_Load_Setting").createNestedObject();
  status["Device_type"] = "ELM";
  status["Vendor"] = "Sunstar";
  status["Success"] = success;
}

void buildDGLoadPayload(JsonDocument& doc, bool success)
{
  JsonObject status = doc.createNestedArray("DG_Load_Setting").createNestedObject();
  status["Device_type"] = "ELM";
  status["Vendor"] = "Sunstar";
  status["Success"] = success;
}


void checkgwrelaystatus() {
  StaticJsonDocument<200> doc;

  if (relaystatus) {
    logMessage(INFO, "Gateway Relay is On");
    buildgwrelaystatuspayload(doc, true);
  } else {
    logMessage(INFO, "Gateway Relay is Off");
    buildgwrelaystatuspayload(doc, false);
  }

  String gw_relay_payload;
  serializeJson(doc, gw_relay_payload);
  client.publish(aws_handshaketopic.c_str(), gw_relay_payload.c_str());
}

void buildgwrelaystatuspayload(JsonDocument& doc, bool success) {
  JsonObject status = doc.createNestedArray("GW_RELAY_STATUS").createNestedObject();
  status["Device_type"] = "GW_WiFi";
  status["Success"] = success;
}

void buildrestartpayload(bool success) {
  StaticJsonDocument<200> doc;

  JsonObject status = doc.createNestedArray("RESTART_DEVICE").createNestedObject();
  status["Device_type"] = "GW_WiFI";
  status["Success"] = success;

  String restart_payload;
  serializeJson(doc, restart_payload);
  client.publish(aws_handshaketopic.c_str(), restart_payload.c_str());
}

void buildClearEEPROMPayload(bool success) {
  StaticJsonDocument<200> doc;

  JsonObject status = doc.createNestedArray("CLEAR_EEPROM").createNestedObject();
  status["Device_type"] = "GW_WiFi";  // Adjust to your device type
  status["Success"] = success;

  String eeprom_payload;
  serializeJson(doc, eeprom_payload);
  bool result = client.publish(aws_handshaketopic.c_str(), eeprom_payload.c_str());

  // if (result) {
  //   logMessage(INFO, "Clear EEPROM payload published successfully: %s", eeprom_payload.c_str());
  // } else {
  //   logMessage(ERROR, "Failed to publish clear EEPROM payload: %s", eeprom_payload.c_str());
  // }
}

// void defaultpayload(bool success) {
//   StaticJsonDocument<200> doc;
//   JsonObject status = doc.createNestedArray("UNKNOWN_DATA").createNestedObject();
//   status["Success"] = success;

//   String default_payload;
//   serializeJson(doc, default_payload);
//   client.publish(aws_handshaketopic.c_str(), default_payload.c_str());
// }

void defaultpayload(bool success) {
  StaticJsonDocument<200> doc;

  JsonArray dataArray = doc.createNestedArray("UNKNOWN_DATA");
  JsonObject status = dataArray.createNestedObject();
  status["Success"] = success;

  String default_payload;
  serializeJson(doc, default_payload);

  // Log the payload before publishing
  // logMessage(INFO, "Default payload to publish: %s", default_payload.c_str());

  bool result = client.publish(aws_handshaketopic.c_str(), default_payload.c_str());
  if (!result) {
    // logMessage(ERROR, "MQTT publish failed for default payload.");
  }
}

void publishHandshakePayload(JsonDocument& doc, uint8_t slave_id)
{
    String payload;
    serializeJson(doc, payload);
    String mac = WiFi.macAddress();
    mac.replace(":", "");
    mac.toLowerCase(); 

    String topic = "msw/" + mac + "/" + String(slave_id) + "/pub/handshake";

    client.publish(topic.c_str(), payload.c_str());
}

void checkELMstatus(uint8_t deviceID, const String& vendor, Action action) {
  StaticJsonDocument<200> doc;

  if (vendor != "Sunstar") {
    logMessage(ERROR, "Vendor not supported");
    buildELMStatusPayload(doc, false, false);
    return;
  }

  node.begin(deviceID, Serial2);
  node.preTransmission(pretransmission);
  node.postTransmission(posttransmission);

  switch (action) {
    case LOAD_STATUS:
      elmLoadstatus(doc);
      break;

    case RELAY_STATUS:
      elmRelaystatus(doc, deviceID);
      break;

    default:
      defaultpayload(false);
      break;
  }
  String elm_payload;
  serializeJson(doc, elm_payload);
  publishHandshakePayload(doc, deviceID);
}

void elmLoadstatus(JsonDocument& doc) {
  uint16_t result_load = node.readHoldingRegisters(171, 1);

  if (result_load == node.ku8MBSuccess) {
    uint32_t current_value = 0;
    for (uint8_t i = 0; i < 2; i++) {
      current_value <<= 16;
      current_value |= node.getResponseBuffer(i);
    }

    if (current_value > 0) {
      logMessage(INFO, "ELM is loaded");
      buildELMStatusPayload(doc, true, true);
    } else {
      logMessage(INFO, "ELM is unloaded");
      buildELMStatusPayload(doc, false, true);
    }
  } else {
    logMessage(ERROR, "No response: %X", result_load);
    buildELMStatusPayload(doc, false, false);
  }
}

void elmRelaystatus(JsonDocument& doc, uint8_t deviceID){
    if (isSinglePhaseMeter)
    {
        elmRelaystatus_single(doc, deviceID);   // Your single phase function
    }
    else
    {
        elmRelaystatus_multi(doc, deviceID);    // Your two/three phase function
    }
}

void buildelmrelaystatuspayload(JsonDocument& doc, uint8_t deviceID, bool success)
{
  JsonObject status = doc.createNestedArray("RELAY_STATUS").createNestedObject();

  status["Device_type"] = "ELM";
  status["Vendor"] = "Sunstar";
  // status["Device_ID"] = deviceID;
  status["Success"] = success;
}

void publishRelayStatusDefault(uint8_t deviceID, bool success)
{
  StaticJsonDocument<200> doc;

  JsonArray dataArray = doc.createNestedArray("RELAY_STATUS");
  JsonObject status = dataArray.createNestedObject();

  status["Device_type"] = "ELM";
  status["Vendor"] = "Sunstar";
  // status["Device_ID"] = deviceID;
  status["Success"] = success;

  String payload;
  serializeJson(doc, payload);

  String mac = WiFi.macAddress();
  mac.replace(":", "");
  mac.toLowerCase(); 

  String topic = "msw/" + mac + "/" + String(deviceID) + "/pub/handshake";

  client.publish(topic.c_str(), payload.c_str());
}

void elmRelaystatus_single(JsonDocument& doc, uint8_t deviceID) {
  uint16_t result_relay_status = node.readHoldingRegisters(153, 1);
  
  Serial.println("-----------------This is single phase meter relay status-----------");

  if (result_relay_status == node.ku8MBSuccess) {

    uint16_t combinedValue = 0;
    combinedValue = node.getResponseBuffer(0) << 16 | node.getResponseBuffer(1);

    if (combinedValue == 0) {
      logMessage(INFO, "ELM Relay is Off");
      buildelmrelaystatuspayload(doc, deviceID,  false);
    } else if (combinedValue == 1) {
      logMessage(INFO, "ELM Relay is On");
      buildelmrelaystatuspayload(doc, deviceID, true);
    }
  } else {
    logMessage(ERROR, "No Response for ELM Relay status : %X", result_relay_status);
    publishRelayStatusDefault(deviceID, false);
    return;
  }
}

void elmRelaystatus_multi(JsonDocument& doc, uint8_t deviceID) {
    bool relayOn = false;
    bool loadOn = false;

    // 1. Read Relay Status (1 register)
    uint16_t result_relay = node.readHoldingRegisters(153, 1);
    Serial.println("-----------------This is multi phase meter relay status-----------");

    if (result_relay == node.ku8MBSuccess) {
        uint16_t relayValue = node.getResponseBuffer(0) << 16 | node.getResponseBuffer(1);
        relayOn = (relayValue == 1);
        logMessage(INFO, "Relay Register (153): %u, relayOn: %s", relayValue, relayOn ? "true" : "false");
    } else {
        logMessage(ERROR, "No Response for RELAY_STATUS: %X", result_relay);
    }

    delay(50);

    // 2. Read Load Status (2 registers)
    uint16_t result_load = node.readHoldingRegisters(171, 1);
    if (result_load == node.ku8MBSuccess) {
        uint16_t loadReg1 = node.getResponseBuffer(0);
        uint16_t loadReg2 = node.getResponseBuffer(1);

        uint32_t current_value = ((uint32_t)loadReg1 << 16) | loadReg2;
        loadOn = (current_value > 0);

        logMessage(INFO, "Load Register1 (171): %u, Load Register2 (172): %u", loadReg1, loadReg2);
        logMessage(INFO, "Combined Load Value: %lu, loadOn: %s", current_value, loadOn ? "true" : "false");
    } else {
        logMessage(ERROR, "No Response for LOAD_STATUS: %X", result_load);
    }

    // 3. OR condition
    if (relayOn || loadOn) {
        logMessage(INFO, "ELM Active (Relay or Load ON)");
        buildelmrelaystatuspayload(doc, deviceID, true);
    } else {
        logMessage(INFO, "ELM Inactive (Both OFF)");
        buildelmrelaystatuspayload(doc, deviceID, false);
    }
}



// void buildelmrelaystatuspayload(JsonDocument& doc, bool success) {
//   JsonObject status = doc.createNestedArray("RELAY_STATUS").createNestedObject();
//   status["Device_type"] = "ELM";
//   status["Vendor"] = "Sunstar";
//   status["Success"] = success;
// }

void buildELMStatusPayload(JsonDocument& doc, bool load, bool success) {
  JsonObject status = doc.createNestedArray("LOAD_STATUS").createNestedObject();
  status["Device_type"] = "ELM";
  status["Vendor"] = "Sunstar";
  status["Load"] = load;
  status["Success"] = success;
}

void checkWTMload(uint8_t deviceID, const String& vendor, Action action) {
  StaticJsonDocument<200> doc;

  if (vendor == "Accumax") {
    node.begin(deviceID, Serial2);
    node.preTransmission(pretransmission);
    node.postTransmission(posttransmission);

    uint16_t result_status = node.readHoldingRegisters(0, 6);

    if (result_status == node.ku8MBSuccess) {
      float flowValue = (node.getResponseBuffer(1) << 16) | node.getResponseBuffer(0);

      if (flowValue > 0) {
        logMessage(INFO, "WTM is loaded");
        buildWTMStatusPayload(doc, "Accumax", true, true);
      } else {
        logMessage(INFO, "WTM is unloaded");
        buildWTMStatusPayload(doc, "Accumax", false, true);
      }
    } else {
      logMessage(ERROR, "No response: %X", result_status);
      buildWTMStatusPayload(doc, "Accumax", false, false);
    }
  } else if (vendor == "Labtech") {
    node.begin(deviceID, Serial2);
    node.preTransmission(pretransmission);
    node.postTransmission(posttransmission);

    uint16_t result_flow = node.readHoldingRegisters(0, 4);

    if (result_flow == node.ku8MBSuccess) {
      uint16_t current_flow = node.getResponseBuffer(3);

      if (current_flow > 0) {
        logMessage(INFO, "WTM loaded");
        buildWTMStatusPayload(doc, "Labtech", true, true);
      } else {
        logMessage(INFO, "WTM not loaded");
        buildWTMStatusPayload(doc, "Labtech", false, true);
      }
    } else {
      logMessage(ERROR, "No response: %X", result_flow);
      buildWTMStatusPayload(doc, "Labtech", false, false);
    }
  } else {
    logMessage(ERROR, "Vendor not supported");
    buildWTMStatusPayload(doc, "Unknown", false, false);
  }

  String wtm_payload;
  serializeJson(doc, wtm_payload);
  client.publish(aws_handshaketopic.c_str(), wtm_payload.c_str());
}

void buildWTMStatusPayload(JsonDocument& doc, const String& vendor, bool load, bool success) {
  JsonObject status = doc.createNestedArray("LOAD_STATUS").createNestedObject();
  status["Device_type"] = "WTM";
  status["Vendor"] = vendor;
  status["Load"] = load;
  status["Success"] = success;
}

void clearBalance(uint8_t deviceID, const String& vendor) {

  StaticJsonDocument<200> doc;

  if (vendor == "Sunstar") {
    node.begin(deviceID, Serial2);
    node.preTransmission(pretransmission);
    node.postTransmission(posttransmission);

    uint16_t result_clear = node.writeSingleRegister(CLEAR_BALANCE_REGISTER, 0);

    if (result_clear == node.ku8MBSuccess) {
      logMessage(INFO, "Balance amount cleared for Device ID %u", deviceID);
      buildclearbalancepayload(doc, true);
    } else {
      logMessage(ERROR, "Could not clear Balance for Device ID %u: %X", deviceID, result_clear);
      buildclearbalancepayload(doc, false);
    }

  } else {
    logMessage(ERROR, "Vendor not supported");
    defaultpayload(false);
  }

  String clear_payload;
  serializeJson(doc, clear_payload);
  client.publish(aws_handshaketopic.c_str(), clear_payload.c_str());
}

void buildclearbalancepayload(JsonDocument& doc, bool success) {
  JsonObject status = doc.createNestedArray("CLEAR_BALANCE").createNestedObject();
  status["Device_type"] = "ELM";
  status["Vendor"] = "Sunstar";
  status["Success"] = success;
}

void factoryReset(uint8_t deviceID, const String& vendor) {

  StaticJsonDocument<200> doc;

  if (vendor == "Sunstar") {
    node.begin(deviceID, Serial2);
    node.preTransmission(pretransmission);
    node.postTransmission(posttransmission);

    uint16_t result_reset = node.writeSingleRegister(FACTORY_RESET_OFFSET, 0);

    if (result_reset == node.ku8MBSuccess) {
      logMessage(INFO, "Factory reset successful for Device ID %u", deviceID);
      buildFactoryResetPayload(doc, true);
    } else {
      logMessage(ERROR, "Factory reset failed for Device ID %u: %X", deviceID, result_reset);
      buildFactoryResetPayload(doc, false);
    }

  } else {
    logMessage(ERROR, "Vendor not supported");
    defaultpayload(false);
  }

  String reset_payload;
  serializeJson(doc, reset_payload);
  client.publish(aws_handshaketopic.c_str(), reset_payload.c_str());
}

void buildFactoryResetPayload(JsonDocument& doc, bool success) {
  JsonObject status = doc.createNestedArray("FACTORY_RESET").createNestedObject();
  status["Device_type"] = "ELM";
  status["Vendor"] = "Sunstar";
  status["Success"] = success;
}

void clearhappyhour(uint8_t deviceID, const String& vendor) {

  uint16_t value = 0;
  StaticJsonDocument<200> doc;

  if (vendor == "Sunstar") {
    node.begin(deviceID, Serial2);
    node.preTransmission(pretransmission);
    node.postTransmission(posttransmission);

    uint16_t result_clear = node.writeSingleRegister(Happy_Hour_OFFSET, value);

    if (result_clear == node.ku8MBSuccess) {
      logMessage(INFO, "Happy Hour cleared for Device ID %u", deviceID);
      buildclearhappyhourpayload(doc, true);
    } else {
      logMessage(ERROR, "Could not clear Happy Hour for Device ID %u: %X", deviceID, result_clear);
      buildclearhappyhourpayload(doc, false);
    }

  } else {
    logMessage(ERROR, "Vendor not supported");
    defaultpayload(false);
  }

  String clearhappyhour_payload;
  serializeJson(doc, clearhappyhour_payload);
  client.publish(aws_handshaketopic.c_str(), clearhappyhour_payload.c_str());
}

void buildclearhappyhourpayload(JsonDocument& doc, bool success) {
  JsonObject status = doc.createNestedArray("CLEAR_HAPPYHOUR").createNestedObject();
  status["Device_type"] = "ELM";
  status["Vendor"] = "Sunstar";
  status["Success"] = success;
}

void rechargeBalance(uint8_t deviceID, uint16_t amount, const String& vendor) {

  StaticJsonDocument<200> doc;

  if (vendor == "Sunstar") {
    node.begin(deviceID, Serial2);
    node.preTransmission(pretransmission);
    node.postTransmission(posttransmission);

    uint32_t current_balance = 0;

    uint8_t result_read = node.readHoldingRegisters(162, 2);

    if (result_read == node.ku8MBSuccess) {
      uint16_t register_value1 = node.getResponseBuffer(0);
      uint16_t register_value2 = node.getResponseBuffer(1);
      
      current_balance = ((uint32_t)register_value1 << 16) | register_value2;

      uint32_t balance = current_balance / 100;
            
      uint32_t new_balance = amount;

      uint16_t balance_add = (new_balance >> 8) | (new_balance << 8);

      delay(5);

      uint8_t result_recharge = node.writeSingleRegister(BALANCE_REGISTER, balance_add);

      uint32_t currentbalance = balance + amount;

      if (result_recharge == node.ku8MBSuccess) {
        logMessage(INFO, "Balance Amount added to Device ID %u: %u", deviceID, amount);
        buildrechargepayload(doc, true, currentbalance);
      } 
    } else {
    // logMessage(ERROR, "Vendor does not support this feature");
    defaultpayload(false); 
    return;
    }
  } else {
    // logMessage(ERROR, "Vendor does not support this feature");
    defaultpayload(false);
    return;
  }

  String recharge_payload;
  serializeJson(doc, recharge_payload);
  client.publish(aws_handshaketopic.c_str(), recharge_payload.c_str());
}

void buildrechargepayload(JsonDocument& doc, bool success, uint32_t balance) {
  JsonObject status = doc.createNestedArray("RECHARGE_BALANCE").createNestedObject();
  status["Device_type"] = "ELM";
  status["Vendor"] = "Sunstar";
  status["Success"] = success;
  status["Balance"] = balance;
}

void dailycharge(uint8_t deviceID, uint16_t charge, const String& vendor)
{ 
  StaticJsonDocument<200> doc;

  if(vendor == "Sunstar")
  {
      node.begin(deviceID, Serial2);
      node.preTransmission(pretransmission);
      node.postTransmission(posttransmission);
      
      // Swap bytes (big-endian to little-endian)
      uint16_t daily_charge = (charge >> 8) | (charge << 8);
      
      uint8_t result_daily = node.writeSingleRegister(DAILY_CHARGE_REGISTER, daily_charge);

      if(result_daily == node.ku8MBSuccess)
      {
        logMessage(INFO,"Daily charge set to Device ID %u: %u", deviceID, charge);
        buildDailyRechargePayload(doc, true);
      } 
      else 
      {
        logMessage(ERROR,"Could not set Daily charge to Device ID %u: %X", deviceID, result_daily);
        buildDailyRechargePayload(doc, false);
      }
      
  } 
  else 
  {
    logMessage(ERROR,"Vendor does not support this feature");
    defaultpayload(false);
  }

  String daily_payload;
  serializeJson(doc, daily_payload);
  client.publish(aws_handshaketopic.c_str(), daily_payload.c_str());
}


void buildDailyRechargePayload(JsonDocument& doc, bool success) {
  JsonObject status = doc.createNestedArray("Daily_charge").createNestedObject();
  status["Device_type"] = "ELM";
  status["Vendor"] = "Sunstar";
  status["Success"] = success;
}


// void rechargeBalance(uint8_t deviceID, uint16_t amount, const String& vendor) {
//   StaticJsonDocument<200> doc;

//   if (vendor == "Sunstar") {
//     node.begin(deviceID, Serial2);
//     node.preTransmission(pretransmission);
//     node.postTransmission(posttransmission);

//     uint32_t current_balance = 0;

//     // Reading balance from holding register 40162 (function code 03, 2 registers)
//     uint8_t result_read = node.readHoldingRegisters(162, 2);  // Read 2 registers (16-bit each)

//     if (result_read == node.ku8MBSuccess) {
//       uint16_t register_value1 = node.getResponseBuffer(0);  // First 16 bits of the balance
//       uint16_t register_value2 = node.getResponseBuffer(1);  // Second 16 bits of the balance

//       // Combine the two 16-bit registers into a 32-bit value
//       current_balance = ((uint32_t)register_value1 << 16) | register_value2;

//       // Assuming the balance is in paise, divide by 100 to convert to rupees
//       uint32_t balance_in_rupees = current_balance / 100;  // Converting from paise to rupees

//       logMessage(INFO, "Previous balance of Device ID %u: %u rupees", deviceID, balance_in_rupees);

//       // Convert the recharge amount from rupees to paise
//       uint32_t recharge_in_paise = amount * 100;

//       // Add the recharge amount to the balance in paise
//       uint32_t new_balance_in_paise = current_balance + recharge_in_paise;

//       // Convert the new balance back into two 16-bit values to write
//       uint16_t new_register_value1 = (new_balance_in_paise >> 16) & 0xFFFF;  // Higher 16 bits
//       uint16_t new_register_value2 = new_balance_in_paise & 0xFFFF;  // Lower 16 bits

//       // Write the new balance to holding register 0xA1B5 (function code 06)
//       uint8_t result_recharge = node.writeSingleRegister(BALANCE_REGISTER, new_register_value1);  // Write higher 16 bits first
//       if (result_recharge == node.ku8MBSuccess) {
//         result_recharge = node.writeSingleRegister(BALANCE_REGISTER + 1, new_register_value2);  // Write lower 16 bits next
//       }

//       if (result_recharge == node.ku8MBSuccess) {
//         logMessage(INFO, "Balance Amount added to Device ID %u: %u rupees", deviceID, amount);
//         buildrechargepayload(doc, true);
//       } else {
//         logMessage(ERROR, "Failed to write new balance to Device ID %u", deviceID);
//       }
//     } else {
//       logMessage(ERROR, "Failed to read balance from Device ID %u", deviceID);
//     }
//   } else {
//     logMessage(ERROR, "Vendor does not support this feature");
//     defaultpayload(false);
//   }

//   String recharge_payload;
//   serializeJson(doc, recharge_payload);
//   client.publish(aws_handshaketopic.c_str(), recharge_payload.c_str());
// }

// void buildrechargepayload(JsonDocument& doc, bool success) {
//   JsonObject status = doc.createNestedArray("RECHARGE_BALANCE").createNestedObject();
//   status["Device_type"] = "ELM";
//   status["Vendor"] = "Sunstar";
//   status["Success"] = success;
// }

void happyhour(uint8_t deviceID, uint8_t starthour, uint8_t endhour, const String& vendor) {
    StaticJsonDocument<200> doc;
    uint16_t resultConfig, value, read;

    value = (starthour << 8) | endhour;

    if (vendor == "Sunstar") {
        // Initialize communication with the device
        node.begin(deviceID, Serial2);
        node.preTransmission(pretransmission);
        node.postTransmission(posttransmission);

        // Write to the Happy Hour offset to configure the duration
        resultConfig = node.writeSingleRegister(Happy_Hour_OFFSET, value);

        if (resultConfig == node.ku8MBSuccess) {
            logMessage(INFO, "Happy Hour starts for ELM Sunstar Device ID %u", deviceID);
            buildhappyhourpayload(doc, true);
        } else {
            logMessage(ERROR, "Failed to set Happy Hour for Device ID %u: %X", deviceID, resultConfig);
            buildhappyhourpayload(doc, false);
        }
    } else {
        logMessage(ERROR, "Vendor not supported for Happy Hour ELM");
        defaultpayload(false);
    }
  String happyhour_payload;
  serializeJson(doc, happyhour_payload);
  client.publish(aws_handshaketopic.c_str(), happyhour_payload.c_str());
}

void buildhappyhourpayload(JsonDocument& doc, bool success) {
  JsonObject status = doc.createNestedArray("Happy_Hour").createNestedObject();
  status["Device_type"] = "ELM";
  status["Vendor"] = "Sunstar";
  status["Success"] = success;
}

void happyday(uint8_t deviceID, uint32_t time, const String& vendor) {
    StaticJsonDocument<200> doc;
    uint16_t resultConfig;

    if (vendor == "Sunstar") {
        // Initialize communication with the device
        node.begin(deviceID, Serial2);
        node.preTransmission(pretransmission);
        node.postTransmission(posttransmission);

        // Write to the Happy Day offset to configure the duration
        resultConfig = node.writeSingleRegister(Happy_Day, time);

        if (resultConfig == node.ku8MBSuccess) {
            logMessage(INFO, "Happy Day set for %u minutes on ELM Sunstar Device ID %u", time, deviceID);
            buildhappydaypayload(doc, true);
        } else {
            logMessage(ERROR, "Failed to set Happy Day for Device ID %u: %X", deviceID, resultConfig);
            buildhappydaypayload(doc, false);
        }
    } else {
        logMessage(ERROR, "Vendor not supported for Happy Day ELM");
        defaultpayload(false);
    }
  String happyday_payload;
  serializeJson(doc, happyday_payload);
  client.publish(aws_handshaketopic.c_str(), happyday_payload.c_str());
}

void buildhappydaypayload(JsonDocument& doc, bool success) {
  JsonObject status = doc.createNestedArray("Happy_Day").createNestedObject();
  status["Device_type"] = "ELM";
  status["Vendor"] = "Sunstar";
  status["Success"] = success;
}

void ebterrif(uint8_t deviceID, uint16_t money, const String& vendor)
{ 
  StaticJsonDocument<200> doc;

  if(vendor == "Sunstar")
  {
      node.begin(deviceID, Serial2);
      node.preTransmission(pretransmission);
      node.postTransmission(posttransmission);
      
      uint16_t ebterrif_amt = (money >> 8) | (money << 8);
      
      uint8_t result_money = node.writeSingleRegister(EB_Terrif_OFFSET, ebterrif_amt);

      if(result_money == node.ku8MBSuccess)
      {
        logMessage(INFO,"EB Terrif is set to Device ID %u: %u",deviceID,money);
        buildebterrifpayload(doc, true);
      } else {
        logMessage(ERROR,"Could not set EB Terrif to Device ID %u: %X",deviceID,result_money);
        buildebterrifpayload(doc, false);
      }
      
  } else {
    logMessage(ERROR,"Vendor does not support this feature");
    defaultpayload(false);
  }
  String ebterrif_payload;
  serializeJson(doc, ebterrif_payload);
  client.publish(aws_handshaketopic.c_str(), ebterrif_payload.c_str());
}

void buildebterrifpayload(JsonDocument& doc, bool success) {
  JsonObject status = doc.createNestedArray("EB_Terrif").createNestedObject();
  status["Device_type"] = "ELM";
  status["Vendor"] = "Sunstar";
  status["Success"] = success;
}

void dgterrif(uint8_t deviceID, uint16_t paisa, const String& vendor)
{ 
  StaticJsonDocument<200> doc;

  if(vendor == "Sunstar")
  {
      node.begin(deviceID, Serial2);
      node.preTransmission(pretransmission);
      node.postTransmission(posttransmission);
      
      uint16_t dgterrif_amt = (paisa >> 8) | (paisa << 8);
      
      uint8_t result_paisa = node.writeSingleRegister(DG_Terrif_OFFSET, dgterrif_amt);

      if(result_paisa == node.ku8MBSuccess)
      {
        logMessage(INFO,"DG Terrif is set to Device ID %u: %u",deviceID,paisa);
        builddgterrifpayload(doc, true);
      } else {
        logMessage(ERROR,"Could not set DG Terrif to Device ID %u: %X",deviceID,result_paisa);
        builddgterrifpayload(doc, false);
      }
      
  } else {
    logMessage(ERROR,"Vendor does not support this feature");
    defaultpayload(false);
  }
  String dgterrif_payload;
  serializeJson(doc, dgterrif_payload);
  client.publish(aws_handshaketopic.c_str(), dgterrif_payload.c_str());
}

void builddgterrifpayload(JsonDocument& doc, bool success) {
  JsonObject status = doc.createNestedArray("DG_Terrif").createNestedObject();
  status["Device_type"] = "ELM";
  status["Vendor"] = "Sunstar";
  status["Success"] = success;
}

void slaveid(uint8_t deviceID, uint16_t newslaveid, const String& vendor) {

  StaticJsonDocument<200> doc;

  if (vendor == "Sunstar") {
    node.begin(deviceID, Serial2);
    node.preTransmission(pretransmission);
    node.postTransmission(posttransmission);

    // Directly use the newSlaveID passed by the user
    uint8_t result_slave_id = node.writeSingleRegister(SLAVE_ID_OFFSET, newslaveid);

    if (result_slave_id == node.ku8MBSuccess) {
      logMessage(INFO, "Slave ID changed for Device ID %u: %X", deviceID, newslaveid);
      buildSlaveIDPayload(doc, true);
    } else {
      logMessage(ERROR, "Could not change Slave ID for Device ID %u: %X", deviceID, result_slave_id);
      buildSlaveIDPayload(doc, false);
    }

  } else {
    logMessage(ERROR, "Vendor does not support this feature");
    defaultpayload(false);
  }

  String slave_id_payload;
  serializeJson(doc, slave_id_payload);
  client.publish(aws_handshaketopic.c_str(), slave_id_payload.c_str());
}

void buildSlaveIDPayload(JsonDocument& doc, bool success) {
  JsonObject status = doc.createNestedArray("Slave_ID").createNestedObject();
  status["Device_type"] = "ELM";
  status["Vendor"] = "Sunstar";
  status["Success"] = success;
}

void handleGWRelay(Action action) 
{

  StaticJsonDocument<200> doc;

  switch (action) {
    case RELAY_ON:
      digitalWrite(RELAY_PIN, HIGH);
      relaystatus = true;
      logMessage(INFO, "Gateway relay turned on");
      buildgwrelaypayload(doc, true);
      break;

    case RELAY_OFF:
      digitalWrite(RELAY_PIN, LOW);
      relaystatus = false;
      logMessage(INFO, "Gateway relay turned off");
      buildgwrelaypayload(doc, true);
      break;

    case UNKNOWN_ACTION:
    default:
      logMessage(ERROR, "Unknown action");
      buildgwrelaypayload(doc, false);
  }

  String gw_payload;
  serializeJson(doc, gw_payload);
  client.publish(aws_handshaketopic.c_str(), gw_payload.c_str());
}

void buildgwrelaypayload(JsonDocument& doc, bool success) {
  JsonObject status = doc.createNestedArray("RELAY_CONTROL").createNestedObject();
  status["Device_type"] = "GW_WiFi";
  status["Success"] = success;
}

void handleELMrelay(uint8_t deviceID, const String& vendor, Action action) {
  uint16_t resulton, resultoff,resultoffd;

  StaticJsonDocument<200> doc;

  if (vendor == "Sunstar") {
    node.begin(deviceID, Serial2);
    node.preTransmission(pretransmission);
    node.postTransmission(posttransmission);

    switch (action) {
      case RELAY_ON:
        resulton = node.writeSingleRegister(ELM_RELAY_ON, 0);

        if (resulton == node.ku8MBSuccess) {
          logMessage(INFO, "ELM Sunstar Relay for Device ID %u turned on", deviceID);
          buildDeviceRelaypayload(doc, "ELM", "Sunstar", deviceID, true);
        } else {
          logMessage(ERROR, "Could not turn on ELM Sunstar Relay for Device ID %u: %X", deviceID, resulton);
          buildDeviceRelaypayload(doc, "ELM", "Sunstar", deviceID, false);
        }
      break;

      case RELAY_OFF:

        resultoff = node.writeSingleRegister(ELM_RELAY_OFF, 1);

        if (resultoff == node.ku8MBSuccess) {
          logMessage(INFO, "ELM Sunstar Relay for Device ID %u turned off", deviceID);
          buildDeviceRelaypayload(doc, "ELM", "Sunstar", deviceID, true);
        } else {
          logMessage(ERROR, "Could not turn off ELM Sunstar Relay for Device ID %u: %X", deviceID, resultoff);
          buildDeviceRelaypayload(doc, "ELM", "Sunstar", deviceID, false);
        }

      break;

      case RELAY_DEFAULT:

        resultoff = node.writeSingleRegister(ELM_RELAY_OFF, 1);

        if (resultoff == node.ku8MBSuccess) {
          logMessage(INFO, "ELM Sunstar Relay for Device ID %u turned off", deviceID);
          buildDeviceRelaypayload(doc, "ELM", "Sunstar", deviceID, true);
        } else {
          logMessage(ERROR, "Could not turn off ELM Sunstar Relay for Device ID %u: %X", deviceID, resultoff);
          buildDeviceRelaypayload(doc, "ELM", "Sunstar", deviceID, false);
        }

        delay(50);
        
        resultoffd = node.writeSingleRegister(ELM_DEFAULT_RELAY, 0);

        if(resultoffd == node.ku8MBSuccess)
        {
            logMessage(INFO,"ELM Sunstar Relay for Device ID %u set to default",deviceID);
            buildDeviceRelaypayload(doc, "ELM", "Sunstar", deviceID, true);
        } else {
            logMessage(ERROR,"Could not Set the ELM Sunstar Relay to default for Device ID %u: %X",deviceID,resultoffd);
            buildDeviceRelaypayload(doc, "ELM", "Sunstar", deviceID, false);
          }
      break;

      case UNKNOWN_ACTION:
      default:
        logMessage(ERROR, "Unknown action");
        buildDeviceRelaypayload(doc, "ELM", "Sunstar", deviceID, false);
        break;
    }

  } else {
    logMessage(ERROR, "Vendor not supported for ELM");
    buildDeviceRelaypayload(doc, "ELM", "Sunstar", deviceID, false);
  }

  String payload;
  serializeJson(doc, payload);
  publishHandshakePayload(doc, deviceID);
}


void handleWTMrelay(uint8_t deviceID, const String& vendor, Action action) {

  StaticJsonDocument<200> doc;

  uint16_t resultonamax, resultoffamax, resultonltech, resultoffltech;
  if (vendor == "Accumax") {
    node.begin(deviceID, Serial2);
    node.preTransmission(pretransmission);
    node.postTransmission(posttransmission);

    switch (action) {
      case RELAY_ON:
        resultonamax = node.writeSingleRegister(WTMamax_RELAY_ON, 0);

        if (resultonamax == node.ku8MBSuccess) {
          logMessage(INFO, "WTM Accumax Relay for Device ID %u turned on", deviceID);
          buildDeviceRelaypayload(doc, "WTM", "Accumax", deviceID, true);
        } else {
          logMessage(ERROR, "Could not turn on WTM Accumax Relay for Device ID %u: %X", deviceID, resultonamax);
          buildDeviceRelaypayload(doc, "WTM", "Accumax", deviceID, false);
        }
        break;

      case RELAY_OFF:

        resultoffamax = node.writeSingleRegister(WTMamax_RELAY_OFF, 1);

        if (resultoffamax == node.ku8MBSuccess) {
          logMessage(INFO, "WTM Accumax Relay for Device ID %u turned off", deviceID);
          buildDeviceRelaypayload(doc, "WTM", "Accumax", deviceID, true);
        } else {
          logMessage(ERROR, "Could not turn off WTM Accumax Relay for Device ID %u: %X", deviceID, resultoffamax);
          buildDeviceRelaypayload(doc, "WTM", "Accumax", deviceID, false);
        }
        break;

      case UNKNOWN_ACTION:
      default:
        logMessage(ERROR, "Unknown action");
        buildDeviceRelaypayload(doc, "WTM", "Accumax", deviceID, false);
        break;
    }
  } else if (vendor == "Labtech") {
    node.begin(deviceID, Serial2);
    node.preTransmission(pretransmission);
    node.postTransmission(posttransmission);

    switch (action) {
      case RELAY_ON:

        resultonltech = node.writeSingleRegister(WTMltech_RELAY_ON, 0);

        if (resultonltech == node.ku8MBSuccess) {
          logMessage(INFO, "WTM Labtech Relay for Device ID %u turned on", deviceID);
          buildDeviceRelaypayload(doc, "WTM", "Labtech", deviceID, true);
        } else {
          logMessage(ERROR, "Could not turn on WTM Labtech Relay for Device ID %u: %X", deviceID, resultonltech);
          buildDeviceRelaypayload(doc, "WTM", "Labtech", deviceID, false);
        }
        break;

      case RELAY_OFF:

        resultoffltech = node.writeSingleRegister(WTMltech_RELAY_OFF, 1);

        if (resultoffltech == node.ku8MBSuccess) {
          logMessage(INFO, "WTM Labtech Relay for Device ID %u turned off", deviceID);
          buildDeviceRelaypayload(doc, "WTM", "Labtech", deviceID, true);
        } else {
          logMessage(ERROR, "Could not turn off WTM Labtech Relay for Device ID %u: %X", deviceID, resultoffltech);
          buildDeviceRelaypayload(doc, "WTM", "Labtech", deviceID, false);
        }
        break;

      case UNKNOWN_ACTION:
      default:
        logMessage(ERROR, "Unknown action");
        buildDeviceRelaypayload(doc, "WTM", "Labtech", deviceID, false);
        break;
    }
  } else {
    logMessage(ERROR, "Unknown vendor for WTM");
    buildDeviceRelaypayload(doc, "WTM", "Labtech", deviceID, false);
  }
  String payload;
  serializeJson(doc, payload);
  client.publish(aws_handshaketopic.c_str(), payload.c_str());
}

// void buildDeviceRelaypayload(JsonDocument& doc, const String& devicetype, const String& vendor, bool success) {
//   JsonObject status = doc.createNestedArray("RELAY_CONTROL").createNestedObject();
//   status["Device_type"] = devicetype;
//   status["Vendor"] = vendor;
//   status["Success"] = success;
// }


void buildDeviceRelaypayload(JsonDocument& doc,
                             const String& devicetype,
                             const String& vendor,
                             uint8_t slave_id,
                             bool success)
{
  JsonObject status = doc.createNestedArray("RELAY_CONTROL").createNestedObject();

  status["Device_type"] = devicetype;
  status["Vendor"] = vendor;
  // status["Device_ID"] = slave_id;
  status["Success"] = success;
}


void deleteTasks() {
  if (sendToAWSTaskHandle != NULL) {
    vTaskDelete(sendToAWSTaskHandle);
    sendToAWSTaskHandle = NULL;
  }

  if (rs485_rwTaskHandle != NULL) {
    vTaskDelete(rs485_rwTaskHandle);
    rs485_rwTaskHandle = NULL;
  }

  if (rs485_WTM_rwTaskHandle != NULL) {
    vTaskDelete(rs485_WTM_rwTaskHandle);
    rs485_WTM_rwTaskHandle = NULL;
  }

  if (wifiReconnectTaskHandle != NULL) {
    vTaskDelete(wifiReconnectTaskHandle);
    wifiReconnectTaskHandle = NULL;
  }
}

void performOTA(const String& URL) {

  deleteTasks();

  StaticJsonDocument<200> doc;

  HTTPClient http;

  http.begin(URL);

  logMessage(INFO, "Firmware URL Received validating..");

  int httpCode = http.GET();

  if (httpCode == HTTP_CODE_OK) {
    int contentLength = http.getSize();

    if (contentLength > 0) {
      bool canBegin = Update.begin(contentLength);

      if (canBegin) {
        WiFiClient* fwClient = http.getStreamPtr();
        size_t written = Update.writeStream(*fwClient);

        if (written == contentLength) {
          logMessage(INFO, "Firmware written successfully, finalizing update...");

          if (Update.end()) {
            // Verify if the update was successful
            if (Update.isFinished()) {
              logMessage(INFO, "OTA Update successful. Rebooting...");
              buildotaupdatepayload(doc, true);
              delay(2000);
              ESP.restart();  // Reboot the ESP32 to apply the new firmware
            } else {
              logMessage(ERROR, "OTA Update failed: Not finished.");
              buildotaupdatepayload(doc, false);
            }
          } else {
            logMessage(ERROR, "OTA Update failed. Error #: %d\n", Update.getError());
            buildotaupdatepayload(doc, false);
          }
        } else {
          logMessage(ERROR, "Written only: %d/%d bytes. OTA Update failed.\n", written, contentLength);
          buildotaupdatepayload(doc, false);
        }
      } else {
        logMessage(ERROR, "Not enough space to begin OTA.");
        buildotaupdatepayload(doc, false);
      }
    } else {
      logMessage(ERROR, "Content length invalid, can't begin OTA.");
      buildotaupdatepayload(doc, false);
    }
  } else {
    logMessage(ERROR, "HTTP GET request failed, error: %s\n", http.errorToString(httpCode).c_str());
    buildotaupdatepayload(doc, false);
  }

  http.end();  // Close the HTTP connection
}

void buildotaupdatepayload(JsonDocument& doc, bool success) {
  JsonObject status = doc.createNestedArray("FIRMWARE_UPDATE").createNestedObject();
  status["Device_type"] = "GW_WiFi";
  status["Success"] = success;

  String ota_payload;
  serializeJson(doc, ota_payload);
  client.publish(aws_handshaketopic.c_str(), ota_payload.c_str());
}

void setpolldelay(int delayAWS, int delayRS485) {
  EEPROM.writeInt(AWS_DELAY_ADDR, delayAWS);
  EEPROM.writeInt(RS485_DELAY_ADDR, delayRS485);
  EEPROM.commit();
  logMessage(INFO, "Delay times updated, restarting to change effects..");
  buildpolldelay(true);
  delay(2000);
  restartESP();
}

void buildpolldelay(bool success) {
  StaticJsonDocument<200> doc;

  JsonObject status = doc.createNestedArray("POLLING_INTERVAL").createNestedObject();
  status["Device_type"] = "GW_WiFi";
  status["Success"] = success;

  String poll_payload;
  serializeJson(doc, poll_payload);
  client.publish(aws_handshaketopic.c_str(), poll_payload.c_str());
}

// void initServerBaseFlag()
// {
//     EEPROM.begin(EEPROM_SIZE);

//     uint8_t val = EEPROM.read(EEPROM_SERVER_BASE_ADDR);
//     server_base_flag = (val == 1) ? true : false;

//     logMessage(INFO, "Server_Base flag loaded: %d", server_base_flag);
// }

// void initServerBaseFlag()
// {
//     EEPROM.begin(EEPROM_SIZE);

//     for (int i = 1; i <= MAX_SLAVES; i++) {
//         uint8_t val = EEPROM.read(EEPROM_SERVER_BASE_ADDR + i);
//         server_base_flag[i] = (val == 1);
//     }

//     logMessage(INFO, "Server_Base flags loaded per slave");
// }

// void saveServerBaseFlag(bool value)
// {
//     if (server_base_flag == value) return; // no rewrite

//     server_base_flag = value;
//     EEPROM.write(EEPROM_SERVER_BASE_ADDR, value ? 1 : 0);
//     EEPROM.commit();
// }

// void saveServerBaseFlag(uint8_t slaveID, bool value)
// {
//     if (slaveID == 0 || slaveID > MAX_SLAVES) return;

//     server_base_flag[slaveID] = value;
//     EEPROM.write(EEPROM_SERVER_BASE_ADDR + slaveID, value ? 1 : 0);
//     EEPROM.commit();

//     logMessage(INFO,
//         "Server_Base updated | Slave:%d Value:%d",
//         slaveID, value);
// }