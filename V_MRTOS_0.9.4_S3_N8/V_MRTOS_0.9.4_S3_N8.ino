#include <WiFi.h>
#include <ESPAsyncWebServer.h>
#include <pgmspace.h>
#include <AsyncTCP.h>
#include <LittleFS.h>
#include <WiFiClientSecure.h>
#include <PubSubClient.h>
#include <ArduinoJson.h>
#include <Update.h>
#include <HTTPClient.h>
#include <ModbusMaster.h>
#include <EEPROM.h>
#include <rom/rtc.h>
#include <Ticker.h>
#include <time.h>
#include <Preferences.h>
#include <WiFiMulti.h>
#include <esp_task_wdt.h>
#include "freeRTOS\freeRTOS.h"
#include "freeRTOS\task.h"
#include <freertos\semphr.h>
#include "esp_chip_info.h"
 #include "esp_flash.h"
#include <esp_partition.h>
#include <esp_log.h>
#include <esp_ota_ops.h>
#include "esp_log.h"
#include "esp_intr_alloc.h"
#include "esp_core_dump.h"
#include "esp_err.h"
#include "cert.h"
#include "handlemqtt.h"
#include "handleRS485.h"
#include "Sunstar.h"
#include "Accumax.h"
#include "Labtech.h"
#include "Efex.h"
#include "DN50.h"

#define SENSOR 34

#define PUBLISH_INTERVAL 10000

#define WDT_TIMEOUT 600

#define FW_VERSION_FULL "V_MRTOS_0.9.4_S3_N8"
#define DEVICE_BOARD "S3"  // WR or S3

const esp_task_wdt_config_t wdt_config = {
  .timeout_ms = WDT_TIMEOUT * 1000,                 // 10 seconds
  .idle_core_mask = (1 << portNUM_PROCESSORS) - 1,  // Monitor all cores
  .trigger_panic = true                             // Restart ESP on timeout
};

unsigned long lastPrint = 0;  // Tracks last "Loop alive" print time

// uint16_t RELAY_STATUS_REGISTER 153

#define MAX_PAYLOAD_SIZE 256  // Define the maximum expected message size
byte messageBuffer[MAX_PAYLOAD_SIZE];

bool ENABLE_LOGGING = false;

// Relay OFF Flags
#define RELAY_OFF_CMD_FLAG 0x00010000
#define LOW_BALANCE_FLAG 0x00100000
#define OVER_LOAD_FLAG 0x01000000
#define OVER_LOAD_LIMIT_COUNT_FLAG 0x10000000
#define NORMAL_RELAY_OFF 0x00000000

unsigned long previous = 0;
const unsigned long interval = 1000;
unsigned long publishTimeout = 180000;
unsigned long lastWiFifail = 0;
unsigned long lastawsfail = 0;
const unsigned long limit = 30000;
unsigned long startTime = millis();

void sendtoAWS(void* param);

SemaphoreHandle_t rs485Semaphore;

portMUX_TYPE mux = portMUX_INITIALIZER_UNLOCKED;  // FreeRTOS mux for critical sections

volatile int pulseCount = 0;
volatile int lowpulseCount = 0;

typedef struct msw_task_state_s {
  volatile bool aws_running_state;
  volatile bool wifi_reconnect_state;
  volatile bool msw_rs48_read_state;
} msw_task_state_t;
volatile msw_task_state_t msw_task_state;


elm_max_slaves_array_t elm_max_slaves_array[MAX_SLAVES];
wtm_max_slaves_array_t wtm_max_slaves_array[MAX_SLAVES];

volatile float* elm_value = NULL;
volatile float* wtm_amax_value = NULL;
volatile float* wtm_ltech_value = NULL;
volatile float* wtm_efex_value = NULL;
volatile float* wtm_ltechdn50_value = NULL;

WiFiClientSecure net;      // WiFi client for connecting to the internet
PubSubClient client(net);  // Create the MQTT client object using the WiFi client
ModbusMaster node;
WiFiMulti wifiMulti;
AsyncWebServer server(80);
Preferences prefs;
Ticker restartTicker;

String awsEndpoint;
String lambdaendpoint;
String thingName;
String aws_pubtopic;
String aws_subtopic;
String aws_handshaketopic;

const char* certificate = NULL;
const char* private_key = NULL;

//Timestamps for status
unsigned long int lastPublishTime = 0;
unsigned long timestamp_pulse, timestamp_elm, timestamp_wtm, timestamp_gw;
unsigned int lastPulseCount_reset = 0;

// File paths for storing AWS detail
// const char* endpointPath = "/aws_endpoint.txt";
// const char* thingNamePath = "/aws_thingname.txt";
// const char* subTopicPath = "/aws_subtopic.txt";
// const char* pubTopicPath = "/aws_pubtopic.txt";
// const char* lambdaPath = "/aws_lambdapoint.txt";

//Storing WiFi and AP details
const char* AP_NAME = "apName";
const char* AP_PASS = "apPassword";
const char* PARAM_SSID = "ssid";
const char* PARAM_PASSWORD = "password";

//EEPROM Addresses
const int EEPROM_SIZE = 512;
const int SSID_ADDR = 0;
const int PASSWORD_ADDR = 32;
const int APNAME_ADDR = 64;
const int APPASS_ADDR = 150;
const int AWS_DELAY_ADDR = 300;
const int RS485_DELAY_ADDR = 304;

//Consol log levels
const String DEBUG = "DEBUG";
const String INFO = "INFO";
const String ERROR = "ERROR";

//Buffers for logs
char logBufferInfo[1024 * 5];
char logBufferError[1024 * 5];
char logBufferDebug[1024 * 10];

//Json buffers for AWS
char buffer1[512];
char buffer2[256];
char buffer3[256];
char buffer4[256];
char buffer5[256];
char buffer6[350];
char buffer7[256];
char buffer8[256];

//Default delays for Tasks
int defaultDelay = 1;
int delayAWS = defaultDelay;
int delayRS485 = defaultDelay;

TaskHandle_t sendToAWSTaskHandle = NULL;
TaskHandle_t rs485_rwTaskHandle = NULL;
TaskHandle_t rs485_WTM_rwTaskHandle = NULL;
TaskHandle_t wifiReconnectTaskHandle = NULL;

// NTP settings for Indian Time Zone (IST, GMT +5:30)
const char* ntpServer = "pool.ntp.org";
const long gmtOffset_sec = 19800;  // 5 hours 30 minutes in seconds
const int daylightOffset_sec = 0;

// Save WiFi Details
// void saveCredentials(String ssid, String password)
// {
//   EEPROM.writeString(SSID_ADDR, ssid);
//   EEPROM.writeString(PASSWORD_ADDR, password);
//   EEPROM.commit();
// }


String getHWVersion() {
    String hwPrefix = "MSW_110W_";
    String chipModelStr = "UNKNOWN";
    String flashSizeStr = "N0";

    esp_chip_info_t chip_info;
    esp_chip_info(&chip_info);

    if (chip_info.model == CHIP_ESP32) {
        chipModelStr = "WR";
    } else if (chip_info.model == CHIP_ESP32S3) {
        chipModelStr = "S3";
    }

    uint32_t flash_size;
    if (esp_flash_get_size(NULL, &flash_size) == ESP_OK) {
        int sizeMB = flash_size / (1024 * 1024);
        flashSizeStr = "N" + String(sizeMB);
    }

    return hwPrefix + chipModelStr + "_" + flashSizeStr;
}

String getFlashTag() {
  uint32_t flashMB = ESP.getFlashChipSize() / (1024 * 1024);

  if (flashMB == 4) return "N4";
  if (flashMB == 8) return "N8";

  return "UNKNOWN";
}

bool parseVersion(const String& ver, int& major, int& minor, int& patch) {
  int d1 = ver.indexOf('.');
  int d2 = ver.indexOf('.', d1 + 1);

  if (d1 < 0 || d2 < 0) return false;

  major = ver.substring(0, d1).toInt();
  minor = ver.substring(d1 + 1, d2).toInt();
  patch = ver.substring(d2 + 1).toInt();

  return true;
}

bool extractVersion(const String& src, String& out) {
  int firstDigit = -1;

  // Find first digit
  for (int i = 0; i < src.length(); i++) {
    if (isDigit(src[i])) {
      firstDigit = i;
      break;
    }
  }

  if (firstDigit < 0) return false;

  int end = firstDigit;
  while (end < src.length() && (isDigit(src[end]) || src[end] == '.')) {
    end++;
  }

  // Extract version like "0.5.0"
  out = src.substring(firstDigit, end);
  return true;
}

bool isFirmwareCompatible(const String& filename) {
  Serial.print("Checking firmware compatibility for: ");
  Serial.println(filename);

  // Must be .ino.bin
  if (!filename.endsWith(".ino.bin")) {
    Serial.println("Invalid extension. Must be .ino.bin");
    return false;
  }

  // Remove ".ino.bin"
  String name = filename.substring(0, filename.length() - 8);

  // Expected:
  // V_MRTOS_0.9.0_WR_N8

  int p1 = name.indexOf('_');
  int p2 = name.indexOf('_', p1 + 1);
  int p3 = name.indexOf('_', p2 + 1);
  int p4 = name.indexOf('_', p3 + 1);

  if (p1 < 0 || p2 < 0 || p3 < 0 || p4 < 0) {
    Serial.println("Invalid firmware name format");
    return false;
  }

  String versionPart = name.substring(p2 + 1, p3);
  String boardPart = name.substring(p3 + 1, p4);
  String flashPart = name.substring(p4 + 1);

  Serial.println("Parsed Firmware:");
  Serial.println("Version : " + versionPart);
  Serial.println("Board   : " + boardPart);
  Serial.println("Flash   : " + flashPart);

  // ---------- BOARD CHECK ----------
  if (!boardPart.equalsIgnoreCase(DEVICE_BOARD)) {
    Serial.println("Board mismatch");
    return false;
  }

  // ---------- FLASH CHECK ----------
  String runtimeFlash = getFlashTag();

  if (!flashPart.equalsIgnoreCase(runtimeFlash)) {
    Serial.println("Flash mismatch");
    Serial.println("Device Flash: " + runtimeFlash);
    return false;
  }

  // ---------- VERSION FORMAT CHECK ----------
  int maj, min, pat;

  if (!parseVersion(versionPart, maj, min, pat)) {
    Serial.println("Invalid version format");
    return false;
  }

  Serial.println("Firmware accepted");
  return true;
}


bool changeSlaveID_Local(uint8_t deviceID, uint16_t newSlaveID, const String& vendor)
{
  if (vendor != "Sunstar") {
    logMessage(ERROR, "Unsupported vendor");
    return false;
  }

  bool status = false;

  if (xSemaphoreTake(rs485Semaphore, pdMS_TO_TICKS(2000)) == pdTRUE) {

    node.begin(deviceID, Serial2);
    node.preTransmission(pretransmission);
    node.postTransmission(posttransmission);

    uint8_t result = node.writeSingleRegister(SLAVE_ID_OFFSET, newSlaveID);

    if (result == node.ku8MBSuccess) {
      logMessage(INFO, "Slave ID updated: Old=%u → New=%u", deviceID, newSlaveID);
      status = true;
    } else {
      logMessage(ERROR, "Slave ID update failed for Device ID %u", deviceID);
      status = false;
    }

    xSemaphoreGive(rs485Semaphore);
  } else {
    logMessage(ERROR, "RS485 busy, could not change Slave ID");
    status = false;
  }

  return status;
}


void saveTwoCredentials(String ssid1, String password1, String ssid2, String password2) {
  EEPROM.begin(128);  // Ensure EEPROM size is enough

  // Clear and write first SSID/password
  for (int i = 0; i < 32; i++) {
    EEPROM.write(SSID_ADDR + i, 0);
    EEPROM.write(PASSWORD_ADDR + i, 0);
  }
  for (int i = 0; i < ssid1.length() && i < 32; i++) {
    EEPROM.write(SSID_ADDR + i, ssid1[i]);
  }
  for (int i = 0; i < password1.length() && i < 32; i++) {
    EEPROM.write(PASSWORD_ADDR + i, password1[i]);
  }

  // Clear and write second SSID/password (offset by 64 bytes)
  for (int i = 0; i < 32; i++) {
    EEPROM.write(SSID_ADDR + 64 + i, 0);
    EEPROM.write(PASSWORD_ADDR + 64 + i, 0);
  }
  for (int i = 0; i < ssid2.length() && i < 32; i++) {
    EEPROM.write(SSID_ADDR + 64 + i, ssid2[i]);
  }
  for (int i = 0; i < password2.length() && i < 32; i++) {
    EEPROM.write(PASSWORD_ADDR + 64 + i, password2[i]);
  }

  EEPROM.commit();
  EEPROM.end();
}

// Retrieve Wi-Fi credentials from EEPROM
void getCredentials(String& ssid, String& password) {
  prefs.begin("wifi", true);
  ssid = prefs.getString("ssid1", "");
  password = prefs.getString("pass1", "");
  prefs.end();
}

void saveAP(String apName, String apPassword) {
  EEPROM.writeString(APNAME_ADDR, apName);
  EEPROM.writeString(APPASS_ADDR, apPassword);
  EEPROM.commit();
}

void getAP(String& apName, String& apPassword)
{
  // Try reading stored credentials (only if user changed earlier)
  apName = EEPROM.readString(APNAME_ADDR);
  apPassword = EEPROM.readString(APPASS_ADDR);

  // If AP Name not stored → Generate from MAC
  if (apName.length() == 0 || apName == " ")
  {
    uint8_t mac[6];
    WiFi.macAddress(mac);

    char macPortion[7]; // 6 hex chars + null
    sprintf(macPortion, "%02X%02X%02X", mac[3], mac[4], mac[5]);

    apName = "MSW_" + String(macPortion);
  }

  // If Password not stored → Use default
  if (apPassword.length() == 0 || apPassword == " ")
  {
    apPassword = "password";
  }
}


// void handleSave(AsyncWebServerRequest *request)
// {

//   if (request->hasArg(PARAM_SSID) && request->hasArg(PARAM_PASSWORD))
//   {


//       if(PARAM_SSID == nullptr || PARAM_PASSWORD == nullptr)
//       {
//         logMessage(ERROR,"Wifi ssid and pass null");
//         return;
//       }

//        String ssid = request->arg(PARAM_SSID);
//        String password = request->arg(PARAM_PASSWORD);

//       saveCredentials(ssid, password);

//       String response = "<h1>WiFi Credentials Saved</h1><p>Restarting...</p>";

//      request->send(200, "text/html", response);

//      restartTicker.once(2,restartESP);
//   } else {
//     request->send(400, "text/html", "<h1>Bad Request</h1><p>Missing parameters</p>");
//   }
// }

void handleSave(AsyncWebServerRequest* request) {
  if (request->hasParam("ssid1", true) && request->hasParam("password1", true)) {
    String ssid1 = request->getParam("ssid1", true)->value();
    String password1 = request->getParam("password1", true)->value();

    String ssid2 = "";
    String password2 = "";

    if (request->hasParam("ssid2", true) && request->hasParam("password2", true)) {
      ssid2 = request->getParam("ssid2", true)->value();
      password2 = request->getParam("password2", true)->value();
    }

    prefs.begin("wifi", false);
    prefs.putString("ssid1", ssid1);
    prefs.putString("pass1", password1);
    prefs.putString("ssid2", ssid2);
    prefs.putString("pass2", password2);
    prefs.end();

    String response = "<h1>WiFi Credentials Saved</h1><p>Restarting...</p>";


    request->send(200, "text/html", response);

    restartTicker.once(2, restartESP);
  } else {
    request->send(400, "text/html", "<h1>Bad Request</h1><p>Missing required parameters</p>");
  }
}

void connectToBestWiFi() {
  prefs.begin("wifi", true);
  String ssid1 = prefs.getString("ssid1", "");
  String pass1 = prefs.getString("pass1", "");
  String ssid2 = prefs.getString("ssid2", "");
  String pass2 = prefs.getString("pass2", "");
  prefs.end();

  Serial.println("Stored Wi-Fi Networks:");
  if (!ssid1.isEmpty()) {
    Serial.println(" - " + ssid1);
    wifiMulti.addAP(ssid1.c_str(), pass1.c_str());
  }
  if (!ssid2.isEmpty()) {
    Serial.println(" - " + ssid2);
    wifiMulti.addAP(ssid2.c_str(), pass2.c_str());
  }

  int maxRetries = 10;
  int retryCount = 0;
  while (wifiMulti.run() != WL_CONNECTED && retryCount < maxRetries) {
    // Serial.print(".");
    vTaskDelay(pdMS_TO_TICKS(1000));
    retryCount++;
  }
}

void restartESP() {
  ESP.restart();
}

void handleAP(AsyncWebServerRequest* request) {

  if (request->hasArg(AP_NAME) && request->hasArg(AP_PASS)) {


    if (AP_NAME == nullptr || AP_PASS == nullptr) {
      logMessage(ERROR, "AP name and pass null");
      return;
    }
    String apName = request->arg(AP_NAME);
    String apPassword = request->arg(AP_PASS);

    saveAP(apName, apPassword);

    String response = "<h1>AP Name Changed</h1><p>Restarting with new AP Name.....</p>";

    request->send(200, "text/html", response);

    restartTicker.once(2, restartESP);
  } else {
    request->send(400, "text/html", "<h1>Error: No AP Name Provided</h1><a href='/'>Go Back</a>");
  }
}

void clearEEPROMHandler(AsyncWebServerRequest* request) {
  String response = "<html><body><h1>Clear EEPROM</h1>";

  // Initialize EEPROM
  if (!EEPROM.begin(EEPROM_SIZE)) {
    response += "<p>Failed to initialize EEPROM.</p>";
    response += "<a href='/'>Return Home</a></body></html>";
    request->send(500, "text/html", response);
    return;
  }

  // Clear the EEPROM
  Serial.println("Clearing EEPROM...");

  for (int i = 0; i < EEPROM_SIZE; i++) {
    EEPROM.write(i, 0);  // Set all EEPROM locations to 0
  }

  EEPROM.commit();  // Commit changes to EEPROM

  Serial.println("EEPROM cleared successfully!");

  // Response to the client
  response += "<p>EEPROM cleared successfully!</p>";
  response += "<a href='/'>Return Home</a></body></html>";

  request->send(200, "text/html", response);  // Send back the response
}

// Function to read file content
String readFile(const char* path) {
  File file = LittleFS.open(path, "r");
  if (!file) {
    Serial.printf("Failed to open file: %s\n", path);
    return "";
  }
  String content;
  while (file.available()) {
    content += (char)file.read();
  }
  file.close();
  return content;
}

// Function to write to file
void writeFile(const char* path, const String& data) {
  File file = LittleFS.open(path, "w");
  if (!file) {
    Serial.printf("Failed to open file for writing: %s\n", path);
    return;
  }
  file.print(data);
  file.close();
}

void handleFirmwareUpload(AsyncWebServerRequest* request,
                          const String& filename,
                          size_t index,
                          uint8_t* data,
                          size_t len,
                          bool final) {
  if (index == 0) {
    const esp_partition_t* running = esp_ota_get_running_partition();
    const esp_partition_t* update_partition = esp_ota_get_next_update_partition(NULL);

    Serial.printf("Running partition: %s\n", running->label);
    Serial.printf("Update partition: %s\n", update_partition->label);
    Serial.printf("Update partition size: %d\n", update_partition->size);

    Serial.printf("Firmware Upload Start: %s\n", filename.c_str());

    // bool allowed = true;
    bool allowed = isFirmwareCompatible(filename);

    if (!allowed) {
      Serial.println("❌ Firmware rejected by compatibility check");
      Update.abort();  // 🔴 ABSOLUTELY REQUIRED
      request->send(400, "text/plain",
                    "Firmware rejected: incompatible version");
      return;
    }

    Serial.println("✅ Firmware accepted, starting OTA");

    if (!Update.begin(UPDATE_SIZE_UNKNOWN)) {
      Update.printError(Serial);
      request->send(500, "text/plain",
                    "Firmware update failed to start");
      return;
    }
  }

  if (len) {
    if (Update.write(data, len) != len) {
      Update.printError(Serial);
      request->send(500, "text/plain",
                    "Firmware update failed during write");
      return;
    }
  }

  if (final) {
    if (Update.end(true)) {
      logMessage(INFO, "Firmware Update Success");
      request->send(200, "text/plain",
                    "Firmware update completed successfully. Restarting...");
      restartTicker.once(1, restartESP);
    } else {
      Update.printError(Serial);
      request->send(500, "text/plain",
                    "Firmware update failed during end");
    }
  }
}



const char html[] PROGMEM = R"=====(
<!DOCTYPE html>
<html>
  <head>
    <title>Device Control</title>
    <style>
        h1 {
            color: #032a53;
            font-weight: bolder; 
            text-align: center; 
            font-size: xxx-large;
        }
      body {
        font-family: 'Times New Roman', Times, serif, sans-serif;
        margin: 20px;
      }

        h4 {
            color: #032a53;
            font-weight: bolder; 
            text-align: center; 
            font-size: larger;
        }
      body {
        font-family: 'Times New Roman', Times, serif, sans-serif;
        margin: 20px;
      }


/* Container for tab buttons */
.tab {
  overflow: hidden;
  background-color: #ffffff; /* Tab container background color */
  border: none; /* Border for the tab container */
  margin-top: 50px;
  margin-left:25rex;
  margin-right: 25rex;
  margin-bottom: 40px;
}

/* Style for each tab button */
.tab button {
  background-color: inherit; /* Background color for tab buttons */
  border: 1px solid #030303; /* Border for each tab button */
  font-family: 'Times New Roman', Times, serif ;
  font-size: large;
  font-weight: bold;
  padding: 14px 16px; /* Padding inside the tab buttons */
  cursor: pointer; /* Hand cursor on hover */
  transition: background-color 0.3s, border-color 0.3s; /* Smooth transition for background and border color */
  color: #044182;
  font-weight: bolder;
  font-size: large;
  margin-top: 5px;
}

/* Active tab button */
.tab button.active {
  background-color: #044182; /* Background color for the active tab button */
  border-bottom: 1px solid #fff; /* Hide bottom border for active tab button */
  color: #e0e0e0; /* Text color for the active tab button */
}

/* Tab content */
.tabcontent {
  display: none; /* Hide tab content by default */
  padding: 20px; /* Padding inside the tab content */
  border: 1px solid #ccc; /* Border around the tab content */
  border-radius: 0 0 4px 4px; /* Rounded bottom corners for tab content */
}

/* Show the active tab content */
.tabcontent.show {
  display: block; /* Show the active tab content */
}

      /* Custom styles */
       h2 {
        color: #044182;
        font-weight: bold;
      }
      h3 {
        color: #044182;
        font-weight: lighter;
      }
      h5 {
        color: #044182;
        font-size:medium;
        font-weight: bold;
        text-align: center;
      }
      input[type="text"], input[type="file"], input[type="password"], input[type="number"] {
        width: 100%;
        padding: 8px;
        margin: 5px 0 15px 0;
        border: 1px solid #ccc;
        border-radius: 4px;
      }
      input[type="submit"], button {
        background-color: #044182;
        color: white;
        padding: 10px 20px;
        border: none;
        border-radius: 4px;
        cursor: pointer;
        font-size: 16px;
      }
      input[type="submit"]:hover, button:hover {
        background-color: #5ebaef;
      }
      button.clear-button {
        background-color: red;
      }
      button.clear-button:hover {
        background-color: darkred;
      }
      progress {
        width: 100%;
        margin-top: 10px;
      }
      #logform {
        white-space: pre-wrap;
      }
    </style>
        <title>Wi-Fi Configuration</title>
        <script>
          function togglePassword() {
            var pwFields = [document.getElementById("password1"), document.getElementById("password2")];
            pwFields.forEach(function(pwField) {
              if (pwField.type === "password") {
                pwField.type = "text";
              } else {
                pwField.type = "password";
              }
            });
          }
        </script>
  </head>
  <body>
    

    <script>
      window.deviceBoard = "";
      window.deviceFlash = "";

      async function loadFirmwareInfo() {
        try {
          const res = await fetch('/fw_info');

          console.log("FW INFO RESPONSE STATUS:", res.status);

          const info = await res.json();

          console.log("FW INFO DATA:", info);

          window.deviceBoard = info.board;
          window.deviceFlash = info.flash;

          document.getElementById("fwVersion").innerText =
          "Build Version : " + info.version;
          document.getElementById("hwVersion").innerText =
          "Hardware Version : " + info.hardware;

        } catch (e) {
          console.log("FW INFO ERROR:", e);
          alert("Failed to load device firmware info");
        }
      }
      window.addEventListener('load', loadFirmwareInfo);

    </script>



    <h1> Mettsenia Solutions Pvt Ltd</h1>

    <h4 id="fwVersion">Build Version : Loading...</h4>
    <h5 id="hwVersion">Hardware Version : Loading...</h5>

    <h5 id = "display-details">Connection Status: </h5>

    <!-- Tabs navigation -->

    <div class="tab">
      <button class="tablinks" onclick="openTab(event, 'wifi_details')">WiFi Details</button>
      <button class="tablinks" onclick="openTab(event, 'ap_details')">AP Details</button>
      <button class="tablinks" onclick="openTab(event, 'firmware_update')">Firmware Update</button>
      <button class="tablinks" onclick="openTab(event, 'meter_config')">Meter Configuration</button>
      <button class="tablinks" onclick="openTab(event, 'esp32_control')">Gateway Control</button>
      <button class="tablinks" onclick="openTab(event, 'eeprom_clear')">EEPROM Clear</button>
    </div>

        <div id="wifi_details" class="tabcontent">
          <h2>Enter Wi-Fi Details</h2>
          <form action="/save" method="POST">
            <h3>Wi-Fi Network 1</h3>
            <label for="ssid1">SSID:</label><br>
            <input type="text" id="ssid1" name="ssid1" required><br><br>
            <label for="password1">Password:</label><br>
            <input type="password" id="password1" name="password1" required><br><br>

            <h3>Wi-Fi Network 2</h3>
            <label for="ssid2">SSID:</label><br>
            <input type="text" id="ssid2" name="ssid2"><br><br>
            <label for="password2">Password:</label><br>
            <input type="password" id="password2" name="password2"><br><br>

            <input type="checkbox" onclick="togglePassword()"> Show Passwords<br><br>
            <input type="submit" value="Save">
          </form>
        </div>

    <div id="ap_details" class="tabcontent">
        <h2>Enter AP Details</h2>
        <p id="ap-display">Last Connected to : </p>
        <form action="/saveap" method="POST">
        <label for="apName">Enter New AP Name:</label><br>
        <input type="text" id="apName" name="apName"><br><br>
        <label for="apPassword">Password:</label><br>
        <input type="password" id="apPassword" name="apPassword"><br><br>
        <input type="checkbox" onclick="togglePassword()"> Show Password<br><br>        
        <input type="submit" value="Save">        

      </form>
    </div>

    <div id="firmware_update" class="tabcontent">
    <h2>Upload Firmware</h2>
    <p id="fwRule" style="text-align:center;color:#044182;"></p>

      <form id="uploadForm" action="/update" method="post" enctype="multipart/form-data">
        <input type="file" name="firmware" accept=".bin,.ino.bin"><br><br>
        <input type="submit" value="Upload Firmware" id="uploadBtn" disabled>
      </form>

      <progress id="progressBar" value="0" max="100"></progress>

      <!-- Upload & progress logic (KEEP AS IS) -->
      <script>
        const form = document.getElementById('uploadForm');
        form.addEventListener('submit', function(event) {
          event.preventDefault();
          const formData = new FormData(form);
          const xhr = new XMLHttpRequest();
          xhr.open('POST', '/update', true);
          xhr.upload.onprogress = function(event) {
            if (event.lengthComputable) {
              const percent = Math.round((event.loaded / event.total) * 100);
              document.getElementById('progressBar').value = percent;
            }
          };
          xhr.onload = function() {
            if (xhr.status === 200) {
              alert('Firmware update completed successfully.');
              document.getElementById('progressBar').value = 100;
            } else {
              alert('Firmware update failed.');
            }
          };
          xhr.send(formData);
        });
      </script>

      <!-- ✅ REPLACEMENT: Correct compatibility validation -->
      <script>
        const firmwareInput = document.querySelector('input[name="firmware"]');
        const uploadBtn = document.getElementById('uploadBtn');

        function parseVersion(ver) {
          const parts = ver.split('.').map(Number);
          if (parts.length !== 3 || parts.some(isNaN)) return null;
          return parts;
        }

        function isVersionLower(v1, v2) {
          for (let i = 0; i < 3; i++) {
            if (v1[i] < v2[i]) return true;
            if (v1[i] > v2[i]) return false;
          }
          return false;
        }

        firmwareInput.addEventListener('change', function () {

        uploadBtn.disabled = true;
      
        if (!this.files.length) return;
      
        const fileName = this.files[0].name;
      
        // STRICT FORMAT:
        // V_MRTOS_0.9.0_WR_N4.ino.bin
      
        const match = fileName.match(
          /^V_MRTOS_(\d+\.\d+\.\d+)_(WR|S3)_(N4|N8)\.ino\.bin$/i
        );
      
        if (!match) {
          alert(
            "Invalid firmware format.\n\n" +
            "Expected:\nV_MRTOS_x.x.x_BOARD_FLASH.ino.bin"
          );
          this.value = "";
          return;
        }
      
        const board = match[2].toUpperCase();
        const flash = match[3].toUpperCase();
      
        if (board !== window.deviceBoard.toUpperCase()) {
          alert(
            "Firmware board mismatch!\n" +
            "Device Board: " + window.deviceBoard + "\n" +
            "File Board: " + board
          );
          this.value = "";
          return;
        }
      
        if (flash !== window.deviceFlash.toUpperCase()) {
          alert(
            "Firmware flash mismatch!\n" +
            "Device Flash: " + window.deviceFlash + "\n" +
            "File Flash: " + flash
          );
          this.value = "";
          return;
        }
      
        uploadBtn.disabled = false;
      });
      </script>
    </div>

    <div id="meter_config" class="tabcontent">
    <h2>View Meter Configuration</h2>
    <button type="button" onclick="window.location.href='/allconfig'">View Configuration</button>

    <h2>Meter Phase Mode</h2>
    <p id="phaseCurrent" style="font-weight:bold;color:#044182;">
          Current Mode : Loading...
          </p>


      <form action="/setphasemode" method="POST">

        <label>Select Meter Phase Type</label><br><br>

        <select name="mode" required>
          <option value="two">Two / Three Phase (Default)</option>
          <option value="single">Single Phase</option>
        </select>

        <br><br>
        <input type="submit" value="Save Phase Mode">
      </form>

    <hr>

      <h2>Meter Configuration</h2>

      <h3>Add Slave ID</h3>
      <form id="meterForm" method="POST" action="/setRegisters">
        <label for="meter">Select Meter:</label>
        <select id="meter" name="meter" required>
          <option value="Sunstar Electric Meter">Sunstar Electric Meter</option>
          <option value="Accumax Water Meter">Accumax Water Meter</option>
          <option value="Labtech Water Meter">Labtech Water Meter</option>
          <option value="Labtech DN50 Water Meter">Labtech DN50 Water Meter</option>
          <option value="Efex Water Meter">Efex Water Meter</option>
        </select><br><br>
        <div id="slaveIdsContainer">
          <div class="slaveIdWrapper">
            <label for="slaveId">Slave ID:</label>
            <input type="number" name="slaveId[]" required>
          </div>
        </div>
        <button type="button" onclick="addSlaveId()">Add Another Slave ID</button>
        <button type="button" class="clear-button" onclick="removeSlaveId()">Remove Last Slave ID</button>
        <input type="submit" value="Submit">
      </form>

      <h3>Remove Slave IDs</h3>
    <form action="/removeSlaveId" method="POST">
      <label for="meterRemove">Select Meter:</label>
      <select id="meterRemove" name="meter" required>
        <option value="Sunstar Electric Meter">Sunstar Electric Meter</option>
        <option value="Accumax Water Meter">Accumax Water Meter</option>
        <option value="Labtech Water Meter">Labtech Water Meter</option>
        <option value="Labtech DN50 Water Meter">Labtech DN50 Water Meter</option>
        <option value="Efex Water Meter">Efex Water Meter</option>
      </select><br><br>

      <div id="removeSlaveIdsContainer">
        <div class="slaveIdWrapper">
          <label for="slaveIdToRemove">Slave ID to Remove:</label>
          <input type="number" name="slaveIdToRemove[]" required>
        </div>
      </div>

      <button type="button" onclick="addRemoveSlaveId()">Add Another Slave ID</button>
      <button type="button" class="clear-button" onclick="removeRemoveSlaveId()">Remove Last Slave ID</button>
      
      <input type="submit" value="Submit">
    </form>
    
    <hr>
    <h2>Change Slave ID</h2>

    <form id="changeSlaveForm">
      
      <label>Old Slave ID (Default: 170):</label>
      <input type="number" name="oldId" value="170" required>

      <label>New Slave ID:</label>
      <input type="number" name="newId" required>

      <label>Vendor:</label>
      <select name="vendor">
        <option value="Sunstar">Sunstar</option>
      </select>

      <br><br>
      <button type="submit">Update Slave ID</button>

    </form>

    <p id="slaveStatus" style="font-weight:bold; margin-top:10px;"></p>

    </div>

    <div id="esp32_control" class="tabcontent">
      <h2>Control your Gateway</h2>
      <button type="button" onclick="window.location.href='/restart'">Restart Device</button>
      <button type="button" onclick="window.location.href='/download/previous'">View Previous Console Log</button>
      <button type="button" onclick="window.location.href='/getstatus'">Gateway Details</button>
      <button type="button" onclick="window.location.href='/getdata'">Meter Data</button>
      <button type="button" onclick="window.location.href='/core_dump'">Download Core Dump</button>
      
      <h2>Log Viewer</h2>
      <form id="logform" action="/set_log_level" method="get">
      <label><input type="radio" name="level" value="DEBUG"> DEBUG</label><br>
      <label><input type="radio" name="level" value="INFO"> INFO</label><br>
      <label><input type="radio" name="level" value="ERROR"> ERROR</label><br>
      <input type="submit" value="View Console Log" style="margin-top: 10px;">
      </form>
    </div>

    <div id="eeprom_clear" class="tabcontent">
      <h2>Clear EEPROM</h2>
      <p>This will erase all saved data in EEPROM (WiFi, AP, and meter config).</p>
      <form action="/cleareeprom" method="GET" onsubmit="return confirm('Are you sure you want to clear EEPROM?')">
        <input type="submit" value="Clear EEPROM">
      </form>
    </div>
    

    <script>
    
    const logform = document.getElementById('logform');
    let autoRefreshInterval;

     function fetchLogs() {
            fetch(`/set_log_level?level=${selectedLevel}`)
                .then(response => response.text())
                .then(data => {
                    logform.textContent = data; // Display logs in the logOutput div
                })
                .catch(err => {
                    logform .textContent = "Error fetching logs: " + err;
                });
        }

        
        // Function to start auto-refresh every 5 seconds
        function startAutoRefresh() {
            // Clear any existing interval before starting a new one
            if (autoRefreshInterval) {
                clearInterval(autoRefreshInterval);
            }
            // Start a new interval to fetch logs every 5 seconds
            autoRefreshInterval = setInterval(fetchLogs, 5000);
        }

        // Submit handler for the form to prevent page reload and fetch logs
        logform.addEventListener('submit', function(event) {
            event.preventDefault(); // Prevent form submission (page reload)
            
            // Get the selected log level from the form
            selectedLevel = document.querySelector('input[name="level"]:checked').value;

            // Fetch and display the logs immediately
            fetchLogs();

            // Start auto-refreshing logs every 5 seconds
            startAutoRefresh();
        });
        </script>
    
        <script>
       function updatessid() {
       fetch('/lastid')
      .then(response => response.text())
      .then(data => document.getElementById('ssid-display').innerText = "SSID: " + data);
      }
      updatessid();
      </script>

        <script>
       function updateap() {
       fetch('/lastap')
      .then(response => response.text())
      .then(data => document.getElementById('ap-display').innerText = "AP Name: " + data);
      }
      updateap();
      </script>

<script>
  function updatestatus() {
    fetch('/htmlstatus')
      .then(response => response.text())
      .then(data => {
        const [id, status, ip] = data.split(',');

        // Use template literals or string concatenation to create displayText
        const displayText = "WiFi Status: " + id + "\nInternet Status: " + status + "\nIP Address: " + ip;

        // Set the inner text of the element to the formatted string
        document.getElementById('display-details').innerText = displayText;
      })
      .catch(error => console.error('Error fetching data:', error));
  }
  updatestatus(); 
  async function loadPhaseStatus() {
      try {
          const res = await fetch('/phase_status');
          const txt = await res.text();

          document.getElementById("phaseCurrent").innerText =
              "Current Mode : " + txt;

      } catch(e) {
          console.log("Phase status load failed");
      }
  }

  window.addEventListener('load', loadPhaseStatus);  
</script>



    <script>
      function openTab(evt, tabName) {
        var i, tabcontent, tablinks;
        tabcontent = document.getElementsByClassName("tabcontent");
        for (i = 0; i < tabcontent.length; i++) {
          tabcontent[i].style.display = "none";
        }
        tablinks = document.getElementsByClassName("tablinks");
        for (i = 0; i < tablinks.length; i++) {
          tablinks[i].className = tablinks[i].className.replace(" active", "");
        }
        document.getElementById(tabName).style.display = "block";
        evt.currentTarget.className += " active";
      }
      let addSlaveIdCount = 1;
      let removeSlaveIdCount = 1;

      function addSlaveId() {
        addSlaveIdCount++;
        const container = document.getElementById('slaveIdsContainer');
        const wrapper = document.createElement('div');
        wrapper.className = 'slaveIdWrapper';
        wrapper.innerHTML = `
          <label for="slaveId">Slave ID:</label>
          <input type="number" name="slaveId[]" required>
        `;
        container.appendChild(wrapper);
      }
      

      function removeSlaveId() {
        if (addSlaveIdCount > 1) {
          const container = document.getElementById('slaveIdsContainer');
          container.removeChild(container.lastElementChild);
          addSlaveIdCount--;
        }
      }

      function addRemoveSlaveId() {
        removeSlaveIdCount++;
        const container = document.getElementById('removeSlaveIdsContainer');
        const wrapper = document.createElement('div');
        wrapper.className = 'slaveIdWrapper';
        wrapper.innerHTML = `
          <label for="slaveIdToRemove">Slave ID to Remove:</label>
          <input type="number" name="slaveIdToRemove[]" required>
        `;
        container.appendChild(wrapper);
      }

      function togglePassword() {
      var passwordField = document.getElementById("password");
      var apPasswordField = document.getElementById("apPassword");
      if (passwordField.type === 'password' || apPasswordField.type == 'password') {
      passwordField.type = 'text';
      apPasswordField.type = 'text';
      } else {
      passwordField.type = 'password';
      apPasswordField.type = 'password';
      }
     }

      function removeRemoveSlaveId() {
        if (removeSlaveIdCount > 1) {
          const container = document.getElementById('removeSlaveIdsContainer');
          container.removeChild(container.lastElementChild);
          removeSlaveIdCount--;
        }
      }

    document.getElementById("changeSlaveForm").addEventListener("submit", function(e) {
      e.preventDefault();

      const formData = new FormData(this);

      const statusEl = document.getElementById("slaveStatus");
      statusEl.style.color = "#044182";
      statusEl.innerText = "Processing... Please wait";

      fetch("/changeSlaveID", {
        method: "POST",
        body: formData
      })
      .then(res => res.text())
      .then(data => {

        if (data.startsWith("SUCCESS")) {
          statusEl.style.color = "green";
        } else {
          statusEl.style.color = "red";
        }

        statusEl.innerText = data;
      })
      .catch(err => {
        statusEl.style.color = "red";
        statusEl.innerText = "ERROR: Communication failure with device.";
      });
    });

    function clearEEPROM() {
      fetch('/cleareeprom?nocache=' + Date.now(), { method: 'GET' })
        .then(res => res.text())
        .then(msg => alert(msg))
        .catch(err => alert('Error: ' + err));
      }
    </script>
  </body>
</html>
  )=====";


void handleRoot(AsyncWebServerRequest* request) {

  request->send_P(200, "text/html", html);

  Serial.printf("Free heap memory after server access : %d\n", ESP.getFreeHeap());

  if (request == NULL) {
    Serial.printf("HTML PAGE REQUEST ERROR");
    return;
  }
}

void saveMeterConfig(MeterConfig_t& config, const String& filename) {

  if (!LittleFS.begin()) {
    logMessage(ERROR, "LittleFS mount failed");
    return;
  }

  File file = LittleFS.open(filename, "w");
  if (!file) {
    logMessage(ERROR, "Failed to open file for writing");
    return;
  }

  StaticJsonDocument<512> doc;
  doc["meterType"] = config.meterType;

  JsonArray array = doc.createNestedArray("slaveID");
  for (int i = 0; i < MAX_SLAVES; i++) {
    if (config.slaveID[i] != 0) {
      array.add(config.slaveID[i]);
    }
  }

  if (serializeJson(doc, file) == 0) {
    logMessage(ERROR, "Failed to write to file");
  }
  file.close();
}

void loadMeterConfig(MeterConfig_t& config, const String& filename) {

  if (!LittleFS.begin()) {
    logMessage(ERROR, "LittleFS mount failed");
    return;
  }

  File file = LittleFS.open(filename, "r");
  if (!file) {
    return;
  }

  StaticJsonDocument<512> doc;
  DeserializationError error = deserializeJson(doc, file);
  if (error) {
    logMessage(ERROR, "Failed to parse JSON");
    file.close();
    return;
  }
  file.close();

  config.meterType = doc["meterType"].as<String>();

  JsonArray array = doc["slaveID"].as<JsonArray>();
  int i = 0;
  for (JsonVariant v : array) {
    if (i < MAX_SLAVES) {
      config.slaveID[i++] = v.as<uint8_t>();
    }
  }
}

void handleSlaveID(AsyncWebServerRequest* request) {
  int paramsCount = request->params();
  uint8_t slave_id, elm_slave_count, amax_slave_count, ltech_slave_count, efex_slave_count, j;
  String meterType;
  const AsyncWebParameter* p;

  // Check if "meter" argument exists
  if (request->hasParam("meter", true)) {
    meterType = request->getParam("meter", true)->value();
    logMessage(INFO, "Received Meter: %s", meterType.c_str());

    // Add new slave IDs
    for (int i = 0; i < paramsCount; i++) {
      p = request->getParam(i);
      if (p == nullptr) {
        logMessage(ERROR, "Slave parameter null");
        return;
      }
      if (p->name() == "slaveId[]") {
        slave_id = p->value().toInt();
        logMessage(INFO, "Slave ID: %u", slave_id);

        // Store slave IDs for each meter
        if (meterType == "Sunstar Electric Meter") {
          for (int j = 0; j < MAX_SLAVES; j++) {
            if (sunstarConfig.slaveID[j] == slave_id) {
              request->send(400, "text/html", "<html><body><h1>Slave ID already exists in Sunstar Electric Meter.</h1><a href='/'>Return Home</a></body></html>");
              logMessage(ERROR, "Slave ID already exists");
              return;
            }
          }
          elm_slave_count = 0;
          for (j = 0; j < MAX_SLAVES; j++) {
            if (sunstarConfig.slaveID[j] != 0) {
              elm_slave_count++;
            }
          }

          if (elm_slave_count >= MAX_SLAVES) {
            request->send(400, "text/html", "<html><body><h1>Cannot configure more than 32 slaves.</h1><a href='/'>Return Home</a></body></html>");
            return;
          }
          for (int j = 0; j < MAX_SLAVES; j++) {
            if (sunstarConfig.slaveID[j] == 0) {
              sunstarConfig.slaveID[j] = slave_id;
              break;
            }
          }
          saveMeterConfig(sunstarConfig, "/sunstarConfig.json");
        } else if (meterType == "Accumax Water Meter") {
          for (int j = 0; j < MAX_SLAVES; j++) {
            if (accumaxConfig.slaveID[j] == slave_id) {
              request->send(400, "text/html", "<html><body><h1>Slave ID already exists in Accumax Water Meter.</h1><a href='/'>Return Home</a></body></html>");
              return;
            }
          }
          amax_slave_count = 0;
          for (j = 0; j < MAX_SLAVES; j++) {
            if (accumaxConfig.slaveID[j] != 0) {
              amax_slave_count++;
            }
          }

          if (amax_slave_count >= MAX_SLAVES) {
            request->send(400, "text/html", "<html><body><h1>Cannot configure more than 32 slaves.</h1><a href='/'>Return Home</a></body></html>");
            return;
          }
          for (int j = 0; j < MAX_SLAVES; j++) {
            if (accumaxConfig.slaveID[j] == 0) {
              accumaxConfig.slaveID[j] = slave_id;
              break;
            }
          }
          saveMeterConfig(accumaxConfig, "/accumaxConfig.json");
        } else if (meterType == "Labtech Water Meter") {
          for (int j = 0; j < MAX_SLAVES; j++) {
            if (labtechConfig.slaveID[j] == slave_id) {
              request->send(400, "text/html", "<html><body><h1>Slave ID already exists in Labtech Water Meter.</h1><a href='/'>Return Home</a></body></html>");
              return;
            }
          }
          ltech_slave_count = 0;
          for (j = 0; j < MAX_SLAVES; j++) {
            if (labtechConfig.slaveID[j] != 0) {
              ltech_slave_count++;
            }
          }

          if (ltech_slave_count >= MAX_SLAVES) {
            request->send(400, "text/html", "<html><body><h1>Cannot configure more than 32 slaves.</h1><a href='/'>Return Home</a></body></html>");
            return;
          }
          for (int j = 0; j < MAX_SLAVES; j++) {
            if (labtechConfig.slaveID[j] == 0) {
              labtechConfig.slaveID[j] = slave_id;
              break;
            }
          }
          saveMeterConfig(labtechConfig, "/labtechConfig.json");
        } else if (meterType == "Efex Water Meter") {
          for (int j = 0; j < MAX_SLAVES; j++) {
            if (efexConfig.slaveID[j] == slave_id) {
              request->send(400, "text/html", "<html><body><h1>Slave ID already exists in Efex Water Meter.</h1><a href='/'>Return Home</a></body></html>");
              return;
            }
          }
          efex_slave_count = 0;
          for (j = 0; j < MAX_SLAVES; j++) {
            if (efexConfig.slaveID[j] != 0) {
              efex_slave_count++;
            }
          }

          if (efex_slave_count >= MAX_SLAVES) {
            request->send(400, "text/html", "<html><body><h1>Cannot configure more than 32 slaves.</h1><a href='/'>Return Home</a></body></html>");
            return;
          }
          for (int j = 0; j < MAX_SLAVES; j++) {
            if (efexConfig.slaveID[j] == 0) {
              efexConfig.slaveID[j] = slave_id;
              break;
            }
          }
          saveMeterConfig(efexConfig, "/efexConfig.json");
        } else if (meterType == "Labtech DN50 Water Meter") {
          for (int j = 0; j < MAX_SLAVES; j++) {
            if (labtechdn50Config.slaveID[j] == slave_id) {
              request->send(400, "text/html", "<html><body><h1>Slave ID already exists in Labtech DN50 Water Meter.</h1><a href='/'>Return Home</a></body></html>");
              return;
            }
          }
          ltech_slave_count = 0;
          for (j = 0; j < MAX_SLAVES; j++) {
            if (labtechdn50Config.slaveID[j] != 0) {
              ltech_slave_count++;
            }
          }

          if (ltech_slave_count >= MAX_SLAVES) {
            request->send(400, "text/html", "<html><body><h1>Cannot configure more than 32 slaves.</h1><a href='/'>Return Home</a></body></html>");
            return;
          }
          for (int j = 0; j < MAX_SLAVES; j++) {
            if (labtechdn50Config.slaveID[j] == 0) {
              labtechdn50Config.slaveID[j] = slave_id;
              break;
            }
          }
          saveMeterConfig(labtechdn50Config, "/labtechdn50Config.json");
        }
      }
    }
    displayAllMeterConfig(request);
  } else {
    request->send(400, "text/html", "<html><body><h1>Bad Request</h1><a href='/'>Return Home</a></body></html>");
  }
}

void handleRemoveSlaveID(AsyncWebServerRequest* request) {
  int paramsCount = request->params();
  uint8_t slave_id;

  // Check if "meter" parameter exists
  if (request->hasParam("meter", true)) {
    String meterType = request->getParam("meter", true)->value();
    logMessage(INFO, "Meter: %s", meterType.c_str());

    // Remove slave ID from the correct configuration
    for (int i = 0; i < paramsCount; i++) {
      const AsyncWebParameter* p = request->getParam(i);
      if (p->name() == "slaveIdToRemove[]") {
        slave_id = p->value().toInt();
        logMessage(INFO, "Removing Slave ID: %u", slave_id);

        bool slaveidexists = false;

        // Remove slave IDs from each meter
        if (meterType == "Sunstar Electric Meter") {
          for (int j = 0; j < MAX_SLAVES; j++) {
            if (sunstarConfig.slaveID[j] == slave_id) {
              sunstarConfig.slaveID[j] = 0;
              slaveidexists = true;
              break;
            }
          }
          saveMeterConfig(sunstarConfig, "/sunstarConfig.json");
        } else if (meterType == "Accumax Water Meter") {
          for (int j = 0; j < MAX_SLAVES; j++) {
            if (accumaxConfig.slaveID[j] == slave_id) {
              accumaxConfig.slaveID[j] = 0;
              slaveidexists = true;
              break;
            }
          }
          saveMeterConfig(accumaxConfig, "/accumaxConfig.json");
        } else if (meterType == "Labtech Water Meter") {
          for (int j = 0; j < MAX_SLAVES; j++) {
            if (labtechConfig.slaveID[j] == slave_id) {
              labtechConfig.slaveID[j] = 0;
              slaveidexists = true;
              break;
            }
          }
          saveMeterConfig(labtechConfig, "/labtechConfig.json");
        } else if (meterType == "Efex Water Meter") {
          for (int j = 0; j < MAX_SLAVES; j++) {
            if (efexConfig.slaveID[j] == slave_id) {
              efexConfig.slaveID[j] = 0;
              slaveidexists = true;
              break;
            }
          }
          saveMeterConfig(efexConfig, "/efexConfig.json");
        } else if (meterType == "Labtech DN50 Water Meter") {
          for (int j = 0; j < MAX_SLAVES; j++) {
            if (labtechdn50Config.slaveID[j] == slave_id) {
              labtechdn50Config.slaveID[j] = 0;
              slaveidexists = true;
              break;
            }
          }
          saveMeterConfig(labtechdn50Config, "/labtechdn50Config.json");
        }

        if (!slaveidexists) {
          request->send(400, "text/html", "<html><body><h1>Requested Slave ID does not exist in " + meterType + ".</h1><a href='/'>Return Home</a></body></html>");
          logMessage(ERROR, "Slave ID does not exist");
          return;
        }
      }
    }

    displayAllMeterConfig(request);

  } else {
    request->send(400, "text/html", "<html><body><h1>Bad Request</h1><a href='/'>Return Home</a></body></html>");
  }
}

void displayAllMeterConfig(AsyncWebServerRequest* request) {


  String response = "<html><body><h1>All Meter Configurations</h1>";

  // Sunstar Electric Meter Configuration
  response += "<h2>Sunstar Electric Meter</h2><ul>";
  bool hasSunstarSlaves = false;
  for (int j = 0; j < MAX_SLAVES; j++) {
    if (sunstarConfig.slaveID[j] != 0) {
      response += "<li>Slave ID: " + String(sunstarConfig.slaveID[j]) + "</li>";
      hasSunstarSlaves = true;
    }
  }
  if (!hasSunstarSlaves) {
    response += "<li>No Slave IDs in Sunstar Electric Meter.</li>";
  }
  response += "</ul>";

  // Accumax Water Meter Configuration
  response += "<h2>Accumax Water Meter</h2><ul>";
  bool hasAccumaxSlaves = false;
  for (int j = 0; j < MAX_SLAVES; j++) {
    if (accumaxConfig.slaveID[j] != 0) {
      response += "<li>Slave ID: " + String(accumaxConfig.slaveID[j]) + "</li>";
      hasAccumaxSlaves = true;
    }
  }
  if (!hasAccumaxSlaves) {
    response += "<li>No Slave IDs in Accumax Water Meter.</li>";
  }
  response += "</ul>";

  // Labtech Water Meter Configuration
  response += "<h2>Labtech Water Meter</h2><ul>";
  bool hasLabtechSlaves = false;
  for (int j = 0; j < MAX_SLAVES; j++) {
    if (labtechConfig.slaveID[j] != 0) {
      response += "<li>Slave ID: " + String(labtechConfig.slaveID[j]) + "</li>";
      hasLabtechSlaves = true;
    }
  }
  if (!hasLabtechSlaves) {
    response += "<li>No Slave IDs in Labtech Water Meter.</li>";
  }
  response += "</ul>";

  // Labtech Water Meter Configuration
  response += "<h2>Labtech DN50 Water Meter</h2><ul>";
  bool hasLabtechdn50Slaves = false;
  for (int j = 0; j < MAX_SLAVES; j++) {
    if (labtechdn50Config.slaveID[j] != 0) {
      response += "<li>Slave ID: " + String(labtechdn50Config.slaveID[j]) + "</li>";
      hasLabtechdn50Slaves = true;
    }
  }
  if (!hasLabtechdn50Slaves) {
    response += "<li>No Slave IDs in Labtech Water Meter.</li>";
  }
  response += "</ul>";


  // Efex Water Meter Configuration
  response += "<h2>Efex Water Meter</h2><ul>";
  bool hasEfexSlaves = false;
  for (int j = 0; j < MAX_SLAVES; j++) {
    if (efexConfig.slaveID[j] != 0) {
      response += "<li>Slave ID: " + String(efexConfig.slaveID[j]) + "</li>";
      hasEfexSlaves = true;
    }
  }
  if (!hasEfexSlaves) {
    response += "<li>No Slave IDs in Efex Water Meter.</li>";
  }
  response += "</ul>";


  response += "<a href='/'>Return Home</a></body></html>";

  request->send(200, "text/html", response);
}

// void handleSetAWS(AsyncWebServerRequest *request) {

//   if (request->hasParam("endpoint", true) && request->hasParam("lambdaendpoint",true) && request->hasParam("thingname", true) && request->hasParam("subtopic", true) && request->hasParam("pubtopic", true)) {

//     awsEndpoint = request->getParam("endpoint", true)->value();
//     thingName = request->getParam("thingname", true)->value();
//     aws_subtopic = request->getParam("subtopic", true)->value();
//     aws_pubtopic = request->getParam("pubtopic", true)->value();
//     lambdaendpoint = request->getParam("lambdaendpoint",true)->value();

//     // Write AWS parameters to LittleFS
//     if(endpointPath == nullptr || lambdaPath == nullptr || thingNamePath == NULL || subTopicPath == NULL || pubTopicPath == NULL)
//     {
//       logMessage(ERROR,"Aws details null");
//       return;
//     }

//     writeFile(endpointPath, awsEndpoint);
//     writeFile(lambdaPath, lambdaendpoint);
//     writeFile(thingNamePath, thingName);
//     writeFile(subTopicPath, aws_subtopic);
//     writeFile(pubTopicPath, aws_pubtopic);

//     request->send(200, "text/html", "<html><body><h1>AWS Details Saved</h1><a href='/'>Return Home</a></body></html>");

//     client.disconnect();

//   } else {
//     request->send(400, "text/html", "<html><body><h1>Bad Request: Missing Parameters</h1><a href='/'>Return Home</a></body></html>");
//   }
// }
void pretransmission() {
  digitalWrite(DE_PIN, HIGH);
  digitalWrite(RE_PIN, HIGH);
}

void posttransmission() {
  digitalWrite(DE_PIN, LOW);
  digitalWrite(RE_PIN, LOW);
}

void storebuffer() {

  File logFile = LittleFS.open("/current.txt", FILE_WRITE);
  if (!logFile) {
    Serial.println("Failed to open");
    return;
  }
  logFile.print(logBufferDebug);
  logFile.flush();
  logFile.close();
}

void loadBuffer() {
  File logFile = LittleFS.open("/previous.txt", FILE_READ);
  if (!logFile) {
    Serial.println("Failed to read, no buffer");
    return;
  }
  String previousbuffer = "";
  while (logFile.available()) {
    previousbuffer += (char)logFile.read();
  }
  logFile.close();
}

void rotatelogs() {
  if (LittleFS.exists("/current.txt")) {
    // Rename current.txt to previous.txt
    LittleFS.rename("/current.txt", "/previous.txt");
  }
}

String getTime() {
  struct tm timeinfo;
  if (!getLocalTime(&timeinfo)) {
    return "Loading Time";
  }
  char timeString[30];
  strftime(timeString, sizeof(timeString), "%d-%m-%Y %H:%M:%S", &timeinfo);
  return String(timeString);
}

// Function to initialize log buffers dynamically using malloc
void initializeLogBuffers() {
  if (logBufferInfo == NULL || logBufferError == NULL || logBufferDebug == NULL) {
    logMessage(ERROR, "Failed to allocate memory for logBuffers");
    return;
  }
  // Ensure buffers are initialized to empty strings
  memset(logBufferInfo, 0, (1024 * 5));
  memset(logBufferError, 0, (1024 * 5));
  memset(logBufferDebug, 0, (1024 * 10));
}

// Helper function to append to log buffer
void appendLog(char* buffer, const char* logEntry, size_t logEntryLen, size_t maxLogSize) {
  if (buffer == nullptr || logEntry == nullptr) {
    logMessage(ERROR, "Buffer append null");
    return;
  }

  size_t bufferLen = strlen(buffer);

  if (bufferLen + logEntryLen > maxLogSize) {
    // Shift buffer content and append logEntry at the end
    memmove(buffer, buffer + logEntryLen, bufferLen - logEntryLen);          // Shift old data
    memcpy(buffer + (maxLogSize - logEntryLen - 1), logEntry, logEntryLen);  // Add new log
    buffer[maxLogSize - 1] = '\0';                                           // Null terminate
  } else {
    strcat(buffer, logEntry);  // Append new log to buffer
  }
  storebuffer();
}

void printboth(const char* msg, size_t msgLen, const String& level) {

  if (!ENABLE_LOGGING && level != "ERROR") {
    return;
  }

  if (msg == nullptr) {
    logMessage(ERROR, "Message for print both null");
    return;
  }
  // Print to Serial Monitor
  Serial.write(msg, msgLen);

  // Append to the appropriate log buffer
  if (level == "DEBUG") {
    appendLog(logBufferDebug, msg, msgLen, (1024 * 10));
  } else if (level == "INFO") {
    appendLog(logBufferInfo, msg, msgLen, (1024 * 5));
    appendLog(logBufferDebug, msg, msgLen, (1024 * 10));
  } else if (level == "ERROR") {
    appendLog(logBufferError, msg, msgLen, (1024 * 5));
    appendLog(logBufferDebug, msg, msgLen, (1024 * 10));
  }
}


void logMessage(const String& level, const char* format, ...) {
  char buffer[256];
  unsigned long timestamp = millis() / 1000;

  // Start variadic argument handling
  va_list args;
  va_start(args, format);

  // If format is not empty, format the message using vsnprintf
  vsnprintf(buffer, sizeof(buffer), format, args);
  va_end(args);  // End variadic argument handling

  // Combine timestamp, log level, and message
  String logEntry = "[" + getTime() + "s] [" + level + "] " + String(buffer) + "\n";

  // Convert the log entry from String to const char*
  const char* logEntryCStr = logEntry.c_str();
  size_t logEntryLen = strlen(logEntryCStr);

  // Print the log message to both buffer and serial monitor
  printboth(logEntryCStr, logEntryLen, level.c_str());
}

String getLogsByLevel(const String& level) {
  if (level == "DEBUG") {
    return String(logBufferDebug);
  } else if (level == "INFO") {
    return String(logBufferInfo);
  } else if (level == "ERROR") {
    return String(logBufferError);
  } else {
    return "";  // Return empty string if level is unknown
  }
}

unsigned long lastPulseCount = 0;
void IRAM_ATTR countPulse() {
  static unsigned long lastPulseMillis = 0;
  static unsigned long lastlow = 0;
  unsigned long currentPulseMillis = millis();  // Only count the pulse if at least 5 seconds have passed since the last pulse

  if ((currentPulseMillis - lastPulseMillis) >= 5000) {
    if (digitalRead(SENSOR) == LOW) {
      portENTER_CRITICAL_ISR(&mux);
      lowpulseCount++;
      portEXIT_CRITICAL_ISR(&mux);

      if ((millis() - lastlow) >= 100) {
        if (digitalRead(SENSOR) == LOW) {
          // Enter critical section to increment shared counter safely
          portENTER_CRITICAL_ISR(&mux);
          pulseCount++;
          portEXIT_CRITICAL_ISR(&mux);  // Exit critical section
          lastPulseMillis = currentPulseMillis;
        }
        lastlow = millis();
      }
    }
  }
}


void handleCoreDumpRequest(AsyncWebServerRequest* request) {

  // Check if core dump is available
  size_t core_dump_addr, core_dump_size;
  esp_err_t err = esp_core_dump_image_get(&core_dump_addr, &core_dump_size);

  if (err == ESP_OK && core_dump_size > 0) {
    // Core dump is available
    Serial.println("Core dump found.");

    const esp_partition_t* core_dump_partition = esp_partition_find_first(
      ESP_PARTITION_TYPE_DATA, ESP_PARTITION_SUBTYPE_DATA_COREDUMP, NULL);

    if (core_dump_partition) {
      uint8_t* core_dump_buffer = new uint8_t[core_dump_size];

      if (!core_dump_buffer) {
        logMessage(ERROR, "Failed to allocate memory for core dump.");
        request->send(500, "text/plain", "Failed to allocate memory.");
        return;
      }

      // Read the core dump from the partition
      if (esp_partition_read(core_dump_partition, 0, core_dump_buffer, core_dump_size) == ESP_OK) {
        // Prepare the response for file download
        AsyncWebServerResponse* response = request->beginResponse(
          "application/octet-stream", core_dump_size,
          [core_dump_buffer, core_dump_size](uint8_t* buffer, size_t maxLen, size_t index) {
            size_t bytesToCopy = min(maxLen, static_cast<size_t>(core_dump_size - index));
            memcpy(buffer, core_dump_buffer + index, bytesToCopy);
            return bytesToCopy;
          });

        // Add headers to make the browser download the file
        response->addHeader("Content-Disposition", "attachment; filename=\"core_dump.bin\"");
        response->addHeader("Content-Type", "application/octet-stream");

        // Send the response
        request->send(response);
        logMessage(INFO, "Core dump read and sent as a downloadable binary file.");

        // Handle disconnection and erase core dump once the client disconnects
        request->onDisconnect([core_dump_buffer]() {
          Serial.println("Client disconnected, erasing core dump...");
          erasecoredump();
          delete[] core_dump_buffer;
        });

      } else {
        logMessage(ERROR, "Failed to read core dump.");
        request->send(500, "text/plain", "Failed to read core dump.");
        delete[] core_dump_buffer;
      }
    } else {
      Serial.println("Core dump partition not found.");
      request->send(404, "text/plain", "Core dump partition not found.");
    }
  } else {
    // No core dump available or failed to get core dump information
    Serial.println("No core dump available.");
    request->send(404, "text/plain", "No core dump available.");
  }
}

void erasecoredump() {
  const esp_partition_t* core_dump_partition = esp_partition_find_first(
    ESP_PARTITION_TYPE_DATA, ESP_PARTITION_SUBTYPE_DATA_COREDUMP, NULL);

  if (core_dump_partition) {
    Serial.println("Erasing core dump partition...");
    esp_err_t erase_result = esp_partition_erase_range(core_dump_partition, 0, core_dump_partition->size);

    if (erase_result == ESP_OK) {
      logMessage(INFO, "Core dump partition erased successfully.");
    } else {
      logMessage(ERROR, "Failed to erase core dump partition, error code: %d\n", erase_result);
    }
  } else {
    Serial.println("Core dump partition not found.");
  }
}

void initializejsonbuffers() {
  if (buffer1 == NULL || buffer2 == NULL || buffer3 == NULL || buffer4 == NULL || buffer5 == NULL || buffer6 == NULL || buffer7 == NULL || buffer8 == NULL) {
    logMessage(ERROR, "Failed to allocate memory for Json Buffers");
    return;
  }

  memset(buffer1, 0, 512);
  memset(buffer2, 0, 256);
  memset(buffer3, 0, 256);
  memset(buffer4, 0, 256);
  memset(buffer5, 0, 256);
  memset(buffer6, 0, 350);
  memset(buffer7, 0, 256);
  memset(buffer8, 0, 256);
}

void loadDelay() {
  // Read the AWS delay from EEPROM
  delayAWS = EEPROM.readInt(AWS_DELAY_ADDR);
  if (delayAWS <= 0) {
    delayAWS = defaultDelay;
  }

  // Read the ETM delay from EEPROM
  delayRS485 = EEPROM.readInt(RS485_DELAY_ADDR);
  if (delayRS485 <= 0) {
    delayRS485 = defaultDelay;
  }
}


#if 0
void initializeRegisterMap()
{  

   for(int i = 0; i < MAX_SUNSTAR_REGISTERS; i++)
   {
      Sunstar_register_map.Sunstar_regarray[i].name = (char*)malloc(strlen(Sunstar_register_details[i].name) + 1);
      strcpy(Sunstar_register_map.Sunstar_regarray[i].name, Sunstar_register_details[i].name);

      Sunstar_register_map.Sunstar_regarray[i].address = Sunstar_register_details[i].address;

      Sunstar_register_map.Sunstar_regarray[i].reg_param = (char*)malloc(strlen(Sunstar_register_details[i].reg_param) + 1);
      strcpy(Sunstar_register_map.Sunstar_regarray[i].reg_param, Sunstar_register_details[i].reg_param);

      Sunstar_register_map.Sunstar_regarray[i].scaling_factor = Sunstar_register_details[i].scaling_factor; 
      Sunstar_register_map.Sunstar_regarray[i].type = Sunstar_register_details[i].type;    

      Serial.printf("%d : %s\n",i,Sunstar_register_map.Sunstar_regarray[i].name);
   }

   Sunstar_register_map.sunstar_reg_bitmap = 0;

   uint8_t default_sunstar_registers[8] = {0,4,8,9,13,16,19,20};
   for(int i = 0; i < 8 ; i++)
   {
      Sunstar_register_map.sunstar_reg_bitmap |= (1ULL << default_sunstar_registers[i]);
   }

}
#endif

// void checkRelayStatus() {
//   for (int i = 0; i < MAX_SLAVES; i++) {
//     uint8_t sun_slaveid = sunstarConfig.slaveID[i];

//     if (sun_slaveid == 0) {
//       continue; // Skip invalid IDs
//     }

//     uint32_t relay_status = 0;
//     uint32_t result = node.readHoldingRegisters(153, 2);

//     if (result == node.ku8MBSuccess) {

//       relay_status = (node.getResponseBuffer(0) << 16) | node.getResponseBuffer(1);

//       // Log the raw relay status value for debugging
//       logMessage(INFO, "Raw Relay Status (Device ID %u): 0x%08X", sun_slaveid, relay_status);

//       // 🔹 Relay is OFF - Check reasons and log the specific cause
//       logMessage(INFO, "Relay OFF (Device ID %u) - Checking reason...", sun_slaveid);

//       if (relay_status & RELAY_OFF_CMD_FLAG) {
//         logMessage(INFO, "Relay OFF due to Command (Device ID %u)", sun_slaveid);
//       } else if (relay_status & LOW_BALANCE_FLAG) {
//         logMessage(INFO, "Relay OFF due to Low Balance (Device ID %u)", sun_slaveid);
//       } else if (relay_status & OVER_LOAD_FLAG) {
//         logMessage(INFO, "Relay OFF due to Overload (Device ID %u)", sun_slaveid);
//       } else if (relay_status & OVER_LOAD_LIMIT_COUNT_FLAG) {
//         logMessage(INFO, "Relay OFF due to Overload Limit Count (Device ID %u)", sun_slaveid);
//       } else if (relay_status == NORMAL_RELAY_OFF) {
//         logMessage(INFO, "Relay OFF normally (Device ID %u)", sun_slaveid);
//       } else {
//         logMessage(INFO, "Relay is ON by default (Device ID %u) - Unmapped status: 0x%08X", sun_slaveid, relay_status);
//       }

//     } else {
//       logMessage(ERROR, "Failed to read relay status from Device ID %u. Error code: %X", sun_slaveid, result);
//     }
//   }
// }

void initializeAwsDetails() {
  // awsEndpoint     = "a2m7kgpzrmeln3-ats.iot.ap-south-1.amazonaws.com";
  // lambdaendpoint  = "https://lyf76lyv7h.execute-api.ap-south-1.amazonaws.com/default/JITP_LAMBDA_MSW";
  // thingName       = "IOTGW_JITP_DEV_MSW";  // Hardcoded thing name

  awsEndpoint = "a11nhhfi4ikt6a-ats.iot.ap-south-1.amazonaws.com";
  lambdaendpoint = "https://l2cau6im56.execute-api.ap-south-1.amazonaws.com/default/JITP_LAMBDA";
  thingName = "JITP_AWS_IOT_CORE";  //IOTGW_JITP_DEV_MSW

  String mac = WiFi.macAddress();  // Example: "A4:CF:12:34:56:78"
  mac.replace(":", "");            // Result: "A4CF12345678"
  mac.toLowerCase();

  aws_pubtopic = "msw/" + mac + "/pub";
  aws_subtopic = "msw/" + mac + "/sub";

  Serial.println("AWS Publish Topic: " + aws_pubtopic);
  Serial.println("AWS Subscribe Topic: " + aws_subtopic);
}

// void setup()
// {

//    BaseType_t xReturned;
//    TaskHandle_t xHandle = NULL;

//    initializeLogBuffers();  //  log buffers dynamically with the given size
//    initializejsonbuffers();

//    configTime(gmtOffset_sec, daylightOffset_sec, ntpServer);

//    Serial.begin(115200);
//    EEPROM.begin(EEPROM_SIZE);

//    esp_core_dump_init();

//    // Initialize LittleFS
//    mountFileSystem();


//    EEPROM.begin(512);

//    loadBuffer();

//    pinMode(RELAY_PIN,OUTPUT);
//    digitalWrite(RELAY_PIN, HIGH);

//    rotatelogs();
//    loadDelay();

//    //  recreate the WiFiClientSecure instance
//    net = WiFiClientSecure();

//    WiFi.mode(WIFI_MODE_APSTA);

//    mst_wifi_connect();

//    mst_ap_connect();

//    initializeAwsDetails();

//    pinMode(SENSOR, INPUT_PULLUP);
//    pulseCount = 0;

//    attachInterrupt(digitalPinToInterrupt(SENSOR), countPulse, FALLING);
//    delay(2000);

//    rs485Semaphore = xSemaphoreCreateBinary();
//    if (rs485Semaphore == NULL) {
//       logMessage(ERROR, "Failed to create RS485 semaphore");

//     }
//    xSemaphoreGive(rs485Semaphore);

//    loadMeterConfig(sunstarConfig, "/sunstarConfig.json");
//    loadMeterConfig(accumaxConfig, "/accumaxConfig.json");
//    loadMeterConfig(labtechConfig, "/labtechConfig.json");
//    loadMeterConfig(labtechdn50Config, "/labtechdn50Config.json");
//    loadMeterConfig(efexConfig, "/efexConfig.json");

//   //  checkRelayStatus();

//    Serial2.begin(9600, SERIAL_8N1, RX_PIN, TX_PIN);
//    pinMode(DE_PIN, OUTPUT);
//    pinMode(RE_PIN, OUTPUT);

//    digitalWrite(DE_PIN, LOW);
//    digitalWrite(RE_PIN, LOW);

//    memset((void*)&msw_task_state, 0, sizeof(msw_task_state_t));

//    memset((void*)&elm_max_slaves_array, 0, sizeof(elm_max_slaves_array_t));
//    memset((void*)&wtm_max_slaves_array, 0, sizeof(wtm_max_slaves_array_t));

//    setupMQTT();

//    server_on();

//    // Start the web server
//    server.begin();

//    xTaskCreate(msw_rs485_rw, "msw_rs485_rwTask", (5 * 1024), NULL, 4, &rs485_rwTaskHandle);
//    xTaskCreate(sendtoAWS, "msw_sendtoAWSTask", (5 * 1024), NULL, 4, &sendToAWSTaskHandle);
//    xTaskCreate(msw_rs485_WTM_rw, "msw_rs485_WTM_rwTask", (3 * 1024), NULL, 4, &rs485_WTM_rwTaskHandle);
//    xTaskCreate(mst_wifi_reconnect, "mst_wifi_reconnectTask", (3 * 1024), NULL, 4, &wifiReconnectTaskHandle);

//   //  xTaskCreate(relayMonitorTask, "RelayMonitor", 4096, NULL, 4, NULL);
// }


extern volatile bool isSinglePhaseMeter;  // Default → Two Phase Logic

void savePhaseFlag(bool singlePhase) {
  prefs.begin("meter", false);
  prefs.putBool("single", singlePhase);
  prefs.end();

  isSinglePhaseMeter = singlePhase;

  logMessage(INFO, "Meter Mode Saved: %s",
             singlePhase ? "Single Phase" : "Two/Three Phase");
}

void loadPhaseFlag() {
  prefs.begin("meter", true);
  isSinglePhaseMeter = prefs.getBool("single", false);  // default = false → Two phase
  prefs.end();

  logMessage(INFO, "Meter Mode Loaded: %s",
             isSinglePhaseMeter ? "Single Phase" : "Two/Three Phase");
}


void setup() {
  BaseType_t xReturned;
  TaskHandle_t xHandle = NULL;

  initializeLogBuffers();  //  log buffers dynamically with the given size
  initializejsonbuffers();

  configTime(gmtOffset_sec, daylightOffset_sec, ntpServer);

  Serial.begin(115200);
  EEPROM.begin(EEPROM_SIZE);

  esp_core_dump_init();

  // Initialize LittleFS
  mountFileSystem();

  EEPROM.begin(512);

  loadBuffer();

  // checkOTARollback();

  loadPhaseFlag();

  logMessage(INFO, "Board Type: %s", DEVICE_BOARD);
  logMessage(INFO, "Flash Type: %s", getFlashTag().c_str());
  logMessage(INFO, "Firmware Version: %s", FW_VERSION_FULL);

  pinMode(RELAY_PIN, OUTPUT);
  digitalWrite(RELAY_PIN, HIGH);

  rotatelogs();
  loadDelay();

  //  recreate the WiFiClientSecure instance
  net = WiFiClientSecure();

  WiFi.mode(WIFI_MODE_APSTA);

  server_on();

  // Start the web server
  server.begin();


  mst_ap_connect();

  mst_wifi_connect();


  initializeAwsDetails();

  pinMode(SENSOR, INPUT_PULLUP);
  pulseCount = 0;

  attachInterrupt(digitalPinToInterrupt(SENSOR), countPulse, FALLING);
  vTaskDelay(pdMS_TO_TICKS(2000));  // replaces delay(2000)

  rs485Semaphore = xSemaphoreCreateBinary();
  if (rs485Semaphore == NULL) {
    logMessage(ERROR, "Failed to create RS485 semaphore");
  }
  xSemaphoreGive(rs485Semaphore);

  loadMeterConfig(sunstarConfig, "/sunstarConfig.json");
  loadMeterConfig(accumaxConfig, "/accumaxConfig.json");
  loadMeterConfig(labtechConfig, "/labtechConfig.json");
  loadMeterConfig(labtechdn50Config, "/labtechdn50Config.json");
  loadMeterConfig(efexConfig, "/efexConfig.json");

  //  checkRelayStatus();

  Serial2.begin(9600, SERIAL_8N1, RX_PIN, TX_PIN);
  pinMode(DE_PIN, OUTPUT);
  pinMode(RE_PIN, OUTPUT);

  digitalWrite(DE_PIN, LOW);
  digitalWrite(RE_PIN, LOW);

  memset((void*)&msw_task_state, 0, sizeof(msw_task_state_t));

  memset((void*)&elm_max_slaves_array, 0, sizeof(elm_max_slaves_array_t));
  memset((void*)&wtm_max_slaves_array, 0, sizeof(wtm_max_slaves_array_t));

  setupMQTT();

  //  initServerBaseFlag();

  esp_err_t r = esp_task_wdt_reconfigure(&wdt_config);
  if (r == ESP_OK) {
    Serial.printf("✅ Task WDT reconfigured (timeout %u s)\n", WDT_TIMEOUT);
  } else if (r == ESP_ERR_INVALID_STATE) {
    // TWDT not init yet, try init
    r = esp_task_wdt_init(&wdt_config);
    if (r == ESP_OK) {
      Serial.printf("✅ Task WDT initialized (timeout %u s)\n", WDT_TIMEOUT);
    } else {
      Serial.printf("⚠️ WDT init failed: %d\n", r);
    }
  } else {
    // other error code
    Serial.printf("⚠️ WDT reconfigure returned %d\n", r);
  }

  // Register the Arduino loopTask with the TWDT (only once).
  // Do NOT call esp_task_wdt_add(NULL) from your FreeRTOS worker tasks.
  esp_err_t r2 = esp_task_wdt_add(NULL);
  if (r2 == ESP_OK) {
    Serial.println("✅ loopTask registered to Task WDT");
  } else if (r2 == ESP_ERR_INVALID_STATE || r2 == ESP_ERR_INVALID_ARG) {
    Serial.printf("ℹ️ loopTask WDT add returned %d (already added?).\n", r2);
  } else {
    Serial.printf("⚠️ loopTask WDT add error: %d\n", r2);
  }

  xTaskCreate(msw_rs485_rw, "msw_rs485_rwTask", (5 * 1024), NULL, 4, &rs485_rwTaskHandle);
  xTaskCreate(sendtoAWS, "msw_sendtoAWSTask", (5 * 1024), NULL, 4, &sendToAWSTaskHandle);
  xTaskCreate(msw_rs485_WTM_rw, "msw_rs485_WTM_rwTask", (3 * 1024), NULL, 4, &rs485_WTM_rwTaskHandle);
  xTaskCreate(mst_wifi_reconnect, "mst_wifi_reconnectTask", (3 * 1024), NULL, 4, &wifiReconnectTaskHandle);
  //  xTaskCreate(relayMonitorTask, "RelayMonitor", 4096, NULL, 4, NULL);
}

void mst_wifi_connect() {
  String ssid, password;
  getCredentials(ssid, password);
  if (ssid.length() > 0 && password.length() > 0) {
    WiFi.begin(ssid.c_str(), password.c_str());

    int attempts = 0;
    while (WiFi.status() != WL_CONNECTED && attempts < 20) {
      vTaskDelay(pdMS_TO_TICKS(1000));
      Serial.print(".");
      attempts++;
    }

    if (WiFi.status() == WL_CONNECTED) {
      logMessage(INFO, "Connected to Wi-Fi! : %s", ssid.c_str());

      String wifi_ip = WiFi.localIP().toString();
      const char* wificstr = wifi_ip.c_str();

      logMessage(INFO, "IP Address: %s", wificstr);
    } else {
      // logMessage(ERROR,"Failed to connect to saved network : %s",ssid.c_str());
    }
  }
}

void mst_ap_connect() {

  String apName, apPassword;

  // Load AP credentials
  getAP(apName, apPassword);

  // Start the AP with the retrieved or default name and password
  WiFi.softAP(apName.c_str(), apPassword.c_str());

  logMessage(INFO, "Access Point started: %s", apName);

  String AP_IP = WiFi.softAPIP().toString();
  logMessage(INFO, "AP IP Address: %s", AP_IP);

  String mac_addr = WiFi.macAddress();
  const char* macAddrCStr = mac_addr.c_str();
  logMessage(INFO, "MAC Address: %s", macAddrCStr);
}

void mountFileSystem() {
  if (!LittleFS.begin()) {
    logMessage(INFO, "Formatting LittleFS...");

    if (LittleFS.format()) {

      if (LittleFS.begin()) {
        logMessage(INFO, "LittleFS mounted successfully after formatting");
      } else {
        logMessage(ERROR, "Failed to mount LittleFS after formatting");
      }
    } else {
      logMessage(ERROR, "Failed to format LittleFS");
    }
  } else {
    logMessage(INFO, "LittleFS mounted successfully");
  }
}

void server_on() {

  server.on("/", HTTP_GET, handleRoot);


  server.on(
    "/update", HTTP_POST, [](AsyncWebServerRequest* request) {
      // DO NOTHING HERE
    },
    handleFirmwareUpload);

    // server.on("/fw_info", HTTP_GET, [](AsyncWebServerRequest* request) {
    //   StaticJsonDocument<256> doc;

    //   doc["version"] = FW_VERSION_FULL;
    //   doc["board"] = DEVICE_BOARD;
    //   doc["flash"] = getFlashTag();

    //   String out;
    //   serializeJson(doc, out);

    //   request->send(200, "application/json", out);
    // });

    server.on("/fw_info", HTTP_GET, [](AsyncWebServerRequest* request) {
      StaticJsonDocument<256> doc;
  
      doc["version"] = FW_VERSION_FULL;
      doc["hardware"] = getHWVersion();   // ⭐ NEW
      doc["board"] = DEVICE_BOARD;
      doc["flash"] = getFlashTag();
  
      String out;
      serializeJson(doc, out);
      request->send(200, "application/json", out);
    });

    server.on("/phase_status", HTTP_GET, [](AsyncWebServerRequest* request) {
        prefs.begin("meter", true);
        bool single = prefs.getBool("single", false);
        prefs.end();

        if(single)
            request->send(200, "text/plain", "Single Phase");
        else
            request->send(200, "text/plain", "Two / Three Phase");
    });




  // server.on("/setaws", HTTP_POST, [](AsyncWebServerRequest *request) {
  // handleSetAWS(request);
  // });

  server.on("/setRegisters", HTTP_POST, [](AsyncWebServerRequest* request) {
    handleSlaveID(request);
  });

  server.on("/changeSlaveID", HTTP_POST, [](AsyncWebServerRequest* request) {

    if (request->hasParam("oldId", true) &&
        request->hasParam("newId", true) &&
        request->hasParam("vendor", true)) {

      uint8_t oldId = request->getParam("oldId", true)->value().toInt();
      uint16_t newId = request->getParam("newId", true)->value().toInt();
      String vendor = request->getParam("vendor", true)->value();

      bool result = changeSlaveID_Local(oldId, newId, vendor);

      if (result) {
        request->send(200, "text/plain", "SUCCESS: Slave ID updated successfully.");
      } else {
        request->send(200, "text/plain", "ERROR: Failed to update Slave ID. Check device connection.");
      }

    } else {
      request->send(400, "text/plain", "Invalid request parameters.");
    }
  });

  server.on("/removeSlaveId", HTTP_POST, [](AsyncWebServerRequest* request) {
    handleRemoveSlaveID(request);
  });

  server.on("/set_log_level", HTTP_GET, [](AsyncWebServerRequest* request) {
    if (request->hasParam("level")) {
      String level = request->getParam("level")->value();
      String logs = getLogsByLevel(level);
      request->send(200, "text/plain", logs);
    } else {
      request->send(400, "text/plain", "Log level not specified");
    }
  });

  server.on("/setphasemode", HTTP_POST, [](AsyncWebServerRequest* request) {
    if (request->hasParam("mode", true)) {
      String mode = request->getParam("mode", true)->value();

      if (mode == "single") {
        savePhaseFlag(true);
      } else {
        savePhaseFlag(false);  // Default → Two Phase
      }

      request->send(200, "text/plain", "Phase mode saved. Restarting...");
      restartTicker.once(2, restartESP);
    } else {
      request->send(400, "text/plain", "Missing mode parameter");
    }
  });


  server.on("/download/previous", HTTP_GET, [](AsyncWebServerRequest* request) {
    File logFile = LittleFS.open("/previous.txt", FILE_READ);
    if (!logFile) {
      request->send(404, "text/plain", "Previous log file not found");
      return;
    }
    String logs = "";
    while (logFile.available()) {
      logs += logFile.readString();
    }
    logFile.close();
    request->send(200, "text/plain", logs);
  });

  server.on("/core_dump", HTTP_GET, [](AsyncWebServerRequest* request) {
    handleCoreDumpRequest(request);
  });

  server.on("/save", HTTP_POST, [](AsyncWebServerRequest* request) {
    handleSave(request);
  });

  server.on("/saveap", HTTP_POST, handleAP);


  server.on("/restart", HTTP_GET, [](AsyncWebServerRequest* request) {
    request->send(200, "text/plain", "Gateway is restarting...");
    restartTicker.once(2, restartESP);
  });

  //   server.on("/cleareeprom", HTTP_GET, [](AsyncWebServerRequest *request){
  //     // Logic to clear EEPROM goes here
  //     EEPROM.begin(512);  // Initialize EEPROM with size (adjust as needed)

  //     for (int i = 0; i < EEPROM.length(); i++) {
  //         EEPROM.write(i, 0);  // Set all values to 0
  //     }
  //     EEPROM.commit();  // Save changes to EEPROM

  //     request->send(200, "text/plain", "EEPROM successfully cleared.");
  // });

  server.on("/cleareeprom", HTTP_GET, [](AsyncWebServerRequest* request) {
    // Clear EEPROM
    for (int i = 0; i < EEPROM_SIZE; i++) {
      EEPROM.write(i, 0);
    }
    EEPROM.commit();

    // Clear NVS Preferences
    prefs.begin("wifi", false);
    prefs.clear();
    prefs.end();

    prefs.begin("ap", false);
    prefs.clear();
    prefs.end();

    prefs.begin("meter", false);  // ✅ ADD
    prefs.clear();
    prefs.end();


    Serial.println("EEPROM & Preferences cleared. Restarting in 2 seconds...");

    // 3. Send response before restart
    request->send(200, "text/plain", "EEPROM & Preferences cleared. Restarting...");

    // 4. Schedule restart
    restartTicker.once(2, restartESP);
  });


#if 0
  server.on("/selectSunstarRegisters", HTTP_GET, [](AsyncWebServerRequest *request) {

    loadsunstarregbitmap();

    String html = "<h2 style=\"font-size: 24px;\">Select Registers</h2>"
                  "<form action=\"/selectSunstarRegisters\" method=\"POST\">"
                  "<div style=\"line-height: 1.2; font-size: 25px;\">"; 

    for (int i = 0; i < MAX_SUNSTAR_REGISTERS; i++) {
        if (Sunstar_register_map.sunstar_reg_bitmap & (1ULL << i)) {
            html += "<label style=\"display: flex; align-items: center;\">"
                    "<input type=\"checkbox\" name=\"register\" value=\"" + String(i) + "\" style=\"width: 34px; height: 34px; margin-right: 12px;\" checked />";

            // Check if the name pointer is valid before accessing it
            if (Sunstar_register_map.Sunstar_regarray[i].name != NULL) {
                html += String(Sunstar_register_map.Sunstar_regarray[i].name);
            } else {
                html += "Unnamed Register";  // Fallback text if name is NULL
            }

            html += "</label><br />";
        }
    }

    html += "</div>"
            "<input type=\"submit\" value=\"Submit\" style=\"font-size: 30px; padding: 12px 24px; margin-top: 15px; cursor: pointer;\" />"
            "</form>";

    request->send(200, "text/html", html);
});

server.on("/selectSunstarRegisters", HTTP_POST, [](AsyncWebServerRequest *request) {
    uint64_t submittedBitmap_sunstar = 0;
    const AsyncWebParameter* p;

    for (int i = 0; i < request->params(); i++) {
         p = request->getParam(i);

         if(p == nullptr)
         {
           logMessage(ERROR,"Register Checkbox entry null");
           return;
         }

        if (p->name() == "register") {
            int regIndex = p->value().toInt();
            if (regIndex >= 0 && regIndex < MAX_SUNSTAR_REGISTERS) {

                submittedBitmap_sunstar |= (1ULL << regIndex);
            }
        }
    }

    Sunstar_register_map.sunstar_reg_bitmap = (Sunstar_register_map.sunstar_reg_bitmap & ~((1ULL << MAX_SUNSTAR_REGISTERS) - 1)) | submittedBitmap_sunstar;

    savesunstarregbitmap();

    request->send(200, "text/html", "Sunstar Registers updated successfully.");
});
#endif

  server.on("/lastid", HTTP_GET, [](AsyncWebServerRequest* request) {
    String ssid, password;
    getCredentials(ssid, password);
    request->send(200, "text/plain", ssid);
  });

  server.on("/lastap", HTTP_GET, [](AsyncWebServerRequest* request) {
    String apName, apPassword;
    getAP(apName, apPassword);
    request->send(200, "text/plain", apName);
  });

  server.on("/lastaws", HTTP_GET, [](AsyncWebServerRequest* request) {
    // aws_subtopic = readFile(subTopicPath);
    // thingName = readFile(thingNamePath);
    String response = aws_subtopic + "," + thingName;
    request->send(200, "text/plain", response);
  });

  server.on("/allconfig", HTTP_GET, [](AsyncWebServerRequest* request) {
    displayAllMeterConfig(request);
  });


  server.on("/htmlstatus", HTTP_GET, [](AsyncWebServerRequest* request) {
    String wifi_status, internet_status, ip_addr;

    if (WiFi.status() == WL_CONNECTED) {
      wifi_status = "Connected to " + WiFi.SSID();
    } else {
      wifi_status = "Not Connected";
    }

    if (client.connected()) {
      internet_status = "Connected";
    } else {
      internet_status = "Not Connected";
    }

    ip_addr = WiFi.softAPIP().toString();

    String response = wifi_status + "," + internet_status + "," + ip_addr;
    request->send(200, "text/plain", response);
  });

  server.on("/getstatus", HTTP_GET, [](AsyncWebServerRequest* request) {
    String jsondata = gatewaystatus();                 // Collect data
    request->send(200, "application/json", jsondata);  // Send JSON data as response
  });

  server.on("/getdata", HTTP_GET, [](AsyncWebServerRequest* request) {
    String jsondata2 = meterdata();                     // Collect data
    request->send(200, "application/json", jsondata2);  // Send JSON data as response
  });

  server.on("/clearcerts", HTTP_GET, [](AsyncWebServerRequest* request) {
    if (LittleFS.exists("/AmazonRootCA1.pem")) {
      LittleFS.remove("/AmazonRootCA1.pem");
    }
    if (LittleFS.exists("deviceCertAndCACert.crt")) {
      LittleFS.remove("deviceCertAndCACert.crt");
    }
    if (LittleFS.exists("deviceCert.key")) {
      LittleFS.remove("deviceCert.key");
    }

    request->send(200, "text/html", "<html><body><h1>Certificates Cleared</h1><a href='/'>Return Home</a></body></html>");
  });

  // server.on("/cleardetails",HTTP_GET, [](AsyncWebServerRequest *request) {
  //   if(LittleFS.exists("/aws_endpoint.txt")) {
  //   LittleFS.remove("/aws_endpoint.txt");
  // }
  //   if(LittleFS.exists("/aws_thingname.txt")) {
  //   LittleFS.remove("/aws_thingname.txt");
  // }
  //   if(LittleFS.exists("/aws_subtopic.txt")) {
  //   LittleFS.remove("/aws_subtopic.txt");
  // }
  //   if(LittleFS.exists("/aws_pubtopic.txt")) {
  //   LittleFS.remove("/aws_pubtopic.txt");
  //   }

  //   if(LittleFS.exists("aws_lambdapoint.txt")) {
  //     LittleFS.remove("/aws_lambdapoint.txt");
  //   }

  //   request->send(200, "text/html", "<html><body><h1>AWS Details Cleared</h1><a href='/'>Return Home</a></body></html>");
  // });
}


void taskstatus(TaskHandle_t myTaskHandle) {
  eTaskState taskState = eTaskGetState(myTaskHandle);
  switch (taskState) {
    case eRunning:
      Serial.println("Task is running");
      break;
    case eReady:
      Serial.println("Task is ready");
      break;
    case eBlocked:
      Serial.println("Task is blocked");
      break;
    case eSuspended:
      Serial.println("Task is suspended");
      break;
    case eDeleted:
      Serial.println("Task is deleted");
      break;
    default:
      Serial.println("Unknown task state");
      break;
  }
}


void msw_rs485_WTM_rw(void* param) {
  for (;;) {
    if (client.connected()) {
      client.loop();
    }
    if (!msw_task_state.aws_running_state) {
      msw_task_state.msw_rs48_read_state = 1;

      readWTMAMAX();
      vTaskDelay(pdMS_TO_TICKS(2000));
      readWTMLTECH();
      vTaskDelay(pdMS_TO_TICKS(2000));
      readWTMEFEX();
      vTaskDelay(pdMS_TO_TICKS(2000));
      readWTMLTECHDN50();

      msw_task_state.msw_rs48_read_state = 0;
    }
    vTaskDelay((delayRS485 * 60 * 1000) / portTICK_RATE_MS);
  }
}

void msw_rs485_rw(void* param) {
  // taskstatus(rs485_rwTaskHandle);
  for (;;) {
    if (client.connected()) {
      client.loop();  //MQTT connection
    }
    if (!msw_task_state.aws_running_state) {
      if (xSemaphoreTake(rs485Semaphore, pdMS_TO_TICKS(10000)) == pdTRUE) {
        msw_task_state.msw_rs48_read_state = 1;

        readSunstar();

        msw_task_state.msw_rs48_read_state = 0;
        xSemaphoreGive(rs485Semaphore);
      }
    }
    // taskstatus(wifiReconnectTaskHandle);
    vTaskDelay((delayRS485 * 60 * 1000) / portTICK_RATE_MS);
  }
}

// void relayMonitorTask(void *parameter) {
//     while (1) {
//         checkRelayStatus();  // Call relay status function
//         vTaskDelay(5000 / portTICK_PERIOD_MS);  // Check every 5 seconds
//     }
// }

void mst_wifi_reconnect(void* parameter) {
  for (;;) {
    if (WiFi.status() != WL_CONNECTED) {
      logMessage(ERROR, "Wi-Fi disconnected. Attempting reconnection...");

      prefs.begin("wifi", true);
      String ssid1 = prefs.getString("ssid1", "");
      String pass1 = prefs.getString("pass1", "");
      String ssid2 = prefs.getString("ssid2", "");
      String pass2 = prefs.getString("pass2", "");
      prefs.end();

      bool connected = false;

      if (!ssid1.isEmpty()) {
        logMessage(INFO, "Trying SSID1: %s", ssid1.c_str());
        WiFi.begin(ssid1.c_str(), pass1.c_str());

        int attempts = 0;
        while (WiFi.status() != WL_CONNECTED && attempts < 10) {
          vTaskDelay(1000 / portTICK_PERIOD_MS);
          attempts++;
        }

        if (WiFi.status() == WL_CONNECTED) {
          connected = true;
          logMessage(INFO, "Connected to SSID1: %s", ssid1.c_str());
        } else {
          logMessage(ERROR, "Failed to connect to SSID1: %s", ssid1.c_str());
        }
      }

      if (!connected && !ssid2.isEmpty()) {
        logMessage(INFO, "Trying SSID2: %s", ssid2.c_str());
        WiFi.begin(ssid2.c_str(), pass2.c_str());

        int attempts = 0;
        while (WiFi.status() != WL_CONNECTED && attempts < 10) {
          vTaskDelay(1000 / portTICK_PERIOD_MS);
          attempts++;
        }

        if (WiFi.status() == WL_CONNECTED) {
          connected = true;
          logMessage(INFO, "Connected to SSID2: %s", ssid2.c_str());
        } else {
          logMessage(ERROR, "Failed to connect to SSID2: %s", ssid2.c_str());
        }
      }

      if (connected) {
        String ipStr = WiFi.localIP().toString();
        logMessage(INFO, "STA IP Address: %s", ipStr.c_str());
      } else {
        logMessage(ERROR, "Both SSID1 and SSID2 failed. Only AP is active.");
      }
    }

    vTaskDelay((1000 * 600) / portTICK_PERIOD_MS);  // Check every 10 minutes
  }
}

void mst_mqtt_reconnect() {
  if ((WiFi.status() == WL_CONNECTED) && (!client.connected())) {

    logMessage(ERROR, "Disconnected from AWS");
    vTaskDelay(1000 / portTICK_PERIOD_MS);
    logMessage(INFO, "AWS Client State: %d", client.state());
    setupMQTT();
  }
}

void mst_aws_wifi_error_check() {
  if (WiFi.status() != WL_CONNECTED) {
    if (millis() - lastWiFifail > limit) {
      error_counter.wifi_connect_fail++;
      lastWiFifail = millis();
    }
  }

  if (error_counter.wifi_connect_fail > 30 || error_counter.aws_connect_fail > 30) {
    Serial.print("WiFi Connect Fail Count: ");
    Serial.println(error_counter.wifi_connect_fail);
    Serial.print("AWS Connect Fail Count: ");
    Serial.println(error_counter.aws_connect_fail);
    logMessage(INFO, "Restarting the Gateway");
    ESP.restart();
  }

  if (!client.connected()) {
    if (millis() - lastawsfail > limit) {
      error_counter.aws_connect_fail++;
      lastawsfail = millis();
    }
  }
}

void mst_nb_delay(uint32_t ms) {
  vTaskDelay(ms / portTICK_PERIOD_MS);
}

// void loop()
// {

//     if(client.connected())
//     {
//       client.loop();
//     }

//     mst_mqtt_reconnect();

//     mst_aws_wifi_error_check();

//     // vTaskDelay((1000*30) / portTICK_RATE_MS);
//     yield();
// }

void loop() {
  // Feed watchdog IMMEDIATELY at loop start
  esp_task_wdt_reset();

  // Debug heartbeat
  // if (millis() - lastPrint > 2000) {
  //   Serial.printf("[Loop alive] %lu ms\n", millis());
  //   lastPrint = millis();
  // }

  // MQTT keep-alive (non-blocking)
  if (client.connected()) {
    client.loop();
  }

  // Important: feed WDT before entering reconnect logic
  esp_task_wdt_reset();
  mst_mqtt_reconnect();  // Must be NON-BLOCKING!

  // Feed again (Wi-Fi checks sometimes block)
  esp_task_wdt_reset();
  mst_aws_wifi_error_check();

  // Give FreeRTOS time to run lower-priority tasks
  vTaskDelay(pdMS_TO_TICKS(20));
}

// Function to set up MQTT connection
void setupMQTT() {

  // Load AWS details from LittleFS
  //  awsEndpoint = readFile(endpointPath);
  //  lambdaendpoint = readFile(lambdaPath);
  //  thingName = readFile(thingNamePath);
  //  aws_pubtopic = readFile(pubTopicPath);

  if (awsEndpoint.length() > 0 && thingName.length() > 0 && lambdaendpoint.length() > 0 && aws_pubtopic.length() > 0) {

    if (client.connected()) {
      client.disconnect();
    }
    vTaskDelay(pdMS_TO_TICKS(2000));

    aws_handshaketopic = aws_pubtopic + "/handshake";

    String deviceId = WiFi.macAddress();
    String thing_Name = thingName.c_str();

    String payload = "{\"device_id\":\"" + deviceId + "\",\"thing_name\":\"" + thing_Name + "\"}";

    // Configure WiFiClientSecure
    net.stop();
    // delay(1000);

    // After stopping, recreate the WiFiClientSecure instance
    net = WiFiClientSecure();

    if (getCertificateFromLambda(payload)) {
      logMessage(INFO, "Device certificate and private key generated successfully");

      net.setCACert(AWS_CERT_CA);
      net.setCertificate(certificate);
      net.setPrivateKey(private_key);

      // Connect to MQTT broker
      client.setKeepAlive(120);
      client.setBufferSize(1024);
      client.setServer(awsEndpoint.c_str(), 8883);
      client.setCallback(mqttCallback);

      unsigned long startTime = millis();
      unsigned long timeout = 20000;

      String clientID = WiFi.macAddress();

      logMessage(INFO, "Gateway connecting to AWS IoT ");

      while (!client.connect(clientID.c_str())) {
        Serial.print(".");
        if (millis() - startTime >= timeout) {
          logMessage(ERROR, "Failed to connect to AWS IoT within timeout period.");
          return;  // Exit the function if the timeout has occurred
        }
        vTaskDelay(pdMS_TO_TICKS(1000));
      }

      if (client.connected()) {
        logMessage(INFO, "Connected to AWS IoT!: %s", thingName.c_str());
        client.subscribe(aws_pubtopic.c_str());


      } else {
        logMessage(INFO, "AWS IoT connection failed.");
      }
    } else {
      logMessage(ERROR, "Could not generate certificates");
    }
  }
}

// AWS Pulse ccode
void sendtoAWS_pulse() {
  // aws_subtopic = readFile(subTopicPath);

  StaticJsonDocument<512> doc3;

  timestamp_pulse = millis() / 1000;

  int retrycount = 0;

  unsigned int deltaPulseCount = 0;

  if (client.connected())  //Only do differential data when there is AWS connection.
  {

    if (pulseCount < lastPulseCount_reset) {
      lastPulseCount_reset = 0;  //If pulseCount is less than lastPulseCount_reset, it would be overflow case and reset lastPulseCount_reset to 0.
    }

    portENTER_CRITICAL(&mux);
    deltaPulseCount = pulseCount - lastPulseCount_reset;
    lastPulseCount_reset = pulseCount;
    portEXIT_CRITICAL(&mux);  // Exit critical section
  }

  logMessage(INFO, ("Pulse Count: " + String(pulseCount * 10) + " Liters").c_str());
  logMessage(INFO, ("Delta Pulse Count: " + String(deltaPulseCount * 10) + " Liters").c_str());

  JsonArray array3 = doc3.createNestedArray("Device_data");
  JsonObject nested3 = array3.createNestedObject();
  nested3["Serial_no"] = WiFi.macAddress();
  nested3["Device_Type"] = "WTM_P";
  nested3["Device_ID"] = "1";
  nested3["Device_connection"] = "PULSE";
  nested3["timestamp"] = timestamp_pulse + String("sec");
  nested3["Water_flowrate"] = 10;
  nested3["water_consumption"] = (deltaPulseCount * 10);

  serializeJson(doc3, buffer3, 256);

  while ((client.connected()) && (retrycount < 6)) {
    if (client.publish(aws_subtopic.c_str(), buffer3)) {
      break;
    } else {
      mst_nb_delay(4000);
      retrycount++;
      if (!client.connected()) {
        break;  // Exit the loop if MQTT connection is lost
      }
    }
  }
}

// void sendtoAWSELM()
// {
//     // aws_subtopic = readFile(subTopicPath);

//     StaticJsonDocument<512> doc1;

//     uint8_t etm_slave_id, j;

//     for (int i = 0; i < MAX_SLAVES; i++)
//     {
//         if(sunstarConfig.slaveID[i] == 0)
//         {
//            continue;
//         }

//         elm_value = &elm_max_slaves_array[i].elm_reg_val[0];
//         etm_slave_id = sunstarConfig.slaveID[i];

//         if(client.connected())
//         {
//              client.loop();
//         }

//         timestamp_elm = millis()/1000;
//         JsonArray array1 = doc1.createNestedArray("Device_data");
//         JsonObject nested1 = array1.createNestedObject();
//         nested1["Serial_no"] = WiFi.macAddress();
//         nested1["Device_Type"] = "ELM";
//         nested1["Device_ID"] = etm_slave_id;
//         nested1["Device_connection"] = "MODBUS";
//         nested1["timestamp"] = timestamp_elm + String("sec");

//         for(j = 0; j < MAX_SUNSTAR_REGISTERS; j++)
//         {
//             // Check if the current register is V30 (Power Consumption) or V31 (Export Active)
//             if ((strcmp(Sunstar_register_details[j].name, "Power Consumption") == 0) && (elm_value[j] == 0))
//             {
//                 // logMessage(INFO, "Skipping %s value (zero detected), exiting this slave's data send", Sunstar_register_details[j].name);
//                 break;  // Exit the loop for this slave if the value is zero
//             }

//             // Otherwise, add the register value to the JSON document
//             nested1[Sunstar_register_details[j].reg_param] = elm_value[j];
//         }

//         // If a zero value for V30 or V31 was encountered, we break the loop, so don't send to AWS
//         if (j < MAX_SUNSTAR_REGISTERS) {
//             // We broke the loop early, don't send this slave's data to AWS
//             continue;
//         }

//         if(client.connected())
//         {
//              client.loop();
//         }

//         serializeJson(doc1, buffer1, 512);

//         int retrycount = 0;

//         while ((client.connected()) && (retrycount < 6))
//         {
//             if(client.publish(aws_subtopic.c_str(), buffer1))
//             {
//                 client.loop();
//                 break;
//             }
//             else
//             {
//                 mst_nb_delay(4000);
//                 retrycount++;
//                 if (!client.connected())
//                 {
//                     break;
//                 }
//             }
//         }
//     }
// }


void sendtoAWSELM() {
  StaticJsonDocument<512> doc1;

  uint8_t etm_slave_id, j;

  for (int i = 0; i < MAX_SLAVES; i++) {
    doc1.clear();  // 🔥 IMPORTANT

    if (sunstarConfig.slaveID[i] == 0) {
      continue;
    }

    elm_value = &elm_max_slaves_array[i].elm_reg_val[0];
    etm_slave_id = sunstarConfig.slaveID[i];

    if (client.connected()) {
      client.loop();
    }

    timestamp_elm = millis() / 1000;

    JsonArray array1 = doc1.createNestedArray("Device_data");
    JsonObject nested1 = array1.createNestedObject();

    nested1["Serial_no"] = WiFi.macAddress();
    nested1["Device_Type"] = "ELM";
    nested1["Server_Base"] = true;  // ✅ FLAG
    nested1["Device_ID"] = etm_slave_id;
    nested1["Device_connection"] = "MODBUS";
    nested1["timestamp"] = timestamp_elm + String("sec");

    for (j = 0; j < MAX_SUNSTAR_REGISTERS; j++) {
      if ((strcmp(Sunstar_register_details[j].name, "Power Consumption") == 0) && (elm_value[j] == 0)) {
        break;
      }

      nested1[Sunstar_register_details[j].reg_param] = elm_value[j];
    }

    if (j < MAX_SUNSTAR_REGISTERS) {
      continue;
    }

    serializeJson(doc1, buffer1, 512);

    int retrycount = 0;

    while ((client.connected()) && (retrycount < 6)) {
      if (client.publish(aws_subtopic.c_str(), buffer1)) {
        client.loop();
        break;
      } else {
        mst_nb_delay(4000);
        retrycount++;
        if (!client.connected()) break;
      }
    }
  }
}



void sendtoAWSWTMamax() {

  //  aws_subtopic = readFile(subTopicPath);

  uint8_t amax_slave_id;
  int i;

  StaticJsonDocument<256> doc2;


  for (i = 0; i < MAX_SLAVES; i++) {
    if (accumaxConfig.slaveID[i] == 0) {
      continue;
    }

    wtm_amax_value = &wtm_max_slaves_array[i].wtm_amax_reg_val[0];
    amax_slave_id = accumaxConfig.slaveID[i];

    if (client.connected()) {
      client.loop();
    }


    timestamp_wtm = millis() / 1000;
    JsonArray array2 = doc2.createNestedArray("Device_data");
    JsonObject nested2 = array2.createNestedObject();
    nested2["Serial_no"] = WiFi.macAddress();
    nested2["Device_Type"] = "WTM";
    nested2["Device_ID"] = amax_slave_id;
    nested2["Device_connection"] = "MODBUS";
    nested2["timestamp"] = timestamp_wtm + String("sec");
    nested2["Water_flowrate"] = wtm_amax_value[0];
    nested2["water_consumption"] = (65535 * wtm_amax_value[2]) + wtm_amax_value[1];

    serializeJson(doc2, buffer2, 256);

    int retrycount = 0;

    while ((client.connected()) && retrycount < 6) {
      if (client.publish(aws_subtopic.c_str(), buffer2)) {
        client.loop();
        break;
      } else {
        mst_nb_delay(4000);
        retrycount++;
        if (!client.connected()) {
          break;
        }
      }
    }
  }
}

void sendtoAWSWTMlabtech() {

  //  aws_subtopic = readFile(subTopicPath);

  StaticJsonDocument<256> doc4;

  uint8_t labtech_slave_id;

  for (int i = 0; i < MAX_SLAVES; i++) {
    if (labtechConfig.slaveID[i] == 0) {
      continue;
    }

    wtm_ltech_value = &wtm_max_slaves_array[i].wtm_ltech_reg_val[0];
    labtech_slave_id = labtechConfig.slaveID[i];

    if (client.connected()) {
      client.loop();
    }


    timestamp_wtm = millis() / 1000;
    JsonArray array8 = doc4.createNestedArray("Device_data");
    JsonObject nested8 = array8.createNestedObject();
    nested8["Serial_no"] = WiFi.macAddress();
    nested8["Device_Type"] = "WTM";
    nested8["Device_ID"] = labtech_slave_id;
    nested8["Device_connection"] = "MODBUS";
    nested8["timestamp"] = timestamp_wtm + String("sec");
    nested8["Water_flowrate"] = wtm_ltech_value[1];
    nested8["water_consumption"] = wtm_ltech_value[0];

    serializeJson(doc4, buffer7, 256);

    int retrycount = 0;

    while ((client.connected()) && retrycount < 6) {
      if (client.publish(aws_subtopic.c_str(), buffer7)) {
        client.loop();
        break;
      } else {
        mst_nb_delay(4000);
        retrycount++;
        if (!client.connected()) {
          break;
        }
      }
    }
  }
}

void sendtoAWSWTMlabtechdn50() {

  //  aws_subtopic = readFile(subTopicPath);

  StaticJsonDocument<256> doc4;

  uint8_t labtechdn50_slave_id;

  for (int i = 0; i < MAX_SLAVES; i++) {
    if (labtechdn50Config.slaveID[i] == 0) {
      continue;
    }

    wtm_ltechdn50_value = &wtm_max_slaves_array[i].wtm_ltechdn50_reg_val[0];
    labtechdn50_slave_id = labtechdn50Config.slaveID[i];

    if (client.connected()) {
      client.loop();
    }


    timestamp_wtm = millis() / 1000;
    JsonArray array8 = doc4.createNestedArray("Device_data");
    JsonObject nested8 = array8.createNestedObject();
    nested8["Serial_no"] = WiFi.macAddress();
    nested8["Device_Type"] = "WTM";
    nested8["Device_ID"] = labtechdn50_slave_id;
    nested8["Device_connection"] = "MODBUS";
    nested8["timestamp"] = timestamp_wtm + String("sec");
    nested8["Water_flowrate"] = wtm_ltechdn50_value[0] * 10000.0;
    nested8["water_consumption"] = wtm_ltechdn50_value[1] * 1000.0;

    serializeJson(doc4, buffer7, 256);

    int retrycount = 0;

    while ((client.connected()) && retrycount < 6) {
      if (client.publish(aws_subtopic.c_str(), buffer7)) {
        client.loop();
        break;
      } else {
        mst_nb_delay(4000);
        retrycount++;
        if (!client.connected()) {
          break;
        }
      }
    }
  }
}


void sendtoAWSWTMEFEX() {
  // aws_subtopic = readFile(subTopicPath);

  StaticJsonDocument<256> doc4;

  uint8_t efex_slave_id;

  for (int i = 0; i < MAX_SLAVES; i++) {
    if (efexConfig.slaveID[i] == 0) {
      continue;  // Skip if no valid slave ID
    }

    wtm_efex_value = &wtm_max_slaves_array[i].wtm_efex_reg_val[0];
    efex_slave_id = efexConfig.slaveID[i];

    if (client.connected()) {
      client.loop();
    }

    timestamp_wtm = millis() / 1000;

    // Create JSON payload
    JsonArray array8 = doc4.createNestedArray("Device_data");
    JsonObject nested8 = array8.createNestedObject();
    nested8["Serial_no"] = WiFi.macAddress();
    nested8["Device_Type"] = "WTM";
    nested8["Device_ID"] = efex_slave_id;
    nested8["Device_connection"] = "MODBUS";
    nested8["timestamp"] = timestamp_wtm + String(" sec");
    nested8["Water_flowrate"] = wtm_efex_value[1];     // Instantaneous flow
    nested8["water_consumption"] = wtm_efex_value[0];  // Cumulative flow

    // Serialize JSON to buffer
    serializeJson(doc4, buffer7, 256);

    int retrycount = 0;

    // Publish to AWS IoT
    while ((client.connected()) && retrycount < 6) {
      if (client.publish(aws_subtopic.c_str(), buffer7)) {
        client.loop();
        break;  // Successfully published
      } else {
        mst_nb_delay(4000);  // Retry delay
        retrycount++;
        if (!client.connected()) {
          break;  // Exit if disconnected
        }
      }
    }
  }
}

void collectstatuspulse() {

  StaticJsonDocument<256> doc3;

  timestamp_pulse = millis() / 1000;

  int retrycount = 0;

  unsigned int deltaPulseCount = 0;


  JsonArray array3 = doc3.createNestedArray("MSW_DEV_HEALTH");
  JsonObject nested3 = array3.createNestedObject();
  nested3["Serial_no"] = WiFi.macAddress();
  nested3["Device_Type"] = "WTM_P";
  nested3["Device_ID"] = "1";
  nested3["Device_connection"] = "PULSE";
  nested3["timestamp"] = timestamp_pulse + String("sec");

  portENTER_CRITICAL_ISR(&mux);
  nested3["False_Pulse"] = lowpulseCount;
  nested3["Pulse_Count"] = pulseCount;
  portEXIT_CRITICAL_ISR(&mux);

  serializeJson(doc3, buffer3, 256);

  while ((client.connected()) && (retrycount < 6)) {
    if (client.publish(aws_subtopic.c_str(), buffer3)) {
      break;
    } else {
      mst_nb_delay(4000);
      retrycount++;
      if (!client.connected()) {
        break;  // Exit the loop if MQTT connection is lost
      }
    }
  }
}

void collectstatusSunstar() {
  StaticJsonDocument<256> data;
  timestamp_gw = millis() / 1000;

  uint8_t elm_status_id;

  for (int i = 0; i < MAX_SLAVES; i++) {
    elm_status_id = sunstarConfig.slaveID[i];
    if (sunstarConfig.slaveID[i] == 0) {
      continue;
    }

    JsonArray array4 = data.createNestedArray("MSW_DEV_HEALTH");
    JsonObject nested4 = array4.createNestedObject();
    nested4["Serial_no"] = WiFi.macAddress();
    nested4["WiFi_network"] = WiFi.SSID();
    nested4["Device_type"] = "ELM";
    nested4["Timestamp"] = getTime();
    nested4["Device_UpTime"] = String(timestamp_gw) + " sec";
    nested4["Device_ID"] = elm_status_id;
    nested4["Elm_error_count"] = error_counter.elm_read_fail[i];

    serializeJson(data, buffer4, 256);

    int retrycount = 0;
    // aws_subtopic = readFile(subTopicPath);

    while ((client.connected()) && retrycount < 6) {
      if (client.publish(aws_subtopic.c_str(), buffer4)) {
        break;
      } else {
        mst_nb_delay(4000);
        retrycount++;
        if (!client.connected()) {
          break;  // Exit loop if connection is lost
        }
      }
    }
  }
}

void collectstatuswtmamax() {
  // aws_subtopic = readFile(subTopicPath);
  StaticJsonDocument<256> data;
  timestamp_gw = millis() / 1000;

  for (int i = 0; i < MAX_SLAVES; i++) {
    uint8_t amax_status_id = accumaxConfig.slaveID[i];
    if (accumaxConfig.slaveID[i] == 0) {
      continue;
    }

    JsonArray array5 = data.createNestedArray("MSW_DEV_HEALTH");
    JsonObject nested5 = array5.createNestedObject();
    nested5["Serial_no"] = WiFi.macAddress();
    nested5["WiFi_network"] = WiFi.SSID();
    nested5["Device_type"] = "WTM";
    nested5["Timestamp"] = getTime();
    nested5["Device_UpTime"] = String(timestamp_gw) + " sec";
    nested5["Device_ID"] = amax_status_id;
    nested5["Wtm_error_count"] = error_counter.wtmamax_read_fail[i];

    serializeJson(data, buffer5, 256);

    int retrycount = 0;

    while ((client.connected()) && retrycount < 6) {
      if (client.publish(aws_subtopic.c_str(), buffer5)) {
        break;
      } else {
        mst_nb_delay(4000);
        retrycount++;
        if (!client.connected()) {
          break;  // Exit loop if connection is lost
        }
      }
    }
  }
}

void collectstatuswtmltech() {
  // aws_subtopic = readFile(subTopicPath);
  StaticJsonDocument<256> data;
  timestamp_gw = millis() / 1000;

  for (int i = 0; i < MAX_SLAVES; i++) {
    uint8_t ltech_status_id = labtechConfig.slaveID[i];
    if (labtechConfig.slaveID[i] == 0) {
      continue;
    }

    JsonArray array6 = data.createNestedArray("MSW_DEV_HEALTH");
    JsonObject nested6 = array6.createNestedObject();
    nested6["Serial_no"] = WiFi.macAddress();
    nested6["WiFi_network"] = WiFi.SSID();
    nested6["Device_type"] = "WTM";
    nested6["Timestamp"] = getTime();
    nested6["Device_UpTime"] = String(timestamp_gw) + " sec";
    nested6["Device_ID"] = ltech_status_id;
    nested6["Wtm_error_count"] = error_counter.wtmltech_read_fail[i];

    serializeJson(data, buffer8, 256);

    int retrycount = 0;

    while ((client.connected()) && retrycount < 6) {
      if (client.publish(aws_subtopic.c_str(), buffer8)) {
        break;
      } else {
        mst_nb_delay(4000);
        retrycount++;
        if (!client.connected()) {
          break;  // Exit loop if connection is lost
        }
      }
    }
  }
}

void collectstatuswtmltechdn50() {
  // aws_subtopic = readFile(subTopicPath);
  StaticJsonDocument<256> data;
  timestamp_gw = millis() / 1000;

  for (int i = 0; i < MAX_SLAVES; i++) {
    uint8_t ltechdn50_status_id = labtechdn50Config.slaveID[i];
    if (labtechdn50Config.slaveID[i] == 0) {
      continue;
    }

    JsonArray array6 = data.createNestedArray("MSW_DEV_HEALTH");
    JsonObject nested6 = array6.createNestedObject();
    nested6["Serial_no"] = WiFi.macAddress();
    nested6["WiFi_network"] = WiFi.SSID();
    nested6["Device_type"] = "WTM";
    nested6["Timestamp"] = getTime();
    nested6["Device_UpTime"] = String(timestamp_gw) + " sec";
    nested6["Device_ID"] = ltechdn50_status_id;
    nested6["Wtm_error_count"] = error_counter.wtmltechdn50_read_fail[i];

    serializeJson(data, buffer8, 256);

    int retrycount = 0;

    while ((client.connected()) && retrycount < 6) {
      if (client.publish(aws_subtopic.c_str(), buffer8)) {
        break;
      } else {
        mst_nb_delay(4000);
        retrycount++;
        if (!client.connected()) {
          break;  // Exit loop if connection is lost
        }
      }
    }
  }
}


void collectstatuswtmefex() {
  // aws_subtopic = readFile(subTopicPath);
  StaticJsonDocument<256> data;
  timestamp_gw = millis() / 1000;

  for (int i = 0; i < MAX_SLAVES; i++) {
    uint8_t efex_status_id = efexConfig.slaveID[i];
    if (efexConfig.slaveID[i] == 0) {
      continue;  // Skip if no valid slave ID
    }

    JsonArray array6 = data.createNestedArray("MSW_DEV_HEALTH");
    JsonObject nested6 = array6.createNestedObject();
    nested6["Serial_no"] = WiFi.macAddress();
    nested6["WiFi_network"] = WiFi.SSID();
    nested6["Device_type"] = "WTM";
    nested6["Timestamp"] = getTime();
    nested6["Device_UpTime"] = String(timestamp_gw) + " sec";
    nested6["Device_ID"] = efex_status_id;
    nested6["Wtm_error_count"] = error_counter.wtmefex_read_fail[i];

    // Serialize JSON to buffer
    serializeJson(data, buffer8, 256);

    int retrycount = 0;

    // Publish to AWS IoT
    while ((client.connected()) && retrycount < 6) {
      if (client.publish(aws_subtopic.c_str(), buffer8)) {
        break;  // Successfully published
      } else {
        mst_nb_delay(4000);  // Retry delay
        retrycount++;
        if (!client.connected()) {
          break;  // Exit if disconnected
        }
      }
    }
  }
}

void sendstatustoaws() {
  // aws_subtopic = readFile(subTopicPath);
  StaticJsonDocument<512> data;
  timestamp_gw = millis() / 1000;

  JsonArray array7 = data.createNestedArray("MSW_GW_Health");
  JsonObject nested7 = array7.createNestedObject();
  nested7["Serial_no"] = WiFi.macAddress();
  nested7["Build_Version"] = FW_VERSION_FULL;
  nested7["Hardware_Version"] = getHWVersion();
  nested7["Timestamp"] = getTime();
  nested7["Device_type"] = "GW_WiFi";
  nested7["WiFi_Signal_Strength"] = String(WiFi.RSSI()) + "dBm";
  nested7["Device_UpTime"] = String(timestamp_gw) + " sec";
  nested7["AWS_connection_status"] = client.state();  // AWS connection state as an integer
  nested7["Free_Heap"] = ESP.getFreeHeap();
  nested7["WiFi_Disconnection_count"] = error_counter.wifi_connect_fail;
  nested7["AWS_Disconnection_count"] = error_counter.aws_connect_fail;

  serializeJson(data, buffer6, 350);

  int retrycount = 0;

  while ((client.connected()) && retrycount < 6) {
    if (client.publish(aws_subtopic.c_str(), buffer6)) {
      break;
    } else {
      mst_nb_delay(4000);
      retrycount++;
      if (!client.connected()) {
        break;  // Exit loop if connection is lost
      }
    }
  }
}

void loopclient() {
  if (client.connected()) {
    client.loop();
  }
}

void sendtoAWS(void* param) {

  for (;;) {

    loopclient();

    if (!msw_task_state.msw_rs48_read_state) {
      msw_task_state.aws_running_state = 1;
      sendtoAWSELM();

      loopclient();

      vTaskDelay(pdMS_TO_TICKS(50));

      sendtoAWSWTMamax();

      loopclient();

      vTaskDelay(pdMS_TO_TICKS(50));

      sendtoAWSWTMlabtech();

      loopclient();

      vTaskDelay(pdMS_TO_TICKS(50));

      sendtoAWSWTMlabtechdn50();

      loopclient();

      vTaskDelay(pdMS_TO_TICKS(50));

      sendtoAWSWTMEFEX();

      loopclient();

      vTaskDelay(pdMS_TO_TICKS(50));

      sendtoAWS_pulse();

      loopclient();

      vTaskDelay(pdMS_TO_TICKS(50));

      collectstatusSunstar();

      loopclient();

      vTaskDelay(pdMS_TO_TICKS(50));

      collectstatuswtmamax();

      loopclient();

      vTaskDelay(pdMS_TO_TICKS(50));

      collectstatuswtmltech();

      loopclient();

      vTaskDelay(pdMS_TO_TICKS(50));

      collectstatuswtmltechdn50();

      loopclient();

      vTaskDelay(pdMS_TO_TICKS(50));

      collectstatuswtmefex();

      loopclient();

      vTaskDelay(pdMS_TO_TICKS(50));

      collectstatuspulse();

      loopclient();

      vTaskDelay(pdMS_TO_TICKS(50));

      sendstatustoaws();

      loopclient();

      vTaskDelay(pdMS_TO_TICKS(50));

      if (client.connected()) {
        logMessage(INFO, "Data published to AWS");
        client.loop();  // Maintain MQTT connection
      } else {
        logMessage(ERROR, "AWS Connection down, could not publish");
      }

      vTaskDelay(pdMS_TO_TICKS(50));

      msw_task_state.aws_running_state = 0;
    }
    //  taskstatus(rs485_rwTaskHandle);
    vTaskDelay((delayAWS * 60 * 1000) / portTICK_RATE_MS);
  }
}

String gatewaystatus() {
  // thingName = readFile(thingNamePath);
  StaticJsonDocument<512> status;

  JsonArray array9 = status.createNestedArray("Gateway Status");
  JsonObject nested9 = array9.createNestedObject();

  if (WiFi.status() == WL_CONNECTED) {
    nested9["WiFi_Network: "] = WiFi.SSID();
  } else {
    nested9["WiFi_Network: "] = "Not Connected/Connection Down";
  }
  nested9["WiFi_Signal_Strength: "] = String(WiFi.RSSI()) + "dBm";
  nested9["WiFi_IP: "] = WiFi.localIP().toString();
  nested9["MAC_Address: "] = WiFi.macAddress();
  nested9["AWS_ThingName: "] = thingName;
  nested9["WiFi_Disconnection_count: "] = error_counter.wifi_connect_fail;
  nested9["AWS_Disconnection_count: "] = error_counter.aws_connect_fail;

  String jsonString;

  serializeJsonPretty(status, jsonString);

  return jsonString;
}

String meterdata() {
  StaticJsonDocument<512> data;
  ;
  timestamp_gw = millis() / 1000;


  JsonArray array10 = data.createNestedArray("Data_Count");
  JsonObject nested10 = array10.createNestedObject();

  nested10["WiFi_Network"] = WiFi.SSID();
  nested10["Signal_strength"] = String(WiFi.RSSI()) + "dBm";
  nested10["WiFi_IP"] = WiFi.localIP().toString();
  nested10["Timestamp"] = String(timestamp_gw) + " sec";

  JsonArray elmArray = nested10.createNestedArray("ELM_error_count");
  JsonArray wtmArray = nested10.createNestedArray("WTM_AMAX_error_count");
  JsonArray wtmltechArray = nested10.createNestedArray("WTM_LTECH_error_count");
  JsonArray wtmltechdn50Array = nested10.createNestedArray("WTM_LTECHDN50_error_count");
  JsonArray wtmefexArray = nested10.createNestedArray("WTM_EFEX_error_count");

  for (int i = 0; i < MAX_SLAVES; i++) {
    uint8_t elm_status_id = sunstarConfig.slaveID[i];
    if (sunstarConfig.slaveID[i] != 0) {
      JsonObject elmObject = elmArray.createNestedObject();
      elmObject["ELM_Device_ID"] = elm_status_id;
      elmObject["ELM_Fail_count"] = error_counter.elm_read_fail[i];
    }
  }

  for (int i = 0; i < MAX_SLAVES; i++) {
    uint8_t wtm_status_id = accumaxConfig.slaveID[i];
    if (accumaxConfig.slaveID[i] != 0) {
      JsonObject wtmObject = wtmArray.createNestedObject();
      wtmObject["WTM_AMAX_Device_ID"] = wtm_status_id;
      wtmObject["WTM_AMAX_Fail_count"] = error_counter.wtmamax_read_fail[i];
    }
  }
  for (int i = 0; i < MAX_SLAVES; i++) {
    uint8_t wtm_ltech_status_id = labtechConfig.slaveID[i];
    if (labtechConfig.slaveID[i] != 0) {
      JsonObject wtmltechObject = wtmltechArray.createNestedObject();
      wtmltechObject["WTM_LTECH_Device_ID"] = wtm_ltech_status_id;
      wtmltechObject["WTM_LTECH_Fail_count"] = error_counter.wtmltech_read_fail[i];
    }
  }

  for (int i = 0; i < MAX_SLAVES; i++) {
    uint8_t wtm_ltechdn50_status_id = labtechdn50Config.slaveID[i];
    if (labtechdn50Config.slaveID[i] != 0) {
      JsonObject wtmltechObject = wtmltechdn50Array.createNestedObject();
      wtmltechObject["WTM_LTECHDN50_Device_ID"] = wtm_ltechdn50_status_id;
      wtmltechObject["WTM_LTECHDN50_Fail_count"] = error_counter.wtmltechdn50_read_fail[i];
    }
  }

  for (int i = 0; i < MAX_SLAVES; i++) {
    uint8_t wtm_efex_status_id = efexConfig.slaveID[i];
    if (efexConfig.slaveID[i] != 0) {
      JsonObject wtmefexObject = wtmefexArray.createNestedObject();
      wtmefexObject["WTM_EFEX_Device_ID"] = wtm_efex_status_id;
      wtmefexObject["WTM_EFEX_Fail_count"] = error_counter.wtmefex_read_fail[i];
    }
  }

  String jsonString2;

  serializeJsonPretty(data, jsonString2);

  return jsonString2;
}

// Callback function when MQTT message is received
void mqttCallback(char* topic, byte* payload, unsigned int length) {

  String message;
  for (int i = 0; i < length; i++) {
    message += (char)payload[i];
  }

  logMessage(INFO, "Message Received from AWS");

  messageHandler(message);
}

bool diagnostic() {
  unsigned long test_time = 0;
  unsigned long test_interval = 30000;

  logMessage(INFO, "Diagnosing Current firmware, please wait...");

  if (millis() - test_time > test_interval) {
    if (WiFi.status() != WL_CONNECTED) {
      return false;
    }

    if (!client.connected()) {
      return false;
    }
    test_time = millis();
  }
  return true;
}

void checkOTARollback() {
  const esp_partition_t* running = esp_ota_get_running_partition();
  esp_ota_img_states_t ota_state;

  if (esp_ota_get_state_partition(running, &ota_state) == ESP_OK) {
    // if(ota_state == ESP_OTA_IMG_PENDING_VERIFY)
    // {
    bool diagnostic_is_ok = diagnostic();

    if (diagnostic_is_ok) {
      logMessage(INFO, "Diagnostics Completed, Continuing execution...");
      esp_ota_mark_app_valid_cancel_rollback();
    } else {
      logMessage(ERROR, "Diagnostics Failed, Rolling back to previous version...");
      esp_ota_mark_app_invalid_rollback_and_reboot();
    }
    // }
  }
}

bool getCertificateFromLambda(String payload) {
  //  lambdaendpoint = readFile(lambdaPath);

  HTTPClient http;
  http.begin(lambdaendpoint.c_str());
  http.addHeader("Content-Type", "application/json");

  // Sending the payload
  int httpResponseCode = http.POST(payload);
  if (httpResponseCode > 0) {
    String response = http.getString();

    StaticJsonDocument<512> doc;
    DeserializationError error = deserializeJson(doc, response);
    if (error) {
      return false;
    }

    certificate = doc["certificate"];
    private_key = doc["private_key"];

    // Check if the values are valid
    if (!certificate || !private_key) {
      return false;
    }

    return true;
  } else {
    Serial.printf("Error on HTTP request: %s\n", http.errorToString(httpResponseCode).c_str());  // Log error
  }

  http.end();
  return false;
}