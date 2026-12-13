/*
 * LoRa APRS for LILYGO T-Deck Plus (ESP32-S3 + SX1262 + MIA-M10Q GPS)
 * Arduino IDE sketch. TNC2 APRS text is sent in the RadioLib APRS-over-LoRa
 * envelope. This is not AX.25/AFSK APRS compatibility.
 */
#include <SPI.h>
#include <SD.h>
#include <Wire.h>
#include <Preferences.h>
#include "tft_setup.h"
#include <TFT_eSPI.h>
#include <RadioLib.h>
#include <TinyGPSPlus.h>
#include <WiFi.h>
#include <WebServer.h>
#if __has_include(<BLEDevice.h>)
#define TDECK_LEGACY_BLE_API 1
#include <BLEDevice.h>
#include <BLEServer.h>
#include <BLEUtils.h>
#include <BLE2902.h>
#include <BLESecurity.h>
#else
#define TDECK_LEGACY_BLE_API 0
#include <BLE.h>
#endif
#include <ESP_I2S.h>
#include <math.h>
#include <stdlib.h>
#include <stdarg.h>
#include <string.h>
#include "web_page.h"

// T-Deck Plus pins, from the current LILYGO board documentation.
#define PIN_POWER 10
#define PIN_LORA_CS 9
#define PIN_LORA_DIO1 45
#define PIN_LORA_RST 17
#define PIN_LORA_BUSY 13
#define PIN_SPI_SCK 40
#define PIN_SPI_MISO 38
#define PIN_SPI_MOSI 41
#define PIN_TFT_CS 12
#define PIN_SD_CS 39
#define PIN_BATTERY_ADC 4
#define PIN_TFT_DC 11
#define PIN_TFT_BL 42
#define PIN_I2C_SDA 18
#define PIN_I2C_SCL 8
#define PIN_KB_INT 46
#define PIN_TRACK_UP 3
#define PIN_TRACK_RIGHT 2
#define PIN_TRACK_DOWN 15
#define PIN_TRACK_LEFT 1
#define PIN_TRACK_CLICK 0
#define PIN_I2S_BCK 7
#define PIN_I2S_WS 5
#define PIN_I2S_DOUT 6
#define KEYBOARD_ADDR 0x55
static const uint8_t KEYBOARD_RAW_MODE_CMD = 0x03;
static const uint8_t KEYBOARD_KEY_MODE_CMD = 0x04;

// Set these for your local band plan and matching LoRa APRS peers.
// Frequency, bandwidth, spreading factor, coding rate, sync word, TX power.
static const float LORA_MHZ = 433.775;
static const float LORA_BW_KHZ = 125.0;
static const uint8_t LORA_SF = 12;
static const uint8_t LORA_CR = 5;  // RadioLib convention: 5 means 4/5
static const uint8_t LORA_SYNC_WORD = RADIOLIB_SX126X_SYNC_WORD_PRIVATE;
static const int8_t LORA_TX_DBM = 10;

static const char DEFAULT_CALLSIGN[] = "N0CALL-7"; // Editable in the settings page
static const char APRS_TO_CALL[] = "APZ8HC";
static const char APRS_PATH[] = "WIDE1-1";
static const uint32_t BEACON_INTERVAL_MS = 180000;
static const uint32_t DISPLAY_IDLE_TIMEOUT_MS = 60000;
static const uint32_t DRIVEMODE_TIMEOUT_HOLD_MS = 1000;
static const uint32_t GPS_STALE_MS = 120000;
static const size_t GPS_RX_BUFFER_BYTES = 4096;
static const uint32_t PAGE_CHANGE_DEBOUNCE_MS = 650;
static const uint8_t FIRST_SYMBOL_PRESET = 12;
static const uint8_t WIFI_MODE_SETTING = 19;
static const uint8_t APRSIS_SETTING = 24;
static const uint8_t KEY_LOCK_SETTING = 28;
static const uint8_t LANGUAGE_SETTING = 33;
static const uint8_t MAIN_SETTING_ITEMS[] = {LANGUAGE_SETTING, 0, 1, 2, 3, 23, 32, 29, 30, 31, 4, 22, 19, 20, 21, APRSIS_SETTING, KEY_LOCK_SETTING};
static const uint8_t MAIN_SETTING_COUNT = sizeof(MAIN_SETTING_ITEMS) / sizeof(MAIN_SETTING_ITEMS[0]);
static const uint8_t DETAIL_SETTING_COUNT = 22; // SmartBeacon, symbols, position options, APRS-IS

SX1262 radio = new Module(PIN_LORA_CS, PIN_LORA_DIO1, PIN_LORA_RST, PIN_LORA_BUSY);
TFT_eSPI *display = new TFT_eSPI();
TinyGPSPlus gps;
HardwareSerial gpsSerial(1);
// Temporary GPS diagnostics: retain complete NMEA lines for the serial monitor.
char gpsDebugLine[128];
size_t gpsDebugIndex = 0;
bool gpsRawOutputEnabled = false;
Preferences prefs;
WebServer webServer(80);
WiFiClient aprsIsClient;
bool webRoutesConfigured = false;
bool webServerStarted = false;
enum WifiProfileMode : uint8_t { WLAN_OFF = 0, WLAN_AP = 1, WLAN_CLIENT = 2, WIRELESS_BLUETOOTH = 3 };
uint8_t wifiMode = WLAN_OFF;
static const char BLE_DEVICE_NAME[] = "TDeck APRS TNC";
// APRSdroid 9M2PJU Mod's BLE-KISS profile used by CA2RXU LoRa APRS Tracker.
static const char BLE_KISS_SERVICE_UUID[] = "00000001-BA2A-46C9-AE49-01B0961F68BB";
static const char BLE_KISS_RX_UUID[] = "00000002-BA2A-46C9-AE49-01B0961F68BB";
static const char BLE_KISS_TX_UUID[] = "00000003-BA2A-46C9-AE49-01B0961F68BB";
#if TDECK_LEGACY_BLE_API
BLEServer *bleServer = nullptr;
BLECharacteristic *bleTxCharacteristic = nullptr;
#else
BLEServer bleServer;
BLECharacteristic bleTxCharacteristic;
#endif
bool bleStarted = false;
volatile bool bleConnected = false;
uint32_t blePairingPin = 0;
uint8_t bleRxQueue[512];
volatile uint16_t bleRxHead = 0, bleRxTail = 0;
portMUX_TYPE bleRxMux = portMUX_INITIALIZER_UNLOCKED;
bool manualPositionEnabled = false;
bool languageEnglish = false;
double manualLatitude = 0.0, manualLongitude = 0.0;
bool manualLatitudeSet = false, manualLongitudeSet = false;
bool gpsUartStarted = false;
bool gpsFreshFixAfterResume = false;
char wifiSsid[33] = "TDeck-AP";
char wifiPassword[64] = "";
int lastWifiStatus = -1;
bool aprsIsEnabled = false;
bool aprsIsBeaconEnabled = false;
bool aprsIsRxGateEnabled = true;
bool aprsIsUiConnected = false;
char aprsIsServer[64] = "rotate.aprs2.net";
char aprsIsPasscode[8] = "";
uint8_t aprsIsRadiusKm = 50;
char aprsIsRxLine[513];
size_t aprsIsRxLength = 0;
bool aprsIsDiscardLine = false;
uint32_t aprsIsReconnectAt = 0;
uint32_t aprsIsLastStatusAt = 0;
double aprsIsFilterLat = 999.0, aprsIsFilterLon = 999.0;
char myCallsign[10];
char stationComment[48];
char stationStatus[48];
char stationSymbol = '>';
volatile bool packetReady = false;
uint32_t lastBeacon = 0;
uint32_t positionBeaconCount = 0;
uint32_t rxCount = 0;
char inputLine[180];
size_t inputLen = 0;

static const uint8_t MAX_STATIONS = 50;
static const uint8_t MAX_MESSAGES = 200;
struct Station {
  char call[16];
  double lat, lon;
  bool hasPos;
  uint32_t heardAt;
  uint32_t timestamp;
  char beaconText[100];
  char statusText[100];
} stations[MAX_STATIONS];
uint8_t stationCount = 0;
struct __attribute__((packed)) StoredStation {
  uint32_t marker;
  char call[16];
  double lat, lon;
  uint8_t hasPos;
  uint32_t timestamp;
};
struct __attribute__((packed)) StoredStationV1 {
  uint32_t marker;
  char call[16];
  double lat, lon;
  uint8_t hasPos;
};
static const uint32_t STATION_MARKER = 0x41505254; // New record format with UTC timestamp.
static const uint32_t STATION_MARKER_V1 = 0x41505253;
static const char STATION_LOG_PATH[] = "/aprs_stations.bin";
bool smartBeaconEnabled = true;
uint16_t smartSlowRateMin = 10;
uint16_t smartFastRateSec = 60;
uint16_t smartLowSpeedKmh = 5;
uint16_t smartHighSpeedKmh = 60;
uint16_t smartTurnAngleDeg = 25;
uint16_t smartTurnSlope = 255;
uint16_t smartTurnTimeSec = 30;
bool beaconSpeedEnabled = false;
bool beaconAltitudeEnabled = false;
uint8_t positionPrecision = 0; // 0 exact, 1..4 APRS ambiguity levels
float lastBeaconCourseDeg = 0.0f;
bool lastBeaconCourseValid = false;

struct AprsMessage { char from[16]; char text[100]; uint32_t timestamp; bool outgoing; bool acked; } messages[MAX_MESSAGES];
uint8_t messageCount = 0;
bool sdReady = false;
static const char MESSAGE_LOG_PATH[] = "/aprs_rx.bin";
struct __attribute__((packed)) StoredRxMessage {
  uint32_t marker;
  char from[16];
  char text[100];
  uint32_t timestamp;
};
struct __attribute__((packed)) StoredRxMessageV1 {
  uint32_t marker;
  char from[16];
  char text[100];
};
static const uint32_t RX_MESSAGE_MARKER = 0x41505259; // New record format with UTC timestamp.
static const uint32_t RX_MESSAGE_MARKER_V1 = 0x41505258;
bool messageBeepActive = false;
bool audioReady = false;
I2SClass audioI2S(I2S_NUM_0);
bool messageToneEnabled = true;
bool batteryStatusEnabled = false;
uint8_t statusBeaconInterval = 10;
uint8_t keyLockTimeoutSeconds = 0;
bool keyboardLocked = false;
uint8_t keyLockSequenceStage = 0;
uint32_t keyLockSequenceDeadline = 0;
uint32_t keyLockPromptUntil = 0;
uint32_t lastPhysicalInputAt = 0;
bool batteryReadingValid = false;
float batteryVoltage = 0.0f;
uint8_t batteryPercent = 0;
uint32_t lastBatteryRead = 0;
uint32_t activeCpuFrequencyMhz = 160;
uint32_t messageBeepStartedAt = 0;
uint32_t messageBeepSample = 0;
uint8_t currentPage = 0;
static const uint8_t DISPLAY_PAGE_COUNT = 7;
bool driveModeTimeoutDisabled = false;
bool driveTimeoutKeyCheckActive = false;
bool driveTimeoutLongPressFired = false;
uint32_t driveTimeoutKeyPressedAt = 0;
uint32_t driveTimeoutRawModeStartedAt = 0;
static const uint8_t SERIAL_LOG_CAPACITY = 50;
static const uint8_t SERIAL_LOG_LINE_CHARS = 240;
static const uint8_t SERIAL_LOG_VISIBLE_LINES = 4;
char serialLogLines[SERIAL_LOG_CAPACITY][SERIAL_LOG_LINE_CHARS];
char serialLogPartial[SERIAL_LOG_LINE_CHARS];
uint8_t serialLogHead = 0;
uint8_t serialLogCount = 0;
uint8_t logScrollOffset = 0;
size_t serialLogPartialLength = 0;
portMUX_TYPE serialLogMux = portMUX_INITIALIZER_UNLOCKED;
uint8_t stationSelection = 0, messageSelection = 0, settingsSelection = 0;
uint8_t settingsMenuSelection = 0, detailsSelection = 0;
bool stationDetailsOpen = false;
bool uiDirty = true;
bool displayAwake = true;
bool displayInitialized = false;
uint32_t lastDisplayActivity = 0;
bool editMode = false;
char editBuffer[100];
uint8_t editLimit = 0;
uint8_t composeStage = 0; // 0 idle, 1 destination, 2 message text
char composeTo[10];
char composeText[120];
uint16_t nextMessageId = 1;
volatile int16_t trackX = 0, trackY = 0;
volatile uint32_t trackClickFlag = 0;
int16_t handledTrackX = 0, handledTrackY = 0;
uint32_t handledClick = 0;
uint32_t lastTrackEvent = 0;
uint32_t lastFooterUpdate = 0;
uint32_t lastDriveModeRefresh = 0;
uint32_t lastPageChange = 0;
uint32_t lastKeyboardActivity = 0;
bool keyboardBacklightOn = false;
char uiNotice[32] = "";
uint32_t uiNoticeUntil = 0;

enum { C_BG = 0x0861, C_PANEL = 0x18E3, C_WHITE = 0xFFFF, C_MUTED = 0x9CF3,
       C_CYAN = 0x07FF, C_GREEN = 0x07E0, C_YELLOW = 0xFFE0, C_RED = 0xF800 };

const char *uiText(const char *german, const char *english) {
  return languageEnglish ? english : german;
}

void onDio1() { packetReady = true; }
void maybeAckMessage(const char *packet, const char *info);
void drawUi();
void commitEdit();
void showUiNotice(const char *message);
void startMessageBeep();
void serviceMessageBeep();
void wakeDisplay();
void updateBatteryReading();
void drawBatteryIndicator();
void applyBatteryCpuFrequency();
void applyPositionSource();
void startGpsUart();
void serviceGpsInput();
void setKeyboardMode(uint8_t modeCommand);
void finishDriveTimeoutKeyCheck();
void beginDriveTimeoutKeyCheck();
void pollDriveTimeoutKeyCheck();
void serviceAprsIs();
void stopAprsIs();
bool sendOwnPacketToAprsIs(const char *packet);
void forwardLoRaPacketToAprsIs(const char *source, const char *gt, const char *colon);
void serviceKeyLock();
void showKeyLockPrompt();
void handleLockedKey(char key);

void captureSerialLog(const char *data, size_t length) {
  bool addedLine = false;
  portENTER_CRITICAL(&serialLogMux);
  for (size_t i = 0; i < length; ++i) {
    char c = data[i];
    if (c == '\r') continue;
    if (c == '\n') {
      if (serialLogPartialLength) {
        serialLogPartial[serialLogPartialLength] = 0;
        memcpy(serialLogLines[serialLogHead], serialLogPartial, serialLogPartialLength + 1);
        serialLogHead = (serialLogHead + 1) % SERIAL_LOG_CAPACITY;
        if (serialLogCount < SERIAL_LOG_CAPACITY) ++serialLogCount;
        serialLogPartialLength = 0;
        addedLine = true;
      }
    } else if (serialLogPartialLength < SERIAL_LOG_LINE_CHARS - 1) {
      serialLogPartial[serialLogPartialLength++] = c;
    }
  }
  portEXIT_CRITICAL(&serialLogMux);
  if (addedLine && currentPage == 5) uiDirty = true;
}

bool copySerialLogLine(uint8_t chronologicalIndex, char *destination, size_t capacity) {
  if (!destination || !capacity) return false;
  bool found = false;
  portENTER_CRITICAL(&serialLogMux);
  if (chronologicalIndex < serialLogCount) {
    uint8_t oldest = (serialLogHead + SERIAL_LOG_CAPACITY - serialLogCount) % SERIAL_LOG_CAPACITY;
    uint8_t index = (oldest + chronologicalIndex) % SERIAL_LOG_CAPACITY;
    strncpy(destination, serialLogLines[index], capacity - 1);
    destination[capacity - 1] = 0;
    found = true;
  }
  portEXIT_CRITICAL(&serialLogMux);
  return found;
}

uint8_t currentSerialLogCount() {
  portENTER_CRITICAL(&serialLogMux);
  uint8_t count = serialLogCount;
  portEXIT_CRITICAL(&serialLogMux);
  return count;
}

void logSerialPrint(const char *text) {
  if (!text) return;
  Serial.print(text);
  captureSerialLog(text, strlen(text));
}

void logSerialPrintln(const char *text = nullptr) {
  if (text) Serial.println(text);
  else Serial.println();
  if (text) captureSerialLog(text, strlen(text));
  captureSerialLog("\r\n", 2);
}

void logSerialPrintf(const char *format, ...) {
  char output[512];
  va_list arguments;
  va_start(arguments, format);
  int length = vsnprintf(output, sizeof(output), format, arguments);
  va_end(arguments);
  if (length <= 0) return;
  size_t written = min((size_t)length, sizeof(output) - 1);
  Serial.write((const uint8_t *)output, written);
  captureSerialLog(output, written);
}

size_t logSerialWrite(const uint8_t *data, size_t length) {
  size_t written = Serial.write(data, length);
  captureSerialLog((const char *)data, written);
  return written;
}

size_t logSerialWrite(uint8_t value) {
  size_t written = Serial.write(value);
  char c = (char)value;
  captureSerialLog(&c, written);
  return written;
}

bool parseDecimalDegrees(const char *text, double minimum, double maximum, double &value) {
  if (!text || !*text) return false;
  const char *p = text;
  if (*p == '-' || *p == '+') ++p;
  bool digitSeen = false, decimalSeen = false;
  for (; *p; ++p) {
    if (isdigit((unsigned char)*p)) digitSeen = true;
    else if (*p == '.' && !decimalSeen) decimalSeen = true;
    else return false;
  }
  if (!digitSeen) return false;
  char *end = nullptr;
  double parsed = strtod(text, &end);
  if (end == text || *end || !isfinite(parsed) || parsed < minimum || parsed > maximum) return false;
  value = parsed;
  return true;
}

bool manualPositionValid() {
  return manualLatitudeSet && manualLongitudeSet &&
         isfinite(manualLatitude) && isfinite(manualLongitude) &&
         manualLatitude >= -90.0 && manualLatitude <= 90.0 &&
         manualLongitude >= -180.0 && manualLongitude <= 180.0;
}

bool currentPositionValid() {
  return manualPositionEnabled ? manualPositionValid() :
      (gpsFreshFixAfterResume && gps.location.isValid() && gps.location.age() < GPS_STALE_MS);
}

double currentLatitude() { return manualPositionEnabled ? manualLatitude : gps.location.lat(); }
double currentLongitude() { return manualPositionEnabled ? manualLongitude : gps.location.lng(); }

void applyPositionSource() {
  // Keep the GPS UART running across position-source changes. In manual mode
  // the input service drains bytes without feeding them into TinyGPS++.
  startGpsUart();
  if (manualPositionEnabled) {
    gpsDebugIndex = 0;
    logSerialPrintln(uiText("Positionsquelle: Manuell | GPS-Daten werden ignoriert",
                            "Position source: Manual | GPS data is ignored"));
  } else {
    gpsDebugIndex = 0;
    gpsFreshFixAfterResume = false;
    logSerialPrintln(uiText("Positionsquelle: GPS", "Position source: GPS"));
  }
}

void startGpsUart() {
  if (!gpsUartStarted) {
    // Allocate before begin(); the larger RX buffer bridges display/storage
    // initialization and prevents setup-time UART overruns.
    gpsSerial.setRxBufferSize(GPS_RX_BUFFER_BYTES);
    gpsSerial.begin(38400, SERIAL_8N1, 44, 43);
    gpsUartStarted = true;
    logSerialPrintln(uiText("GPS UART gestartet: RX=44 TX=43 @ 38400 Baud",
                            "GPS UART started: RX=44 TX=43 @ 38400 baud"));
  }
}

void serviceGpsInput() {
  if (!gpsUartStarted) return;
  while (gpsSerial.available()) {
    int value = gpsSerial.read();
    if (manualPositionEnabled) continue; // Drain UART, but ignore GPS in manual mode.
    uint8_t c = (uint8_t)value;
    gps.encode(c);
    if (gpsRawOutputEnabled) {
      if (c == '\n') {
        gpsDebugLine[gpsDebugIndex] = '\0';
        if (strstr(gpsDebugLine, "GGA") || strstr(gpsDebugLine, "RMC"))
          logSerialPrintf(uiText("GPS Rohdaten: %s\n", "GPS raw data: %s\n"), gpsDebugLine);
        gpsDebugIndex = 0;
      } else if (gpsDebugIndex < sizeof(gpsDebugLine) - 1) {
        gpsDebugLine[gpsDebugIndex++] = (char)c;
      }
    }
    if (gps.location.isUpdated() && gps.location.isValid()) gpsFreshFixAfterResume = true;
  }
}

void IRAM_ATTR onTrackUp() { ++trackY; }
void IRAM_ATTR onTrackRight() { ++trackX; }
void IRAM_ATTR onTrackDown() { --trackY; }
void IRAM_ATTR onTrackLeft() { --trackX; }
void IRAM_ATTR onTrackClick() { ++trackClickFlag; }

double parseCoord(const char *s, bool latitude) {
  // APRS uncompressed DDMM.mmN / DDDMM.mmE. Ambiguous trailing minute
  // digits are interpreted at the center of their reported area.
  int degDigits = latitude ? 2 : 3;
  int deg = 0;
  for (int i = 0; i < degDigits; ++i) deg = deg * 10 + (s[i] - '0');
  int minuteDigits[4];
  const int positions[] = {degDigits, degDigits + 1, degDigits + 3, degDigits + 4};
  bool ambiguityStarted = false;
  for (int i = 0; i < 4; ++i) {
    char digit = s[positions[i]];
    if (digit == ' ') ambiguityStarted = true;
    minuteDigits[i] = digit == ' ' ? 0 : digit - '0';
  }
  // Replace the first ambiguous digit with 5 (the cell midpoint) and all
  // following digits with 0, preserving any known leading digits.
  ambiguityStarted = false;
  for (int i = 0; i < 4; ++i) {
    if (s[positions[i]] == ' ') ambiguityStarted = true;
    if (ambiguityStarted) minuteDigits[i] = (s[positions[i]] == ' ' &&
                                              (i == 0 || s[positions[i - 1]] != ' ')) ? 5 : 0;
  }
  double minutes = minuteDigits[0] * 10 + minuteDigits[1] +
                   minuteDigits[2] / 10.0 + minuteDigits[3] / 100.0;
  double result = deg + minutes / 60.0;
  char hemi = s[degDigits + 5];
  if (hemi == 'S' || hemi == 'W') result = -result;
  return result;
}

uint32_t currentGpsTimestamp() {
  if (manualPositionEnabled || !gpsFreshFixAfterResume) return 0;
  if (!gps.date.isValid() || !gps.time.isValid() ||
      gps.date.age() > GPS_STALE_MS || gps.time.age() > GPS_STALE_MS) return 0;
  int year = gps.date.year();
  unsigned month = gps.date.month(), day = gps.date.day();
  if (year < 1970 || year > 2106 || month < 1 || month > 12 || day < 1 || day > 31) return 0;
  year -= month <= 2;
  const int era = (year >= 0 ? year : year - 399) / 400;
  const unsigned yearOfEra = (unsigned)(year - era * 400);
  const unsigned adjustedMonth = month > 2 ? month - 3 : month + 9;
  const unsigned dayOfYear = (153 * adjustedMonth + 2) / 5 + day - 1;
  const unsigned dayOfEra = yearOfEra * 365 + yearOfEra / 4 - yearOfEra / 100 + dayOfYear;
  const int64_t daysSinceEpoch = (int64_t)era * 146097 + dayOfEra - 719468;
  uint64_t seconds = (uint64_t)daysSinceEpoch * 86400ULL +
                     gps.time.hour() * 3600UL + gps.time.minute() * 60UL + gps.time.second();
  return seconds <= UINT32_MAX ? (uint32_t)seconds : 0;
}

void utcDateTimeFields(uint32_t timestamp, int &year, unsigned &month, unsigned &day,
                       unsigned &hour, unsigned &minute, unsigned &second) {
  uint32_t days = timestamp / 86400UL;
  uint32_t daySeconds = timestamp % 86400UL;
  hour = daySeconds / 3600UL;
  minute = (daySeconds / 60UL) % 60UL;
  second = daySeconds % 60UL;
  int64_t z = (int64_t)days + 719468;
  int64_t era = (z >= 0 ? z : z - 146096) / 146097;
  unsigned dayOfEra = (unsigned)(z - era * 146097);
  unsigned yearOfEra = (dayOfEra - dayOfEra / 1460 + dayOfEra / 36524 - dayOfEra / 146096) / 365;
  year = (int)yearOfEra + (int)(era * 400);
  unsigned dayOfYear = dayOfEra - (365 * yearOfEra + yearOfEra / 4 - yearOfEra / 100);
  unsigned monthPrime = (5 * dayOfYear + 2) / 153;
  day = dayOfYear - (153 * monthPrime + 2) / 5 + 1;
  month = monthPrime < 10 ? monthPrime + 3 : monthPrime - 9;
  year += month <= 2;
}

void formatCompactUtcTimestamp(uint32_t timestamp, char *out, size_t capacity) {
  if (!capacity) return;
  if (!timestamp) { snprintf(out, capacity, "--.-- --:--Z"); return; }
  int year; unsigned month, day, hour, minute, second;
  utcDateTimeFields(timestamp, year, month, day, hour, minute, second);
  snprintf(out, capacity, "%02u.%02u %02u:%02uZ", day, month, hour, minute);
}

bool extractPosition(const char *info, double &lat, double &lon) {
  // Supports APRS uncompressed positions with or without a timestamp.
  const char *p = info + 1;
  if (info[0] == '/' || info[0] == '@') p += 7;
  else if (info[0] != '!' && info[0] != '=') return false;
  if (strlen(p) < 18) return false;
  for (int i = 0; i < 4; ++i) if (p[i] < '0' || p[i] > '9') return false;
  if (p[4] != '.' || (p[5] != ' ' && (p[5] < '0' || p[5] > '9')) ||
      (p[6] != ' ' && (p[6] < '0' || p[6] > '9')) ||
      (p[7] != 'N' && p[7] != 'S')) return false;
  for (int i = 9; i <= 13; ++i)
    if (p[i] != ' ' && (p[i] < '0' || p[i] > '9')) return false;
  if (p[14] != '.' || (p[15] != ' ' && (p[15] < '0' || p[15] > '9')) ||
      (p[16] != ' ' && (p[16] < '0' || p[16] > '9'))) return false;
  // APRS ambiguity is contiguous from least-significant to more-significant
  // minute digits. Reject malformed fields with a digit after a blank.
  const int latDigits[] = {6, 5, 3, 2};
  bool blankSeen = false;
  for (int i = 0; i < 4; ++i) {
    char c = p[latDigits[i]];
    if (c == ' ') blankSeen = true;
    else if (blankSeen) return false;
  }
  const int lonDigits[] = {16, 15, 13, 12};
  blankSeen = false;
  for (int i = 0; i < 4; ++i) {
    char c = p[lonDigits[i]];
    if (c == ' ') blankSeen = true;
    else if (blankSeen) return false;
  }
  if (p[17] != 'E' && p[17] != 'W') return false;
  char a[9], b[10];
  memcpy(a, p, 8); a[8] = 0;
  memcpy(b, p + 9, 9); b[9] = 0;
  lat = parseCoord(a, true); lon = parseCoord(b, false);
  return fabs(lat) <= 90 && fabs(lon) <= 180;
}

void copyTrimmedAprsText(const char *text, char *out, size_t capacity) {
  if (!capacity) return;
  while (*text == ' ') ++text;
  size_t length = strlen(text);
  while (length && (text[length - 1] == ' ' || text[length - 1] == '\r' || text[length - 1] == '\n')) --length;
  if (length >= capacity) length = capacity - 1;
  memcpy(out, text, length);
  out[length] = 0;
}

void extractBeaconText(const char *info, char *out, size_t capacity) {
  if (!capacity) return;
  out[0] = 0;
  double lat, lon;
  if (!extractPosition(info, lat, lon)) return;
  const char *position = info + 1;
  if (info[0] == '/' || info[0] == '@') position += 7;
  const char *text = position + 19; // Coordinates and symbol table/symbol code.
  bool skippedExtension;
  do {
    skippedExtension = false;
    if (strlen(text) >= 7 && isDigit(text[0]) && isDigit(text[1]) && isDigit(text[2]) &&
        text[3] == '/' && isDigit(text[4]) && isDigit(text[5]) && isDigit(text[6])) {
      text += 7; skippedExtension = true;
    } else if (strlen(text) >= 9 && text[0] == '/' && text[1] == 'A' && text[2] == '=' &&
               isDigit(text[3]) && isDigit(text[4]) && isDigit(text[5]) &&
               isDigit(text[6]) && isDigit(text[7]) && isDigit(text[8])) {
      text += 9; skippedExtension = true;
    }
  } while (skippedExtension);
  copyTrimmedAprsText(text, out, capacity);
}

void extractStatusText(const char *info, char *out, size_t capacity) {
  if (!capacity) return;
  out[0] = 0;
  if (info[0] != '>') return;
  const char *text = info + 1;
  size_t length = strlen(text);
  bool sixDigits = length >= 7;
  for (uint8_t i = 0; i < 6; ++i) if (!isDigit(text[i])) sixDigits = false;
  bool sevenDigits = length >= 8;
  for (uint8_t i = 0; i < 7; ++i) if (!isDigit(text[i])) sevenDigits = false;
  if (sevenDigits && text[7] == 'z') text += 8;        // DDDHHMMz
  else if (sixDigits && text[6] == '/') text += 7;      // DDHHMM/
  copyTrimmedAprsText(text, out, capacity);
}

int findStation(const char *call) {
  for (int i = 0; i < stationCount; ++i) if (!strcmp(stations[i].call, call)) return i;
  if (stationCount >= MAX_STATIONS) {
    memmove(stations, stations + 1, sizeof(stations[0]) * (MAX_STATIONS - 1));
    --stationCount;
  }
  int n = stationCount++;
  memset(&stations[n], 0, sizeof(stations[n]));
  strncpy(stations[n].call, call, sizeof(stations[n].call) - 1);
  stations[n].call[sizeof(stations[n].call) - 1] = 0;
  stations[n].hasPos = false;
  stations[n].heardAt = millis();
  stations[n].timestamp = 0;
  return n;
}

bool stationIsNewer(int a, int b) {
  const Station &left = stations[a];
  const Station &right = stations[b];
  if (left.heardAt && right.heardAt) {
    uint32_t elapsed = left.heardAt - right.heardAt;
    if (elapsed && elapsed != 0x80000000UL) return (int32_t)elapsed > 0;
  } else if (left.heardAt != right.heardAt) {
    return left.heardAt != 0; // Stations heard this session precede restored entries.
  }
  if (left.timestamp && right.timestamp && left.timestamp != right.timestamp)
    return left.timestamp > right.timestamp;
  if (left.timestamp != right.timestamp) return left.timestamp != 0;
  // Persisted records retain oldest-to-newest order when no valid GPS time exists.
  return a > b;
}

void getStationOrderNewestFirst(int *order) {
  for (int i = 0; i < stationCount; ++i) {
    int j = i;
    while (j > 0 && stationIsNewer(i, order[j - 1])) {
      order[j] = order[j - 1];
      --j;
    }
    order[j] = i;
  }
}

void cleanSource(const char *packet, char *out, size_t cap) {
  out[0] = 0;
  const char *gt = strchr(packet, '>');
  if (!gt) return;
  const char *end = gt, *start = gt;
  while (start > packet && (isalnum((unsigned char)start[-1]) || start[-1] == '-')) --start;
  if (end - start >= 3 && (size_t)(end - start) < cap) {
    memcpy(out, start, end - start); out[end - start] = 0;
  }
}

void storeMessage(const char *from, const char *text, bool outgoing, uint32_t timestamp = 0) {
  if (messageCount >= MAX_MESSAGES) {
    memmove(messages, messages + 1, sizeof(messages[0]) * (MAX_MESSAGES - 1));
    --messageCount;
  }
  AprsMessage &m = messages[messageCount++];
  strncpy(m.from, from, sizeof(m.from) - 1); m.from[sizeof(m.from) - 1] = 0;
  strncpy(m.text, text, sizeof(m.text) - 1); m.text[sizeof(m.text) - 1] = 0;
  m.timestamp = timestamp;
  m.outgoing = outgoing; m.acked = false;
  messageSelection = 0; // Selection is a newest-first visual rank.
  uiDirty = true;
}

bool rewriteReceivedMessageLog();

void persistReceivedMessage(const char *from, const char *text, uint32_t timestamp) {
  if (!sdReady) return;
  StoredRxMessage record = {};
  record.marker = RX_MESSAGE_MARKER;
  strncpy(record.from, from, sizeof(record.from) - 1);
  strncpy(record.text, text, sizeof(record.text) - 1);
  record.timestamp = timestamp;
  File file = SD.open(MESSAGE_LOG_PATH, FILE_APPEND);
  if (!file) {
    logSerialPrintln(uiText("SD: Nachrichtenprotokoll kann nicht geoeffnet werden",
                            "SD: Could not open message archive"));
    return;
  }
  size_t written = file.write((const uint8_t *)&record, sizeof(record));
  size_t logSize = file.size();
  file.flush();
  file.close();
  if (written != sizeof(record)) logSerialPrintln(uiText("SD: Nachricht konnte nicht vollstaendig gespeichert werden",
                                                          "SD: Could not save the complete message"));
  else if (logSize > sizeof(record) * (size_t)MAX_MESSAGES && !rewriteReceivedMessageLog())
    logSerialPrintln(uiText("SD: Nachrichtenarchiv konnte nicht auf 200 Eintraege begrenzt werden",
                            "SD: Could not limit the message archive to 200 entries"));
}

void loadReceivedMessages() {
  if (!sdReady) return;
  File file = SD.open(MESSAGE_LOG_PATH, FILE_READ);
  if (!file) return; // First boot or no messages yet.
  size_t total = file.size();
  uint32_t firstMarker = 0;
  if (file.read((uint8_t *)&firstMarker, sizeof(firstMarker)) != sizeof(firstMarker)) { file.close(); return; }
  bool legacy = firstMarker == RX_MESSAGE_MARKER_V1;
  size_t recordSize = legacy ? sizeof(StoredRxMessageV1) : sizeof(StoredRxMessage);
  if (!legacy && firstMarker != RX_MESSAGE_MARKER) { file.close(); return; }
  size_t start = total > recordSize * MAX_MESSAGES ? total - recordSize * MAX_MESSAGES : 0;
  // Align to a record boundary so a partially written final record is ignored.
  start = (start / recordSize) * recordSize;
  file.seek(start);
  while (file.available() >= (int)recordSize) {
    if (legacy) {
      StoredRxMessageV1 oldRecord;
      if (file.read((uint8_t *)&oldRecord, recordSize) != recordSize) break;
      if (oldRecord.marker != RX_MESSAGE_MARKER_V1 || !memchr(oldRecord.from, 0, sizeof(oldRecord.from)) ||
          !memchr(oldRecord.text, 0, sizeof(oldRecord.text))) continue;
      storeMessage(oldRecord.from, oldRecord.text, false, 0);
    } else {
      StoredRxMessage record;
      if (file.read((uint8_t *)&record, recordSize) != recordSize) break;
      if (record.marker != RX_MESSAGE_MARKER || !memchr(record.from, 0, sizeof(record.from)) ||
          !memchr(record.text, 0, sizeof(record.text))) continue;
      storeMessage(record.from, record.text, false, record.timestamp);
    }
  }
  file.close();
  if (messageCount) {
    messageSelection = 0;
    logSerialPrintf(uiText("SD: %u empfangene Nachrichten wiederhergestellt\n",
                           "SD: Restored %u received messages\n"), messageCount);
    if (legacy && !rewriteReceivedMessageLog()) logSerialPrintln(uiText("SD: Altes Nachrichtenformat konnte nicht migriert werden",
                                                                        "SD: Could not migrate the old message format"));
  }
}

bool rewriteReceivedMessageLog() {
  if (!sdReady) return false;
  static const char tempPath[] = "/aprs_rx.tmp";
  static const char backupPath[] = "/aprs_rx.bak";
  SD.remove(tempPath);
  File file = SD.open(tempPath, FILE_WRITE);
  if (!file) return false;
  bool ok = true;
  for (int i = 0; i < messageCount; ++i) {
    if (messages[i].outgoing) continue;
    StoredRxMessage record = {};
    record.marker = RX_MESSAGE_MARKER;
    strncpy(record.from, messages[i].from, sizeof(record.from) - 1);
    strncpy(record.text, messages[i].text, sizeof(record.text) - 1);
    record.timestamp = messages[i].timestamp;
    if (file.write((const uint8_t *)&record, sizeof(record)) != sizeof(record)) ok = false;
  }
  file.flush();
  file.close();
  if (!ok) { SD.remove(tempPath); return false; }
  SD.remove(backupPath);
  bool hadOriginal = SD.exists(MESSAGE_LOG_PATH);
  if (hadOriginal && !SD.rename(MESSAGE_LOG_PATH, backupPath)) { SD.remove(tempPath); return false; }
  if (!SD.rename(tempPath, MESSAGE_LOG_PATH)) {
    if (hadOriginal) SD.rename(backupPath, MESSAGE_LOG_PATH);
    return false;
  }
  if (hadOriginal) SD.remove(backupPath);
  return true;
}

bool deleteMessageAt(uint8_t index) {
  if (index >= messageCount) return false;
  memmove(&messages[index], &messages[index + 1], sizeof(messages[0]) * (messageCount - index - 1));
  --messageCount;
  if (!messageCount) messageSelection = 0;
  else if (messageSelection >= messageCount) messageSelection = messageCount - 1;
  bool archived = rewriteReceivedMessageLog();
  if (sdReady && !archived) logSerialPrintln(uiText("SD: Nachrichtenarchiv konnte nach dem Loeschen nicht aktualisiert werden",
                                                    "SD: Could not update the message archive after deletion"));
  uiDirty = true;
  return true;
}

bool rewriteStationLog() {
  if (!sdReady) return false;
  static const char tempPath[] = "/aprs_sta.tmp";
  static const char backupPath[] = "/aprs_sta.bak";
  SD.remove(tempPath);
  File file = SD.open(tempPath, FILE_WRITE);
  if (!file) return false;
  int order[MAX_STATIONS];
  for (int i = 0; i < stationCount; ++i) {
    int j = i;
    while (j > 0 && stations[order[j - 1]].heardAt > stations[i].heardAt) {
      order[j] = order[j - 1];
      --j;
    }
    order[j] = i;
  }
  int first = stationCount > MAX_STATIONS ? stationCount - MAX_STATIONS : 0;
  bool ok = true;
  for (int n = first; n < stationCount; ++n) {
    Station &station = stations[order[n]];
    StoredStation record = {};
    record.marker = STATION_MARKER;
    strncpy(record.call, station.call, sizeof(record.call) - 1);
    record.lat = station.lat;
    record.lon = station.lon;
    record.hasPos = station.hasPos ? 1 : 0;
    record.timestamp = station.timestamp;
    if (file.write((const uint8_t *)&record, sizeof(record)) != sizeof(record)) ok = false;
  }
  file.flush();
  file.close();
  if (!ok) { SD.remove(tempPath); return false; }
  SD.remove(backupPath);
  bool hadOriginal = SD.exists(STATION_LOG_PATH);
  if (hadOriginal && !SD.rename(STATION_LOG_PATH, backupPath)) { SD.remove(tempPath); return false; }
  if (!SD.rename(tempPath, STATION_LOG_PATH)) {
    if (hadOriginal) SD.rename(backupPath, STATION_LOG_PATH);
    return false;
  }
  if (hadOriginal) SD.remove(backupPath);
  return true;
}

void loadStationLog() {
  if (!sdReady) return;
  File file = SD.open(STATION_LOG_PATH, FILE_READ);
  if (!file) return;
  uint32_t firstMarker = 0;
  if (file.read((uint8_t *)&firstMarker, sizeof(firstMarker)) != sizeof(firstMarker)) { file.close(); return; }
  bool legacy = firstMarker == STATION_MARKER_V1;
  if (!legacy && firstMarker != STATION_MARKER) { file.close(); return; }
  file.seek(0);
  while (stationCount < MAX_STATIONS) {
    Station &station = stations[stationCount];
    memset(&station, 0, sizeof(station));
    if (legacy) {
      if (file.available() < (int)sizeof(StoredStationV1)) break;
      StoredStationV1 record;
      if (file.read((uint8_t *)&record, sizeof(record)) != sizeof(record)) break;
      if (record.marker != STATION_MARKER_V1 || !memchr(record.call, 0, sizeof(record.call))) continue;
      strncpy(station.call, record.call, sizeof(station.call) - 1);
      station.lat = record.lat;
      station.lon = record.lon;
      station.hasPos = record.hasPos != 0;
    } else {
      if (file.available() < (int)sizeof(StoredStation)) break;
      StoredStation record;
      if (file.read((uint8_t *)&record, sizeof(record)) != sizeof(record)) break;
      if (record.marker != STATION_MARKER || !memchr(record.call, 0, sizeof(record.call))) continue;
      strncpy(station.call, record.call, sizeof(station.call) - 1);
      station.lat = record.lat;
      station.lon = record.lon;
      station.hasPos = record.hasPos != 0;
      station.timestamp = record.timestamp;
    }
    station.heardAt = 0; // Restored stations appear older than stations heard this session.
    ++stationCount;
  }
  file.close();
  if (stationCount) logSerialPrintf(uiText("SD: %u Stationen wiederhergestellt\n",
                                           "SD: Restored %u stations\n"), stationCount);
  if (legacy && stationCount && !rewriteStationLog()) logSerialPrintln(uiText("SD: Altes Stationsformat konnte nicht migriert werden",
                                                                               "SD: Could not migrate the old station format"));
}

bool deleteStationAt(uint8_t index) {
  if (index >= stationCount) return false;
  memmove(&stations[index], &stations[index + 1], sizeof(stations[0]) * (stationCount - index - 1));
  --stationCount;
  if (!stationCount) stationSelection = 0;
  else if (stationSelection >= stationCount) stationSelection = stationCount - 1;
  bool archived = rewriteStationLog();
  if (sdReady && !archived) logSerialPrintln(uiText("SD: Stationsliste konnte nach dem Loeschen nicht aktualisiert werden",
                                                    "SD: Could not update the station list after deletion"));
  uiDirty = true;
  return true;
}

void initializeMessageStorage() {
  sdReady = SD.begin(PIN_SD_CS, SPI, 20000000);
  if (!sdReady) {
    logSerialPrintln(uiText("SD: nicht verfuegbar; empfangene Nachrichten bleiben nur bis zum Neustart gespeichert",
                            "SD: Unavailable; received messages will only be kept until restart"));
    return;
  }
  logSerialPrintf(uiText("SD: Karte bereit, %llu MB\n", "SD: Card ready, %llu MB\n"),
                  (unsigned long long)(SD.cardSize() / (1024ULL * 1024ULL)));
  loadReceivedMessages();
  loadStationLog();
}

void startReplyToSelectedMessage() {
  if (!messageCount) {
    composeStage = 1;
    composeTo[0] = 0;
  } else {
    if (messageSelection >= messageCount) messageSelection = messageCount - 1;
    uint8_t messageIndex = messageCount - 1 - messageSelection;
    strncpy(composeTo, messages[messageIndex].from, sizeof(composeTo) - 1);
    composeTo[sizeof(composeTo) - 1] = 0;
    composeStage = 2;  // Skip recipient entry; start directly in the reply text.
  }
  composeText[0] = 0;
  uiDirty = true;
}

void startMessageBeep() {
  if (!audioReady || !messageToneEnabled) return;
  messageBeepActive = true;
  messageBeepStartedAt = millis();
  messageBeepSample = 0;
  const int16_t silence[64] = {};
  audioI2S.write(silence, sizeof(silence));
  logSerialPrintln(uiText("Audio: 1750-Hz-Piep gestartet (500 ms)",
                          "Audio: 1750 Hz beep started (500 ms)"));
}

void serviceMessageBeep() {
  if (!messageBeepActive) return;
  if ((uint32_t)(millis() - messageBeepStartedAt) >= 500) {
    messageBeepActive = false;
    const int16_t silence[64] = {};
    audioI2S.write(silence, sizeof(silence));
    return;
  }

  // Send the tone in both I2S slots. MAX98357A board revisions can select
  // either left or right; duplicating the signal makes the alert audible on both.
  // At 28 kHz there are exactly 16 frames per 1750 Hz square-wave cycle.
  int16_t samples[512];
  for (size_t i = 0; i < 256; ++i) {
    int16_t value = ((messageBeepSample++ & 0x08) != 0) ? 2600 : -2600;
    samples[i * 2] = value;
    samples[i * 2 + 1] = value;
  }
  size_t written = audioI2S.write(samples, sizeof(samples));
  if (written != sizeof(samples)) {
    logSerialPrintf(uiText("Audio I2S Schreibfehler: %d, %u/%u Bytes\n",
                           "Audio I2S write error: %d, %u/%u bytes\n"), audioI2S.lastError(),
                    (unsigned)written, (unsigned)sizeof(samples));
  }
}

void copyMessageTextForDisplay(const char *source, char *dest, size_t capacity) {
  if (!capacity) return;
  // APRS uses {ID at the end of a message for ACK matching. Keep it in the
  // transmitted/stored protocol string, but omit it from user-facing text.
  const char *id = strchr(source, '{');
  size_t length = id ? (size_t)(id - source) : strlen(source);
  if (length >= capacity) length = capacity - 1;
  memcpy(dest, source, length);
  dest[length] = '\0';
}

void showPacket(const char *packet, int rssi, float snr, bool fromAprsIs = false) {
  wakeDisplay();
  bool beepAfterPacketHandling = false;
  char src[16] = "?", info[160] = "";
  const char *gt = strchr(packet, '>'), *colon = strchr(packet, ':');
  if (!gt || !colon || gt > colon) {
    logSerialPrintf(uiText("RX Rohdaten [%d Bytes], RSSI %d SNR %.1f\n",
                           "RX raw [%d bytes], RSSI %d SNR %.1f\n"), (int)strlen(packet), rssi, snr);
    return;
  }
  cleanSource(packet, src, sizeof(src));
  if (!src[0]) strcpy(src, "?");
  if (strcasecmp(src, myCallsign) == 0) {
    logSerialPrintf(uiText("Eigenes Rufzeichen in RX ignoriert: %s\n",
                           "Ignored own callsign in RX: %s\n"), src);
    return;
  }
  strncpy(info, colon + 1, sizeof(info) - 1); info[sizeof(info) - 1] = 0;
  double lat, lon;
  int ix = findStation(src);
  stations[ix].heardAt = millis();
  stations[ix].timestamp = currentGpsTimestamp();
  if (extractPosition(info, lat, lon)) {
    stations[ix].lat = lat; stations[ix].lon = lon; stations[ix].hasPos = true;
    extractBeaconText(info, stations[ix].beaconText, sizeof(stations[ix].beaconText));
  } else if (info[0] == '>') {
    extractStatusText(info, stations[ix].statusText, sizeof(stations[ix].statusText));
  }
  if (sdReady && !rewriteStationLog()) logSerialPrintln(uiText("SD: Stationsliste konnte nicht gespeichert werden",
                                                                "SD: Could not save station list"));
  if (fromAprsIs) logSerialPrintf("\nAPRS-IS RX %s\n", packet);
  else logSerialPrintf("\nRX %s  RSSI %d dBm  SNR %.1f dB\n%s\n", packet, rssi, snr, packet);
  if (stations[ix].hasPos) {
    logSerialPrintf(uiText("  Position: %.5f, %.5f", "  Position: %.5f, %.5f"), stations[ix].lat, stations[ix].lon);
    if (currentPositionValid()) {
      double km = TinyGPSPlus::distanceBetween(currentLatitude(), currentLongitude(), stations[ix].lat, stations[ix].lon) / 1000.0;
      logSerialPrintf(uiText(" | Entfernung: %.1f km", " | Distance: %.1f km"), km);
    } else logSerialPrint(uiText(" | eigene Position fehlt", " | own position unavailable"));
    logSerialPrintln();
  }
  // APRS message format: :ADDRESSEE(9 chars):message{ID
  if (info[0] == ':' && strlen(info) > 11 && info[10] == ':') {
    char visibleText[100];
    copyMessageTextForDisplay(info + 11, visibleText, sizeof(visibleText));
    logSerialPrintf(uiText("  APRS-Nachricht an %.9s: %s\n", "  APRS message to %.9s: %s\n"), info + 1, visibleText);
    char target[10]; memcpy(target, info + 1, 9); target[9] = 0;
    for (int i = 8; i >= 0 && target[i] == ' '; --i) target[i] = 0;
    if (strncasecmp(info + 11, "ack", 3) == 0) {
      const char *ackId = info + 14;
      for (int i = 0; i < messageCount; ++i) {
        char suffix[16]; snprintf(suffix, sizeof(suffix), "{%s", ackId);
        if (messages[i].outgoing && strstr(messages[i].text, suffix)) messages[i].acked = true;
      }
    } else if (strcasecmp(target, myCallsign) == 0) {
      uint32_t timestamp = currentGpsTimestamp();
      storeMessage(src, visibleText, false, timestamp);
      persistReceivedMessage(src, visibleText, timestamp);
      beepAfterPacketHandling = true;
    }
  }
  maybeAckMessage(packet, info);
  if (!fromAprsIs) forwardLoRaPacketToAprsIs(src, gt, colon);
  // ACK transmission is synchronous and can take longer than the 500 ms tone.
  // Start the timer only after that radio operation has finished.
  if (beepAfterPacketHandling) startMessageBeep();
  uiDirty = true;
}

bool sendPacket(const char *payload) {
  // RadioLib APRS-over-LoRa peers require the 3-byte marker 3C FF 01.
  // Incoming packets from APRSClient begin with this marker before TNC2 text.
  size_t payloadLen = strlen(payload);
  if (payloadLen > 200) { logSerialPrintln(uiText("Fehler: Paket zu lang (max. 200 Zeichen)",
                                                  "Error: packet too long (max. 200 characters)")); return false; }
  uint8_t frame[203] = { '<', 0xFF, 0x01 };
  memcpy(frame + 3, payload, payloadLen);
  int state = radio.transmit(frame, payloadLen + 3);
  if (state == RADIOLIB_ERR_NONE) {
    logSerialPrintf("TX: %s\n", payload);
    sendOwnPacketToAprsIs(payload);
  }
  else logSerialPrintf(uiText("TX fehlgeschlagen: %d\n", "TX failed: %d\n"), state);
  radio.startReceive();
  return state == RADIOLIB_ERR_NONE;
}

void maybeAckMessage(const char *packet, const char *info) {
  // APRS message info: :ADDRESSEE(9 chars):text{message-id
  if (info[0] != ':' || strlen(info) < 13 || info[10] != ':') return;
  char addressee[10];
  memcpy(addressee, info + 1, 9); addressee[9] = 0;
  for (int i = 8; i >= 0 && addressee[i] == ' '; --i) addressee[i] = 0;
  if (strcasecmp(addressee, myCallsign) != 0) return;

  const char *body = info + 11;
  if (!strncmp(body, "ack", 3) || !strncmp(body, "rej", 3)) return;
  const char *marker = strchr(body, '{');
  if (!marker || marker[1] == 0) return;
  char msgId[12]; size_t idLen = 0;
  while (marker[1 + idLen] && marker[1 + idLen] != ' ' && idLen < sizeof(msgId) - 1) {
    msgId[idLen] = marker[1 + idLen]; ++idLen;
  }
  if (!idLen) return;
  msgId[idLen] = 0;

  const char *gt = strchr(packet, '>');
  if (!gt) return;
  char source[16] = "";
  const char *run = gt;
  while (run > packet) {
    const char *end = run;
    while (run > packet && (isalnum((unsigned char)run[-1]) || run[-1] == '-')) --run;
    if (end - run >= 3 && end - run < (int)sizeof(source)) {
      memcpy(source, run, end - run); source[end - run] = 0; break;
    }
    if (run == packet) break;
    --run;
  }
  if (!source[0]) return;

  char ack[180];
  snprintf(ack, sizeof(ack), "%s>%s,%s::%-9.9s:ack%s", myCallsign, APRS_TO_CALL, APRS_PATH, source, msgId);
  logSerialPrintf(uiText("  Sende ACK an %s fuer ID %s\n", "  Sending ACK to %s for ID %s\n"), source, msgId);
  sendPacket(ack);
}

void formatAprsCoordinate(double decimalDegrees, bool latitude, uint8_t ambiguity, char *out, size_t capacity) {
  char hemisphere = latitude ? (decimalDegrees < 0 ? 'S' : 'N') : (decimalDegrees < 0 ? 'W' : 'E');
  double absolute = fabs(decimalDegrees);
  int degrees = (int)absolute;
  double minutes = (absolute - degrees) * 60.0;
  char value[10];
  if (latitude) snprintf(value, sizeof(value), "%02d%05.2f%c", degrees, minutes, hemisphere);
  else snprintf(value, sizeof(value), "%03d%05.2f%c", degrees, minutes, hemisphere);
  int degreeDigits = latitude ? 2 : 3;
  // APRS ambiguity is encoded by blanking progressively less-significant
  // minute digits in both coordinates (0.1', 1', 10', then 1 degree).
  if (ambiguity >= 1) value[degreeDigits + 4] = ' ';
  if (ambiguity >= 2) value[degreeDigits + 3] = ' ';
  if (ambiguity >= 3) value[degreeDigits + 1] = ' ';
  if (ambiguity >= 4) value[degreeDigits] = ' ';
  strncpy(out, value, capacity - 1);
  out[capacity - 1] = 0;
}

void sendBeacon(bool manual = false) {
  if (!currentPositionValid()) {
    logSerialPrintln(manualPositionEnabled
      ? uiText("Beacon ausgesetzt: manuelle Koordinaten fehlen oder sind ungueltig.",
               "Beacon skipped: manual coordinates are missing or invalid.")
      : uiText("Beacon ausgesetzt: GPS-Position nicht aktuell.",
               "Beacon skipped: GPS position is not current."));
    return;
  }
  char lat[10], lon[11], speedExtension[10] = "", altitudeExtension[16] = "", packet[220];
  formatAprsCoordinate(currentLatitude(), true, positionPrecision, lat, sizeof(lat));
  formatAprsCoordinate(currentLongitude(), false, positionPrecision, lon, sizeof(lon));
  if (!manualPositionEnabled && beaconSpeedEnabled && gps.speed.isValid() && gps.speed.age() < GPS_STALE_MS) {
    int course = 0;
    if (gps.course.isValid() && gps.course.age() < GPS_STALE_MS) {
      course = (int)lround(gps.course.deg());
      if (course >= 360) course = 0;
    }
    int speedKnots = constrain((int)lround(gps.speed.kmph() / 1.852), 0, 999);
    snprintf(speedExtension, sizeof(speedExtension), "%03d/%03d", course, speedKnots);
  }
  if (!manualPositionEnabled && beaconAltitudeEnabled && gps.altitude.isValid() && gps.altitude.age() < GPS_STALE_MS && gps.altitude.meters() >= 0) {
    unsigned long altitudeFeet = min((unsigned long)999999, (unsigned long)lround(gps.altitude.meters() * 3.28084));
    snprintf(altitudeExtension, sizeof(altitudeExtension), "/A=%06lu", altitudeFeet);
  }
  snprintf(packet, sizeof(packet), "%s>%s,%s:=%s/%s%c%s%s%s", myCallsign, APRS_TO_CALL, APRS_PATH,
           lat, lon, stationSymbol, speedExtension, altitudeExtension, stationComment);
  bool positionSent = sendPacket(packet);
  if (positionSent) ++positionBeaconCount;
  lastBeacon = millis();
  if (!manualPositionEnabled && gps.course.isValid() && gps.course.age() < 10000) {
    lastBeaconCourseDeg = gps.course.deg();
    lastBeaconCourseValid = true;
  }
  if (positionSent && positionBeaconCount % statusBeaconInterval == 0) {
    updateBatteryReading();
    char statusText[80];
    if (batteryStatusEnabled && batteryReadingValid)
      snprintf(statusText, sizeof(statusText), "%s%sAkku %u%% %.2fV", stationStatus,
               stationStatus[0] ? " | " : "", batteryPercent, batteryVoltage);
    else
      snprintf(statusText, sizeof(statusText), "%s", stationStatus);
    if (statusText[0]) {
      char statusPacket[140];
      snprintf(statusPacket, sizeof(statusPacket), "%s>%s,%s:>%s", myCallsign, APRS_TO_CALL, APRS_PATH, statusText);
      sendPacket(statusPacket);
      logSerialPrintf(uiText("APRS-Status gesendet (Positionsbake %lu)\n",
                             "APRS status sent (position beacon %lu)\n"), (unsigned long)positionBeaconCount);
    }
  }
  if (manual && positionSent) showUiNotice(uiText("Bake gesendet", "Beacon sent"));
}

float normalizeAngleDifference(float a, float b) {
  float d = fmodf(fabsf(a - b), 360.0f);
  return d > 180.0f ? 360.0f - d : d;
}

void serviceBeaconing() {
  if (!currentPositionValid()) return;
  uint32_t now = millis();
  float speedKmh = (!manualPositionEnabled && gps.speed.isValid() && gps.speed.age() < 10000) ? gps.speed.kmph() : 0.0f;
  uint32_t intervalMs = BEACON_INTERVAL_MS;
  bool turnBeacon = false;

  if (smartBeaconEnabled) {
    if (speedKmh <= smartLowSpeedKmh) {
      intervalMs = (uint32_t)smartSlowRateMin * 60000UL;
    } else if (speedKmh >= smartHighSpeedKmh) {
      intervalMs = (uint32_t)smartFastRateSec * 1000UL;
    } else {
      // Classic SmartBeaconing speed curve, bounded by slow/fast rates.
      float seconds = (float)smartFastRateSec * smartHighSpeedKmh / speedKmh;
      seconds = constrain(seconds, (float)smartFastRateSec, (float)smartSlowRateMin * 60.0f);
      intervalMs = (uint32_t)(seconds * 1000.0f);
    }
    if (speedKmh > smartLowSpeedKmh && gps.course.isValid() && gps.course.age() < 10000 && lastBeaconCourseValid) {
      float threshold = smartTurnAngleDeg + (float)smartTurnSlope / speedKmh;
      if (threshold > 120.0f) threshold = 120.0f;
      float change = normalizeAngleDifference((float)gps.course.deg(), lastBeaconCourseDeg);
      // Keep the configured SmartBeaconing turn time, without an extra fixed 30-second floor.
      uint32_t turnMinimumMs = (uint32_t)smartTurnTimeSec * 1000UL;
      turnBeacon = change >= threshold && (now - lastBeacon >= turnMinimumMs);
    }
  }

  bool intervalBeacon = (lastBeacon == 0) || (now - lastBeacon >= intervalMs);
  if (intervalBeacon || turnBeacon) {
    logSerialPrintf(uiText("SmartBeacon: %s | %.1f km/h | Intervall %lu s%s\n",
                           "SmartBeacon: %s | %.1f km/h | Interval %lu s%s\n"),
      smartBeaconEnabled ? uiText("aktiv", "active") : uiText("aus (Festintervall)", "off (fixed interval)"), speedKmh,
      (unsigned long)(intervalMs / 1000UL), turnBeacon && !intervalBeacon
        ? uiText(" | Kursaenderung", " | course change") : "");
    sendBeacon();
  }
}

void sendMessage(char *line) {
  // Command: m CALLSIGN-SSID message text
  char *target = strtok(line, " \t");
  char *body = strtok(nullptr, "");
  if (!target || !body) { logSerialPrintln(uiText("Nutzung: m ZIEL-SSID Nachrichtentext",
                                                  "Usage: m TARGET-CALLSIGN message text")); return; }
  while (*body == ' ') ++body;
  char padded[10]; memset(padded, ' ', 9); padded[9] = 0;
  size_t n = min(strlen(target), (size_t)9); memcpy(padded, target, n);
  char packet[220];
  char id[8]; snprintf(id, sizeof(id), "%u", nextMessageId++);
  char text[150]; snprintf(text, sizeof(text), "%s{%s", body, id);
  snprintf(packet, sizeof(packet), "%s>%s,%s::%s:%s", myCallsign, APRS_TO_CALL, APRS_PATH, padded, text);
  storeMessage(target, text, true, currentGpsTimestamp());
  sendPacket(packet);
}

void printGpsStatus() {
  if (manualPositionEnabled) {
    if (manualPositionValid())
      logSerialPrintf(uiText("Position: Manuell | Fix: ja | %.6f, %.6f\n",
                             "Position: Manual | Fix: yes | %.6f, %.6f\n"), manualLatitude, manualLongitude);
    else
      logSerialPrintln(uiText("Position: Manuell | Latitude/Longitude fehlen oder sind ungueltig",
                              "Position: Manual | latitude/longitude missing or invalid"));
    logSerialPrintln(uiText("GPS UART-Empfang pausiert", "GPS UART input paused"));
    return;
  }
  if (gps.satellites.isValid())
    logSerialPrintf(uiText("GPS: %lu Satelliten", "GPS: %lu satellites"), (unsigned long)gps.satellites.value());
  else
    logSerialPrint(uiText("GPS: Satellitenzahl noch nicht verfuegbar", "GPS: satellite count not available yet"));
  if (currentPositionValid()) {
    logSerialPrintf(uiText(" | Fix: ja | %.6f, %.6f | Datenalter %lu s\n",
                           " | Fix: yes | %.6f, %.6f | Data age %lu s\n"),
      gps.location.lat(), gps.location.lng(), (unsigned long)(gps.location.age() / 1000));
  } else {
    logSerialPrintf(uiText(" | Fix: nein | letzte Positionsdaten %s\n",
                           " | Fix: no | last position data %s\n"),
      gps.location.isValid() ? uiText("veraltet", "stale") : uiText("keine", "none"));
  }
  logSerialPrintf(uiText("GPS Parser: Zeichen %lu | NMEA OK %lu | Pruefsummenfehler %lu | Saetze mit Fix %lu\n",
                         "GPS parser: characters %lu | NMEA OK %lu | checksum errors %lu | sentences with fix %lu\n"),
    (unsigned long)gps.charsProcessed(), (unsigned long)gps.passedChecksum(),
    (unsigned long)gps.failedChecksum(), (unsigned long)gps.sentencesWithFix());
}

void handleCommand(char *line) {
  if (!strcmp(line, "?")) {
    logSerialPrintln(uiText("Befehle: ? | b (Bake senden) | m ZIEL-SSID Text | gps (Status) | gpsraw (Rohdaten umschalten) | p/roh (Aliase)",
                            "Commands: ? | b (send beacon) | m TARGET-CALLSIGN text | gps (status) | gpsraw (toggle raw data) | p/roh (aliases)"));
  } else if (!strcmp(line, "b")) sendBeacon(true);
  else if (!strcmp(line, "gps") || !strcmp(line, "p")) printGpsStatus();
  else if (!strcmp(line, "gpsraw") || !strcmp(line, "roh")) {
    gpsRawOutputEnabled = !gpsRawOutputEnabled;
    gpsDebugIndex = 0;
    logSerialPrintf(uiText("GPS-Rohdatenausgabe %s\n", "GPS raw output %s\n"),
                    gpsRawOutputEnabled ? uiText("ein", "on") : uiText("aus", "off"));
  }
  else if (line[0] == 'm' && line[1] == ' ') sendMessage(line + 2);
  else if (*line) logSerialPrintln(uiText("Unbekannter Befehl. ? zeigt Hilfe.", "Unknown command. Enter ? for help."));
}

void loadSettings() {
  prefs.begin("lora-aprs", false);
  languageEnglish = prefs.getBool("lang_en", false);
  String s = prefs.getString("call", DEFAULT_CALLSIGN); s.toCharArray(myCallsign, sizeof(myCallsign));
  s = prefs.getString("comment", "T-Deck Plus"); s.toCharArray(stationComment, sizeof(stationComment));
  s = prefs.getString("status", "LoRa APRS"); s.toCharArray(stationStatus, sizeof(stationStatus));
  stationSymbol = prefs.getChar("symbol", '>');
  manualPositionEnabled = prefs.getBool("pos_manual", false);
  String manualLatText = prefs.getString("man_lat", "");
  String manualLonText = prefs.getString("man_lon", "");
  manualLatitudeSet = parseDecimalDegrees(manualLatText.c_str(), -90.0, 90.0, manualLatitude);
  manualLongitudeSet = parseDecimalDegrees(manualLonText.c_str(), -180.0, 180.0, manualLongitude);
  wifiMode = prefs.getUChar("wifi_mode", WLAN_OFF);
  if (wifiMode > WIRELESS_BLUETOOTH) wifiMode = WLAN_OFF;
  s = prefs.getString("wifi_ssid", "TDeck-AP"); s.toCharArray(wifiSsid, sizeof(wifiSsid));
  s = prefs.getString("wifi_pass", ""); s.toCharArray(wifiPassword, sizeof(wifiPassword));
  aprsIsEnabled = prefs.getBool("is_on", false);
  aprsIsBeaconEnabled = prefs.getBool("is_beacon", false);
  aprsIsRxGateEnabled = prefs.getBool("is_rxgate", true);
  s = prefs.getString("is_host", "rotate.aprs2.net"); s.toCharArray(aprsIsServer, sizeof(aprsIsServer));
  s = prefs.getString("is_pass", ""); s.toCharArray(aprsIsPasscode, sizeof(aprsIsPasscode));
  aprsIsRadiusKm = constrain(prefs.getUChar("is_radius", 50), (uint8_t)1, (uint8_t)100);
  smartBeaconEnabled = prefs.getBool("sb_on", true);
  smartSlowRateMin = prefs.getUShort("sb_slow", 10);
  smartFastRateSec = prefs.getUShort("sb_fast", 60);
  smartLowSpeedKmh = prefs.getUShort("sb_low", 5);
  smartHighSpeedKmh = prefs.getUShort("sb_high", 60);
  smartTurnAngleDeg = prefs.getUShort("sb_angle", 25);
  smartTurnSlope = prefs.getUShort("sb_slope", 255);
  smartTurnTimeSec = max((uint16_t)30, prefs.getUShort("sb_time", 30));
  beaconSpeedEnabled = prefs.getBool("tx_speed", false);
  beaconAltitudeEnabled = prefs.getBool("tx_alt", false);
  positionPrecision = min((uint8_t)4, prefs.getUChar("pos_precision", 0));
  messageToneEnabled = prefs.getBool("tone_on", true);
  batteryStatusEnabled = prefs.getBool("bat_status", false);
  statusBeaconInterval = constrain(prefs.getUChar("status_int", 10), (uint8_t)1, (uint8_t)100);
  keyLockTimeoutSeconds = prefs.getUChar("keylock_sec", 0);
  if (keyLockTimeoutSeconds != 0 && keyLockTimeoutSeconds != 10 && keyLockTimeoutSeconds != 20 &&
      keyLockTimeoutSeconds != 30 && keyLockTimeoutSeconds != 60) keyLockTimeoutSeconds = 0;
  if (!myCallsign[0]) strcpy(myCallsign, DEFAULT_CALLSIGN);
  prefs.end();
}

void saveSettings() {
  prefs.begin("lora-aprs", false);
  prefs.putBool("lang_en", languageEnglish);
  prefs.putString("call", myCallsign);
  prefs.putString("comment", stationComment);
  prefs.putString("status", stationStatus);
  prefs.putChar("symbol", stationSymbol);
  prefs.putBool("pos_manual", manualPositionEnabled);
  if (manualLatitudeSet) prefs.putString("man_lat", String(manualLatitude, 8));
  else prefs.putString("man_lat", "");
  if (manualLongitudeSet) prefs.putString("man_lon", String(manualLongitude, 8));
  else prefs.putString("man_lon", "");
  prefs.putUChar("wifi_mode", wifiMode);
  prefs.putString("wifi_ssid", wifiSsid);
  prefs.putString("wifi_pass", wifiPassword);
  prefs.putBool("is_on", aprsIsEnabled);
  prefs.putBool("is_beacon", aprsIsBeaconEnabled);
  prefs.putBool("is_rxgate", aprsIsRxGateEnabled);
  prefs.putString("is_host", aprsIsServer);
  prefs.putString("is_pass", aprsIsPasscode);
  prefs.putUChar("is_radius", aprsIsRadiusKm);
  prefs.putBool("sb_on", smartBeaconEnabled);
  prefs.putUShort("sb_slow", smartSlowRateMin);
  prefs.putUShort("sb_fast", smartFastRateSec);
  prefs.putUShort("sb_low", smartLowSpeedKmh);
  prefs.putUShort("sb_high", smartHighSpeedKmh);
  prefs.putUShort("sb_angle", smartTurnAngleDeg);
  prefs.putUShort("sb_slope", smartTurnSlope);
  prefs.putUShort("sb_time", smartTurnTimeSec);
  prefs.putBool("tx_speed", beaconSpeedEnabled);
  prefs.putBool("tx_alt", beaconAltitudeEnabled);
  prefs.putUChar("pos_precision", positionPrecision);
  prefs.putBool("tone_on", messageToneEnabled);
  prefs.putBool("bat_status", batteryStatusEnabled);
  prefs.putUChar("status_int", statusBeaconInterval);
  prefs.putUChar("keylock_sec", keyLockTimeoutSeconds);
  prefs.end();
  logSerialPrintf(uiText("Einstellungen gespeichert: %s Symbol %c\n", "Settings saved: %s symbol %c\n"), myCallsign, stationSymbol);
}

const char *wifiModeName() {
  if (wifiMode == WLAN_AP) return "AP";
  if (wifiMode == WLAN_CLIENT) return "Client";
  if (wifiMode == WIRELESS_BLUETOOTH) return "Bluetooth";
  return uiText("Aus", "Off");
}

#if TDECK_LEGACY_BLE_API
class TDeckBleServerCallbacks : public BLEServerCallbacks {
  void onConnect(BLEServer *) override { bleConnected = true; uiDirty = true; logSerialPrintln(uiText("BLE-Verbindung aufgebaut", "BLE connection established")); }
  void onDisconnect(BLEServer *server) override {
    bleConnected = false;
    uiDirty = true;
    logSerialPrintln(uiText("BLE-Verbindung getrennt; Advertising wird neu gestartet",
                            "BLE disconnected; restarting advertising"));
    server->startAdvertising();
  }
};

class TDeckBleRxCallbacks : public BLECharacteristicCallbacks {
  void onWrite(BLECharacteristic *characteristic) override {
    String value = characteristic->getValue();
    portENTER_CRITICAL(&bleRxMux);
    for (size_t i = 0; i < value.length(); ++i) {
      uint16_t next = (bleRxHead + 1) % sizeof(bleRxQueue);
      if (next == bleRxTail) break;
      bleRxQueue[bleRxHead] = (uint8_t)value[i];
      bleRxHead = next;
    }
    portEXIT_CRITICAL(&bleRxMux);
  }
};

class TDeckBleSecurityCallbacks : public BLESecurityCallbacks {
  bool onSecurityRequest() override { return true; }
};

TDeckBleServerCallbacks bleServerCallbacks;
TDeckBleRxCallbacks bleRxCallbacks;
TDeckBleSecurityCallbacks bleSecurityCallbacks;
#endif

void enqueueBleBytes(const uint8_t *data, size_t length) {
  portENTER_CRITICAL(&bleRxMux);
  for (size_t i = 0; i < length; ++i) {
    uint16_t next = (bleRxHead + 1) % sizeof(bleRxQueue);
    if (next == bleRxTail) break;
    bleRxQueue[bleRxHead] = data[i];
    bleRxHead = next;
  }
  portEXIT_CRITICAL(&bleRxMux);
}

void stopBleTnc() {
  if (!bleStarted) return;
#if TDECK_LEGACY_BLE_API
  if (bleServer) bleServer->getAdvertising()->stop();
  BLEDevice::deinit(false);
  bleServer = nullptr;
  bleTxCharacteristic = nullptr;
#else
  BLE.stopAdvertising();
  BLE.end(false);
  bleServer = BLEServer();
  bleTxCharacteristic = BLECharacteristic();
#endif
  bleStarted = false;
  bleConnected = false;
  bleRxHead = bleRxTail = 0;
    logSerialPrintln(uiText("Bluetooth-TNC beendet", "Bluetooth TNC stopped"));
}

void startBleTnc() {
  if (bleStarted) return;
  prefs.begin("lora-aprs", false);
  blePairingPin = prefs.getUInt("ble_pin", 0xFFFFFFFFUL);
  if (blePairingPin > 999999) {
    blePairingPin = (uint32_t)(esp_random() % 1000000UL);
    prefs.putUInt("ble_pin", blePairingPin);
  }
  prefs.end();
#if TDECK_LEGACY_BLE_API
  if (!BLEDevice::init(BLE_DEVICE_NAME)) {
    logSerialPrintln(uiText("BLE konnte nicht initialisiert werden", "Could not initialize BLE"));
    return;
  }
  BLEDevice::setSecurityCallbacks(&bleSecurityCallbacks);
  BLESecurity::setPassKey(true, blePairingPin);
  BLESecurity::setCapability(ESP_IO_CAP_OUT);
  BLESecurity::setAuthenticationMode(true, true, true);
  BLESecurity::setForceAuthentication(false);
  bleServer = BLEDevice::createServer();
  bleServer->setCallbacks(&bleServerCallbacks);
  BLEService *service = bleServer->createService(BLE_KISS_SERVICE_UUID);
  BLECharacteristic *rx = service->createCharacteristic(
      BLE_KISS_RX_UUID, BLECharacteristic::PROPERTY_WRITE | BLECharacteristic::PROPERTY_WRITE_NR |
                       BLECharacteristic::PROPERTY_WRITE_AUTHEN);
  rx->setCallbacks(&bleRxCallbacks);
  bleTxCharacteristic = service->createCharacteristic(
      BLE_KISS_TX_UUID, BLECharacteristic::PROPERTY_NOTIFY | BLECharacteristic::PROPERTY_READ |
                       BLECharacteristic::PROPERTY_READ_AUTHEN);
  bleTxCharacteristic->addDescriptor(new BLE2902());
  service->start();
  BLEAdvertising *advertising = BLEDevice::getAdvertising();
  advertising->addServiceUUID(BLE_KISS_SERVICE_UUID);
  advertising->setScanResponse(true);
  advertising->start();
#else
  BTStatus initStatus = BLE.begin(BLE_DEVICE_NAME);
  if (!initStatus) {
    logSerialPrintf(uiText("BLE konnte nicht initialisiert werden: %s\n", "Could not initialize BLE: %s\n"), initStatus.toString());
    return;
  }
  BLESecurity security = BLE.getSecurity();
  security.setPassKey(true, blePairingPin);
  security.setIOCapability(BLEIOCapability::DisplayOnly);
  security.setAuthenticationMode(true, true, true);
  // Pair only when the client opens the protected KISS characteristics. Some
  // TNC apps close the link if the server starts pairing before GATT discovery.
  security.setForceAuthentication(false);
  security.onSecurityRequest([](const BLEConnInfo &) { return true; });
  security.onPassKeyDisplay([](const BLEConnInfo &, uint32_t pin) {
    logSerialPrintf(uiText("BLE-Kopplung: PIN %06lu am T-Deck eingeben\n",
                           "BLE pairing: enter PIN %06lu on the T-Deck\n"), (unsigned long)pin);
  });
  security.onAuthenticationComplete([](const BLEConnInfo &, bool success) {
    logSerialPrintln(success ? uiText("BLE-PIN akzeptiert", "BLE PIN accepted")
                             : uiText("BLE-Kopplung fehlgeschlagen", "BLE pairing failed"));
  });
  bleServer = BLE.createServer();
  bleServer.onConnect([](BLEServer, const BLEConnInfo &) {
    bleConnected = true; uiDirty = true; logSerialPrintln(uiText("BLE-Verbindung aufgebaut", "BLE connection established"));
  });
  bleServer.onDisconnect([](BLEServer, const BLEConnInfo &, uint8_t reason) {
    bleConnected = false; uiDirty = true;
    logSerialPrintf(uiText("BLE-Verbindung getrennt (Grund 0x%02X); Advertising neu gestartet\n",
                           "BLE disconnected (reason 0x%02X); advertising restarted\n"), reason);
    BLE.startAdvertising();
  });
  BLEService service = bleServer.createService(BLE_KISS_SERVICE_UUID);
  BLECharacteristic rx = service.createCharacteristic(
      BLE_KISS_RX_UUID, BLEProperty::Write | BLEProperty::WriteNR, BLEPermission::WriteAuthenticated);
  rx.onWrite([](BLECharacteristic &characteristic, const BLEConnInfo &) {
    size_t length = 0;
    const uint8_t *value = characteristic.getValue(&length);
    if (value && length) enqueueBleBytes(value, length);
  });
  bleTxCharacteristic = service.createCharacteristic(
      BLE_KISS_TX_UUID, BLEProperty::Notify | BLEProperty::Read, BLEPermission::ReadAuthenticated);
  if (!bleServer.start()) {
    logSerialPrintln(uiText("BLE GATT-Server konnte nicht gestartet werden", "Could not start BLE GATT server"));
    BLE.end(false);
    return;
  }
  BLEAdvertising advertising = BLE.getAdvertising();
  advertising.addServiceUUID(BLE_KISS_SERVICE_UUID);
  advertising.setScanResponse(true);
  if (!BLE.startAdvertising()) {
    logSerialPrintln(uiText("BLE Advertising konnte nicht gestartet werden", "Could not start BLE advertising"));
    BLE.end(false);
    return;
  }
#endif
  bleStarted = true;
  logSerialPrintf(uiText("BLE-KISS TNC bereit | Name '%s' | Kopplungs-PIN %06lu\n",
                         "BLE-KISS TNC ready | Name '%s' | pairing PIN %06lu\n"),
                BLE_DEVICE_NAME, (unsigned long)blePairingPin);
}

bool decodeAx25Address(const uint8_t *block, char *call, size_t capacity, bool &repeated) {
  if (!block || capacity < 2) return false;
  char base[7];
  size_t n = 0;
  for (uint8_t i = 0; i < 6; ++i) {
    char c = (char)(block[i] >> 1);
    if (c == ' ') continue;
    if (!((c >= 'A' && c <= 'Z') || (c >= '0' && c <= '9'))) return false;
    base[n++] = c;
  }
  if (!n) return false;
  base[n] = 0;
  uint8_t ssid = (block[6] >> 1) & 0x0F;
  repeated = (block[6] & 0x80) != 0;
  int written = ssid ? snprintf(call, capacity, "%s-%u", base, ssid)
                     : snprintf(call, capacity, "%s", base);
  return written > 0 && (size_t)written < capacity;
}

bool decodeKissToTnc2(const uint8_t *kissData, size_t kissLength, char *packet, size_t packetCapacity) {
  if (!kissData || !packet || packetCapacity < 8 || kissLength < 2) return false;

  // Accept a TNC2 text payload too, for KISS bridges that carry text directly.
  bool printable = true;
  for (size_t i = 0; i < kissLength; ++i)
    if (kissData[i] < 0x20 || kissData[i] > 0x7E) { printable = false; break; }
  if (printable) {
    const char *text = (const char *)kissData;
    const char *gt = (const char *)memchr(text, '>', kissLength);
    const char *colon = (const char *)memchr(text, ':', kissLength);
    if (gt && colon && gt < colon && kissLength < packetCapacity) {
      memcpy(packet, text, kissLength);
      size_t n = kissLength;
      while (n && (packet[n - 1] == '\r' || packet[n - 1] == '\n')) --n;
      packet[n] = 0;
      return n > 0;
    }
  }

  // KISS data frames carry an AX.25 UI frame: destination, source, optional
  // digipeaters, control, PID, then the APRS information field.
  uint8_t addresses[10][7];
  bool repeated[10] = {};
  size_t addressCount = 0, offset = 0;
  bool lastAddress = false;
  while (!lastAddress && addressCount < 10) {
    if (offset + 7 > kissLength) return false;
    memcpy(addresses[addressCount], kissData + offset, 7);
    lastAddress = (kissData[offset + 6] & 0x01) != 0;
    offset += 7;
    ++addressCount;
  }
  if (!lastAddress || addressCount < 2 || offset + 2 > kissLength) return false;

  char calls[10][16];
  for (size_t i = 0; i < addressCount; ++i)
    if (!decodeAx25Address(addresses[i], calls[i], sizeof(calls[i]), repeated[i])) return false;
  if (kissData[offset] != 0x03 || kissData[offset + 1] != 0xF0) return false;
  offset += 2;
  if (offset >= kissLength) return false;

  size_t used = 0;
  int written = snprintf(packet, packetCapacity, "%s>%s", calls[1], calls[0]);
  if (written <= 0 || (size_t)written >= packetCapacity) return false;
  used = (size_t)written;
  for (size_t i = 2; i < addressCount; ++i) {
    written = snprintf(packet + used, packetCapacity - used, ",%s%s", calls[i], repeated[i] ? "*" : "");
    if (written <= 0 || (size_t)written >= packetCapacity - used) return false;
    used += (size_t)written;
  }
  if (used + 2 > packetCapacity) return false;
  packet[used++] = ':';
  while (offset < kissLength && (kissData[offset] == '\r' || kissData[offset] == '\n')) ++offset;
  size_t infoLength = kissLength - offset;
  while (infoLength && (kissData[offset + infoLength - 1] == '\r' || kissData[offset + infoLength - 1] == '\n')) --infoLength;
  if (!infoLength || used + infoLength >= packetCapacity) return false;
  memcpy(packet + used, kissData + offset, infoLength);
  packet[used + infoLength] = 0;
  return true;
}

void serviceBleKiss() {
  static uint8_t frame[256];
  static size_t frameLen = 0;
  static bool inFrame = false, escaped = false;
  for (;;) {
    uint8_t b = 0;
    portENTER_CRITICAL(&bleRxMux);
    bool available = bleRxTail != bleRxHead;
    if (available) { b = bleRxQueue[bleRxTail]; bleRxTail = (bleRxTail + 1) % sizeof(bleRxQueue); }
    portEXIT_CRITICAL(&bleRxMux);
    if (!available) break;
    if (b == 0xC0) {
      if (inFrame && frameLen >= 2 && frame[0] == 0x00) {
        char packet[240];
        if (decodeKissToTnc2(&frame[1], frameLen - 1, packet, sizeof(packet))) {
          logSerialPrintf("BLE KISS TX -> LoRa: %s\n", packet);
          sendPacket(packet);
        } else {
          logSerialPrintf(uiText("BLE KISS: AX.25-Frame konnte nicht dekodiert werden (%u Bytes)\n",
                                 "BLE KISS: Could not decode AX.25 frame (%u bytes)\n"),
                        (unsigned)(frameLen - 1));
        }
      }
      inFrame = true; escaped = false; frameLen = 0;
      continue;
    }
    if (!inFrame) continue;
    if (escaped) {
      if (b == 0xDC) b = 0xC0;
      else if (b == 0xDD) b = 0xDB;
      else { escaped = false; continue; }
      escaped = false;
    } else if (b == 0xDB) { escaped = true; continue; }
    if (frameLen < sizeof(frame)) frame[frameLen++] = b;
    else { inFrame = false; frameLen = 0; }
  }
}

void notifyBleKiss(const uint8_t *rawPacket, size_t rawLength) {
#if TDECK_LEGACY_BLE_API
  if (!bleConnected || !bleTxCharacteristic || rawLength <= 3) return;
#else
  if (!bleConnected || !bleTxCharacteristic || rawLength <= 3) return;
#endif
  size_t start = rawPacket[0] == '<' && rawPacket[1] == 0xFF && rawPacket[2] == 0x01 ? 3 : 0;
  uint8_t kiss[512]; size_t out = 0;
  kiss[out++] = 0xC0; kiss[out++] = 0x00;
  for (size_t i = start; i < rawLength && out < sizeof(kiss) - 3; ++i) {
    if (rawPacket[i] == 0xC0) { kiss[out++] = 0xDB; kiss[out++] = 0xDC; }
    else if (rawPacket[i] == 0xDB) { kiss[out++] = 0xDB; kiss[out++] = 0xDD; }
    else kiss[out++] = rawPacket[i];
  }
  kiss[out++] = 0xC0;
  for (size_t i = 0; i < out; i += 20) {
    size_t chunk = min((size_t)20, out - i);
#if TDECK_LEGACY_BLE_API
    bleTxCharacteristic->setValue(kiss + i, chunk);
    bleTxCharacteristic->notify();
#else
    bleTxCharacteristic.setValue(kiss + i, chunk);
    bleTxCharacteristic.notify();
#endif
  }
}

void applyWifiMode() {
  stopAprsIs();
  aprsIsReconnectAt = 0;
  lastWifiStatus = -1;
  if (webServerStarted) {
    webServer.stop();
    webServerStarted = false;
  }
  WiFi.disconnect(false, false);
  WiFi.mode(WIFI_OFF);
  if (wifiMode != WIRELESS_BLUETOOTH) stopBleTnc();
  if (wifiMode == WLAN_OFF) {
    logSerialPrintln(uiText("WLAN ausgeschaltet", "Wi-Fi disabled"));
  } else if (wifiMode == WIRELESS_BLUETOOTH) {
    WiFi.mode(WIFI_OFF);
    startBleTnc();
  } else if (!wifiSsid[0]) {
    logSerialPrintln(uiText("WLAN nicht gestartet: SSID fehlt", "Wi-Fi not started: SSID is missing"));
  } else if (wifiMode == WLAN_AP) {
    if (strlen(wifiPassword) < 8) {
      logSerialPrintln(uiText("WLAN-AP nicht gestartet: Passwort muss mindestens 8 Zeichen haben",
                              "Wi-Fi AP not started: password must be at least 8 characters"));
    } else {
      WiFi.mode(WIFI_AP);
      if (WiFi.softAP(wifiSsid, wifiPassword)) {
        logSerialPrintf(uiText("WLAN-AP '%s' aktiv | IP %s\n", "Wi-Fi AP '%s' active | IP %s\n"), wifiSsid, WiFi.softAPIP().toString().c_str());
      } else {
        logSerialPrintln(uiText("WLAN-AP konnte nicht gestartet werden", "Could not start Wi-Fi AP"));
        WiFi.mode(WIFI_OFF);
      }
    }
  } else if (wifiMode == WLAN_CLIENT) {
    WiFi.mode(WIFI_STA);
    WiFi.setAutoReconnect(true);
    WiFi.begin(wifiSsid, wifiPassword);
    logSerialPrintf(uiText("WLAN-Client verbindet mit '%s'\n", "Wi-Fi client connecting to '%s'\n"), wifiSsid);
  }
  uiDirty = true;
}

void startSettingEdit() {
  editMode = true;
  switch (settingsSelection) {
    case 0: strncpy(editBuffer, myCallsign, sizeof(editBuffer)); editLimit = 9; break;
    case 1: editBuffer[0] = stationSymbol; editBuffer[1] = 0; editLimit = 1; break;
    case 2: strncpy(editBuffer, stationComment, sizeof(editBuffer)); editLimit = sizeof(stationComment) - 1; break;
    case 3: strncpy(editBuffer, stationStatus, sizeof(editBuffer)); editLimit = sizeof(stationStatus) - 1; break;
    case 30:
      if (manualLatitudeSet) snprintf(editBuffer, sizeof(editBuffer), "%.8f", manualLatitude);
      else editBuffer[0] = 0;
      editLimit = 15;
      break;
    case 31:
      if (manualLongitudeSet) snprintf(editBuffer, sizeof(editBuffer), "%.8f", manualLongitude);
      else editBuffer[0] = 0;
      editLimit = 15;
      break;
    case 32: snprintf(editBuffer, sizeof(editBuffer), "%u", statusBeaconInterval); editLimit = 3; break;
    case 5: snprintf(editBuffer, sizeof(editBuffer), "%u", smartSlowRateMin); editLimit = 3; break;
    case 6: snprintf(editBuffer, sizeof(editBuffer), "%u", smartFastRateSec); editLimit = 3; break;
    case 7: snprintf(editBuffer, sizeof(editBuffer), "%u", smartLowSpeedKmh); editLimit = 3; break;
    case 8: snprintf(editBuffer, sizeof(editBuffer), "%u", smartHighSpeedKmh); editLimit = 3; break;
    case 9: snprintf(editBuffer, sizeof(editBuffer), "%u", smartTurnAngleDeg); editLimit = 3; break;
    case 10: snprintf(editBuffer, sizeof(editBuffer), "%u", smartTurnSlope); editLimit = 3; break;
    case 11: snprintf(editBuffer, sizeof(editBuffer), "%u", smartTurnTimeSec); editLimit = 3; break;
    case 20: strncpy(editBuffer, wifiSsid, sizeof(editBuffer)); editLimit = 32; break;
    case 21: strncpy(editBuffer, wifiPassword, sizeof(editBuffer)); editLimit = 63; break;
    case 25: strncpy(editBuffer, aprsIsServer, sizeof(editBuffer)); editLimit = sizeof(aprsIsServer) - 1; break;
    case 26: strncpy(editBuffer, aprsIsPasscode, sizeof(editBuffer)); editLimit = 5; break;
    case 27: snprintf(editBuffer, sizeof(editBuffer), "%u", aprsIsRadiusKm); editLimit = 3; break;
  }
  editBuffer[sizeof(editBuffer) - 1] = 0;
  uiDirty = true;
}

char presetSymbolCode(uint8_t setting) {
  static const char codes[] = { '$', '>', 'v', 'k', '[', 'F', 's' };
  if (setting < FIRST_SYMBOL_PRESET || setting >= WIFI_MODE_SETTING) return 0;
  return codes[setting - FIRST_SYMBOL_PRESET];
}

void activateSetting() {
  if (settingsSelection == LANGUAGE_SETTING) {
    languageEnglish = !languageEnglish;
    uiNotice[0] = 0;
    saveSettings();
    uiDirty = true;
  } else if (settingsSelection == 29) {
    manualPositionEnabled = !manualPositionEnabled;
    applyPositionSource();
    stopAprsIs();
    aprsIsReconnectAt = 0;
    aprsIsFilterLat = 999.0;
    lastBeacon = 0;
    lastBeaconCourseValid = false;
    saveSettings();
    if (manualPositionEnabled && !manualPositionValid()) showUiNotice(uiText("Latitude/Longitude eingeben", "Enter latitude/longitude"));
    uiDirty = true;
  } else if (settingsSelection == 4) {
    smartBeaconEnabled = !smartBeaconEnabled;
    saveSettings();
    uiDirty = true;
  } else if (settingsSelection >= FIRST_SYMBOL_PRESET && settingsSelection < WIFI_MODE_SETTING) {
    stationSymbol = presetSymbolCode(settingsSelection);
    saveSettings();
    logSerialPrintf(uiText("APRS-Symbol gesetzt: /%c\n", "APRS symbol set: /%c\n"), stationSymbol);
    uiDirty = true;
  } else if (settingsSelection == WIFI_MODE_SETTING) {
    if (wifiMode == WLAN_CLIENT) wifiMode = WLAN_AP;
    else if (wifiMode == WLAN_AP) wifiMode = WLAN_OFF;
    else if (wifiMode == WLAN_OFF) wifiMode = WIRELESS_BLUETOOTH;
    else wifiMode = WLAN_CLIENT;
    saveSettings();
    applyWifiMode();
  } else if (settingsSelection == 22) {
    messageToneEnabled = !messageToneEnabled;
    if (!messageToneEnabled && audioReady) {
      messageBeepActive = false;
      const int16_t silence[64] = {};
      audioI2S.write(silence, sizeof(silence));
    }
    saveSettings();
    uiDirty = true;
  } else if (settingsSelection == 23) {
    batteryStatusEnabled = !batteryStatusEnabled;
    saveSettings();
    uiDirty = true;
  } else if (settingsSelection == APRSIS_SETTING) {
    aprsIsEnabled = !aprsIsEnabled;
    saveSettings();
    if (!aprsIsEnabled) stopAprsIs();
    aprsIsReconnectAt = 0;
    logSerialPrintf(uiText("APRS-IS %s\n", "APRS-IS %s\n"),
                    aprsIsEnabled ? uiText("aktiviert", "enabled") : uiText("deaktiviert", "disabled"));
    uiDirty = true;
  } else if (settingsSelection == KEY_LOCK_SETTING) {
    if (keyLockTimeoutSeconds == 0) keyLockTimeoutSeconds = 10;
    else if (keyLockTimeoutSeconds == 10) keyLockTimeoutSeconds = 20;
    else if (keyLockTimeoutSeconds == 20) keyLockTimeoutSeconds = 30;
    else if (keyLockTimeoutSeconds == 30) keyLockTimeoutSeconds = 60;
    else keyLockTimeoutSeconds = 0;
    keyboardLocked = false;
    keyLockSequenceStage = 0;
    lastPhysicalInputAt = millis();
    saveSettings();
    uiDirty = true;
  } else {
    startSettingEdit();
  }
}

void activateSelectedSetting() {
  if (currentPage == 3) settingsSelection = MAIN_SETTING_ITEMS[settingsMenuSelection];
  else if (currentPage == 4) {
    if (detailsSelection < 14) {
      settingsSelection = 5 + detailsSelection;
      activateSetting();
      return;
    }
    if (detailsSelection == 14) beaconSpeedEnabled = !beaconSpeedEnabled;
    else if (detailsSelection == 15) beaconAltitudeEnabled = !beaconAltitudeEnabled;
    else if (detailsSelection == 16) positionPrecision = (positionPrecision + 1) % 5;
    else if (detailsSelection == 17) aprsIsBeaconEnabled = !aprsIsBeaconEnabled;
    else if (detailsSelection == 21) aprsIsRxGateEnabled = !aprsIsRxGateEnabled;
    else {
      settingsSelection = 25 + detailsSelection - 18;
      startSettingEdit();
      return;
    }
    saveSettings();
    uiDirty = true;
    return;
  }
  activateSetting();
}

void commitEdit() {
  if (currentPage == 3 || currentPage == 4) {
    switch (settingsSelection) {
      case 0: if (strlen(editBuffer) >= 3) strncpy(myCallsign, editBuffer, sizeof(myCallsign)); break;
      case 1: if (editBuffer[0]) stationSymbol = editBuffer[0]; break;
      case 2: strncpy(stationComment, editBuffer, sizeof(stationComment) - 1); stationComment[sizeof(stationComment) - 1] = 0; break;
      case 3: strncpy(stationStatus, editBuffer, sizeof(stationStatus) - 1); stationStatus[sizeof(stationStatus) - 1] = 0; break;
      case 30: {
        double coordinate;
        if (!editBuffer[0]) { manualLatitudeSet = false; manualLatitude = 0.0; }
        else if (parseDecimalDegrees(editBuffer, -90.0, 90.0, coordinate)) {
          manualLatitude = coordinate; manualLatitudeSet = true;
        } else showUiNotice(uiText("Latitude ungueltig: -90 bis 90", "Invalid latitude: -90 to 90"));
        break;
      }
      case 31: {
        double coordinate;
        if (!editBuffer[0]) { manualLongitudeSet = false; manualLongitude = 0.0; }
        else if (parseDecimalDegrees(editBuffer, -180.0, 180.0, coordinate)) {
          manualLongitude = coordinate; manualLongitudeSet = true;
        } else showUiNotice(uiText("Longitude ungueltig: -180 bis 180", "Invalid longitude: -180 to 180"));
        break;
      }
      case 32: statusBeaconInterval = constrain(atoi(editBuffer), 1, 100); break;
      case 5: smartSlowRateMin = constrain(atoi(editBuffer), 1, 100); break;
      case 6: smartFastRateSec = constrain(atoi(editBuffer), 10, 180); break;
      case 7: smartLowSpeedKmh = constrain(atoi(editBuffer), 2, 30); break;
      case 8: smartHighSpeedKmh = constrain(atoi(editBuffer), 3, 90); break;
      case 9: smartTurnAngleDeg = constrain(atoi(editBuffer), 5, 90); break;
      case 10: smartTurnSlope = constrain(atoi(editBuffer), 1, 255); break;
      case 11: smartTurnTimeSec = constrain(atoi(editBuffer), 30, 180); break;
      case 20: strncpy(wifiSsid, editBuffer, sizeof(wifiSsid) - 1); wifiSsid[sizeof(wifiSsid) - 1] = 0; break;
      case 21: strncpy(wifiPassword, editBuffer, sizeof(wifiPassword) - 1); wifiPassword[sizeof(wifiPassword) - 1] = 0; break;
      case 25: {
        bool valid = editBuffer[0] != 0;
        for (size_t i = 0; valid && editBuffer[i]; ++i)
          if (!isalnum((unsigned char)editBuffer[i]) && editBuffer[i] != '-' && editBuffer[i] != '.') valid = false;
        if (valid) { strncpy(aprsIsServer, editBuffer, sizeof(aprsIsServer) - 1); aprsIsServer[sizeof(aprsIsServer) - 1] = 0; }
        break;
      }
      case 26: {
        bool valid = true;
        for (size_t i = 0; editBuffer[i]; ++i) if (!isdigit((unsigned char)editBuffer[i])) valid = false;
        if (valid) { strncpy(aprsIsPasscode, editBuffer, sizeof(aprsIsPasscode) - 1); aprsIsPasscode[sizeof(aprsIsPasscode) - 1] = 0; }
        break;
      }
      case 27: aprsIsRadiusKm = constrain(atoi(editBuffer), 1, 100); break;
    }
    if (smartHighSpeedKmh <= smartLowSpeedKmh)
      smartHighSpeedKmh = min((uint16_t)90, (uint16_t)(smartLowSpeedKmh + 1));
    if (smartFastRateSec >= smartSlowRateMin * 60)
      smartFastRateSec = max((uint16_t)10, (uint16_t)(smartSlowRateMin * 60 - 1));
    saveSettings();
    if ((settingsSelection == 30 || settingsSelection == 31) && manualPositionEnabled) {
      stopAprsIs();
      aprsIsReconnectAt = 0;
      aprsIsFilterLat = 999.0;
      lastBeacon = 0;
      lastBeaconCourseValid = false;
    }
    if (settingsSelection == 20 || settingsSelection == 21) applyWifiMode();
    if (settingsSelection == 0) {
      stopAprsIs();
      aprsIsReconnectAt = 0;
    }
    if (settingsSelection >= 25 && settingsSelection <= 27) {
      stopAprsIs();
      aprsIsReconnectAt = 0;
    }
  }
  editMode = false; uiDirty = true;
}

bool transmitMessage(const char *target, const char *body) {
  if (!target[0] || !body[0]) { logSerialPrintln(uiText("Ziel und Nachricht benoetigt.", "Recipient and message are required.")); return false; }
  char padded[10]; memset(padded, ' ', 9); padded[9] = 0;
  memcpy(padded, target, min(strlen(target), (size_t)9));
  char id[8]; snprintf(id, sizeof(id), "%u", nextMessageId++);
  char text[150]; snprintf(text, sizeof(text), "%s{%s", body, id);
  char packet[220]; snprintf(packet, sizeof(packet), "%s>%s,%s::%s:%s", myCallsign, APRS_TO_CALL, APRS_PATH, padded, text);
  storeMessage(target, text, true, currentGpsTimestamp());
  return sendPacket(packet);
}



void appendJsonString(String &out, const char *value) {
  out += '"';
  while (*value) {
    uint8_t c = (uint8_t)*value++;
    if (c == '"') out += "\\\"";
    else if (c == '\\') out += "\\\\";
    else if (c == '\n') out += "\\n";
    else if (c == '\r') out += "\\r";
    else if (c == '\t') out += "\\t";
    else if (c < 0x20) out += ' ';
    else out += (char)c;
  }
  out += '"';
}

void sendWebError(int statusCode, const char *german, const char *english) {
  String response = "{\"error\":";
  appendJsonString(response, uiText(german, english));
  response += '}';
  webServer.send(statusCode, "application/json; charset=utf-8", response);
}

void handleWebState() {
  String json;
  json.reserve(50000);
  json += "{\"callsign\":"; appendJsonString(json, myCallsign);
  json += ",\"languageEnglish\":"; json += languageEnglish ? "true" : "false";
  bool fix = currentPositionValid();
  json += ",\"positionModeManual\":"; json += manualPositionEnabled ? "true" : "false";
  json += ",\"manualLatitudeSet\":"; json += manualLatitudeSet ? "true" : "false";
  json += ",\"manualLongitudeSet\":"; json += manualLongitudeSet ? "true" : "false";
  json += ",\"manualLatitude\":"; json += manualLatitudeSet ? String(manualLatitude, 8) : "null";
  json += ",\"manualLongitude\":"; json += manualLongitudeSet ? String(manualLongitude, 8) : "null";
  json += ",\"fix\":"; json += fix ? "true" : "false";
  json += ",\"lat\":"; json += fix ? String(currentLatitude(), 6) : "0";
  json += ",\"lon\":"; json += fix ? String(currentLongitude(), 6) : "0";
  json += ",\"satellites\":"; json += !manualPositionEnabled && gps.satellites.isValid() ? String(gps.satellites.value()) : "0";
  json += ",\"toneEnabled\":"; json += messageToneEnabled ? "true" : "false";
  json += ",\"batteryValid\":"; json += batteryReadingValid ? "true" : "false";
  json += ",\"batteryVoltage\":"; json += batteryReadingValid ? String(batteryVoltage, 2) : "null";
  json += ",\"batteryPercent\":"; json += batteryReadingValid ? String(batteryPercent) : "null";
  json += ",\"batteryStatusEnabled\":"; json += batteryStatusEnabled ? "true" : "false";
  json += ",\"smartBeaconEnabled\":"; json += smartBeaconEnabled ? "true" : "false";
  json += ",\"smartSlowRateMin\":"; json += smartSlowRateMin;
  json += ",\"smartFastRateSec\":"; json += smartFastRateSec;
  json += ",\"smartLowSpeedKmh\":"; json += smartLowSpeedKmh;
  json += ",\"smartHighSpeedKmh\":"; json += smartHighSpeedKmh;
  json += ",\"smartTurnAngleDeg\":"; json += smartTurnAngleDeg;
  json += ",\"smartTurnSlope\":"; json += smartTurnSlope;
  json += ",\"smartTurnTimeSec\":"; json += smartTurnTimeSec;
  json += ",\"aprsIsEnabled\":"; json += aprsIsEnabled ? "true" : "false";
  json += ",\"aprsIsBeaconEnabled\":"; json += aprsIsBeaconEnabled ? "true" : "false";
  json += ",\"aprsIsRxGateEnabled\":"; json += aprsIsRxGateEnabled ? "true" : "false";
  json += ",\"aprsIsServer\":"; appendJsonString(json, aprsIsServer);
  json += ",\"aprsIsPasscodeSet\":"; json += aprsIsPasscode[0] ? "true" : "false";
  json += ",\"aprsIsRadiusKm\":"; json += aprsIsRadiusKm;
  json += ",\"aprsIsConnected\":"; json += aprsIsClient.connected() ? "true" : "false";
  json += ",\"wifiMode\":"; json += wifiMode;
  IPAddress ip = wifiMode == WLAN_AP ? WiFi.softAPIP() : WiFi.localIP();
  json += ",\"ip\":"; appendJsonString(json, ip.toString().c_str());
  json += ",\"stations\":[";
  int stationOrder[MAX_STATIONS];
  getStationOrderNewestFirst(stationOrder);
  for (int rank = 0; rank < stationCount; ++rank) {
    int i = stationOrder[rank];
    if (rank) json += ',';
    json += "{\"call\":"; appendJsonString(json, stations[i].call);
    json += ",\"index\":"; json += i;
    json += ",\"beaconText\":"; appendJsonString(json, stations[i].beaconText);
    json += ",\"statusText\":"; appendJsonString(json, stations[i].statusText);
    json += ",\"timestamp\":"; json += stations[i].timestamp ? String(stations[i].timestamp) : "null";
    json += ",\"lat\":"; json += stations[i].hasPos ? String(stations[i].lat, 6) : "null";
    json += ",\"lon\":"; json += stations[i].hasPos ? String(stations[i].lon, 6) : "null";
    json += ",\"distanceKm\":";
    if (fix && stations[i].hasPos) {
      double km = TinyGPSPlus::distanceBetween(currentLatitude(), currentLongitude(), stations[i].lat, stations[i].lon) / 1000.0;
      json += String(km, 2);
      double bearing = TinyGPSPlus::courseTo(currentLatitude(), currentLongitude(), stations[i].lat, stations[i].lon);
      json += ",\"bearingDeg\":"; json += String(bearing, 1);
    } else {
      json += "null,\"bearingDeg\":null";
    }
    json += '}';
  }
  json += "],\"messages\":[";
  for (int i = 0; i < messageCount; ++i) {
    if (i) json += ',';
    char visibleText[100]; copyMessageTextForDisplay(messages[i].text, visibleText, sizeof(visibleText));
    json += "{\"from\":"; appendJsonString(json, messages[i].from);
    json += ",\"index\":"; json += i;
    json += ",\"timestamp\":"; json += messages[i].timestamp ? String(messages[i].timestamp) : "null";
    json += ",\"text\":"; appendJsonString(json, visibleText);
    json += ",\"outgoing\":"; json += messages[i].outgoing ? "true" : "false";
    json += ",\"acked\":"; json += messages[i].acked ? "true" : "false";
    json += '}';
  }
  json += "]}";
  webServer.sendHeader("Cache-Control", "no-store");
  webServer.send(200, "application/json; charset=utf-8", json);
}

void handleWebSend() {
  wakeDisplay();
  String target = webServer.arg("to");
  String body = webServer.arg("text");
  target.trim(); target.toUpperCase(); body.trim();
  bool validCall = target.length() >= 1 && target.length() <= 9;
  for (size_t i = 0; validCall && i < target.length(); ++i) {
    char c = target[i];
    if (!isalnum((unsigned char)c) && c != '-') validCall = false;
  }
  bool validText = body.length() > 0 && body.length() <= 100;
  for (size_t i = 0; validText && i < body.length(); ++i) {
    uint8_t c = (uint8_t)body[i];
    if (c < 0x20 || c == 0x7F) validText = false;
  }
  if (!validCall || !validText) {
    sendWebError(400, "Rufzeichen oder Nachricht ungueltig (max. 100 Zeichen).", "Invalid callsign or message (max 100 characters).");
    return;
  }
  bool sent = transmitMessage(target.c_str(), body.c_str());
  if (!sent) {
    sendWebError(503, "Funkuebertragung fehlgeschlagen.", "Radio transmission failed.");
    return;
  }
  webServer.send(200, "application/json; charset=utf-8", "{\"ok\":true}");
}

bool parseWebInt(const String &value, int minimum, int maximum, int &result) {
  if (!value.length()) return false;
  for (size_t i = 0; i < value.length(); ++i) if (!isDigit(value[i])) return false;
  long parsed = value.toInt();
  if (parsed < minimum || parsed > maximum) return false;
  result = (int)parsed;
  return true;
}

void handleWebSettings() {
  wakeDisplay();
  String positionMode = webServer.arg("positionModeManual");
  String manualLatText = webServer.arg("manualLatitude");
  String manualLonText = webServer.arg("manualLongitude");
  manualLatText.trim();
  manualLonText.trim();
  bool manualMode = positionMode == "1";
  double parsedManualLat = manualLatitude, parsedManualLon = manualLongitude;
  bool manualLatProvided = manualLatText.length() > 0;
  bool manualLonProvided = manualLonText.length() > 0;
  bool manualLatValid = !manualLatProvided || parseDecimalDegrees(manualLatText.c_str(), -90.0, 90.0, parsedManualLat);
  bool manualLonValid = !manualLonProvided || parseDecimalDegrees(manualLonText.c_str(), -180.0, 180.0, parsedManualLon);
  String sbEnabled = webServer.arg("smartBeaconEnabled");
  String isEnabled = webServer.arg("aprsIsEnabled");
  String isBeaconEnabled = webServer.arg("aprsIsBeaconEnabled");
  String isRxGateEnabled = webServer.arg("aprsIsRxGateEnabled");
  String host = webServer.arg("aprsIsServer");
  String passcode = webServer.arg("aprsIsPasscode");
  String clearPasscode = webServer.arg("clearPasscode");
  host.trim();
  if ((positionMode != "0" && positionMode != "1") || !manualLatValid || !manualLonValid ||
      (manualMode && (!manualLatProvided || !manualLonProvided))) {
    sendWebError(400, "Manuelle Position benoetigt Dezimalgrad: Latitude -90 bis 90, Longitude -180 bis 180.", "Manual position requires decimal degrees: latitude -90 to 90, longitude -180 to 180.");
    return;
  }
  if ((sbEnabled != "0" && sbEnabled != "1") ||
      (isEnabled != "0" && isEnabled != "1") ||
      (isBeaconEnabled != "0" && isBeaconEnabled != "1") ||
      (isRxGateEnabled != "0" && isRxGateEnabled != "1")) {
    sendWebError(400, "Schalterwert ungueltig.", "Invalid switch value.");
    return;
  }

  int slow, fast, low, high, angle, slope, turnTime, radius;
  bool numericValid = parseWebInt(webServer.arg("smartSlowRateMin"), 1, 100, slow) &&
      parseWebInt(webServer.arg("smartFastRateSec"), 10, 180, fast) &&
      parseWebInt(webServer.arg("smartLowSpeedKmh"), 2, 30, low) &&
      parseWebInt(webServer.arg("smartHighSpeedKmh"), 3, 90, high) &&
      parseWebInt(webServer.arg("smartTurnAngleDeg"), 5, 90, angle) &&
      parseWebInt(webServer.arg("smartTurnSlope"), 1, 255, slope) &&
      parseWebInt(webServer.arg("smartTurnTimeSec"), 30, 180, turnTime) &&
      parseWebInt(webServer.arg("aprsIsRadiusKm"), 1, 100, radius);
  bool hostValid = host.length() > 0 && host.length() < sizeof(aprsIsServer);
  for (size_t i = 0; hostValid && i < host.length(); ++i)
    if (!isalnum((unsigned char)host[i]) && host[i] != '-' && host[i] != '.') hostValid = false;
  bool passcodeValid = passcode.length() <= 5;
  for (size_t i = 0; passcodeValid && i < passcode.length(); ++i)
    if (!isDigit(passcode[i])) passcodeValid = false;
  if (!numericValid || high <= low || fast >= slow * 60 || !hostValid || !passcodeValid ||
      (clearPasscode != "0" && clearPasscode != "1")) {
    sendWebError(400, "Einstellungen pruefen: Wertebereiche, High > Low, Fast < Slow und gueltiger Server/Passcode.",
      "Check settings: value ranges, high > low, fast < slow, and valid server/passcode.");
    return;
  }

  bool positionSourceChanged = manualPositionEnabled != manualMode;
  bool manualCoordinatesChanged = manualMode &&
      ((manualLatitudeSet != manualLatProvided) || (manualLongitudeSet != manualLonProvided) ||
       (manualLatProvided && fabs(manualLatitude - parsedManualLat) > 0.00000001) ||
       (manualLonProvided && fabs(manualLongitude - parsedManualLon) > 0.00000001));
  bool reconnectAprsIs = positionSourceChanged || manualCoordinatesChanged || aprsIsEnabled != (isEnabled == "1") || strcmp(aprsIsServer, host.c_str()) != 0 ||
      radius != aprsIsRadiusKm || (clearPasscode == "1" && aprsIsPasscode[0]) ||
      (passcode.length() && passcode != aprsIsPasscode);
  manualPositionEnabled = manualMode;
  manualLatitudeSet = manualLatProvided;
  manualLongitudeSet = manualLonProvided;
  if (manualLatProvided) manualLatitude = parsedManualLat;
  if (manualLonProvided) manualLongitude = parsedManualLon;
  smartBeaconEnabled = sbEnabled == "1";
  smartSlowRateMin = slow;
  smartFastRateSec = fast;
  smartLowSpeedKmh = low;
  smartHighSpeedKmh = high;
  smartTurnAngleDeg = angle;
  smartTurnSlope = slope;
  smartTurnTimeSec = turnTime;
  aprsIsEnabled = isEnabled == "1";
  aprsIsBeaconEnabled = isBeaconEnabled == "1";
  aprsIsRxGateEnabled = isRxGateEnabled == "1";
  strncpy(aprsIsServer, host.c_str(), sizeof(aprsIsServer) - 1);
  aprsIsServer[sizeof(aprsIsServer) - 1] = 0;
  if (clearPasscode == "1") aprsIsPasscode[0] = 0;
  else if (passcode.length()) {
    strncpy(aprsIsPasscode, passcode.c_str(), sizeof(aprsIsPasscode) - 1);
    aprsIsPasscode[sizeof(aprsIsPasscode) - 1] = 0;
  }
  aprsIsRadiusKm = radius;
  saveSettings();
  if (positionSourceChanged || manualCoordinatesChanged) {
    if (positionSourceChanged) applyPositionSource();
    lastBeacon = 0;
    lastBeaconCourseValid = false;
    aprsIsFilterLat = 999.0;
  }
  if (reconnectAprsIs) {
    stopAprsIs();
    aprsIsReconnectAt = 0;
  }
  uiDirty = true;
  webServer.send(200, "application/json; charset=utf-8", "{\"ok\":true}");
}

void handleWebTone() {
  wakeDisplay();
  String enabled = webServer.arg("enabled");
  if (enabled != "0" && enabled != "1") {
    sendWebError(400, "enabled muss 0 oder 1 sein.", "enabled must be 0 or 1.");
    return;
  }
  messageToneEnabled = enabled == "1";
  if (!messageToneEnabled && audioReady) {
    messageBeepActive = false;
    const int16_t silence[64] = {};
    audioI2S.write(silence, sizeof(silence));
  }
  saveSettings();
  uiDirty = true;
  webServer.send(200, "application/json; charset=utf-8", "{\"ok\":true}");
}

void handleWebBatteryStatus() {
  wakeDisplay();
  String enabled = webServer.arg("enabled");
  if (enabled != "0" && enabled != "1") {
    sendWebError(400, "enabled muss 0 oder 1 sein.", "enabled must be 0 or 1.");
    return;
  }
  batteryStatusEnabled = enabled == "1";
  saveSettings();
  uiDirty = true;
  webServer.send(200, "application/json; charset=utf-8", "{\"ok\":true}");
}

void handleWebDeleteMessage() {
  wakeDisplay();
  String value = webServer.arg("index");
  bool validIndex = value.length() > 0;
  for (size_t i = 0; i < value.length(); ++i) if (!isDigit(value[i])) validIndex = false;
  if (!validIndex) {
    sendWebError(400, "Nachrichtenindex fehlt.", "Message index is missing.");
    return;
  }
  int index = value.toInt();
  if (index < 0 || index >= messageCount || !deleteMessageAt((uint8_t)index)) {
    sendWebError(404, "Nachricht nicht gefunden.", "Message not found.");
    return;
  }
  webServer.send(200, "application/json; charset=utf-8", "{\"ok\":true}");
}

void handleWebDeleteStation() {
  wakeDisplay();
  String value = webServer.arg("index");
  bool validIndex = value.length() > 0;
  for (size_t i = 0; i < value.length(); ++i) if (!isDigit(value[i])) validIndex = false;
  if (!validIndex) {
    sendWebError(400, "Stationsindex fehlt.", "Station index is missing.");
    return;
  }
  int index = value.toInt();
  if (index < 0 || index >= stationCount || !deleteStationAt((uint8_t)index)) {
    sendWebError(404, "Station nicht gefunden.", "Station not found.");
    return;
  }
  webServer.send(200, "application/json; charset=utf-8", "{\"ok\":true}");
}

void configureWebRoutes() {
  if (webRoutesConfigured) return;
  webServer.on("/", HTTP_GET, []() { webServer.send_P(200, "text/html; charset=utf-8", WEB_PAGE); });
  webServer.on("/api/state", HTTP_GET, handleWebState);
  webServer.on("/api/send", HTTP_POST, handleWebSend);
  webServer.on("/api/settings", HTTP_POST, handleWebSettings);
  webServer.on("/api/tone", HTTP_POST, handleWebTone);
  webServer.on("/api/battery-status", HTTP_POST, handleWebBatteryStatus);
  webServer.on("/api/message/delete", HTTP_POST, handleWebDeleteMessage);
  webServer.on("/api/station/delete", HTTP_POST, handleWebDeleteStation);
  webServer.onNotFound([]() { webServer.send(404, "text/plain; charset=utf-8", uiText("Nicht gefunden", "Not found")); });
  webRoutesConfigured = true;
}

void serviceWebServer() {
  bool networkReady = (wifiMode == WLAN_AP && WiFi.getMode() == WIFI_AP) ||
                      (wifiMode == WLAN_CLIENT && WiFi.status() == WL_CONNECTED);
  if (networkReady && !webServerStarted) {
    webServer.begin();
    webServerStarted = true;
    IPAddress ip = wifiMode == WLAN_AP ? WiFi.softAPIP() : WiFi.localIP();
    logSerialPrintf(uiText("APRS-Webseite: http://%s/\n", "APRS website: http://%s/\n"), ip.toString().c_str());
  }
  if (webServerStarted) webServer.handleClient();
}

void stopAprsIs() {
  bool wasConnected = aprsIsClient.connected();
  if (wasConnected) {
    aprsIsClient.stop();
    logSerialPrintln(uiText("APRS-IS Verbindung getrennt", "APRS-IS disconnected"));
  }
  aprsIsRxLength = 0;
  aprsIsDiscardLine = false;
  aprsIsFilterLat = 999.0;
  if (wasConnected && (currentPage == 3 || currentPage == 4)) uiDirty = true;
}

bool sendAprsIsLine(const char *line) {
  if (!aprsIsEnabled || wifiMode != WLAN_CLIENT || !aprsIsClient.connected()) return false;
  if (!aprsIsPasscode[0]) {
    static bool warnedReceiveOnly = false;
    if (!warnedReceiveOnly) {
      logSerialPrintln(uiText("APRS-IS: ohne Passcode bleibt der Client empfangsbereit; Senden ist gesperrt",
                              "APRS-IS: receive is available without a passcode; transmitting is disabled"));
      warnedReceiveOnly = true;
    }
    return false;
  }
  if (strlen(line) > 510) return false;
  aprsIsClient.print(line);
  aprsIsClient.print("\r\n");
  return true;
}

bool sendOwnPacketToAprsIs(const char *packet) {
  const char *gt = strchr(packet, '>');
  const char *colon = strchr(packet, ':');
  if (!gt || !colon || gt > colon || (size_t)(gt - packet) >= 16) return false;
  char source[16];
  memcpy(source, packet, gt - packet);
  source[gt - packet] = 0;
  if (strcasecmp(source, myCallsign) != 0) return false;
  // APRS-IS forwarding of position beacons and status is an independent opt-in.
  // Keep message/ACK traffic available whenever the APRS-IS connection is enabled.
  const char *information = colon + 1;
  bool isBeacon = *information == '=' || *information == '!' || *information == '/' ||
                  *information == '@' || *information == '>';
  if (isBeacon && !aprsIsBeaconEnabled) {
    logSerialPrintln(uiText("APRS-IS: Positionsbake/Status nicht gesendet (\"Bake auch senden\" ist aus)",
                            "APRS-IS: position beacon/status not sent (\"Send beacon\" is off)"));
    return false;
  }
  const char *destinationEnd = gt + 1;
  while (destinationEnd < colon && *destinationEnd != ',') ++destinationEnd;
  size_t destinationLength = destinationEnd - (gt + 1);
  if (!destinationLength || destinationLength > 9) return false;
  char line[513];
  int n = snprintf(line, sizeof(line), "%s>%.*s,TCPIP*:%s", myCallsign,
                   (int)destinationLength, gt + 1, colon + 1);
  if (n <= 0 || n >= (int)sizeof(line)) return false;
  if (sendAprsIsLine(line)) {
    logSerialPrintf(uiText("APRS-IS TX (%s): %s\n", "APRS-IS TX (%s): %s\n"),
                    isBeacon ? uiText("eigene Bake", "own beacon") : uiText("eigene Nachricht", "own message"), line);
    return true;
  }
  if (!aprsIsEnabled) logSerialPrintln(uiText("APRS-IS: nicht gesendet (Verbindung ausgeschaltet)", "APRS-IS: not sent (connection is disabled)"));
  else if (wifiMode != WLAN_CLIENT) logSerialPrintln(uiText("APRS-IS: nicht gesendet (Wireless muss auf Client stehen)", "APRS-IS: not sent (Wireless must be set to Client)"));
  else if (!aprsIsClient.connected()) logSerialPrintln(uiText("APRS-IS: nicht gesendet (Serververbindung fehlt)", "APRS-IS: not sent (server connection is unavailable)"));
  else if (!aprsIsPasscode[0]) logSerialPrintln(uiText("APRS-IS: nicht gesendet (Passcode fehlt; Empfang-only)", "APRS-IS: not sent (passcode missing; receive-only)"));
  else logSerialPrintln(uiText("APRS-IS: Senden fehlgeschlagen", "APRS-IS: transmission failed"));
  return false;
}

void forwardLoRaPacketToAprsIs(const char *source, const char *gt, const char *colon) {
  if (!aprsIsRxGateEnabled || !aprsIsEnabled || wifiMode != WLAN_CLIENT || !aprsIsClient.connected()) return;
  if (!source[0] || strcasecmp(source, myCallsign) == 0 || !gt || !colon || gt >= colon) return;
  const char *info = colon + 1;
  if (*info == '}') return; // Never re-gate an APRS third-party packet.
  char path[220];
  size_t pathLength = colon - (gt + 1);
  if (!pathLength || pathLength >= sizeof(path)) return;
  memcpy(path, gt + 1, pathLength);
  path[pathLength] = 0;
  for (size_t i = 0; path[i]; ++i) path[i] = toupper((unsigned char)path[i]);
  if (strstr(path, "TCPIP") || strstr(path, "TCPXX") || strstr(path, "NOGATE") ||
      strstr(path, "RFONLY") || strstr(path, ",Q")) return;
  char line[513];
  int n = snprintf(line, sizeof(line), "%s>%.*s,qAR,%s:%s", source,
                   (int)pathLength, gt + 1, myCallsign, info);
  if (n > 0 && n < (int)sizeof(line) && sendAprsIsLine(line))
    logSerialPrintf("APRS-IS TX (%s): %s\n", uiText("LoRa-Gateway", "LoRa gateway"), line);
}

void processAprsIsLine(char *line) {
  if (!line[0]) return;
  if (line[0] == '#') {
    logSerialPrintf("APRS-IS: %.110s\n", line);
    return;
  }
  const char *gt = strchr(line, '>');
  const char *colon = strchr(line, ':');
  if (!gt || !colon || gt >= colon || gt - line < 3 || gt - line >= 16) return;
  char source[16];
  memcpy(source, line, gt - line);
  source[gt - line] = 0;
  if (strcasecmp(source, myCallsign) == 0) return;

  char ownGate[28];
  snprintf(ownGate, sizeof(ownGate), "qAR,%s", myCallsign);
  if (strstr(gt + 1, ownGate) && strstr(gt + 1, ownGate) < colon) return;

  const char *info = colon + 1;
  double lat, lon;
  bool hasPosition = extractPosition(info, lat, lon);
  bool addressedToUs = false;
  if (info[0] == ':' && strlen(info) > 11 && info[10] == ':') {
    char target[10];
    memcpy(target, info + 1, 9); target[9] = 0;
    for (int i = 8; i >= 0 && target[i] == ' '; --i) target[i] = 0;
    addressedToUs = strcasecmp(target, myCallsign) == 0;
  }
  if (!hasPosition && !addressedToUs) return;
  showPacket(line, 0, 0.0f, true);
}

void serviceAprsIs() {
  bool isConnected = aprsIsClient.connected();
  if (isConnected != aprsIsUiConnected) {
    aprsIsUiConnected = isConnected;
    if (currentPage == 3 || currentPage == 4) uiDirty = true;
  }
  bool networkAvailable = aprsIsEnabled && wifiMode == WLAN_CLIENT && WiFi.status() == WL_CONNECTED;
  if (!networkAvailable) {
    if (aprsIsClient.connected()) stopAprsIs();
    return;
  }

  bool positionValid = currentPositionValid();
  if (aprsIsClient.connected() && positionValid && aprsIsFilterLat != 999.0) {
    double movedKm = TinyGPSPlus::distanceBetween(aprsIsFilterLat, aprsIsFilterLon,
                                                  currentLatitude(), currentLongitude()) / 1000.0;
    const double moveThresholdKm = 1.0;
    if (movedKm >= moveThresholdKm) {
      logSerialPrintln(uiText("APRS-IS Radiusfilter wird mit neuer Positionsquelle aktualisiert",
                              "APRS-IS radius filter is updating for the new position source"));
      stopAprsIs();
      aprsIsReconnectAt = 0;
    }
  }

  if (!aprsIsClient.connected()) {
    uint32_t now = millis();
    if ((int32_t)(now - aprsIsReconnectAt) < 0) return;
    aprsIsReconnectAt = now + 10000;
    if (!positionValid) {
      if (now - aprsIsLastStatusAt > 30000) {
        logSerialPrintln(uiText("APRS-IS wartet auf eine gueltige Positionsquelle fuer den Radiusfilter",
                                "APRS-IS waiting for a valid position source for the radius filter"));
        aprsIsLastStatusAt = now;
      }
      return;
    }
    logSerialPrintf(uiText("APRS-IS verbinde mit %s:14580\n", "APRS-IS connecting to %s:14580\n"), aprsIsServer);
    aprsIsClient.setConnectionTimeout(5000);
    if (!aprsIsClient.connect(aprsIsServer, 14580, 5000)) {
      logSerialPrintln(uiText("APRS-IS Verbindung fehlgeschlagen; neuer Versuch in 10 s",
                              "APRS-IS connection failed; retrying in 10 s"));
      return;
    }
    aprsIsClient.setNoDelay(true);
    aprsIsFilterLat = currentLatitude();
    aprsIsFilterLon = currentLongitude();
    char login[220];
    snprintf(login, sizeof(login), "user %s pass %s vers TDeckLoRa 1.0 filter r/%.5f/%.5f/%u",
             myCallsign, aprsIsPasscode[0] ? aprsIsPasscode : "-1",
             aprsIsFilterLat, aprsIsFilterLon, aprsIsRadiusKm);
    aprsIsClient.print(login);
    aprsIsClient.print("\r\n");
    aprsIsReconnectAt = millis() + 10000;
    logSerialPrintf(uiText("APRS-IS Anmeldung gesendet | Filter %u km | Passcode %s\n",
                           "APRS-IS login sent | Filter %u km | Passcode %s\n"),
                    aprsIsRadiusKm, aprsIsPasscode[0] ? uiText("gesetzt", "set") : "receive-only (-1)");
    if (currentPage == 3 || currentPage == 4) uiDirty = true;
  }

  uint16_t processed = 0;
  while (aprsIsClient.connected() && aprsIsClient.available() && processed++ < 160) {
    char c = (char)aprsIsClient.read();
    if (c == '\r') continue;
    if (c == '\n') {
      if (!aprsIsDiscardLine) {
        aprsIsRxLine[aprsIsRxLength] = 0;
        processAprsIsLine(aprsIsRxLine);
      }
      aprsIsRxLength = 0;
      aprsIsDiscardLine = false;
    } else if (aprsIsRxLength < sizeof(aprsIsRxLine) - 1) {
      if (!aprsIsDiscardLine) aprsIsRxLine[aprsIsRxLength++] = c;
    } else {
      aprsIsRxLength = 0;
      aprsIsDiscardLine = true;
    }
  }
}

void appendChar(char *dst, size_t cap, char c) {
  size_t n = strlen(dst);
  if (n + 1 < cap && isPrintable(c)) { dst[n] = c; dst[n + 1] = 0; }
}

void handleKey(char key) {
  if (key == 0) return;
  serviceKeyLock();
  wakeDisplay();
  if (keyboardLocked) {
    handleLockedKey(key);
    return;
  }
  lastPhysicalInputAt = millis();
  if (composeStage) {
    char *target = composeStage == 1 ? composeTo : composeText;
    size_t cap = composeStage == 1 ? sizeof(composeTo) : sizeof(composeText);
    if (key == '\r' || key == '\n') {
      if (composeStage == 1 && composeTo[0]) composeStage = 2;
      else if (composeStage == 2 && composeText[0]) {
        transmitMessage(composeTo, composeText); composeStage = 0;
        composeTo[0] = composeText[0] = 0;
      }
    } else if (key == '\b' || key == 127) {
      size_t n = strlen(target); if (n) target[n - 1] = 0;
    } else appendChar(target, cap, key);
    uiDirty = true; return;
  }
  if (editMode) {
    if (key == '\r' || key == '\n') commitEdit();
    else if (key == '\b' || key == 127) { size_t n = strlen(editBuffer); if (n) editBuffer[n - 1] = 0; }
    else appendChar(editBuffer, min((size_t)editLimit + 1, sizeof(editBuffer)), key);
    uiDirty = true; return;
  }
  if (currentPage == 0 && stationDetailsOpen && (key == 27 || key == '\b' || key == 127)) {
    stationDetailsOpen = false; uiDirty = true;
  } else if (key == '\r' || key == '\n') {
    if (currentPage == 0 && stationCount) { stationDetailsOpen = !stationDetailsOpen; uiDirty = true; }
    else if (currentPage == 2) { composeStage = 1; composeTo[0] = composeText[0] = 0; uiDirty = true; }
    else if (currentPage == 3 || currentPage == 4) activateSelectedSetting();
  } else if (currentPage == 2 && (key == 'm' || key == 'M')) {
    composeStage = 1; composeTo[0] = composeText[0] = 0; uiDirty = true;
  } else if (currentPage == 2 && (key == 'r' || key == 'R')) {
    startReplyToSelectedMessage();
  } else if (currentPage == 2 && (key == 'd' || key == 'D') && messageCount) {
    if (deleteMessageAt(messageCount - 1 - messageSelection)) showUiNotice(uiText("Nachricht geloescht", "Message deleted"));
  } else if (currentPage == 0 && (key == 'd' || key == 'D') && stationCount) {
    int stationOrder[MAX_STATIONS]; getStationOrderNewestFirst(stationOrder);
    if (deleteStationAt(stationOrder[stationSelection])) { stationDetailsOpen = false; showUiNotice(uiText("Station geloescht", "Station deleted")); }
  } else if (key >= '1' && key <= '7') {
    uint8_t targetPage = key - '1';
    if (currentPage == 6 && targetPage != 6) {
      driveModeTimeoutDisabled = false;
      finishDriveTimeoutKeyCheck();
    }
    currentPage = targetPage; stationDetailsOpen = false; uiDirty = true;
  }
}

void handleTrackball(int dx, int dy, bool click) {
  serviceKeyLock();
  if (keyboardLocked) {
    keyLockSequenceStage = 0;
    showKeyLockPrompt();
    return;
  }
  lastPhysicalInputAt = millis();
  if (editMode) { if (click) commitEdit(); return; }
  if (composeStage) { if (click) { composeStage = 0; composeTo[0] = composeText[0] = 0; uiDirty = true; } return; }
  // Trackball sensors may emit a short burst of edges for one movement.
  // Keep horizontal page changes slower and less sensitive than vertical scrolling.
  bool changed = false;
  uint8_t previousPage = currentPage;
  if (dx && millis() - lastPageChange >= PAGE_CHANGE_DEBOUNCE_MS) {
    if (dx < 0) currentPage = (currentPage + DISPLAY_PAGE_COUNT - 1) % DISPLAY_PAGE_COUNT;
    else currentPage = (currentPage + 1) % DISPLAY_PAGE_COUNT;
    if (previousPage == 6 && currentPage != 6) {
      driveModeTimeoutDisabled = false;
      finishDriveTimeoutKeyCheck();
    }
    stationDetailsOpen = false;
    lastPageChange = millis();
    changed = true;
  }
  if (dy != 0) {
    if (currentPage == 0 && stationCount) { int old = stationSelection; stationSelection = constrain((int)stationSelection - dy, 0, stationCount - 1); changed |= old != stationSelection; }
    if (currentPage == 2 && messageCount) { int old = messageSelection; messageSelection = constrain((int)messageSelection - dy, 0, messageCount - 1); changed |= old != messageSelection; }
    if (currentPage == 3) { int old = settingsMenuSelection; settingsMenuSelection = constrain((int)settingsMenuSelection - dy, 0, MAIN_SETTING_COUNT - 1); changed |= old != settingsMenuSelection; }
    if (currentPage == 4) { int old = detailsSelection; detailsSelection = constrain((int)detailsSelection - dy, 0, DETAIL_SETTING_COUNT - 1); changed |= old != detailsSelection; }
    if (currentPage == 5) {
      int maxOffset = max(0, (int)currentSerialLogCount() - SERIAL_LOG_VISIBLE_LINES);
      int old = logScrollOffset;
      logScrollOffset = constrain((int)logScrollOffset + dy, 0, maxOffset);
      changed |= old != logScrollOffset;
    }
  }
  if (click) {
    if (currentPage == 0 && stationCount) { stationDetailsOpen = !stationDetailsOpen; changed = true; }
    else if (currentPage == 2 && !composeStage) { startReplyToSelectedMessage(); changed = true; }
    else if ((currentPage == 3 || currentPage == 4) && !editMode) { activateSelectedSetting(); changed = true; }
    else if (editMode) { commitEdit(); changed = true; }
  }
  if (changed) uiDirty = true;
}

void setKeyboardBacklight(uint8_t brightness) {
  Wire.beginTransmission(KEYBOARD_ADDR);
  Wire.write((uint8_t)0x01); // LILYGO keyboard brightness command
  Wire.write(brightness);    // 0 = off, 127 = comfortable default brightness
  Wire.endTransmission();
  keyboardBacklightOn = brightness != 0;
}

void setKeyboardMode(uint8_t modeCommand) {
  Wire.beginTransmission(KEYBOARD_ADDR);
  Wire.write(modeCommand);
  Wire.endTransmission();
}

void finishDriveTimeoutKeyCheck() {
  if (!driveTimeoutKeyCheckActive) return;
  setKeyboardMode(KEYBOARD_KEY_MODE_CMD);
  driveTimeoutKeyCheckActive = false;
  driveTimeoutLongPressFired = false;
}

void beginDriveTimeoutKeyCheck() {
  wakeDisplay();
  lastPhysicalInputAt = millis();
  driveTimeoutKeyPressedAt = millis();
  driveTimeoutRawModeStartedAt = driveTimeoutKeyPressedAt;
  driveTimeoutLongPressFired = false;
  driveTimeoutKeyCheckActive = true;
  setKeyboardMode(KEYBOARD_RAW_MODE_CMD);
}

void pollDriveTimeoutKeyCheck() {
  uint32_t now = millis();
  uint8_t received = Wire.requestFrom((uint8_t)KEYBOARD_ADDR, (uint8_t)5);
  if (received >= 5) {
    uint8_t columns[5];
    for (uint8_t i = 0; i < 5; ++i) columns[i] = Wire.available() ? (uint8_t)Wire.read() : 0;
    while (Wire.available()) Wire.read();

    // LilyGO raw matrix: five column bitmasks; T is column 2, row 2.
    const bool tHeld = (columns[2] & (1U << 2)) != 0;
    if (!tHeld) {
      finishDriveTimeoutKeyCheck();
      return;
    }
    if (!driveTimeoutLongPressFired && currentPage == 6 &&
        (uint32_t)(now - driveTimeoutKeyPressedAt) >= DRIVEMODE_TIMEOUT_HOLD_MS) {
      driveModeTimeoutDisabled = !driveModeTimeoutDisabled;
      driveTimeoutLongPressFired = true;
      lastDisplayActivity = now;
      showUiNotice(driveModeTimeoutDisabled ? uiText("Timeout aus", "Timeout off") : "Timeout 60 s");
    }
    return;
  }

  while (Wire.available()) Wire.read();
  // Older keyboard-controller firmware may not implement raw-key mode.
  // Restore character mode promptly so ordinary typing keeps working.
  if ((uint32_t)(now - driveTimeoutRawModeStartedAt) >= 150) finishDriveTimeoutKeyCheck();
}

void pollKeyboard() {
  // LILYGO's master example polls the keyboard MCU directly; relying on INT
  // can miss input on keyboard firmware revisions that do not hold INT low.
  static uint32_t lastPoll = 0;
  if (millis() - lastPoll < 5) return;
  lastPoll = millis();
  if (driveTimeoutKeyCheckActive) {
    pollDriveTimeoutKeyCheck();
    return;
  }
  Wire.requestFrom((uint8_t)KEYBOARD_ADDR, (uint8_t)1);
  if (Wire.available()) {
    int rawKey = Wire.read();
    if (rawKey > 0 && rawKey <= 0x7F) {
      char key = (char)rawKey;
      lastKeyboardActivity = millis();
      if (!keyboardBacklightOn) setKeyboardBacklight(127);
      serviceKeyLock();
      if (currentPage == 6 && !keyboardLocked && (key == 't' || key == 'T'))
        beginDriveTimeoutKeyCheck();
      else
        handleKey(key);
    }
  }
}

void pollTrackball() {
  int16_t x, y; uint32_t clicks;
  noInterrupts(); x = trackX; y = trackY; clicks = trackClickFlag; interrupts();
  int dx = x - handledTrackX, dy = y - handledTrackY;
  if ((dx || dy) && millis() - lastTrackEvent > 70) {
    wakeDisplay();
    handledTrackX = x; handledTrackY = y; lastTrackEvent = millis();
    handleTrackball(dx, dy, false);
  }

  static bool clickTracking = false;
  static bool longPressHandled = false;
  static uint32_t clickStartedAt = 0;
  static uint32_t releaseCandidateAt = 0;
  static uint8_t clickStartedPage = 0;

  if (clicks != handledClick) {
    wakeDisplay();
    handledClick = clicks;
    serviceKeyLock();
    if (keyboardLocked) {
      keyLockSequenceStage = 0;
      showKeyLockPrompt();
      clickTracking = false;
      longPressHandled = true;
    } else if (!clickTracking) {
      lastPhysicalInputAt = millis();
      clickTracking = true;
      longPressHandled = false;
      clickStartedAt = millis();
      releaseCandidateAt = 0;
      clickStartedPage = currentPage;
    }
  }

  if (clickTracking && digitalRead(PIN_TRACK_CLICK) == LOW) {
    releaseCandidateAt = 0;
    if (!longPressHandled && clickStartedPage == 0 && millis() - clickStartedAt >= 2000) {
      longPressHandled = true;
      logSerialPrintln(uiText("Trackball-Langdruck: manuelle Positionsbake",
                              "Trackball long press: manual position beacon"));
      sendBeacon(true);
    }
  } else if (clickTracking) {
    if (!releaseCandidateAt) releaseCandidateAt = millis();
    if (millis() - releaseCandidateAt >= 30) {
      if (!longPressHandled) handleTrackball(0, 0, true);
      clickTracking = false;
      releaseCandidateAt = 0;
    }
  }
}

void drawHeader(const char *title) {
  display->fillScreen(C_BG);
  display->fillRect(0, 0, 320, 34, C_PANEL);
  display->setTextSize(2); display->setTextColor(C_CYAN, C_PANEL);
  display->setCursor(8, 8); display->print(title);
  display->setTextSize(1); display->setTextColor(C_MUTED, C_PANEL);
  drawBatteryIndicator();
  display->setTextSize(1); display->setTextColor(C_MUTED, C_PANEL);
  display->setCursor(294, 12); display->printf("%u/%u", currentPage + 1, DISPLAY_PAGE_COUNT);
  display->drawFastHLine(0, 36, 320, C_CYAN);
}

void drawBatteryIndicator() {
  if (!displayInitialized || !displayAwake) return;
  display->fillRect(164, 0, 120, 34, C_PANEL);
  display->setTextSize(2); display->setTextColor(C_CYAN, C_PANEL);
  display->setCursor(166, 8);
  if (batteryReadingValid) display->printf("%s %u%%", uiText("Akku", "Accu"), batteryPercent);
  else display->printf("%s --%%", uiText("Akku", "Accu"));
}

void drawFooter() {
  display->drawFastHLine(0, 214, 320, C_PANEL);
  display->setTextSize(1); display->setTextColor(C_MUTED, C_BG);
  display->setCursor(7, 222);
  if (manualPositionEnabled && manualPositionValid())
    display->printf("%s %.4f,%.4f | %s", uiText("Manuell", "Manual"), manualLatitude, manualLongitude, myCallsign);
  else if (manualPositionEnabled)
    display->printf("%s | %s", uiText("Manuelle Position fehlt", "Manual position missing"), myCallsign);
  else if (currentPositionValid())
    display->printf(uiText("GPS %lu Sat. | %s", "GPS %lu satellites | %s"),
                    (unsigned long)gps.satellites.value(), myCallsign);
  else display->printf("%s | %s", uiText("GPS kein Fix", "GPS no fix"), myCallsign);
  display->setCursor(225, 222); display->print(uiText("< > Seite", "< > Page"));
}

void updateFooter() {
  // Refresh live GPS data without repainting the whole screen.
  if (!displayAwake) return;
  display->fillRect(0, 214, 320, 26, C_BG);
  drawFooter();
}

void drawWrappedStationText(const char *text, int x, int y, uint8_t maxChars, uint8_t maxLines) {
  const char *cursor = text;
  char line[52];
  for (uint8_t row = 0; row < maxLines && *cursor; ++row) {
    while (*cursor == ' ') ++cursor;
    if (!*cursor) break;
    size_t remaining = strlen(cursor);
    size_t count = min(remaining, (size_t)maxChars);
    if (remaining > count) {
      size_t split = count;
      while (split && cursor[split] != ' ') --split;
      if (split) count = split;
    }
    memcpy(line, cursor, count);
    line[count] = 0;
    display->setCursor(x, y + row * 14);
    display->print(line);
    cursor += count;
  }
  while (*cursor == ' ') ++cursor;
  if (*cursor) {
    int markerX = x + maxChars * 6 - 18;
    display->setCursor(markerX, y + (maxLines - 1) * 14);
    display->print("...");
  }
}

void showUiNotice(const char *message) {
  strncpy(uiNotice, message, sizeof(uiNotice) - 1);
  uiNotice[sizeof(uiNotice) - 1] = 0;
  uiNoticeUntil = millis() + 2000;
  uiDirty = true;
}

void wakeDisplay() {
  lastDisplayActivity = millis();
  if (!displayAwake) {
    displayAwake = true;
    digitalWrite(PIN_TFT_BL, HIGH);
    uiDirty = true;
  }
}

void showKeyLockPrompt() {
  wakeDisplay();
  keyLockPromptUntil = millis() + 3000;
  uiDirty = true;
}

void handleLockedKey(char key) {
  uint32_t now = millis();
  char normalized = (char)toupper((unsigned char)key);
  showKeyLockPrompt();
  if (keyLockSequenceStage == 1 && (int32_t)(now - keyLockSequenceDeadline) >= 0)
    keyLockSequenceStage = 0;
  if (keyLockSequenceStage == 0) {
    if (normalized == 'A') {
      keyLockSequenceStage = 1;
      keyLockSequenceDeadline = now + 5000;
    }
  } else if (normalized == 'L') {
    keyboardLocked = false;
    keyLockSequenceStage = 0;
    keyLockPromptUntil = 0;
    lastPhysicalInputAt = now;
    logSerialPrintln(uiText("Tastensperre entsperrt", "Keyboard unlocked"));
  } else {
    keyLockSequenceStage = 0;
  }
  uiDirty = true;
}

void serviceKeyLock() {
  uint32_t now = millis();
  if (!keyboardLocked && keyLockTimeoutSeconds &&
      (uint32_t)(now - lastPhysicalInputAt) >= (uint32_t)keyLockTimeoutSeconds * 1000UL) {
    keyboardLocked = true;
    keyLockSequenceStage = 0;
    keyLockPromptUntil = now + 3000;
    uiDirty = true;
    logSerialPrintf(uiText("Tastensperre aktiv nach %u s\n", "Keyboard locked after %u s\n"), keyLockTimeoutSeconds);
  }
  if (keyLockSequenceStage == 1 && (int32_t)(now - keyLockSequenceDeadline) >= 0) {
    keyLockSequenceStage = 0;
    uiDirty = true;
  }
  if (keyLockPromptUntil && (int32_t)(now - keyLockPromptUntil) >= 0) {
    keyLockPromptUntil = 0;
    uiDirty = true;
  }
}

uint8_t batteryPercentFromVoltage(float voltage) {
  static const uint16_t millivolts[] = {3300, 3500, 3600, 3700, 3750, 3800, 3850, 3900, 3950, 3975, 4000};
  static const uint8_t percentages[] = {0, 5, 10, 20, 30, 40, 50, 60, 75, 90, 100};
  uint16_t mv = (uint16_t)(voltage * 1000.0f + 0.5f);
  if (mv <= millivolts[0]) return 0;
  for (size_t i = 1; i < sizeof(millivolts) / sizeof(millivolts[0]); ++i) {
    if (mv <= millivolts[i]) {
      uint16_t span = millivolts[i] - millivolts[i - 1];
      uint16_t offset = mv - millivolts[i - 1];
      return percentages[i - 1] + (uint8_t)(((uint16_t)(percentages[i] - percentages[i - 1]) * offset + span / 2) / span);
    }
  }
  return 100;
}

void updateBatteryReading() {
  uint32_t sumMillivolts = 0;
  const uint8_t samples = 12;
  for (uint8_t i = 0; i < samples; ++i) {
    sumMillivolts += analogReadMilliVolts(PIN_BATTERY_ADC);
    delayMicroseconds(200);
  }
  batteryVoltage = (sumMillivolts / (float)samples) * 2.0f / 1000.0f;
  batteryReadingValid = batteryVoltage >= 2.5f && batteryVoltage <= 5.0f;
  if (batteryReadingValid) batteryPercent = batteryPercentFromVoltage(batteryVoltage);
  lastBatteryRead = millis();
  applyBatteryCpuFrequency();
  drawBatteryIndicator();
}

void applyBatteryCpuFrequency() {
  if (!batteryReadingValid) return;
  uint32_t targetFrequency = activeCpuFrequencyMhz;
  if (activeCpuFrequencyMhz == 160 && batteryPercent < 25) targetFrequency = 80;
  else if (activeCpuFrequencyMhz == 80 && batteryPercent > 30) targetFrequency = 160;
  if (targetFrequency != activeCpuFrequencyMhz && setCpuFrequencyMhz(targetFrequency)) {
    activeCpuFrequencyMhz = getCpuFrequencyMhz();
    logSerialPrintf(uiText("CPU-Takt angepasst: %lu MHz bei Akku %u%%\n",
                           "CPU frequency adjusted: %lu MHz at %u%% battery\n"),
                    (unsigned long)activeCpuFrequencyMhz, batteryPercent);
  }
}

void sleepDisplay() {
  if (!displayAwake) return;
  displayAwake = false;
  digitalWrite(PIN_TFT_BL, LOW);
}

void drawStations() {
  drawHeader(uiText("Stationen", "Stations"));
  if (stationDetailsOpen && stationCount) {
    int order[MAX_STATIONS]; getStationOrderNewestFirst(order);
    stationSelection = min((uint8_t)(stationCount - 1), stationSelection);
    Station &station = stations[order[stationSelection]];
    display->setTextSize(1); display->setTextColor(C_YELLOW, C_BG);
    display->setCursor(10, 48); display->printf("%s | Station %u/%u", station.call, stationSelection + 1, stationCount);
    display->setTextColor(C_MUTED, C_BG); display->setCursor(10, 63);
    if (station.hasPos) display->printf("%.5f, %.5f", station.lat, station.lon);
    else display->print(uiText("Keine Positionsdaten", "No position data"));
    display->setTextColor(C_CYAN, C_BG); display->setCursor(10, 82); display->print(uiText("Bakentext:", "Beacon text:"));
    display->setTextColor(C_WHITE, C_BG);
    drawWrappedStationText(station.beaconText[0] ? station.beaconText : "—", 10, 96, 48, 4);
    display->setTextColor(C_CYAN, C_BG); display->setCursor(10, 153); display->print(uiText("Statustext:", "Status text:"));
    display->setTextColor(C_WHITE, C_BG);
    drawWrappedStationText(station.statusText[0] ? station.statusText : "—", 10, 167, 48, 3);
    display->setTextColor(C_MUTED, C_BG); display->setCursor(10, 202); display->print(uiText("Klick: zur Stationsliste | Hoch/Runter: Station", "Click: station list | Up/Down: station"));
    drawFooter();
    return;
  }
  display->setTextSize(1); display->setTextColor(C_MUTED, C_BG);
  display->setCursor(8, 43); display->print(uiText("Klick: Details | d: loeschen | Rufzeichen Distanz Richtung", "Click: details | d: delete | Callsign Distance Bearing"));
  if (!stationCount) {
    display->setTextColor(C_WHITE, C_BG); display->setCursor(20, 95); display->setTextSize(2);
    display->print(uiText("Warte auf Stationen...", "Waiting for stations..."));
  }
  int order[MAX_STATIONS]; getStationOrderNewestFirst(order);
  int first = stationSelection > 6 ? stationSelection - 6 : 0;
  for (int row = 0; row < 7 && first + row < stationCount; ++row) {
    int rank = first + row;
    int i = order[rank]; int y = 62 + row * 21;
    bool selected = rank == stationSelection;
    if (selected) display->fillRoundRect(4, y - 2, 312, 19, 3, C_PANEL);
    display->setTextSize(1); display->setTextColor(selected ? C_YELLOW : C_WHITE, selected ? C_PANEL : C_BG);
    display->setCursor(9, y); display->print(stations[i].call);
    if (stations[i].hasPos) {
      if (currentPositionValid()) {
        double km = TinyGPSPlus::distanceBetween(currentLatitude(), currentLongitude(), stations[i].lat, stations[i].lon) / 1000.0;
        double deg = TinyGPSPlus::courseTo(currentLatitude(), currentLongitude(), stations[i].lat, stations[i].lon);
        display->setCursor(130, y); if (km < 10) display->printf("%.2f km", km); else display->printf("%.1f km", km);
        display->setCursor(235, y); display->printf("%03.0f deg", deg);
      } else {
        // The remote station's coordinates are still useful immediately after
        // reboot, before this device has acquired its own GPS fix.
        display->setTextColor(C_WHITE, selected ? C_PANEL : C_BG);
        display->setCursor(130, y); display->printf("%.4f,%.4f", stations[i].lat, stations[i].lon);
      }
    } else {
      display->setTextColor(C_MUTED, selected ? C_PANEL : C_BG); display->setCursor(130, y); display->print(uiText("keine Position", "no position"));
    }
  }
  drawFooter();
}

void drawStationMap() {
  drawHeader(uiText("Rasterkarte", "Station map"));
  const bool ownFix = currentPositionValid();
  uint8_t positioned = 0;
  double centerLat = 0.0, centerLon = 0.0;
  for (uint8_t i = 0; i < stationCount; ++i) {
    if (!stations[i].hasPos) continue;
    centerLat += stations[i].lat;
    centerLon += stations[i].lon;
    ++positioned;
  }
  if (ownFix) {
    centerLat = currentLatitude();
    centerLon = currentLongitude();
  } else if (positioned) {
    centerLat /= positioned;
    centerLon /= positioned;
  } else {
    display->setTextSize(2); display->setTextColor(C_WHITE, C_BG);
    display->setCursor(35, 102); display->print(uiText("Keine Positionsdaten", "No position data"));
    display->setTextSize(1); display->setTextColor(C_MUTED, C_BG);
    display->setCursor(50, 128); display->print(uiText("Warte auf GPS oder Positionsbaken", "Waiting for GPS or position beacons"));
    drawFooter();
    return;
  }

  const int left = 25, right = 295, top = 49, bottom = 190;
  const int centerX = (left + right) / 2, centerY = (top + bottom) / 2;
  const double kmPerDegreeLat = 111.32;
  const double kmPerDegreeLon = 111.32 * cos(centerLat * PI / 180.0);
  double extentX = 1.0, extentY = 1.0; // Keep a useful local scale when positions overlap.
  for (uint8_t i = 0; i < stationCount; ++i) {
    if (!stations[i].hasPos) continue;
    double east = (stations[i].lon - centerLon) * kmPerDegreeLon;
    double north = (stations[i].lat - centerLat) * kmPerDegreeLat;
    extentX = max(extentX, fabs(east));
    extentY = max(extentY, fabs(north));
  }
  double scale = min((right - centerX - 10) / extentX, (centerY - top - 10) / extentY);
  if (ownFix) {
    double east = (currentLongitude() - centerLon) * kmPerDegreeLon;
    double north = (currentLatitude() - centerLat) * kmPerDegreeLat;
    extentX = max(extentX, fabs(east));
    extentY = max(extentY, fabs(north));
  }

  display->drawRect(left, top, right - left, bottom - top, C_MUTED);
  for (int x = left + 54; x < right; x += 54) display->drawFastVLine(x, top, bottom - top, C_PANEL);
  for (int y = top + 35; y < bottom; y += 35) display->drawFastHLine(left, y, right - left, C_PANEL);
  display->drawFastVLine(centerX, top, bottom - top, C_MUTED);
  display->drawFastHLine(left, centerY, right - left, C_MUTED);
  display->setTextSize(1); display->setTextColor(C_WHITE, C_BG);
  display->setCursor(281, 52); display->print("N");
  display->drawFastVLine(285, 63, 12, C_WHITE);
  display->drawLine(282, 67, 285, 63, C_WHITE);
  display->drawLine(288, 67, 285, 63, C_WHITE);

  if (ownFix) {
    display->fillCircle(centerX, centerY, 4, C_YELLOW);
    display->drawFastHLine(centerX - 7, centerY, 15, C_YELLOW);
    display->drawFastVLine(centerX, centerY - 7, 15, C_YELLOW);
    display->setTextSize(1); display->setTextColor(C_YELLOW, C_BG);
    display->setCursor(centerX + 7, centerY - 10); display->print(uiText("Ich", "Me"));
  }
  for (uint8_t i = 0; i < stationCount; ++i) {
    if (!stations[i].hasPos) continue;
    double east = (stations[i].lon - centerLon) * kmPerDegreeLon;
    double north = (stations[i].lat - centerLat) * kmPerDegreeLat;
    int x = centerX + (int)lround(east * scale);
    int y = centerY - (int)lround(north * scale);
    if (x < left + 2 || x > right - 2 || y < top + 2 || y > bottom - 2) continue;
    display->fillCircle(x, y, 3, C_GREEN);
    display->setTextSize(1); display->setTextColor(C_WHITE, C_BG);
    int labelX = x > right - 60 ? x - 56 : x + 5;
    int labelY = constrain(y - 4, top + 2, bottom - 9);
    display->setCursor(labelX, labelY); display->printf("%.9s", stations[i].call);
  }

  double scaleKm = 0.5;
  const double candidates[] = {0.5, 1, 2, 5, 10, 20, 50, 100, 200, 500};
  for (double candidate : candidates) {
    if (candidate * scale <= 58) scaleKm = candidate;
    else break;
  }
  int barWidth = max(8, (int)lround(scaleKm * scale));
  display->drawFastHLine(9, 202, barWidth, C_WHITE);
  display->drawFastVLine(9, 199, 7, C_WHITE);
  display->drawFastVLine(9 + barWidth, 199, 7, C_WHITE);
  display->setTextSize(1); display->setTextColor(C_WHITE, C_BG);
  display->setCursor(13 + barWidth, 198); display->printf("%.1f km", scaleKm);
  display->setTextColor(C_MUTED, C_BG);
  display->setCursor(133, 202); display->printf("%s %.4f, %.4f", uiText("Mitte", "Center"), centerLat, centerLon);
  drawFooter();
}

void drawMessages() {
  drawHeader(uiText("Nachrichten", "Messages"));
  display->setTextSize(1); display->setTextColor(C_MUTED, C_BG); display->setCursor(8, 43);
  display->print(uiText("Klick/R: Antwort | d: loeschen | Enter/m: neu", "Click/R: reply | d: delete | Enter/m: new"));
  int first = messageSelection > 3 ? messageSelection - 3 : 0;
  for (int row = 0; row < 4 && first + row < messageCount; ++row) {
    int rank = first + row;
    int i = messageCount - 1 - rank;
    int y = 58 + row * 28; AprsMessage &m = messages[i];
    if (rank == messageSelection && !composeStage) display->fillRoundRect(4, y - 2, 312, 27, 3, C_PANEL);
    display->setTextColor(m.outgoing ? C_CYAN : C_WHITE, rank == messageSelection && !composeStage ? C_PANEL : C_BG);
    display->setCursor(8, y); display->printf("%c %s", m.outgoing ? '>' : '<', m.from);
    char stamp[20]; formatCompactUtcTimestamp(m.timestamp, stamp, sizeof(stamp));
    display->setTextColor(C_MUTED, rank == messageSelection && !composeStage ? C_PANEL : C_BG);
    display->setCursor(198, y); display->print(stamp);
    char visibleText[100]; copyMessageTextForDisplay(m.text, visibleText, sizeof(visibleText));
    display->setTextColor(m.outgoing ? C_CYAN : C_WHITE, rank == messageSelection && !composeStage ? C_PANEL : C_BG);
    display->setCursor(8, y + 11); display->printf("%.48s", visibleText);
    if (m.outgoing) { display->setCursor(284, y); display->setTextColor(m.acked ? C_GREEN : C_YELLOW, rank == messageSelection && !composeStage ? C_PANEL : C_BG); display->print(m.acked ? "ACK" : "..."); }
  }
  if (composeStage) {
    display->fillRect(0, 174, 320, 40, C_PANEL);
    display->setTextColor(C_YELLOW, C_PANEL); display->setCursor(7, 179);
    if (composeStage == 1) display->printf("%s: %s_", uiText("An", "To"), composeTo);
    else { display->printf("%s %s", uiText("An", "To"), composeTo); display->setCursor(7, 195); display->printf("%s: %s_", uiText("Text", "Text"), composeText); }
  } else {
    display->setTextColor(C_MUTED, C_BG); display->setCursor(8, 190);
    display->print(uiText("Klick/R antwortet; Enter/m erstellt neu", "Click/R replies; Enter/m starts a new message"));
  }
  drawFooter();
}

void drawSettings() {
  drawHeader(uiText("Optionen", "Options"));
  static const char *labelsDe[] = {
    "Rufzeichen:", "Symbol:", "Kommentar:", "Status:", "SmartBeacon:",
    "Slow rate min:", "Fast rate s:", "Low speed km/h:", "High speed km/h:",
    "Turn angle deg:", "Turn slope:", "Turn time s:", "Telefon /$:", "Auto />:",
    "Van /v:", "LKW /k:", "Mensch /[:", "Trecker /F:", "Schiff /s:",
    "Wireless:", "WLAN SSID:", "WLAN Passwort:", "Nachrichtenton:", "Akku im Status:", "APRS-IS:",
    "", "", "", "Tastensperre:", "Position:", "Latitude:", "Longitude:", "Status Intervall:", "Sprache:"
  };
  static const char *labelsEn[] = {
    "Callsign:", "Symbol:", "Comment:", "Status:", "SmartBeaconing:",
    "Slow rate min:", "Fast rate s:", "Low speed km/h:", "High speed km/h:",
    "Turn angle deg:", "Turn slope:", "Turn time s:", "Phone /$:", "Car />:",
    "Van /v:", "Truck /k:", "Human /[:", "Tractor /F:", "Ship /s:",
    "Wireless:", "Wi-Fi SSID:", "Wi-Fi password:", "Message tone:", "Battery in status:", "APRS-IS:",
    "", "", "", "Key lock:", "Position:", "Latitude:", "Longitude:", "Status interval:", "Language:"
  };
  const char *const *labels = languageEnglish ? labelsEn : labelsDe;
  uint8_t first = settingsMenuSelection > 4 ? settingsMenuSelection - 4 : 0;
  for (int row = 0; row < 5 && first + row < MAIN_SETTING_COUNT; ++row) {
    uint8_t item = first + row;
    uint8_t i = MAIN_SETTING_ITEMS[item];
    int y = 47 + row * 31;
    bool selected = item == settingsMenuSelection;
    if (selected) display->fillRoundRect(4, y - 2, 312, 29, 4, C_PANEL);
    display->setTextSize(1); display->setTextColor(selected ? C_YELLOW : C_MUTED, selected ? C_PANEL : C_BG);
    display->setCursor(9, y + 3); display->print(labels[i]);
    display->setTextColor(C_WHITE, selected ? C_PANEL : C_BG); display->setCursor(157, y + 3);
    switch (i) {
      case 0: display->print(myCallsign); break;
      case 1: display->printf("/%c", stationSymbol); break;
      case 2: display->printf("%.18s", stationComment); break;
      case 3: display->printf("%.18s", stationStatus); break;
      case 4: display->print(smartBeaconEnabled ? uiText("AN", "ON") : uiText("AUS", "OFF")); break;
      case 29: display->print(manualPositionEnabled ? uiText("Manuell", "Manual") : "GPS"); break;
      case 30: if (manualLatitudeSet) display->printf("%.8f", manualLatitude); else display->print(uiText("Eingeben", "Enter")); break;
      case 31: if (manualLongitudeSet) display->printf("%.8f", manualLongitude); else display->print(uiText("Eingeben", "Enter")); break;
      case 19: display->print(wifiModeName()); break;
      case 20: display->printf("%.18s", wifiSsid); break;
      case 21: display->print(wifiPassword[0] ? "********" : uiText("(leer)", "(empty)")); break;
      case 22: display->print(messageToneEnabled ? uiText("AN", "ON") : uiText("AUS", "OFF")); break;
      case 23: display->print(batteryStatusEnabled ? uiText("AN", "ON") : uiText("AUS", "OFF")); break;
      case 32: display->printf(uiText("%u Baken", "%u beacons"), statusBeaconInterval); break;
      case LANGUAGE_SETTING: display->print(languageEnglish ? "English" : "Deutsch"); break;
      case APRSIS_SETTING:
        if (!aprsIsEnabled) display->print(uiText("AUS", "OFF"));
        else if (wifiMode != WLAN_CLIENT) display->print(uiText("WLAN Client!", "Wi-Fi client required"));
        else display->print(aprsIsClient.connected() ? "Online" : uiText("AN", "ON"));
        break;
      case KEY_LOCK_SETTING:
        if (!keyLockTimeoutSeconds) display->print(uiText("Aus", "Off"));
        else display->printf("%u s", keyLockTimeoutSeconds);
        break;
      default: display->print(stationSymbol == presetSymbolCode(i) ? uiText("AKTIV", "ACTIVE") : uiText("setzen", "set")); break;
    }
    if (i == 19) {
      String ipLine;
      if (wifiMode == WIRELESS_BLUETOOTH && bleStarted) {
        char pinText[32];
        snprintf(pinText, sizeof(pinText), "BLE PIN: %06lu | %s", (unsigned long)blePairingPin,
                 bleConnected ? uiText("verbunden", "connected") : uiText("bereit", "ready"));
        ipLine = pinText;
      } else if (wifiMode == WIRELESS_BLUETOOTH) ipLine = uiText("BLE-TNC nicht gestartet", "BLE TNC not started");
      else if (wifiMode == WLAN_AP && WiFi.getMode() == WIFI_AP)
        ipLine = String("IP: ") + WiFi.softAPIP().toString();
      else if (wifiMode == WLAN_CLIENT && WiFi.status() == WL_CONNECTED)
        ipLine = String("IP: ") + WiFi.localIP().toString();
      else if (wifiMode == WLAN_CLIENT)
        ipLine = uiText("IP: wartet auf Verbindung", "IP: waiting for connection");
      else if (wifiMode == WLAN_AP)
        ipLine = uiText("IP: AP nicht gestartet", "IP: AP not started");
      else
        ipLine = uiText("IP: WLAN aus", "IP: Wi-Fi off");
      display->setTextColor(selected ? C_CYAN : C_MUTED, selected ? C_PANEL : C_BG);
      display->setCursor(9, y + 15); display->print(ipLine);
    }
    if (editMode && selected) {
      display->setTextColor(C_CYAN, C_PANEL); display->setCursor(157, y + 15);
      display->printf(">%s_", editBuffer);
    }
  }
  display->setTextSize(1); display->setTextColor(C_MUTED, C_BG); display->setCursor(8, 204);
  display->print(uiText("Enter/Klick: aendern", "Enter/Click: change"));
  drawFooter();
}

void drawDetails() {
  drawHeader(uiText("Details", "Details"));
  static const char *labelsDe[DETAIL_SETTING_COUNT] = {
    "Slow rate min:", "Fast rate s:", "Low speed km/h:", "High speed km/h:",
    "Turn angle deg:", "Turn slope:", "Turn time s:", "Telefon /$:", "Auto />:",
    "Van /v:", "LKW /k:", "Mensch /[:", "Trecker /F:", "Schiff /s:",
    "Tempo:", "Hoehe:", "Genauigkeit:", "Bake auch senden:", "Server:", "Passcode:", "Umkreis km:", "RX-Gate:"
  };
  static const char *labelsEn[DETAIL_SETTING_COUNT] = {
    "Slow rate min:", "Fast rate s:", "Low speed km/h:", "High speed km/h:",
    "Turn angle deg:", "Turn slope:", "Turn time s:", "Phone /$:", "Car />:",
    "Van /v:", "Truck /k:", "Human /[:", "Tractor /F:", "Ship /s:",
    "Speed:", "Altitude:", "Position precision:", "Send beacon:", "Server:", "Passcode:", "Radius km:", "RX-Gate:"
  };
  const char *const *labels = languageEnglish ? labelsEn : labelsDe;
  uint8_t section = detailsSelection < 7 ? 0 : (detailsSelection < 14 ? 1 : (detailsSelection < 17 ? 2 : 3));
  uint8_t sectionStart = section == 0 ? 0 : (section == 1 ? 7 : (section == 2 ? 14 : 17));
  uint8_t sectionCount = section < 2 ? 7 : (section == 2 ? 3 : 5);
  uint8_t groupSelection = detailsSelection - sectionStart;
  uint8_t first = groupSelection > 4 ? groupSelection - 4 : 0;
  display->setTextSize(1); display->setTextColor(C_CYAN, C_BG);
  display->setCursor(8, 43);
  if (section == 0) display->print("SmartBeaconing:");
  else if (section == 1) display->print(uiText("APRS Symbol:", "APRS symbol:"));
  else if (section == 2) display->print(uiText("Positionsgenauigkeit:", "Position precision:"));
  else display->print("APRS-IS:");
  for (int row = 0; row < 5 && first + row < sectionCount; ++row) {
    uint8_t item = sectionStart + first + row;
    int y = 61 + row * 26;
    bool selected = item == detailsSelection;
    if (selected) display->fillRoundRect(4, y - 2, 312, 29, 4, C_PANEL);
    display->setTextSize(1); display->setTextColor(selected ? C_YELLOW : C_MUTED, selected ? C_PANEL : C_BG);
    display->setCursor(9, y + 3); display->print(labels[item]);
    display->setTextColor(C_WHITE, selected ? C_PANEL : C_BG); display->setCursor(157, y + 3);
    if (section == 0) {
      switch (item) {
        case 0: display->printf("%u", smartSlowRateMin); break;
        case 1: display->printf("%u", smartFastRateSec); break;
        case 2: display->printf("%u", smartLowSpeedKmh); break;
        case 3: display->printf("%u", smartHighSpeedKmh); break;
        case 4: display->printf("%u", smartTurnAngleDeg); break;
        case 5: display->printf("%u", smartTurnSlope); break;
        case 6: display->printf("%u", smartTurnTimeSec); break;
      }
    } else if (section == 1) {
      uint8_t setting = 5 + item;
      display->print(stationSymbol == presetSymbolCode(setting) ? uiText("AKTIV", "ACTIVE") : uiText("setzen", "set"));
    } else if (section == 2 && item == 14) {
      display->print(beaconSpeedEnabled ? uiText("Ja", "Yes") : uiText("Nein", "No"));
    } else if (section == 2 && item == 15) {
      display->print(beaconAltitudeEnabled ? uiText("Ja", "Yes") : uiText("Nein", "No"));
    } else if (section == 2) {
      static const char *precisionLabels[] = {
        "DD\xB0 MM.mm'", "DD\xB0 MM.m'", "DD\xB0 MM'", "DD\xB0 Mx'", "DD\xB0"
      };
      display->print(precisionLabels[positionPrecision]);
    } else if (item == 17) {
      display->print(aprsIsBeaconEnabled ? uiText("Ja", "Yes") : uiText("Nein", "No"));
    } else if (item == 18) {
      display->printf("%.25s", aprsIsServer);
    } else if (item == 19) {
      display->print(aprsIsPasscode[0] ? "*****" : uiText("(leer)", "(empty)"));
    } else if (item == 20) {
      display->printf("%u km", aprsIsRadiusKm);
    } else {
      display->print(aprsIsRxGateEnabled ? uiText("Ja", "Yes") : uiText("Nein", "No"));
    }
    if (editMode && selected) {
      display->setTextColor(C_CYAN, C_PANEL); display->setCursor(157, y + 15);
      display->printf(">%s_", editBuffer);
    }
  }
  display->setTextSize(1); display->setTextColor(C_MUTED, C_BG); display->setCursor(8, 204);
  display->print(uiText("Enter/Klick: aendern", "Enter/Click: change"));
  drawFooter();
}

void drawSerialLog() {
  drawHeader(uiText("Log", "Log"));
  uint8_t count = currentSerialLogCount();
  int maxOffset = max(0, (int)count - SERIAL_LOG_VISIBLE_LINES);
  logScrollOffset = constrain((int)logScrollOffset, 0, maxOffset);
  int first = max(0, (int)count - SERIAL_LOG_VISIBLE_LINES - (int)logScrollOffset);
  int shown = min((int)SERIAL_LOG_VISIBLE_LINES, (int)count - first);
  if (!count) {
    display->setTextSize(1); display->setTextColor(C_MUTED, C_BG);
    display->setCursor(10, 55); display->print(uiText("Noch keine Logmeldungen.", "No log messages yet."));
  }
  for (int row = 0; row < shown; ++row) {
    char line[SERIAL_LOG_LINE_CHARS];
    if (!copySerialLogLine(first + row, line, sizeof(line))) continue;
    display->setTextSize(1); display->setTextColor(C_WHITE, C_BG);
    drawWrappedStationText(line, 8, 43 + row * 40, 50, 3);
  }
  display->setTextSize(1); display->setTextColor(C_MUTED, C_BG);
  display->setCursor(8, 202);
  if (shown) display->printf(uiText("Zeilen %d-%d/%u | Trackball hoch/runter", "Lines %d-%d/%u | Trackball up/down"), first + 1, first + shown, count);
  else display->print(uiText("Trackball hoch/runter: Verlauf", "Trackball up/down: log"));
  drawFooter();
}

void drawCompassRose() {
  const int cx = 100, cy = 154, radius = 23;
  const int bearingBoxX = 64, bearingBoxY = 117, bearingBoxW = 72, bearingBoxH = 76;
  display->fillRect(bearingBoxX, bearingBoxY, bearingBoxW, bearingBoxH, C_BG);
  display->drawCircle(cx, cy, radius, C_MUTED);

  for (int bearing = 0; bearing < 360; bearing += 45) {
    const float radians = bearing * PI / 180.0f;
    const int innerRadius = (bearing % 90 == 0) ? radius - 6 : radius - 3;
    const int x1 = cx + (int)lroundf(sinf(radians) * innerRadius);
    const int y1 = cy - (int)lroundf(cosf(radians) * innerRadius);
    const int x2 = cx + (int)lroundf(sinf(radians) * radius);
    const int y2 = cy - (int)lroundf(cosf(radians) * radius);
    display->drawLine(x1, y1, x2, y2, C_MUTED);
  }

  display->setTextSize(1); display->setTextColor(C_WHITE, C_BG);
  display->setCursor(cx - 3, 122); display->print("N");
  display->setCursor(126, cy - 3); display->print(uiText("O", "E"));
  display->setCursor(cx - 3, 181); display->print("S");
  display->setCursor(65, cy - 3); display->print("W");

  const bool courseValid = !manualPositionEnabled && gps.course.isValid() && gps.course.age() < GPS_STALE_MS;
  if (courseValid) {
    const float heading = gps.course.deg();
    const float radians = heading * PI / 180.0f;
    const int tipX = cx + (int)lroundf(sinf(radians) * (radius - 10));
    const int tipY = cy - (int)lroundf(cosf(radians) * (radius - 10));
    const int tailX = cx - (int)lroundf(sinf(radians) * 13.0f);
    const int tailY = cy + (int)lroundf(cosf(radians) * 13.0f);
    const float wingLeft = (heading - 150.0f) * PI / 180.0f;
    const float wingRight = (heading + 150.0f) * PI / 180.0f;
    display->drawLine(tailX, tailY, cx, cy, C_CYAN);
    display->drawLine(cx, cy, tipX, tipY, C_RED);
    display->drawLine(tipX, tipY,
      cx + (int)lroundf(sinf(wingLeft) * 8.0f),
      cy - (int)lroundf(cosf(wingLeft) * 8.0f), C_RED);
    display->drawLine(tipX, tipY,
      cx + (int)lroundf(sinf(wingRight) * 8.0f),
      cy - (int)lroundf(cosf(wingRight) * 8.0f), C_RED);
    display->fillCircle(cx, cy, 3, C_WHITE);
  }
}

void drawDriveModeValues() {
  if (!displayAwake || currentPage != 6) return;

  display->fillRect(10, 60, 125, 36, C_BG);
  display->setCursor(15, 61);
  display->setTextSize(3); display->setTextColor(C_WHITE, C_BG);
  if (!manualPositionEnabled && gps.speed.isValid() && gps.speed.age() < GPS_STALE_MS)
    display->printf("%.1f", gps.speed.kmph());
  else
    display->print("---");
  display->setTextSize(1); display->setTextColor(C_CYAN, C_BG);
  display->setCursor(16, 88); display->print("km/h");

  display->fillRect(181, 60, 130, 27, C_BG);
  display->setCursor(190, 61);
  display->setTextSize(2); display->setTextColor(C_YELLOW, C_BG);
  if (!manualPositionEnabled && gps.time.isValid() && gps.time.age() < GPS_STALE_MS)
    display->printf("%02u:%02u:%02u", gps.time.hour(), gps.time.minute(), gps.time.second());
  else
    display->print("--:--:--");

  drawCompassRose();
  display->fillRect(145, 151, 172, 28, C_BG);
  display->setCursor(150, 143);
  display->setTextSize(1); display->setTextColor(C_MUTED, C_BG);
  display->print(uiText("Kurs", "Course"));
  display->setCursor(150, 158);
  display->setTextSize(2); display->setTextColor(C_CYAN, C_BG);
  if (!manualPositionEnabled && gps.course.isValid() && gps.course.age() < GPS_STALE_MS)
    display->printf("%03.0f deg", gps.course.deg());
  else
    display->print("--- deg");

  display->fillRect(145, 183, 172, 18, C_BG);
  display->setCursor(150, 185); display->setTextSize(1);
  display->setTextColor(driveModeTimeoutDisabled ? C_GREEN : C_MUTED, C_BG);
  display->printf(uiText("Timeout: %s (T halten)", "Timeout: %s (hold T)"),
                  driveModeTimeoutDisabled ? uiText("AUS", "OFF") : "60 s");
}

void drawDriveMode() {
  drawHeader("Drivemode");
  display->setTextSize(1); display->setTextColor(C_MUTED, C_BG);
  display->setCursor(14, 46); display->print(uiText("GESCHWINDIGKEIT", "SPEED"));
  display->setCursor(190, 46); display->print("UTC");
  drawDriveModeValues();
  drawFooter();
}

void drawUi() {
  if (!displayAwake) return;
  if (currentPage == 0) drawStations();
  else if (currentPage == 1) drawStationMap();
  else if (currentPage == 2) drawMessages();
  else if (currentPage == 3) drawSettings();
  else if (currentPage == 4) drawDetails();
  else if (currentPage == 5) drawSerialLog();
  else drawDriveMode();
  if (uiNotice[0] && (int32_t)(millis() - uiNoticeUntil) < 0) {
    display->fillRoundRect(56, 178, 208, 30, 5, C_GREEN);
    display->setTextSize(2); display->setTextColor(C_WHITE, C_GREEN);
    display->setCursor(77, 185); display->print(uiNotice);
  }
  if (keyboardLocked && keyLockPromptUntil && (int32_t)(millis() - keyLockPromptUntil) < 0) {
    display->fillRoundRect(24, 80, 272, 82, 8, C_PANEL);
    display->drawRoundRect(24, 80, 272, 82, 8, C_CYAN);
    display->setTextSize(2); display->setTextColor(C_YELLOW, C_PANEL);
    display->setCursor(57, 91); display->print(uiText("Tastatur gesperrt", "Keyboard locked"));
    display->setTextSize(1); display->setTextColor(C_WHITE, C_PANEL);
    display->setCursor(99, 122); display->print(uiText("Entsperren: A + L", "Unlock: A + L"));
    if (keyLockSequenceStage == 1) {
      display->setTextColor(C_CYAN, C_PANEL);
      display->setCursor(88, 140); display->print(uiText("Jetzt L innerhalb 5 s", "Press L within 5 s"));
    }
  }
  uiDirty = false;
}

void setup() {
  setCpuFrequencyMhz(160);
  Serial.begin(115200);
  delay(250);
  prefs.begin("lora-aprs", true);
  languageEnglish = prefs.getBool("lang_en", false);
  prefs.end();
  logSerialPrintf(uiText("BOOT: setup gestartet | CPU %u MHz\n", "BOOT: setup started | CPU %u MHz\n"),
                  (unsigned)getCpuFrequencyMhz());
  logSerialPrintln(uiText("BOOT: GPIO10 vorbereiten", "BOOT: preparing GPIO10"));
  pinMode(PIN_POWER, OUTPUT); digitalWrite(PIN_POWER, HIGH);
  pinMode(PIN_BATTERY_ADC, INPUT);
  analogReadResolution(12);
  analogSetPinAttenuation(PIN_BATTERY_ADC, ADC_11db);
  updateBatteryReading();
  logSerialPrintln(uiText("BOOT: GPIO10 HIGH gesetzt", "BOOT: GPIO10 set HIGH"));
  delay(200);
  logSerialPrintln(uiText("BOOT: Peripherie-Strom an", "BOOT: peripheral power on"));
  // Allow the peripheral rail to settle, then start GPS reception before
  // initializing display, SD, keyboard, radio, and Wi-Fi.
  startGpsUart();
  audioI2S.setPins(PIN_I2S_BCK, PIN_I2S_WS, PIN_I2S_DOUT);
  audioReady = audioI2S.begin(I2S_MODE_STD, 28000, I2S_DATA_BIT_WIDTH_16BIT,
                              I2S_SLOT_MODE_STEREO);
  logSerialPrintf(uiText("I2S Audio: %s\n", "I2S audio: %s\n"),
                  audioReady ? uiText("bereit", "ready") : uiText("nicht verfuegbar", "unavailable"));
  pinMode(PIN_TFT_CS, OUTPUT); digitalWrite(PIN_TFT_CS, HIGH);
  pinMode(PIN_SD_CS, OUTPUT); digitalWrite(PIN_SD_CS, HIGH);
  pinMode(PIN_LORA_CS, OUTPUT); digitalWrite(PIN_LORA_CS, HIGH);
  SPI.begin(PIN_SPI_SCK, PIN_SPI_MISO, PIN_SPI_MOSI, PIN_LORA_CS);
  logSerialPrintln(uiText("BOOT: SPI bereit", "BOOT: SPI ready"));
  initializeMessageStorage();
  loadSettings();
  applyPositionSource();
  serviceGpsInput();
  logSerialPrintln(uiText("BOOT: Einstellungen geladen", "BOOT: settings loaded"));
  pinMode(PIN_TFT_BL, OUTPUT); digitalWrite(PIN_TFT_BL, HIGH);
  displayAwake = true;
  lastDisplayActivity = millis();
  logSerialPrintln(uiText("TFT_eSPI init startet", "TFT_eSPI initialization starting"));
  display->init();
  displayInitialized = true;
  display->setRotation(1); // Setup210: portrait panel rotated to 320x240 landscape
  display->setTextFont(1); // Explicitly select TFT_eSPI's built-in GLCD font
  logSerialPrintln(uiText("TFT_eSPI init abgeschlossen", "TFT_eSPI initialization complete"));
  display->fillScreen(0xF800); delay(120);
  display->fillScreen(0x07E0); delay(120);
  display->fillScreen(0x001F); delay(120);
  display->fillScreen(C_BG);
  serviceGpsInput();
  Wire.begin(PIN_I2C_SDA, PIN_I2C_SCL);
  pinMode(PIN_KB_INT, INPUT_PULLUP);
  driveModeTimeoutDisabled = false; // Never persist the display timeout override.
  setKeyboardMode(KEYBOARD_KEY_MODE_CMD);
  Wire.requestFrom((uint8_t)KEYBOARD_ADDR, (uint8_t)1);
  bool keyboardOnline = Wire.available();
  while (Wire.available()) Wire.read();
  logSerialPrintln(keyboardOnline ? uiText("Tastatur-I2C: online", "Keyboard I2C: online")
                                  : uiText("Tastatur-I2C: keine Antwort", "Keyboard I2C: no response"));
  serviceGpsInput();
  setKeyboardBacklight(0);
  pinMode(PIN_TRACK_UP, INPUT_PULLUP); pinMode(PIN_TRACK_RIGHT, INPUT_PULLUP);
  pinMode(PIN_TRACK_DOWN, INPUT_PULLUP); pinMode(PIN_TRACK_LEFT, INPUT_PULLUP);
  pinMode(PIN_TRACK_CLICK, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(PIN_TRACK_UP), onTrackUp, FALLING);
  attachInterrupt(digitalPinToInterrupt(PIN_TRACK_RIGHT), onTrackRight, FALLING);
  attachInterrupt(digitalPinToInterrupt(PIN_TRACK_DOWN), onTrackDown, FALLING);
  attachInterrupt(digitalPinToInterrupt(PIN_TRACK_LEFT), onTrackLeft, FALLING);
  attachInterrupt(digitalPinToInterrupt(PIN_TRACK_CLICK), onTrackClick, FALLING);
  logSerialPrintf("LoRa APRS | %s | %.3f MHz | SF%u/BW%.0f\n", myCallsign, LORA_MHZ, LORA_SF, LORA_BW_KHZ);
  // RadioLib 8.x takes a ConfigLoRa_t object. Frequencies/bandwidth are Hz.
  ConfigLoRa_t loraConfig;
  loraConfig.frequency = (uint32_t)(LORA_MHZ * 1000000.0f + 0.5f);
  loraConfig.bandwidth = (uint32_t)(LORA_BW_KHZ * 1000.0f + 0.5f);
  loraConfig.spreadingFactor = LORA_SF;
  loraConfig.codingRate = LORA_CR;
  loraConfig.syncWord = LORA_SYNC_WORD;
  loraConfig.power = LORA_TX_DBM;
  int state = radio.begin(loraConfig);
  if (state != RADIOLIB_ERR_NONE) {
    logSerialPrintf(uiText("Radio-Initialisierung fehlgeschlagen: %d\n", "Radio initialization failed: %d\n"), state);
    while (true) delay(1000);
  }
  radio.setDio1Action(onDio1);
  radio.startReceive();
  serviceGpsInput();
  configureWebRoutes();
  applyWifiMode();
  serviceGpsInput();
  logSerialPrintln(uiText("LoRa APRS bereit. Trackball links/rechts wechselt Seiten; Tastatur bedient Eingaben.",
                          "LoRa APRS ready. Trackball left/right changes pages; use the keyboard to enter data."));
  lastPhysicalInputAt = millis();
  uiDirty = true; drawUi();
  printGpsStatus();
}

void loop() {
  if (millis() - lastBatteryRead >= 5000) updateBatteryReading();
  serviceGpsInput();
  serviceKeyLock();
  pollKeyboard();
  pollTrackball();
  if (wifiMode == WLAN_CLIENT) {
    int status = (int)WiFi.status();
    if (status != lastWifiStatus) {
      lastWifiStatus = status;
      if (status == WL_CONNECTED)
        logSerialPrintf(uiText("WLAN verbunden | IP %s\n", "Wi-Fi connected | IP %s\n"), WiFi.localIP().toString().c_str());
      else
        logSerialPrintln(uiText("WLAN-Client noch nicht verbunden", "Wi-Fi client not connected yet"));
      if (currentPage == 3 || currentPage == 4) uiDirty = true;
    }
  } else {
    lastWifiStatus = -1;
  }
  while (Serial.available()) {
    char c = Serial.read();
    if (c != '\r') wakeDisplay();
    if (c == '\r') continue;
    if (c == '\n') { inputLine[inputLen] = 0; handleCommand(inputLine); inputLen = 0; }
    else if (inputLen < sizeof(inputLine) - 1) inputLine[inputLen++] = c;
  }
  if (packetReady) {
    packetReady = false;
    uint8_t buffer[256]; size_t len = radio.getPacketLength();
    if (len > 0 && len < sizeof(buffer)) {
      int state = radio.readData(buffer, len);
      if (state == RADIOLIB_ERR_NONE) {
        buffer[len] = 0; ++rxCount;
        notifyBleKiss(buffer, len);
        showPacket((char *)buffer, radio.getRSSI(), radio.getSNR());
      }
    }
    radio.startReceive();
  }
  serviceBleKiss();
  serviceMessageBeep();
  serviceBeaconing();
  serviceWebServer();
  serviceAprsIs();
  if (displayAwake && currentPage == 6 && millis() - lastDriveModeRefresh >= 1000) {
    lastDriveModeRefresh = millis();
    drawDriveModeValues();
  }
  if (millis() - lastFooterUpdate >= 1000) {
    lastFooterUpdate = millis();
    updateFooter();
  }
  if (keyboardBacklightOn && millis() - lastKeyboardActivity >= 5000) {
    setKeyboardBacklight(0);
  }
  if (uiNotice[0] && (int32_t)(millis() - uiNoticeUntil) >= 0) {
    uiNotice[0] = 0;
    uiDirty = true;
  }
  if (displayAwake && millis() - lastDisplayActivity >= DISPLAY_IDLE_TIMEOUT_MS &&
      !(currentPage == 6 && driveModeTimeoutDisabled)) sleepDisplay();
  if (uiDirty) drawUi();
  delay(2);
}
