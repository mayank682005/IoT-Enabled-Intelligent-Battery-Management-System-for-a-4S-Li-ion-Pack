
#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#include <Adafruit_NeoPixel.h>
#include <WiFi.h>
#include <WebServer.h>
#include <Preferences.h>
#include "driver/mcpwm.h"      
#include "web.h"

const char* AP_SSID = "BMS-4S";
const char* AP_PASS = "bms12345";

#define NUM_CELLS   4
#define NUM_LM35    1
#define NUM_BAL_CH  3       

WebServer server(80);
Preferences prefs;

#define SCREEN_WIDTH 128
#define SCREEN_HEIGHT 64
Adafruit_SSD1306 display(SCREEN_WIDTH, SCREEN_HEIGHT, &Wire, -1);

#define RGB_PIN 23
#define NUM_PIXELS 1
Adafruit_NeoPixel rgbLed(NUM_PIXELS, RGB_PIN, NEO_GRB + NEO_KHZ800);


const int cellPins[NUM_CELLS] = {32, 33, 35, 34};   
const int ACS_PIN = 36;                             


const int lm35Pins[NUM_LM35] = {39};

const int FAN_PIN    = 13;
const int BUZZER_PIN = 5;
const int BUTTON_1   = 19;     
const int BUTTON_2   = 14;   


const int PRECHARGE_FET_PIN = 2;    
const int MAIN_FET_PIN      = 4;    
#define FET_ON  HIGH


const int CHARGE_FET_PIN = 15;
#define CHARGE_FET_ON HIGH


const int balPinA[NUM_BAL_CH] = {26, 16, 25};
const int balPinB[NUM_BAL_CH] = {27, 17, 18};


float cellGain[NUM_CELLS] = {0.7, 0.7, 0.7, 0.7};
float cellCal[NUM_CELLS]    = {1.0228, 0.9926, 0.9877, 1.0126};    
float cellOffset[NUM_CELLS] = {0.0, 0.0, 0.0, 0.0};


const float ACS_SENS_V_PER_A = 0.066;
const float ACS_DIV_RATIO    = 80.0 / 47.0;            
const float ACS_ZERO_DEFAULT = 2.50;
const float CURRENT_SIGN     = 1.0;                   
float acsZeroV = ACS_ZERO_DEFAULT;                     

// Noise handling
const float CURRENT_DEADBAND_A   = 0.25;   
const float CURRENT_SMOOTH_ALPHA = 0.10;  
const int   CURRENT_SAMPLES      = 64;     
const float LM35_OFFSET_C        = 0.0;  


const float CELL_OVERVOLTAGE_CRITICAL  = 4.25;
const float CELL_UNDERVOLTAGE_CRITICAL = 2.80;
const float UV_RECOVER_MARGIN          = 0.20;  
const float MAX_SAFE_TEMP              = 55.0;
const float MAX_CURRENT_LIMIT_A        = 30.0;  
// Charging
const float CELL_FULL_V       = 4.20;   
const float CELL_RECHARGE_V   = 4.10;   
const float CHARGE_TEMP_LIMIT = 45.0;   


const float BAL_START_V = 0.020;         
const float BAL_STOP_V  = 0.008;         
#define BAL_FREQ_HZ         25000
#define DEAD_TIME_NS        300          
#define BAL_ACTIVE_HIGH     1           
#define BAL_HALVES_AFTER_PAIRS 1         

#define BAL_UNIT MCPWM_UNIT_0
#define DEAD_TIME_UNITS (DEAD_TIME_NS / 100)
#if BAL_ACTIVE_HIGH
  #define BAL_DT_MODE MCPWM_ACTIVE_HIGH_COMPLIMENT_MODE
#else
  #define BAL_DT_MODE MCPWM_ACTIVE_LOW_COMPLIMENT_MODE
#endif
const mcpwm_timer_t balTimer[NUM_BAL_CH]       = {MCPWM_TIMER_0, MCPWM_TIMER_1, MCPWM_TIMER_2};
const mcpwm_io_signals_t balSigA[NUM_BAL_CH]   = {MCPWM0A, MCPWM1A, MCPWM2A};
const mcpwm_io_signals_t balSigB[NUM_BAL_CH]   = {MCPWM0B, MCPWM1B, MCPWM2B};


const float PRE_DETECT_A  = 0.08;    
const float PRE_RELEASE_A = 0.03;    
const unsigned long PRECHARGE_MIN_MS = 1500;   
const unsigned long DETECT_HOLD_MS   = 300;
const unsigned long RELEASE_HOLD_MS  = 3000;

enum OutState { OUT_OFF = 0, OUT_PRECHARGE = 1, OUT_MAIN = 2 };
OutState outState = OUT_OFF;
unsigned long outStateSince = 0, detectSince = 0, releaseSince = 0;
bool detecting = false, releasing = false;


float CURRENT_LIMIT_AMPS = 15.0;      
bool  balancerEnabled    = true;      
bool  dischargeEnabled   = true;      
bool  chargerRequested   = true;      
bool  chargeComplete     = false;      
enum ChargeState { CHG_OFF = 0, CHG_CHARGING = 1, CHG_FULL = 2, CHG_BLOCKED = 3 };
ChargeState chargeState = CHG_OFF;

float cellVoltages[NUM_CELLS] = {0};
float packVoltage = 0.0;
float currentAmps = 0.0;
float currentFilt = 0.0;            
float rawCurrentAmps = 0.0;           
float currentSmooth = 0.0;
float totalWatts  = 0.0;

float lm35Temp[NUM_LM35] = {0};
bool  lm35Used[NUM_LM35]  = {false};
bool  lm35Valid[NUM_LM35] = {false};
float tempMax = 0.0;
bool  tempFault = false;

bool balOn[NUM_BAL_CH] = {false};

bool   systemSafe  = true;
String errorReason = "SYSTEM OK";

bool SIMULATION    = false;            
bool oledConnected = false;

float mAh_total = 0.0;

#define BUFFER_SIZE 60
float v_sec[BUFFER_SIZE], i_sec[BUFFER_SIZE];
float v_min[BUFFER_SIZE], i_min[BUFFER_SIZE];
float v_hor[BUFFER_SIZE], i_hor[BUFFER_SIZE];
int   idx_sec = 0, idx_min = 0, idx_hor = 0;
float accV_min = 0, accI_min = 0; int cnt_sec = 0;
float accV_hor = 0, accI_hor = 0; int cnt_min = 0;

unsigned long tickTime = 0, lastCurrentMs = 0, lastResetTry = 0;
const unsigned long CURRENT_PERIOD_MS = 50;

// Prototypes
void readVoltages();
void readCurrent(float dtSec);
void readTemperature();
void manageBalancing();
void stopBalancer();
void updateOLED();
void updateOutputStage();
void setFets(bool pre, bool mainOn);
void updateChargeStage();
const char* chargeStateName();


void beep(int ms) { digitalWrite(BUZZER_PIN, HIGH); delay(ms); digitalWrite(BUZZER_PIN, LOW); }
void beepTwice()  { beep(70); delay(70); beep(70); }


String bootLog[6];
int bootCount = 0;
void bootMsg(const String& m) {
  Serial.println("[BOOT] " + m);
  if (!oledConnected) return;
  if (bootCount < 6) bootLog[bootCount++] = m;
  else { for (int i = 0; i < 5; i++) bootLog[i] = bootLog[i + 1]; bootLog[5] = m; }
  display.clearDisplay();
  display.setTextSize(1);
  display.setTextColor(SSD1306_WHITE);
  for (int i = 0; i < bootCount; i++) { display.setCursor(0, i * 10); display.print(bootLog[i]); }
  display.display();
}


const int OLED_PAGES = 3;
const unsigned long OLED_PAGE_MS = 3000;
int oledPage = 0;
unsigned long pageHoldUntil = 0;
int currentOledPage(unsigned long now) {
  if (now < pageHoldUntil) return oledPage;
  return (now / OLED_PAGE_MS) % OLED_PAGES;
}

bool isAdc2Pin(int p) {
  return p == 0 || p == 2 || p == 4 || p == 12 || p == 13 || p == 14 || p == 15 || p == 25 || p == 26 || p == 27;
}

float readMilliVoltsAvg(int pin, int n) {
  uint32_t sum = 0;
  for (int i = 0; i < n; i++) {
    sum += analogReadMilliVolts(pin);
    delayMicroseconds(20);
  }
  return sum / (float)n;
}

const char* outStateName() {
  switch (outState) {
    case OUT_PRECHARGE: return "PRECHARGE";
    case OUT_MAIN:      return "MAIN";
    default:            return "OFF";
  }
}


String evaluateFaults() {
  for (int i = 0; i < NUM_CELLS; i++)
    if (cellVoltages[i] >= CELL_OVERVOLTAGE_CRITICAL) return "OVERVOLT_C" + String(i + 1);
  for (int i = 0; i < NUM_CELLS; i++)
    if (cellVoltages[i] <= CELL_UNDERVOLTAGE_CRITICAL) return "UNDERVOLT_C" + String(i + 1);
  if (fabsf(rawCurrentAmps) >= CURRENT_LIMIT_AMPS) return "OVERCURRENT";
  if (tempFault) return "TEMP_SENSOR_FAULT";
  if (tempMax >= MAX_SAFE_TEMP) return "OVER_TEMPERATURE";
  return "";
}

void applyProtection() {
  if (!systemSafe) return;
  String f = evaluateFaults();
  if (f.length()) {
    systemSafe = false;
    errorReason = f;
    setFets(false, false);            
    outState = OUT_OFF;
    stopBalancer();
    updateChargeStage();              
    Serial.print("[ALERT] Fault latched: ");
    Serial.println(f);
  }
}


bool tryClearFault(const char* source) {
  readVoltages();
  readTemperature();
  readCurrent(0.0);
  String f = evaluateFaults();
  if (!f.length()) {
    for (int i = 0; i < NUM_CELLS; i++)
      if (cellVoltages[i] < CELL_UNDERVOLTAGE_CRITICAL + UV_RECOVER_MARGIN) { f = "UNDERVOLT_C" + String(i + 1); break; }
  }
  if (f.length()) {
    errorReason = f;
    beep(300);
    Serial.print("[BMS] Reset refused ("); Serial.print(source);
    Serial.print("): "); Serial.println(f);
    return false;
  }
  systemSafe = true;
  dischargeEnabled = true;
  prefs.putBool("dsc_en", true);
  errorReason = "SYSTEM OK";
  mAh_total = 0.0;
  beepTwice();
  Serial.print("[BMS] Reset acknowledged ("); Serial.print(source); Serial.println(").");
  return true;
}


void handleRoot() { server.send(200, "text/html", index_html); }

void appendArr(String& s, const char* key, const float* buf, int idx, int dec, bool last) {
  s += "\""; s += key; s += "\":[";
  for (int i = 0; i < BUFFER_SIZE; i++) {
    s += String(buf[(idx + i) % BUFFER_SIZE], dec);
    if (i < BUFFER_SIZE - 1) s += ",";
  }
  s += last ? "]" : "],";
}

void handleDataAPI() {
  String json;
  json.reserve(4096);
  json = "{";
  json += "\"total\":"   + String(packVoltage, 3) + ",";
  json += "\"current\":" + String(currentAmps, 3) + ",";
  json += "\"mah\":"     + String(mAh_total, 1) + ",";
  json += "\"tmax\":"    + String(tempMax, 1) + ",";
  json += "\"c_lim\":"   + String(CURRENT_LIMIT_AMPS, 0) + ",";
  json += "\"b_en\":"    + String(balancerEnabled ? "1" : "0") + ",";
  json += "\"d_en\":"    + String(dischargeEnabled ? "1" : "0") + ",";
  json += "\"out\":\""   + String(outStateName()) + "\",";
  json += "\"chg_req\":" + String(chargerRequested ? "1" : "0") + ",";
  json += "\"chg\":\""   + String(chargeStateName()) + "\",";
  json += "\"safety\":\"" + (systemSafe ? String("OPERATIONAL") : errorReason) + "\",";
  json += "\"cells\":[";
  for (int i = 0; i < NUM_CELLS; i++) { json += String(cellVoltages[i], 3); if (i < NUM_CELLS - 1) json += ","; }
  json += "],\"bal\":[";
  for (int k = 0; k < NUM_BAL_CH; k++) { json += String(balOn[k] ? 1 : 0); if (k < NUM_BAL_CH - 1) json += ","; }
  json += "],";
  appendArr(json, "v_sec", v_sec, idx_sec, 3, false);
  appendArr(json, "i_sec", i_sec, idx_sec, 2, false);
  appendArr(json, "v_min", v_min, idx_min, 3, false);
  appendArr(json, "i_min", i_min, idx_min, 2, false);
  appendArr(json, "v_hor", v_hor, idx_hor, 3, false);
  appendArr(json, "i_hor", i_hor, idx_hor, 2, true);
  json += "}";
  server.send(200, "application/json", json);
}

void handleToggleBal() {
  balancerEnabled = !balancerEnabled;
  prefs.putBool("bal_en", balancerEnabled);
  if (!balancerEnabled) stopBalancer();
  server.send(200, "text/plain", "OK");
}

void handleToggleCharger() {
  chargerRequested = !chargerRequested;
  prefs.putBool("chg_req", chargerRequested);
  server.send(200, "text/plain", "OK");
}

void handleToggleOut() {
  if (!systemSafe) {
    tryClearFault("web");            
  } else {
    dischargeEnabled = !dischargeEnabled;
    prefs.putBool("dsc_en", dischargeEnabled);
  }
  server.send(200, "text/plain", "OK");
}

void handleSetLimit() {
  if (server.hasArg("value")) {
    CURRENT_LIMIT_AMPS = constrain(server.arg("value").toFloat(), 5.0, MAX_CURRENT_LIMIT_A);
    prefs.putFloat("i_lim", CURRENT_LIMIT_AMPS);
    server.send(200, "text/plain", "OK");
  } else {
    server.send(400, "text/plain", "Bad Request");
  }
}


void balSet(int ch, bool on) {
  mcpwm_timer_t t = balTimer[ch];
  if (on) {
    mcpwm_set_duty(BAL_UNIT, t, MCPWM_OPR_A, 50.0);
    mcpwm_set_duty_type(BAL_UNIT, t, MCPWM_OPR_A, MCPWM_DUTY_MODE_0);
    mcpwm_set_duty(BAL_UNIT, t, MCPWM_OPR_B, 50.0);
    mcpwm_set_duty_type(BAL_UNIT, t, MCPWM_OPR_B, MCPWM_DUTY_MODE_0);
    mcpwm_deadtime_enable(BAL_UNIT, t, BAL_DT_MODE, DEAD_TIME_UNITS, DEAD_TIME_UNITS);
  } else {
    mcpwm_deadtime_disable(BAL_UNIT, t);
#if BAL_ACTIVE_HIGH
    mcpwm_set_signal_low(BAL_UNIT, t, MCPWM_OPR_A);
    mcpwm_set_signal_low(BAL_UNIT, t, MCPWM_OPR_B);
#else
    mcpwm_set_signal_high(BAL_UNIT, t, MCPWM_OPR_A);
    mcpwm_set_signal_high(BAL_UNIT, t, MCPWM_OPR_B);
#endif
  }
  balOn[ch] = on;
}

void balInit() {
  const int offLevel = BAL_ACTIVE_HIGH ? LOW : HIGH;
  for (int ch = 0; ch < NUM_BAL_CH; ch++) {
    pinMode(balPinA[ch], OUTPUT); digitalWrite(balPinA[ch], offLevel);
    pinMode(balPinB[ch], OUTPUT); digitalWrite(balPinB[ch], offLevel);
  }
  mcpwm_config_t cfg;
  cfg.frequency    = BAL_FREQ_HZ;
  cfg.cmpr_a       = 50.0;
  cfg.cmpr_b       = 50.0;
  cfg.counter_mode = MCPWM_UP_COUNTER;
  cfg.duty_mode    = MCPWM_DUTY_MODE_0;
  for (int ch = 0; ch < NUM_BAL_CH; ch++) {
    mcpwm_init(BAL_UNIT, balTimer[ch], &cfg);
    balSet(ch, false);                                  
    mcpwm_gpio_init(BAL_UNIT, balSigA[ch], balPinA[ch]);
    mcpwm_gpio_init(BAL_UNIT, balSigB[ch], balPinB[ch]);
  }
}

void stopBalancer() {
  for (int ch = 0; ch < NUM_BAL_CH; ch++) if (balOn[ch]) balSet(ch, false);
}

void manageBalancing() {
  bool allow = false;
  float d[NUM_BAL_CH];
  d[0] = fabsf(cellVoltages[0] - cellVoltages[1]);
  d[1] = fabsf(cellVoltages[2] - cellVoltages[3]);
  d[2] = fabsf((cellVoltages[2] + cellVoltages[3]) - (cellVoltages[0] + cellVoltages[1])) / 2.0;

  bool want[NUM_BAL_CH];
  for (int ch = 0; ch < NUM_BAL_CH; ch++) {
    if (!allow)         want[ch] = false;
    else if (balOn[ch]) want[ch] = d[ch] > BAL_STOP_V;    
    else                want[ch] = d[ch] > BAL_START_V;
  }
#if BAL_HALVES_AFTER_PAIRS
  if (want[0] || want[1]) want[2] = false;
#endif
  for (int ch = 0; ch < NUM_BAL_CH; ch++)
    if (want[ch] != balOn[ch]) balSet(ch, want[ch]);
}


void setFets(bool pre, bool mainOn) {
  digitalWrite(PRECHARGE_FET_PIN, pre    ? FET_ON : !FET_ON);
  digitalWrite(MAIN_FET_PIN,      mainOn ? FET_ON : !FET_ON);
}


void setChargeFet(bool on) {
  digitalWrite(CHARGE_FET_PIN, on ? CHARGE_FET_ON : !CHARGE_FET_ON);
}

const char* chargeStateName() {
  switch (chargeState) {
    case CHG_CHARGING: return "CHARGING";
    case CHG_FULL:     return "FULL";
    case CHG_BLOCKED:  return "BLOCKED";
    default:           return "OFF";
  }
}

void updateChargeStage() {
  float vMax = cellVoltages[0];
  for (int i = 1; i < NUM_CELLS; i++) if (cellVoltages[i] > vMax) vMax = cellVoltages[i];

  // Full-charge latch with hysteresis
  if (!chargeComplete && vMax >= CELL_FULL_V) chargeComplete = true;
  else if (chargeComplete && vMax <= CELL_RECHARGE_V) chargeComplete = false;

  // Too hot to charge (resumes 5 C lower)
  static bool tooHot = false;
  if (tempFault || tempMax >= CHARGE_TEMP_LIMIT) tooHot = true;
  else if (tempMax <= CHARGE_TEMP_LIMIT - 5.0) tooHot = false;

  // Any latched fault except under-voltage blocks charging.
  // Under-voltage stays chargeable so a deeply discharged pack can recover.
  bool faultBlock = !systemSafe && !errorReason.startsWith("UNDERVOLT");

  if (!chargerRequested)         chargeState = CHG_OFF;
  else if (faultBlock || tooHot) chargeState = CHG_BLOCKED;
  else if (chargeComplete)       chargeState = CHG_FULL;
  else                           chargeState = CHG_CHARGING;

  setChargeFet(chargeState == CHG_CHARGING);
}

void updateOutputStage() {
  unsigned long now = millis();
  bool enabled = systemSafe && dischargeEnabled;

  if (!enabled) {
    if (outState != OUT_OFF) { outState = OUT_OFF; setFets(false, false); }
    detecting = releasing = false;
    return;
  }

  switch (outState) {
    case OUT_OFF:
      outState = OUT_PRECHARGE;
      outStateSince = now;
      detecting = false;
      setFets(true, false);
      break;

    case OUT_PRECHARGE:
      if (now - outStateSince >= PRECHARGE_MIN_MS && currentFilt >= PRE_DETECT_A) {
        if (!detecting) { detecting = true; detectSince = now; }
        if (now - detectSince >= DETECT_HOLD_MS) {
          outState = OUT_MAIN;
          outStateSince = now;
          releasing = false;
          setFets(true, true);              
        }
      } else {
        detecting = false;
      }
      break;

    case OUT_MAIN:
      if (currentFilt < PRE_RELEASE_A) {
        if (!releasing) { releasing = true; releaseSince = now; }
        if (now - releaseSince >= RELEASE_HOLD_MS) {
          outState = OUT_PRECHARGE;
          outStateSince = now;
          detecting = false;
          setFets(true, false);
        }
      } else {
        releasing = false;
      }
      break;
  }

  // Status LED, only on change
  static int lastLed = -1;
  if ((int)outState != lastLed) {
    lastLed = (int)outState;
    uint32_t c = (outState == OUT_MAIN) ? rgbLed.Color(0, 255, 0)
               : (outState == OUT_PRECHARGE) ? rgbLed.Color(255, 140, 0)
               : rgbLed.Color(255, 0, 0);
    rgbLed.setPixelColor(0, c);
    rgbLed.show();
  }
}


void readVoltages() {
  if (SIMULATION) {
    for (int i = 0; i < NUM_CELLS; i++) {
      cellVoltages[i] += currentAmps / 30000.0;
      if (cellVoltages[i] > 4.2) cellVoltages[i] = 4.2;
    }
    // crude simulation of the balancers pulling cells together
    if (balOn[0]) { float d = (cellVoltages[0] - cellVoltages[1]) * 0.05; cellVoltages[0] -= d; cellVoltages[1] += d; }
    if (balOn[1]) { float d = (cellVoltages[2] - cellVoltages[3]) * 0.05; cellVoltages[2] -= d; cellVoltages[3] += d; }
    if (balOn[2]) {
      float s = (cellVoltages[2] + cellVoltages[3]) - (cellVoltages[0] + cellVoltages[1]);
      float d = s * 0.0125;
      cellVoltages[2] -= d; cellVoltages[3] -= d; cellVoltages[0] += d; cellVoltages[1] += d;
    }
  } else {
    for (int i = 0; i < NUM_CELLS; i++) {
      float vPin = readMilliVoltsAvg(cellPins[i], 32) / 1000.0;
      cellVoltages[i] = (vPin / cellGain[i]) * cellCal[i] + cellOffset[i];
      if (cellVoltages[i] < 0) cellVoltages[i] = 0.0;
    }
  }
  packVoltage = 0.0;
  for (int i = 0; i < NUM_CELLS; i++) packVoltage += cellVoltages[i];
}

void calibrateCurrentZero() {
  if (SIMULATION) { acsZeroV = ACS_ZERO_DEFAULT; return; }
  // Output FETs are off here, so no load current can flow
  float z = readMilliVoltsAvg(ACS_PIN, 256) / 1000.0 * ACS_DIV_RATIO;
  if (z > 2.2 && z < 2.8) {
    acsZeroV = z;
    bootMsg("ACS zero " + String(z, 3) + "V");
  } else {
    acsZeroV = ACS_ZERO_DEFAULT;
    bootMsg("ACS zero BAD " + String(z, 2) + "V");
    bootMsg("using 2.50V default");
  }
}

void readCurrent(float dtSec) {
  if (SIMULATION) {
    currentAmps -= (random(0, 100) / 20000.0) * dtSec;
    if (currentAmps < 0) currentAmps = 0;
    rawCurrentAmps = currentAmps;
    currentFilt += 0.2 * (fabsf(currentAmps) - currentFilt);
    return;
  }
  float mv = readMilliVoltsAvg(ACS_PIN, CURRENT_SAMPLES);
  float amps;
  if (mv < 5.0) {
    amps = 0.0;                                
  } else {
    float vSensor = (mv / 1000.0) * ACS_DIV_RATIO;
    amps = CURRENT_SIGN * (vSensor - acsZeroV) / ACS_SENS_V_PER_A;
  }
  rawCurrentAmps = amps;                                 
  currentSmooth += CURRENT_SMOOTH_ALPHA * (amps - currentSmooth);
  currentFilt = fabsf(currentSmooth);                      // pre-charge detection
  currentAmps = (fabsf(currentSmooth) < CURRENT_DEADBAND_A) ? 0.0 : currentSmooth;  
}

void readTemperature() {
  tempMax = -100.0;
  bool anyUsed = false, anyBad = false, anyGood = false;

  for (int i = 0; i < NUM_LM35; i++) {
    if (!lm35Used[i]) { lm35Valid[i] = false; continue; }
    anyUsed = true;

    if (SIMULATION) {
      lm35Temp[i] = 28.5 + sin(millis() / 15000.0 + i * 0.4) * 4.0;
      lm35Valid[i] = true;
    } else {
      bool pinOk = !isAdc2Pin(lm35Pins[i]);       
      float mv = pinOk ? readMilliVoltsAvg(lm35Pins[i], 64) : 0.0;
      lm35Temp[i] = mv / 10.0 + LM35_OFFSET_C;     // 10 mV per degree C
      lm35Valid[i] = pinOk && mv >= 10.0 && mv <= 1600.0;   // ~1..160 C
    }

    if (lm35Valid[i]) { anyGood = true; if (lm35Temp[i] > tempMax) tempMax = lm35Temp[i]; }
    else anyBad = true;
  }

  tempFault = !anyUsed || anyBad;                  
  if (!anyGood) tempMax = 0.0;

  if (tempFault || tempMax >= 40.0) digitalWrite(FAN_PIN, HIGH);
  else if (tempMax < 35.0)          digitalWrite(FAN_PIN, LOW);
}


void setup() {
  // Outputs OFF before anything else
  pinMode(PRECHARGE_FET_PIN, OUTPUT);
  pinMode(MAIN_FET_PIN, OUTPUT);
  setFets(false, false);
  pinMode(CHARGE_FET_PIN, OUTPUT);
  setChargeFet(false);                

  Serial.begin(115200);
  delay(500);
  Serial.println("\n========== STARTING SETUP (4S BMS) ==========");

  Serial.println("1. [INIT] Loading settings");
  prefs.begin("bms_settings", false);
  balancerEnabled    = prefs.getBool("bal_en", true);
  dischargeEnabled   = prefs.getBool("dsc_en", true);
  chargerRequested   = prefs.getBool("chg_req", true);
  CURRENT_LIMIT_AMPS = constrain(prefs.getFloat("i_lim", 15.0), 5.0, MAX_CURRENT_LIMIT_A);

  Serial.println("2. [INIT] Pins");
  pinMode(FAN_PIN, OUTPUT);
  pinMode(BUZZER_PIN, OUTPUT);
  pinMode(BUTTON_1, INPUT_PULLUP);
  pinMode(BUTTON_2, INPUT_PULLUP);
  pinMode(ACS_PIN, INPUT);
  for (int i = 0; i < NUM_CELLS; i++) pinMode(cellPins[i], INPUT);
  analogReadResolution(12);

  lm35Used[0] = (lm35Pins[0] >= 0);
  if (lm35Used[0]) {
    pinMode(lm35Pins[0], INPUT);
    if (isAdc2Pin(lm35Pins[0])) {
      Serial.print("[WARN] LM35 on GPIO "); Serial.print(lm35Pins[0]);
      Serial.println(" is ADC2: unusable with WiFi. Move it to an ADC1 pin (32-39).");
    } else {
      analogSetPinAttenuation(lm35Pins[0], ADC_6db);   
    }
  }

  Serial.println("3. [INIT] Balancer (MCPWM)");
  balInit();

  Serial.println("4. [INIT] OLED / I2C");
  Wire.begin(21, 22);
  Wire.beginTransmission(0x3C);
  if (Wire.endTransmission() == 0 && display.begin(SSD1306_SWITCHCAPVCC, 0x3C)) {
    oledConnected = true;
    display.clearDisplay();
    display.display();
  }
  bootMsg("4S BMS starting");
  bootMsg(oledConnected ? "OLED OK" : "OLED NOT FOUND");

  Serial.println("5. [INIT] RGB LED");
  rgbLed.begin();
  rgbLed.setPixelColor(0, rgbLed.Color(0, 0, 255));
  rgbLed.show();

  Serial.println("6. [INIT] WiFi hotspot");
  WiFi.persistent(false);
  WiFi.mode(WIFI_AP);
  bool apOk = WiFi.softAP(AP_SSID, AP_PASS);
  delay(300);
  server.on("/", handleRoot);
  server.on("/api/data", handleDataAPI);
  server.on("/api/toggleBal", handleToggleBal);
  server.on("/api/toggleCharger", handleToggleCharger);
  server.on("/api/toggleOut", handleToggleOut);
  server.on("/api/setLimit", handleSetLimit);
  server.begin();
  if (apOk) {
    bootMsg(String("WiFi: ") + AP_SSID);
    bootMsg(String("PW: ") + AP_PASS);
    bootMsg("http://" + WiFi.softAPIP().toString());
  } else {
    bootMsg("HOTSPOT FAILED");
  }

  if (SIMULATION) {
    cellVoltages[0] = 3.66;
    cellVoltages[1] = 3.70;
    cellVoltages[2] = 3.62;
    cellVoltages[3] = 3.71;
    currentAmps = 10.0;
  }

  calibrateCurrentZero();       
  readVoltages();
  readTemperature();
  readCurrent(0.0);
  applyProtection();
  lastCurrentMs = millis();

  bootMsg("READY");
  delay(1500);
  Serial.println("========== END OF SETUP ==========");
}


void loop() {
  server.handleClient();
  unsigned long now = millis();

  // Hardware reset button (acts only while a fault is latched)
  if (!systemSafe && digitalRead(BUTTON_1) == LOW && now - lastResetTry > 1000) {
    delay(50);
    if (digitalRead(BUTTON_1) == LOW) {
      lastResetTry = millis();
      tryClearFault("button");
    }
  }

  // BUTTON_2: next OLED page (auto-rotation pauses for 15 s)
  static bool b2Prev = HIGH;
  static unsigned long b2Time = 0;
  bool b2 = digitalRead(BUTTON_2);
  if (b2 == LOW && b2Prev == HIGH && now - b2Time > 200) {
    b2Time = now;
    oledPage = (currentOledPage(now) + 1) % OLED_PAGES;
    pageHoldUntil = now + 15000;
    updateOLED();
  }
  b2Prev = b2;

  // Fast tick (50 ms): current, coulomb counting, protection
  if (now - lastCurrentMs >= CURRENT_PERIOD_MS) {
    float dt = (now - lastCurrentMs) / 1000.0;
    lastCurrentMs = now;
    readCurrent(dt);
    if (currentAmps > 0.1) mAh_total += currentAmps * dt / 3.6;   
    applyProtection();
  }

  // Slow tick (1 s): voltages, temperature, balancing, history, display
  if (now - tickTime >= 1000) {
    tickTime = now;

    readVoltages();
    readTemperature();
    manageBalancing();
    applyProtection();

    totalWatts = packVoltage * currentAmps;

    v_sec[idx_sec] = packVoltage;
    i_sec[idx_sec] = currentAmps;
    idx_sec = (idx_sec + 1) % BUFFER_SIZE;

    accV_min += packVoltage; accI_min += currentAmps; cnt_sec++;
    if (cnt_sec >= 60) {
      float mv = accV_min / 60.0, mi = accI_min / 60.0;
      v_min[idx_min] = mv;
      i_min[idx_min] = mi;
      idx_min = (idx_min + 1) % BUFFER_SIZE;
      accV_hor += mv; accI_hor += mi; cnt_min++;
      accV_min = accI_min = 0.0; cnt_sec = 0;
    }
    if (cnt_min >= 60) {
      v_hor[idx_hor] = accV_hor / 60.0;
      i_hor[idx_hor] = accI_hor / 60.0;
      idx_hor = (idx_hor + 1) % BUFFER_SIZE;
      accV_hor = accI_hor = 0.0; cnt_min = 0;
    }

    updateOLED();
  }

  updateChargeStage();
  updateOutputStage();
}


void drawTitle(const char* t, int page) {
  display.setCursor(0, 0);   display.print(t);
  display.setCursor(104, 0); display.print(page); display.print("/"); display.print(OLED_PAGES);
}

void updateOLED() {
  // One compact serial line per second (optional, for debugging)
  for (int i = 0; i < NUM_CELLS; i++) {
    Serial.print("C"); Serial.print(i + 1); Serial.print(":"); Serial.print(cellVoltages[i], 3); Serial.print(" ");
  }
  Serial.print("| V:"); Serial.print(packVoltage, 2);
  Serial.print(" I:"); Serial.print(currentAmps, 2);
  Serial.print(" mAh:"); Serial.print(mAh_total, 0);
  Serial.print(" T:"); Serial.print(tempMax, 1);
  Serial.print(" OUT:"); Serial.print(outStateName());
  Serial.print(" BAL:"); for (int k = 0; k < NUM_BAL_CH; k++) Serial.print(balOn[k] ? 1 : 0);
  Serial.print(" | "); Serial.println(systemSafe ? "OK" : errorReason);

  if (!oledConnected) return;

  display.clearDisplay();
  display.setTextSize(1);
  display.setTextColor(SSD1306_WHITE);

  float vMin = cellVoltages[0], vMax = cellVoltages[0];
  for (int i = 1; i < NUM_CELLS; i++) {
    if (cellVoltages[i] < vMin) vMin = cellVoltages[i];
    if (cellVoltages[i] > vMax) vMax = cellVoltages[i];
  }

  if (!systemSafe) {
    
    display.setTextSize(2);
    display.setCursor(0, 0);
    display.print("FAULT");
    display.setTextSize(1);
    display.setCursor(0, 18);
    display.print(errorReason);
    for (int i = 0; i < NUM_CELLS; i++) {
      display.setCursor((i % 2) * 64, 28 + (i / 2) * 10);
      display.print("C"); display.print(i + 1); display.print(":"); display.print(cellVoltages[i], 2);
    }
    display.setCursor(0, 47);
    display.print("I:"); display.print(currentAmps, 1);
    display.print("A T:"); display.print(tempMax, 0); display.print("C");
    display.setCursor(0, 56);
    display.print("Reset: button / web");
  } else {
    switch (currentOledPage(millis())) {
      case 0:   // ---- OVERVIEW ----
        for (int i = 0; i < NUM_CELLS; i++) {
          display.setCursor((i % 2) * 64, (i / 2) * 10);
          display.print("C"); display.print(i + 1); display.print(":"); display.print(cellVoltages[i], 2);
        }
        display.setCursor(0, 21);
        display.print("Pk:"); display.print(packVoltage, 2);
        display.print("V T:"); display.print(tempMax, 1); display.print("C");
        display.setCursor(0, 31);
        display.print("I:"); display.print(currentAmps, 2);
        display.print("A P:"); display.print(totalWatts, 0); display.print("W");
        display.setCursor(0, 41);
        display.print("Lim:"); display.print(CURRENT_LIMIT_AMPS, 0);
        display.print("A mAh:"); display.print(mAh_total, 0);
        display.setCursor(0, 53);
        display.print("OUT:"); display.print(outStateName());
        display.print(" BAL:");
        for (int k = 0; k < NUM_BAL_CH; k++) display.print(balOn[k] ? 1 : 0);
        break;

      case 1:   // ---- STATUS ----
        drawTitle("STATUS", 2);
        display.setCursor(0, 10);
        display.print("Output: "); display.print(outStateName());
        display.setCursor(0, 20);
        display.print("Out sw:"); display.print(dischargeEnabled ? "ON" : "OFF");
        display.print(" Bal:"); display.print(balancerEnabled ? "ON" : "OFF");
        display.setCursor(0, 30);
        display.print("B1:"); display.print(balOn[0] ? "ON" : "--");
        display.print(" B2:"); display.print(balOn[1] ? "ON" : "--");
        display.print(" B3:"); display.print(balOn[2] ? "ON" : "--");
        display.setCursor(0, 40);
        display.print("Spread:"); display.print((vMax - vMin) * 1000.0, 0);
        display.print("mV");
        display.setCursor(0, 50);
        display.print("Chg:"); display.print(chargeStateName());
        display.print(" Fan:"); display.print(digitalRead(FAN_PIN) ? "ON" : "OFF");
        break;

      default:  // ---- HOTSPOT / INFO ----
        drawTitle("HOTSPOT", 3);
        display.setCursor(0, 10);
        display.print("SSID:"); display.print(AP_SSID);
        display.setCursor(0, 20);
        display.print("PW:"); display.print(AP_PASS);
        display.setCursor(0, 30);
        display.print("IP:"); display.print(WiFi.softAPIP().toString());
        display.setCursor(0, 40);
        display.print("Clients:"); display.print(WiFi.softAPgetStationNum());
        display.setCursor(0, 50);
        display.print("ACS0:"); display.print(acsZeroV, 2);
        display.print("V Up:"); display.print(millis() / 60000); display.print("m");
        break;
    }
  }

  display.display();
}
