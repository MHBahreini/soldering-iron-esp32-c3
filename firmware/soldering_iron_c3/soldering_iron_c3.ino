/*
 * ============================================================================
 * PROJECT : Gordak 936 DIY Soldering Station Controller (Standard)
 * MCU     : ESP32-C3 (3.3V Logic)
 * PURPOSE : Closed-loop PID temperature controller with Time-Proportional
 *           AC heater switching, 2-stage APDS-9930 stand logic (30s standby
 *           at 150 C with blinking colon -> 5m sleep with heater OFF &
 *           display OFF), TM1637 display, and thermocouple fault protection.
 *
 * [PINOUT & HARDWARE MAP]
 * - GPIO0  (ADC)         : Temperature set potentiometer (0..3.3V -> 150..450 C)
 * - GPIO3  (OUTPUT)      : Heater command -> MOC3063 + BT137 AC stage
 * - GPIO4  (INPUT_PULLUP): MAX6675 SO (SPI data out)
 * - GPIO5  (OUTPUT)      : MAX6675 CS (Chip Select, active LOW)
 * - GPIO6  (OUTPUT)      : MAX6675 SCK (SPI clock)
 * - GPIO7  (OUTPUT)      : TM1637 DIO
 * - GPIO8  (I2C SDA)     : APDS-9930 (0x39) proximity sensor data
 * - GPIO9  (I2C SCL)     : APDS-9930 (0x39) proximity sensor clock
 * - GPIO10 (OUTPUT)      : TM1637 CLK
 *
 * [POWER, ISOLATION & SAFETY NOTES]
 * - Heater power stage : Galvanically isolated AC transformer (~28V open / ~23.5V load)
 * - Soldering iron tip : Connected to protective Earth ground
 * - Supply rail        : Verified on 550mA supply with decoupling capacitance
 * - Fault & sleep cut  : Sensor fault, actualTemp >= 480 C, or SLEEP forces GPIO3 LOW
 *
 * [OPERATING MODES & TIMING]
 * - ACTIVE  : Off stand; PID (1000ms window) tracks pot setTemp (150..450 C)
 * - SETTING : 3,000ms window on pot change; shows setTemp with blinking colon (300ms)
 * - STAND   : After 30,000ms on stand (hysteresis 550/300), target = 150 C
 * - SLEEP   : After 300,000ms on stand, heater OFF and TM1637 cleared
 * - WAKE    : Lifting iron or turning pot restores previous setTemp
 * ============================================================================
 */

#include <TM1637Display.h>
#include <Wire.h>

// پایه‌های نمایشگر TM1637
const int CLK_PIN = 10;
const int DIO_PIN = 7;
TM1637Display display(CLK_PIN, DIO_PIN);

// پایه‌های ماژول MAX6675
const int thermoSO  = 4;
const int thermoCS  = 5;
const int thermoCLK = 6;

// باس I2C مستقل برای سنسور مجاورت APDS-9930 (آدرس 0x39)
const int I2C_SDA_PIN = 8;
const int I2C_SCL_PIN = 9;
const uint8_t APDS_ADDR = 0x39;

// پایه‌های ولوم و فرمان هیتر (MOC3063 + BT137)
const int POT_PIN    = 0;
const int HEATER_PIN = 3;

// آستانه‌های هیسترزیس استند
const uint16_t PROX_ENTER_THRESHOLD = 550;
const uint16_t PROX_EXIT_THRESHOLD  = 300;

// محدوده دما و ایمنی
const int MIN_SET_TEMP   = 150;
const int MAX_SET_TEMP   = 450;
const int STAND_TEMP     = 150;
const int MAX_SAFE_TEMP  = 480;
const int MIN_VALID_TEMP = 5;

// زمان‌بندی‌ها
const unsigned long STAND_DELAY_MS      = 30000;
const unsigned long SLEEP_DELAY_MS      = 300000;
const unsigned long SETTING_DURATION_MS = 3000;
const unsigned long BLINK_INTERVAL_MS   = 300;
const unsigned long PID_WINDOW_MS       = 1000;

// ضرایب PID
float Kp = 18.0;
float Ki = 0.8;
float Kd = 3.5;

// الگوی Err روی سون‌سگمنت
const uint8_t SEG_ERR[] = {
  SEG_A | SEG_D | SEG_E | SEG_F | SEG_G, // E
  SEG_E | SEG_G,                         // r
  SEG_E | SEG_G,                         // r
  0x00
};

int setTemp = 250;
int lastStableSetTemp = 250;
bool hasInitPot = false;

bool apdsReady = false;
uint16_t lastProxRaw = 0;
bool onStandPrev = false;
unsigned long standSinceMs = 0;
bool isStandMode = false;
bool isSleeping = false;

unsigned long settingEndTime = 0;
unsigned long lastBlinkToggle = 0;
bool blinkState = true;

unsigned long lastTempRead = 0;
int currentTemp = 0;
bool sensorError = false;

// متغیرهای PID
float integralTerm = 0.0;
float lastError = 0.0;
bool hasPrevError = false;
unsigned long lastPidCompute = 0;
unsigned long windowStartTime = 0;
unsigned long heaterOnTimeMs = 0;
bool heaterOutputState = false;

void setHeaterPin(bool active) {
  heaterOutputState = active;
  digitalWrite(HEATER_PIN, active ? HIGH : LOW);
}

void apdsWriteReg(uint8_t reg, uint8_t val) {
  Wire.beginTransmission(APDS_ADDR);
  Wire.write(0x80 | reg);
  Wire.write(val);
  Wire.endTransmission();
}

bool initApdsProximity() {
  Wire.begin(I2C_SDA_PIN, I2C_SCL_PIN);
  Wire.setClock(100000);

  Wire.beginTransmission(APDS_ADDR);
  if (Wire.endTransmission() != 0) return false;

  apdsWriteReg(0x00, 0x00);
  apdsWriteReg(0x01, 0xFF);
  apdsWriteReg(0x02, 0xFF);
  apdsWriteReg(0x03, 0xFF);
  apdsWriteReg(0x0E, 0x02);
  apdsWriteReg(0x0F, 0x30);
  apdsWriteReg(0x0D, 0x00);
  apdsWriteReg(0x00, 0x05);
  delay(20);
  return true;
}

bool readApdsProximity(uint16_t &outProx) {
  Wire.beginTransmission(APDS_ADDR);
  Wire.write(0x80 | 0x18);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom(APDS_ADDR, (uint8_t)4) != 4) return false;

  uint8_t pdataL = Wire.read();
  uint8_t pdataH = Wire.read();
  Wire.read();
  Wire.read();

  outProx = ((uint16_t)(pdataH & 0x03) << 8) | pdataL;
  return true;
}

bool updateStandStateFromProximity(bool prevStand, uint16_t prox) {
  if (!prevStand && prox >= PROX_ENTER_THRESHOLD) return true;
  if (prevStand && prox <= PROX_EXIT_THRESHOLD) return false;
  return prevStand;
}

int readSmoothPotRaw() {
  long sum = 0;
  const int samples = 16;
  for (int i = 0; i < samples; i++) {
    sum += analogRead(POT_PIN);
    delayMicroseconds(200);
  }
  return (int)(sum / samples);
}

int readPotTemperature() {
  int raw = readSmoothPotRaw();
  int mapped = map(raw, 0, 4095, MIN_SET_TEMP, MAX_SET_TEMP);
  mapped = constrain(mapped, MIN_SET_TEMP, MAX_SET_TEMP);
  return ((mapped + 2) / 5) * 5;
}

int readMax6675Temp(bool &isError) {
  uint16_t v = 0;
  digitalWrite(thermoCS, LOW);
  delayMicroseconds(10);
  for (int i = 15; i >= 0; i--) {
    digitalWrite(thermoCLK, HIGH);
    delayMicroseconds(5);
    if (digitalRead(thermoSO)) v |= (1 << i);
    digitalWrite(thermoCLK, LOW);
    delayMicroseconds(5);
  }
  digitalWrite(thermoCS, HIGH);

  if ((v & 0x4) || (v == 0x0000)) {
    isError = true;
    return -999;
  }

  v >>= 3;
  int tempC = (int)((v * 0.25) + 0.5);

  if (tempC <= MIN_VALID_TEMP) {
    isError = true;
    return -999;
  }

  isError = false;
  return tempC;
}

void wakeFromStandOrSleep(unsigned long now) {
  isStandMode = false;
  isSleeping = false;
  windowStartTime = now;
  lastPidCompute = now;
  hasPrevError = false;
}

void computePid(int targetC, int actualC, unsigned long now) {
  if (isSleeping || sensorError || actualC >= MAX_SAFE_TEMP) {
    integralTerm = 0.0;
    hasPrevError = false;
    heaterOnTimeMs = 0;
    return;
  }

  unsigned long dtMs = (lastPidCompute == 0) ? 250 : (now - lastPidCompute);
  if (dtMs == 0) dtMs = 1;
  float dtSec = dtMs / 1000.0;
  lastPidCompute = now;

  float error = (float)targetC - (float)actualC;

  if (abs(error) < 40.0) {
    integralTerm += Ki * error * dtSec;
    integralTerm = constrain(integralTerm, 0.0, (float)PID_WINDOW_MS);
  } else {
    integralTerm = 0.0;
  }

  float derivative = 0.0;
  if (hasPrevError) {
    derivative = Kd * ((error - lastError) / dtSec);
  }
  lastError = error;
  hasPrevError = true;

  float output = (Kp * error) + integralTerm + derivative;
  if (output < 0.0) output = 0.0;
  if (output > (float)PID_WINDOW_MS) output = (float)PID_WINDOW_MS;

  heaterOnTimeMs = (unsigned long)output;
}

void applyTimeProportionalOutput(unsigned long now) {
  if (isSleeping || sensorError || currentTemp >= MAX_SAFE_TEMP) {
    setHeaterPin(false);
    return;
  }

  if (now - windowStartTime >= PID_WINDOW_MS) {
    windowStartTime += PID_WINDOW_MS;
    if (now - windowStartTime >= PID_WINDOW_MS) {
      windowStartTime = now;
    }
  }

  unsigned long elapsedInWindow = now - windowStartTime;
  bool shouldBeOn = (heaterOnTimeMs > 0) && (elapsedInWindow < heaterOnTimeMs);
  setHeaterPin(shouldBeOn);
}

void showThreeDigitsWithColon(int value, bool withColon) {
  value = constrain(value, 0, 999);

  int d1 = (value / 100) % 10;
  int d2 = (value / 10) % 10;
  int d3 = value % 10;

  uint8_t segs[4];
  segs[0] = 0x00;
  segs[1] = display.encodeDigit(d1);
  segs[2] = display.encodeDigit(d2);
  segs[3] = display.encodeDigit(d3);

  if (withColon) {
    segs[1] |= 0x80;
  }
  display.setSegments(segs);
}

void showNormalNumber(int value) {
  value = constrain(value, -99, 999);
  display.showNumberDec(value, false);
}

void setup() {
  Serial.begin(115200);

  pinMode(HEATER_PIN, OUTPUT);
  setHeaterPin(false);

  pinMode(thermoCS, OUTPUT);
  pinMode(thermoCLK, OUTPUT);
  pinMode(thermoSO, INPUT_PULLUP);
  digitalWrite(thermoCS, HIGH);

  display.setBrightness(0x0a);
  display.clear();

  apdsReady = initApdsProximity();
  if (apdsReady) {
    uint16_t initProx = 0;
    if (readApdsProximity(initProx)) {
      lastProxRaw = initProx;
      onStandPrev = (initProx >= PROX_ENTER_THRESHOLD);
    }
  } else {
    Serial.println("WARN: APDS (0x39) not detected on I2C bus.");
  }

  int initialTemp = readPotTemperature();
  setTemp = initialTemp;
  lastStableSetTemp = initialTemp;
  hasInitPot = true;

  unsigned long startNow = millis();
  if (onStandPrev) standSinceMs = startNow;
  windowStartTime = startNow;
  lastPidCompute = startNow;

  bool dummyErr = false;
  readMax6675Temp(dummyErr);
  delay(50);

  currentTemp = readMax6675Temp(sensorError);
  lastTempRead = millis();
}

void loop() {
  unsigned long now = millis();

  if (now - lastTempRead >= 250) {
    lastTempRead = now;
    currentTemp = readMax6675Temp(sensorError);

    uint16_t proxNow = lastProxRaw;
    if (apdsReady && readApdsProximity(proxNow)) {
      lastProxRaw = proxNow;
    } else if (!apdsReady) {
      apdsReady = initApdsProximity();
    }

    bool onStandNow = updateStandStateFromProximity(onStandPrev, lastProxRaw);
    if (onStandNow && !onStandPrev) {
      standSinceMs = now;
      isStandMode = false;
      isSleeping = false;
    } else if (!onStandNow && onStandPrev) {
      wakeFromStandOrSleep(now);
    }
    onStandPrev = onStandNow;

    if (onStandNow) {
      unsigned long onStandElapsed = now - standSinceMs;
      if (onStandElapsed >= SLEEP_DELAY_MS) {
        if (!isSleeping) {
          isSleeping = true;
          isStandMode = false;
          heaterOnTimeMs = 0;
          setHeaterPin(false);
        }
      } else if (onStandElapsed >= STAND_DELAY_MS) {
        if (!isStandMode && !isSleeping) {
          isStandMode = true;
          blinkState = true;
          lastBlinkToggle = now;
        }
      }
    }

    int effectiveTarget = isStandMode ? STAND_TEMP : setTemp;
    computePid(effectiveTarget, currentTemp, now);
  }

  int newPotTemp = readPotTemperature();
  if (hasInitPot && abs(newPotTemp - lastStableSetTemp) >= 5) {
    setTemp = newPotTemp;
    lastStableSetTemp = newPotTemp;
    settingEndTime = now + SETTING_DURATION_MS;
    blinkState = true;
    lastBlinkToggle = now;
    if (isStandMode || isSleeping) {
      wakeFromStandOrSleep(now);
    }
  }

  applyTimeProportionalOutput(now);

  if ((now < settingEndTime) || (isStandMode && !isSleeping)) {
    if (now - lastBlinkToggle >= BLINK_INTERVAL_MS) {
      lastBlinkToggle = now;
      blinkState = !blinkState;
    }
  }

  if (sensorError || currentTemp >= MAX_SAFE_TEMP) {
    display.setSegments(SEG_ERR);
  } else if (now < settingEndTime) {
    showThreeDigitsWithColon(setTemp, blinkState);
  } else if (isSleeping) {
    display.clear();
  } else if (isStandMode) {
    showThreeDigitsWithColon(currentTemp, blinkState);
  } else {
    showNormalNumber(currentTemp);
  }

  static unsigned long lastPrint = 0;
  if (now - lastPrint >= 500) {
    lastPrint = now;
    int targetNow = isStandMode ? STAND_TEMP : setTemp;
    String line = "Tip: ";
    line += (sensorError || currentTemp >= MAX_SAFE_TEMP) ? "ERR" : String(currentTemp);
    line += " C | Target: " + String(targetNow);
    line += " C | Prox: " + String(lastProxRaw);
    line += " | Stand: " + String(onStandPrev ? "YES" : "NO");
    line += " | HeaterOn: " + String(heaterOnTimeMs) + "ms";
    line += " | Out: " + String(heaterOutputState ? "ON" : "OFF");
    line += " | State: ";
    if (now < settingEndTime) line += "SETTING";
    else if (isSleeping) line += "SLEEP";
    else if (isStandMode) line += "STAND";
    else line += "ACTIVE";
    Serial.println(line);
  }
}
