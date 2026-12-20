/*
 * ============================================================================
 * PROJECT : Gordak 936 DIY Soldering Station Controller
 * MCU     : ESP32-C3 (3.3V Logic)
 * PURPOSE : Closed-loop PID temperature controller with Time-Proportional
 *           AC heater switching, 2-stage stand logic (Active LOW / GND when
 *           iron is on stand: 30s standby at 150 C with blinking colon ->
 *           5m deep sleep with heater OFF & display OFF), 3-digit TM1637
 *           display, and numbered error codes.
 *
 * [PINOUT & HARDWARE MAP]
 * - GPIO0  (ADC)         : Temperature set potentiometer (0..3.3V -> 150..450 C)
 * - GPIO1  (INPUT_PULLUP): Stand / cradle sensor (LOW / GND when iron is on stand;
 *                           HIGH when iron is off stand)
 * - GPIO3  (OUTPUT)      : Heater command -> series resistor -> MOC3063 Pin 1
 *                          (with external pull-down resistor on optocoupler input
 *                           to prevent noise/floating false triggers; drives BT137)
 * - GPIO4  (INPUT_PULLUP): MAX6675 SO (SPI data out from thermocouple IC)
 * - GPIO5  (OUTPUT)      : MAX6675 CS (Chip Select, active LOW)
 * - GPIO6  (OUTPUT)      : MAX6675 SCK (SPI clock)
 * - GPIO7  (OUTPUT)      : TM1637 DIO (4-digit 7-segment display data)
 * - GPIO10 (OUTPUT)      : TM1637 CLK (4-digit 7-segment display clock)
 *
 * [POWER, ISOLATION & SAFETY NOTES]
 * - Heater power stage : Galvanically isolated transformer (~28V AC open / ~23.5V AC under load)
 * - Soldering iron tip : Connected to protective Earth ground (Pin 3 on handle connector)
 * - Thermocouple K     : Verified polarity (Pin 5 = +, Pin 4 = -)
 * - Fault & sleep cut  : Any error code (ERR-01 / ERR-02) or 5-minute SLEEP mode
 *                        forces HEATER_PIN LOW (0V) so TRIAC is completely OFF.
 *
 * [OPERATING MODES & TIMING]
 * - ACTIVE  : Iron off stand (GPIO1 == HIGH); tracks potentiometer setTemp (150..450 C)
 *             via PID (1000ms window). Display shows live tip temp (colon OFF).
 * - SETTING : Triggered for 3,000ms (3s) when potentiometer changes; shows 3-digit
 *             target setTemp with blinking center colon (300ms interval).
 * - STAND   : After 30,000ms (30s) on stand (GPIO1 == LOW), target becomes
 *             STAND_TEMP (150 C). Display shows live temp with blinking colon.
 * - SLEEP   : After 300,000ms (5m) total on stand (GPIO1 == LOW), heater is
 *             forced OFF (GPIO3 == LOW) and TM1637 display turns completely OFF.
 * - WAKE    : Removing iron from stand (GPIO1 == HIGH) or turning pot wakes the
 *             station immediately and restores previous setTemp.
 *
 * [COLON INDICATOR RULES]
 * - Blinking (300ms) : ONLY in SETTING mode (3s) and STAND mode (30s..5m).
 * - OFF / Inactive   : In normal ACTIVE mode (display is OFF in SLEEP mode).
 *
 * [ERROR CODES]
 * - ERR-01 (Display: E.01) : MAX6675 thermocouple fault / open circuit / SPI read error.
 * - ERR-02 (Display: E.02) : Over-temperature safety trip (actualTemp >= MAX_SAFE_TEMP 480 C).
 * ============================================================================
 */

#include <TM1637Display.h>

// پایه‌های نمایشگر TM1637
const int CLK_PIN = 10;
const int DIO_PIN = 7;
TM1637Display display(CLK_PIN, DIO_PIN);

// پایه‌های ماژول MAX6675
const int thermoSO  = 4;
const int thermoCS  = 5;
const int thermoCLK = 6;

// پایه‌های ولوم، سنسور پایه و فرمان هیتر (MOC3063 + BT137)
const int POT_PIN    = 0;
const int STAND_PIN  = 1; // هنگام قرار گرفتن روی استند به GND وصل می‌شود (LOW = روی استند)
const int HEATER_PIN = 3; // از طریق مقاومت سری به پایه 1 MOC3063 (همراه با پول‌داون روی ورودی اپتوکوپل)

// محدوده دما و ایمنی (درجه سانتی‌گراد)
const int MIN_SET_TEMP  = 150;
const int MAX_SET_TEMP  = 450;
const int STAND_TEMP    = 150; // دمای هدف در حالت ایستگاه (بعد از 30 ثانیه)
const int MAX_SAFE_TEMP = 480;

// زمان‌بندی‌ها (میلی‌ثانیه)
const unsigned long STAND_DELAY_MS      = 30000;  // 30 ثانیه ماندن روی پایه -> ورود به ایستگاه
const unsigned long SLEEP_DELAY_MS      = 300000; // 5 دقیقه ماندن روی پایه -> ورود به خواب کامل
const unsigned long SETTING_DURATION_MS = 3000;   // 3 ثانیه نمایش دمای ستینگ هنگام تغییر ولوم
const unsigned long BLINK_INTERVAL_MS   = 300;    // دوره چشمک زدن نقطه وسط در حالت ستینگ یا ایستگاه
const unsigned long PID_WINDOW_MS       = 1000;   // پنجره Time-Proportional (1 ثانیه)

// ضرایب PID
float Kp = 18.0;
float Ki = 0.8;
float Kd = 3.5;

// الگوی نمایش "Err"
const uint8_t SEG_ERR[] = {
  SEG_A | SEG_D | SEG_E | SEG_F | SEG_G, // E
  SEG_E | SEG_G,                         // r
  SEG_E | SEG_G,                         // r
  0x00
};

int setTemp = 250;
int lastStableSetTemp = 250;
bool hasInitPot = false;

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

// متغیرهای کنترل PID و پنجره زمانی
float integralTerm = 0.0;
float lastError = 0.0;
bool hasPrevError = false;
unsigned long lastPidCompute = 0;
unsigned long windowStartTime = 0;
unsigned long heaterOnTimeMs = 0;
bool heaterOutputState = false;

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

  if (v & 0x4) {
    isError = true;
    return -999;
  }
  isError = false;
  v >>= 3;
  return (int)((v * 0.25) + 0.5);
}

void setHeaterPin(bool active) {
  heaterOutputState = active;
  digitalWrite(HEATER_PIN, active ? HIGH : LOW);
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

  int d1 = (value / 100) % 10; // صدگان
  int d2 = (value / 10) % 10;  // دهگان
  int d3 = value % 10;         // یکان

  uint8_t segs[4];
  segs[0] = 0x00;                     // خانه اول خاموش تا نمایش 3 رقمی بماند
  segs[1] = display.encodeDigit(d1);  // صدگان
  segs[2] = display.encodeDigit(d2);  // دهگان
  segs[3] = display.encodeDigit(d3);  // یکان

  if (withColon) {
    segs[1] |= 0x80; // فعال‌سازی نقطه‌های وسط روی خانه دوم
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

  pinMode(STAND_PIN, INPUT_PULLUP);

  display.setBrightness(0x0a);
  display.clear();

  int initialTemp = readPotTemperature();
  setTemp = initialTemp;
  lastStableSetTemp = initialTemp;
  hasInitPot = true;

  onStandPrev = (digitalRead(STAND_PIN) == LOW);
  if (onStandPrev) {
    standSinceMs = millis();
  }

  unsigned long startNow = millis();
  windowStartTime = startNow;
  lastPidCompute = startNow;
  currentTemp = readMax6675Temp(sensorError);
  lastTempRead = startNow;
}

void loop() {
  unsigned long now = millis();

  // 1. خواندن دمای ترموکوپل، وضعیت پایه (LOW = روی استند) و محاسبه PID هر 250ms
  if (now - lastTempRead >= 250) {
    lastTempRead = now;
    currentTemp = readMax6675Temp(sensorError);

    bool onStandNow = (digitalRead(STAND_PIN) == LOW);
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

  // 2. بررسی تغییر ولوم تنظیم دما (در صورت چرخش از حالت ایستگاه یا خواب خارج می‌شود)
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

  // 3. اعمال خروجی Time-Proportional روی GPIO3 (در حالت خواب کاملاً خاموش است)
  applyTimeProportionalOutput(now);

  // 4. چشمک زدن نقطه وسط برای حالت ستینگ یا ایستگاه
  if ((now < settingEndTime) || (isStandMode && !isSleeping)) {
    if (now - lastBlinkToggle >= BLINK_INTERVAL_MS) {
      lastBlinkToggle = now;
      blinkState = !blinkState;
    }
  }

  // 5. به‌روزرسانی نمایشگر
  if (sensorError) {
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

  // 6. لاگ سریال
  static unsigned long lastPrint = 0;
  if (now - lastPrint >= 500) {
    lastPrint = now;
    int targetNow = isStandMode ? STAND_TEMP : setTemp;
    Serial.print("Tip: ");
    if (sensorError) Serial.print("ERR");
    else Serial.print(currentTemp);
    Serial.print(" C | Target: ");
    Serial.print(targetNow);
    Serial.print(" C | HeaterOn: ");
    Serial.print(heaterOnTimeMs);
    Serial.print("ms | Out: ");
    Serial.print(heaterOutputState ? "ON" : "OFF");
    Serial.print(" | State: ");
    if (now < settingEndTime) Serial.println("SETTING");
    else if (isSleeping) Serial.println("SLEEP");
    else if (isStandMode) Serial.println("STAND");
    else Serial.println("ACTIVE");
  }
}
