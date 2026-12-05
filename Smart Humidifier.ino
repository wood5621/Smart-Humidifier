// Version 0.9 - Pin adjustments. Circuit adjustments. Finalizing. 
#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#include <DHT.h>
#include <OneWire.h>
#include <DallasTemperature.h>
// bare metal
#include "sam.h"
#include <stdint.h>

// --- MAX VALUE % 20kHz PWN PERIOD ---
#define FAN_PWM_MAX 255u
#define FAN_PWM_PERIOD 2399u

// --- OLED SCREEN SETUP ---
#define SCREEN_WIDTH 128
#define SCREEN_HEIGHT 64
#define OLED_RESET    -1
Adafruit_SSD1306 display(SCREEN_WIDTH, SCREEN_HEIGHT, &Wire, OLED_RESET);

// --- SENSOR & PIN SETUP ---
#define DHTPIN 0               // D0 (PA22) - DHT11 data line
#define DHTTYPE DHT11
DHT dht(DHTPIN, DHTTYPE);

const int potPin = A0;         // A0 (PA02) - B10K Potentiometer wiper
const int tankTemp = 2;        // D2 (PA10) - DS18B20 Water Temperature Sensor
const int buttonPin = 3;       // D3 (PA11) - Tactile button (Active LOW to GND)
const int passiveBuzzer = 6;   // D6 (PA20) - Buzzer
const int fanPin = A4;         // A4 (PA05) - Fan PWM control

// --- DS18B20 1-WIRE SETUP ---
OneWire oneWire(tankTemp);
DallasTemperature waterSensor(&oneWire);

// --- STATUS LED PINS (via 1k ohm resistors to GND) ---
const int greenLedPin = 4;     // D4 (PB10) - PWM fan actively running
const int redLedPin = 5;       // D5 (PB11) - Low water warning (HC-SR04 tomorrow)

// --- UI SCREEN & STANDBY STATE ---
int currentScreen = 0;
const int totalScreens = 3;
bool isStandby = false;

// Button debounce & short/long press tracking
bool lastRawButtonState = HIGH;
bool debouncedButtonState = HIGH;
unsigned long lastDebounceTime = 0;
const unsigned long debounceDelay = 40;
unsigned long buttonPressStart = 0;
bool longPressHandled = false;

// Paced & smoothed potentiometer variables
float smoothedPot = 0.0;
int lastPotValue = 0;
int lastTargetHumidity = -1;
unsigned long lastPotSample = 0;
const unsigned long potSampleInterval = 50;

// Knob settle-timer variables
unsigned long lastKnobMoveTime = 0;
const unsigned long knobSettleDelay = 1000;
bool knobPendingChirp = false;

// Cached sensor readings
float currentHumidity = 0.0;
float currentTemperature = 0.0;
float currentWaterTemp = DEVICE_DISCONNECTED_C;
int currentFanPWM = 0;
bool lowWaterAlert = false;    // Will be driven by HC-SR04 tomorrow

unsigned long lastSensorUpdate = 0;
const unsigned long sensorInterval = 1000;

// --- PWM SETUP ---

void fan_pwm_init(void)
{
    // 1. Enable the PORT peripheral clock
    PM->APBBMASK.reg |= PM_APBBMASK_PORT;

    // 2. Enable the TCC0 peripheral bus clock
    PM->APBCMASK.reg |= PM_APBCMASK_TCC0;

    // 3. Connect GCLK0 to TCC0/TCC1
    // Assumes GCLK0 is already running at 48 MHz.
    GCLK->CLKCTRL.reg =
        GCLK_CLKCTRL_ID_TCC0_TCC1 |
        GCLK_CLKCTRL_GEN_GCLK0 |
        GCLK_CLKCTRL_CLKEN;

    while (GCLK->STATUS.bit.SYNCBUSY);

    // 4. Configure PA05 as TCC0/WO[1]
    PORT->Group[0].DIRSET.reg = (1u << 5);

    PORT->Group[0].PMUX[2].reg =
        (PORT->Group[0].PMUX[2].reg & 0x0Fu) | (0x4u << 4);

    PORT->Group[0].PINCFG[5].bit.PMUXEN = 1;

    // 5. Reset TCC0
    TCC0->CTRLA.reg = TCC_CTRLA_SWRST;

    while (TCC0->SYNCBUSY.bit.SWRST);

    // 6. Configure Normal PWM mode
    TCC0->WAVE.reg = TCC_WAVE_WAVEGEN_NPWM;

    while (TCC0->SYNCBUSY.bit.WAVE);

    // 7. Set PWM period
    TCC0->PER.reg = FAN_PWM_PERIOD;

    while (TCC0->SYNCBUSY.bit.PER);

    // 8. Initial duty cycle = 0%
    TCC0->CC[1].reg = 0;

    while (TCC0->SYNCBUSY.reg & TCC_SYNCBUSY_CC1);

    // 9. Enable TCC0, prescaler = DIV1
    TCC0->CTRLA.reg =
        TCC_CTRLA_PRESCALER_DIV1 |
        TCC_CTRLA_ENABLE;

    while (TCC0->SYNCBUSY.bit.ENABLE);
}

// --- SET PWN ---

void fan_pwm_set(uint8_t pwm)
{
    uint32_t compare;

    if (pwm == 0)
    {
        compare = 0;
    }
    else if (pwm == 255)
    {
        compare = FAN_PWM_PERIOD + 1u;
    }
    else
    {
        compare =
            ((uint32_t)pwm * (FAN_PWM_PERIOD + 1u)) / 255u;
    }

    TCC0->CC[1].reg = compare;

    while (TCC0->SYNCBUSY.reg & TCC_SYNCBUSY_CC1);
}

void setup() {
  Serial.begin(9600);
  dht.begin();

  // Start DS18B20 in non-blocking mode and trigger first conversion
  waterSensor.begin();
  waterSensor.setWaitForConversion(false);
  waterSensor.requestTemperatures();

  if (!display.begin(SSD1306_SWITCHCAPVCC, 0x3C)) {
    Serial.println(F("SSD1306 allocation failed"));
    while (1);
  }

  pinMode(buttonPin, INPUT_PULLUP);
  pinMode(passiveBuzzer, OUTPUT);
  fan_pwm_init(); // formerly "pinMode(fanPin, OUTPUT);"

  pinMode(greenLedPin, OUTPUT);
  pinMode(redLedPin, OUTPUT);

  // Initialize baseline knob reading
  int initialRead = analogRead(potPin);
  smoothedPot = initialRead;
  lastPotValue = initialRead;
  lastTargetHumidity = constrain(map(initialRead, 0, 1015, 30, 70), 30, 70);

  display.clearDisplay();
  display.setTextSize(1);
  display.setTextColor(SSD1306_WHITE);
  display.setCursor(0, 0);
  display.println(F("Smart Humidifier"));
  display.println(F("System Ready..."));
  display.display();

  // Sequential LED self-test on boot (Green D4 -> Red D5)
  digitalWrite(greenLedPin, HIGH); delay(200); digitalWrite(greenLedPin, LOW);
  digitalWrite(redLedPin, HIGH);   delay(200); digitalWrite(redLedPin, LOW);
  delay(900);
}

void loop() {
  unsigned long now = millis();
  bool forceDisplayUpdate = false;

  // 1. Debounced Button Check (Short Press = Next Screen | Hold 1.5s = Standby)
  bool reading = digitalRead(buttonPin);
  if (reading != lastRawButtonState) {
    lastDebounceTime = now;
  }

  if ((now - lastDebounceTime) > debounceDelay) {
    if (reading != debouncedButtonState) {
      debouncedButtonState = reading;

      if (debouncedButtonState == LOW) {
        buttonPressStart = now;
        longPressHandled = false;
      } else if (!longPressHandled) {
        if (isStandby) {
          isStandby = false;
          display.ssd1306_command(SSD1306_DISPLAYON);
          tone(passiveBuzzer, 2500, 100);
          forceDisplayUpdate = true;
        } else {
          currentScreen = (currentScreen + 1) % totalScreens;
          tone(passiveBuzzer, 2000, 80);
          forceDisplayUpdate = true;
        }
      }
    }
  }
  lastRawButtonState = reading;

  // Check for 1.5s Long Press to toggle Standby Mode
  if (debouncedButtonState == LOW && !longPressHandled && (now - buttonPressStart >= 1500)) {
    longPressHandled = true;
    isStandby = !isStandby;

    if (isStandby) {
      currentFanPWM = 0;
      fan_pwm_set(0);
      knobPendingChirp = false;

      // Turn off all status LEDs in Standby
      digitalWrite(greenLedPin, LOW);
      digitalWrite(redLedPin, LOW);

      tone(passiveBuzzer, 1200, 150);

      display.clearDisplay();
      display.setTextSize(1);
      display.setCursor(18, 28);
      display.println(F("STANDBY MODE..."));
      display.display();
      delay(700);
      display.ssd1306_command(SSD1306_DISPLAYOFF);
    } else {
      display.ssd1306_command(SSD1306_DISPLAYON);
      tone(passiveBuzzer, 2500, 150);
      forceDisplayUpdate = true;
    }
  }

  // If in Standby Mode, keep knob baseline synced silently and skip active control
  if (isStandby) {
    smoothedPot = analogRead(potPin);
    lastPotValue = (int)round(smoothedPot);
    lastTargetHumidity = constrain(map(lastPotValue, 0, 1015, 30, 70), 30, 70);
    return;
  }

  // 2. Paced & Smoothed B10K Knob Check
  if (now - lastPotSample >= potSampleInterval) {
    lastPotSample = now;

    int rawPot = analogRead(potPin);
    smoothedPot = (0.25 * rawPot) + (0.75 * smoothedPot);
    int potValue = (int)round(smoothedPot);
    int targetHumidity = constrain(map(potValue, 0, 1015, 30, 70), 30, 70);

    if (targetHumidity != lastTargetHumidity && abs(potValue - lastPotValue) >= 22) {
      lastTargetHumidity = targetHumidity;
      lastPotValue = potValue;
      lastKnobMoveTime = now;
      knobPendingChirp = true;
      forceDisplayUpdate = true;
    }
  }

  // 3. Fire ONE chirp once the knob stops moving for 1 second
  if (knobPendingChirp && (now - lastKnobMoveTime >= knobSettleDelay)) {
    knobPendingChirp = false;
    tone(passiveBuzzer, 5000, 100);
    Serial.print(F("Humidity set to: "));
    Serial.println(lastTargetHumidity);
  }

  // 4. Periodic DHT11 & DS18B20 Read
  if (now - lastSensorUpdate >= sensorInterval) {
    lastSensorUpdate = now;

    // Read Room Temp & Humidity
    float h = dht.readHumidity();
    float t = dht.readTemperature();
    if (!isnan(h) && !isnan(t)) {
      currentHumidity = h;
      currentTemperature = t;
    }

    // Read Water Temp from DS18B20, then trigger next background conversion
    float wt = waterSensor.getTempCByIndex(0);
    if (wt != DEVICE_DISCONNECTED_C && wt > -50.0 && wt < 125.0) {
      currentWaterTemp = wt;
    } else {
      currentWaterTemp = DEVICE_DISCONNECTED_C;
    }
    waterSensor.requestTemperatures();

    forceDisplayUpdate = true;
  }

  // 5. Update Fan PWM, Status LEDs & Active OLED Page
  if (forceDisplayUpdate) {
    currentFanPWM = 0;
    if (currentHumidity > 0.0 && currentHumidity < lastTargetHumidity) {
      currentFanPWM = map(lastTargetHumidity - currentHumidity, 0, 40, 100, 255);
      currentFanPWM = constrain(currentFanPWM, 0, 255);
    }
    fan_pwm_set(currentFanPWM); //formerly "analogWrite(fanPin, currentFanPWM);"

    // Update Status LEDs
    bool fanRunning = (currentFanPWM > 0);
    digitalWrite(greenLedPin, fanRunning ? HIGH : LOW);
    digitalWrite(redLedPin, lowWaterAlert ? HIGH : LOW);

    renderOLED();
  }
}

//--- SET FAN PWN ---




void renderOLED() {
  display.clearDisplay();
  display.setTextSize(1);
  display.setTextColor(SSD1306_WHITE);
  display.setCursor(0, 0);

  if (currentScreen == 0) {
    // --- PAGE 1: MAIN HUMIDITY CONTROL ---
    display.println(F("HUMIDIFIER      [1/3]"));
    display.println(F("---------------------"));
    display.print(F("Room Hum: "));
    display.print(currentHumidity, 1);
    display.println(F(" %"));

    display.print(F("Room Temp: "));
    display.print(currentTemperature, 1);
    display.println(F(" C"));

    display.println(F("---------------------"));
    display.print(F("Set Humidity: "));
    display.print(lastTargetHumidity);
    display.println(F(" %"));

  } else if (currentScreen == 1) {
    // --- PAGE 2: TANK SENSORS ---
    display.println(F("TANK SENSORS    [2/3]"));
    display.println(F("---------------------"));
    display.println(F("Water Lvl: Pending"));

    display.print(F("Water Tmp: "));
    if (currentWaterTemp == DEVICE_DISCONNECTED_C) {
      display.println(F("--.- C"));
    } else {
      display.print(currentWaterTemp, 1);
      display.println(F(" C"));
    }

  } else if (currentScreen == 2) {
    // --- PAGE 3: SYSTEM & HARDWARE DEBUG ---
    display.println(F("SYSTEM INFO     [3/3]"));
    display.println(F("---------------------"));
    display.print(F("Fan PWM:   "));
    display.print(currentFanPWM);
    display.println(F(" / 255"));

    display.print(F("Knob ADC:  "));
    display.println(lastPotValue);

    display.print(F("Uptime:    "));
    display.print(millis() / 1000);
    display.println(F(" s"));

    display.println(F("Hold D3 1.5s: Standby"));
  }

  display.display();
}
