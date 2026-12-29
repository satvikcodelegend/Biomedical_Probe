/*
  FORCE SENSOR CONNECTION DIAGNOSTIC
  Target: Waveshare ESP32-S3-Touch-LCD-1.28
  Assumption: analog-voltage sensor output connected to GPIO15.

  Electrical safety:
  - Common GND between sensor/interface and ESP32-S3.
  - GPIO15 signal must remain in the 0..3.3 V range.
  - Do not connect a 5 V output directly.
  - A bare strain-gauge bridge or HX711 is NOT an analog voltage output.
*/
#include <Arduino.h>

static constexpr int FORCE_ADC_PIN = 15;
static constexpr int ADC_MAX = 4095;
static constexpr uint8_t SAMPLES = 16;
static constexpr int RESPONSE_THRESHOLD = 25;
static constexpr uint32_t BASELINE_MS = 1500;

uint16_t baselineRaw = 0;
bool responseSeen = false;
uint32_t lastPrint = 0;

uint16_t readAverageRaw() {
  uint32_t sum = 0;
  for (uint8_t i = 0; i < SAMPLES; ++i) {
    sum += analogRead(FORCE_ADC_PIN);
    delayMicroseconds(250);
  }
  return (uint16_t)(sum / SAMPLES);
}

uint16_t readAverageMilliVolts() {
  uint32_t sum = 0;
  for (uint8_t i = 0; i < SAMPLES; ++i) {
    sum += analogReadMilliVolts(FORCE_ADC_PIN);
    delayMicroseconds(250);
  }
  return (uint16_t)(sum / SAMPLES);
}

void setup() {
  Serial.begin(115200);
  delay(1200);
  analogReadResolution(12);
  analogSetPinAttenuation(FORCE_ADC_PIN, ADC_11db);
  pinMode(FORCE_ADC_PIN, INPUT);

  Serial.println();
  Serial.println(F("ESP32-S3 FORCE INPUT TEST"));
  Serial.println(F("GPIO15 analog ADC | 12 bit | 115200 baud"));
  Serial.println(F("Remove load: capturing zero baseline for 1.5 seconds"));

  uint32_t sum = 0, count = 0;
  uint16_t minRaw = ADC_MAX, maxRaw = 0;
  const uint32_t start = millis();
  while (millis() - start < BASELINE_MS) {
    const uint16_t raw = readAverageRaw();
    sum += raw;
    if (raw < minRaw) minRaw = raw;
    if (raw > maxRaw) maxRaw = raw;
    ++count;
  }
  baselineRaw = count ? (uint16_t)(sum / count) : readAverageRaw();
  Serial.printf("BASELINE raw=%u | spread=%u counts | mV=%u\n",
                baselineRaw, (uint16_t)(maxRaw - minRaw), readAverageMilliVolts());
  Serial.println(F("Now press gently, hold, then release the force sensor."));
  Serial.println(F("Look for SIGNAL RESPONSE SEEN and changing ADC/mV."));
}

void loop() {
  const uint16_t raw = readAverageRaw();
  const uint16_t mv = readAverageMilliVolts();
  const int delta = (int)raw - (int)baselineRaw;
  if (abs(delta) >= RESPONSE_THRESHOLD) responseSeen = true;
  const char *rail = raw <= 8 ? "LOW-RAIL" : (raw >= ADC_MAX - 8 ? "HIGH-RAIL" : "OK");

  if (millis() - lastPrint >= 250) {
    lastPrint = millis();
    Serial.printf("raw=%4u | mV=%4u | delta=%+5d | %s | %s\n",
                  raw, mv, delta, responseSeen ? "SIGNAL RESPONSE SEEN" : "NO RESPONSE YET", rail);
  }
  delay(10);
}
