#include <Arduino.h>
#include <stdio.h>

static const uint8_t PIN_DS_D = 4; // D2 on NodeMCU / Wemos D1 Mini
static const uint8_t PIN_DS_S = 5; // D1 on NodeMCU / Wemos D1 Mini
static unsigned long s_last_log_ms = 0;
static uint32_t s_tick = 0;

void setup() {
  pinMode(PIN_DS_D, INPUT_PULLUP);
  pinMode(PIN_DS_S, INPUT_PULLUP);

  Serial.begin(115200);
  unsigned long start = millis();
  while (!Serial && (millis() - start < 3000)) {
    delay(10);
  }
  Serial.println("ESP8266 initialized in IDLE SAFE mode (INPUT_PULLUP)");
}

void loop() {
  unsigned long now = millis();
  if (now - s_last_log_ms >= 2000) {
    s_last_log_ms = now;
    char buf[96];
    snprintf(buf, sizeof(buf), "ESP8266 IDLE SAFE [%lu]: D(GPIO4)=%d S(GPIO5)=%d",
             (unsigned long)s_tick++, digitalRead(PIN_DS_D), digitalRead(PIN_DS_S));
    Serial.println(buf);
  }
}
