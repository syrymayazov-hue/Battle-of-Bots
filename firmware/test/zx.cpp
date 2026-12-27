#include <Arduino.h>
#include <Servo.h>

constexpr uint8_t  PIN_ESC     = 9;
constexpr uint16_t MIN_US      = 1000;
constexpr uint16_t MAX_US      = 2000;
constexpr uint16_t NEUTRAL_US  = 1500;

Servo esc;
char lineBuf[16];
uint8_t lineLen = 0;
uint16_t currentUs = MIN_US;

void applyPulse(uint16_t us) {
  if (us < MIN_US) us = MIN_US;
  if (us > MAX_US) us = MAX_US;
  currentUs = us;
  esc.writeMicroseconds(currentUs);
  Serial.print(F("OK -> "));
  Serial.print(currentUs);
  Serial.println(F(" us"));
}

void handleCommand(const char* cmd) {
  if (strcmp(cmd, "2000") == 0 || strcmp(cmd, "h") == 0 || strcmp(cmd, "H") == 0) {
    applyPulse(2000);
  } else if (strcmp(cmd, "1500") == 0 || strcmp(cmd, "n") == 0 || strcmp(cmd, "N") == 0) {
    applyPulse(1500);
  } else if (strcmp(cmd, "1000") == 0 || strcmp(cmd, "l") == 0 || strcmp(cmd, "L") == 0) {
    applyPulse(1000);
  } else if (strcmp(cmd, "s") == 0 || strcmp(cmd, "S") == 0) {
    applyPulse(MIN_US);
  } else if (strlen(cmd) > 0) {
    Serial.print(F("Unknown cmd: "));
    Serial.println(cmd);
    Serial.println(F("Use: 2000 (h), 1500 (n), 1000 (l), s (stop 1000)"));
  }
}

void setup() {
  Serial.begin(115200);
  esc.writeMicroseconds(MIN_US);
  esc.attach(PIN_ESC, MIN_US, MAX_US);
  currentUs = MIN_US;

  Serial.println(F("ESC test ready (115200 baud)."));
  Serial.println(F("Commands: 2000 / h = MAX, 1500 / n = NEUTRAL, 1000 / l = MIN, s = STOP"));
}

void loop() {
  while (Serial.available() > 0) {
    char c = (char)Serial.read();
    if (c == '\r' || c == '\n') {
      if (lineLen > 0) {
        lineBuf[lineLen] = '\0';
        handleCommand(lineBuf);
        lineLen = 0;
      }
    } else if (lineLen < sizeof(lineBuf) - 1) {
      lineBuf[lineLen++] = c;
    }
  }
}