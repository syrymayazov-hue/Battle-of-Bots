#include <Arduino.h>
#include <Servo.h>

// ===================== РЕЖИМ ESC И РАБОТЫ =====================
enum EscMode : uint8_t {
  ESC_UNIDIR,     // Обычный ESC: 1000 мкс = стоп, 2000 мкс = макс
  ESC_BIDIR_FWD   // Реверсивный ESC: 1500 мкс = стоп, вращение только в одну сторону
};

// Выбери режим своего ESC:
constexpr EscMode ESC_MODE          = ESC_UNIDIR;
constexpr bool    WEAPON_REVERSE    = false;    // Только для ESC_BIDIR_FWD

// Включи true на время калибровки крайних точек ESC, затем верни в false!
constexpr bool    CALIBRATION_MODE  = false;

// ===================== ПИНЫ И КАНАЛЫ =====================
constexpr uint32_t CRSF_BAUD        = 400000;
constexpr uint8_t  PIN_WEAPON_ESC   = 9;
constexpr uint8_t  PIN_LED          = LED_BUILTIN;

constexpr uint8_t  WEAPON_CHANNEL   = 9;       // Скорость орудия на CH10 (1..16)
constexpr uint8_t  ARM_CHANNEL      = 5;        // 0 = без ARM, иначе 1..16

static_assert(WEAPON_CHANNEL >= 1 && WEAPON_CHANNEL <= 16, "WEAPON_CHANNEL must be 1..16");
static_assert(ARM_CHANNEL <= 16, "ARM_CHANNEL must be 0..16");

// ===================== ТАЙМИНГИ И ПОРОГИ =====================
constexpr uint32_t LINK_TIMEOUT_MS  = 200;
constexpr uint32_t FRAME_GAP_US     = 400;
constexpr uint32_t ESC_BOOT_MS      = 2000;
constexpr uint32_t MAX_DT_MS        = 50;       // Защита от скачков при лагах цикла

constexpr uint16_t RC_MIN_US        = 990;
constexpr uint16_t RC_MAX_US        = 2005;
constexpr uint16_t ARM_THRESHOLD_US = 1500;
constexpr uint16_t THROTTLE_ZERO_US = 1050;     // Ниже этого значения — гарантированный 0
constexpr uint16_t THROTTLE_DB_US   = 20;       // Мёртвая зона вокруг нуля управления

constexpr uint16_t ESC_MIN_US       = 1000;
constexpr uint16_t ESC_MAX_US       = 2000;
constexpr uint16_t ESC_IDLE_US      = 1020;     // UNIDIR: старт вращения после стопа
constexpr uint16_t ESC_NEUTRAL_US   = 1500;     // BIDIR: нейтраль (стоп)
constexpr uint16_t ESC_BIDIR_DB_US  = 30;       // BIDIR: мёртвая зона вокруг нейтрали

// Плавность по команде 0..1000 (0 = мгновенно)
constexpr int16_t  CMD_MAX          = 1000;
constexpr int16_t  RAMP_UP_PER_MS   = 4;        // ~250 мс до максимума
constexpr int16_t  RAMP_DOWN_PER_MS = 12;       // Быстрый сброс газа в стоп

constexpr uint16_t ESC_STOP_US = (ESC_MODE == ESC_UNIDIR) ? ESC_MIN_US : ESC_NEUTRAL_US;

constexpr uint8_t  CRSF_MAX_FRAME     = 64;
constexpr uint8_t  CRSF_TYPE_CHANNELS = 0x16;
constexpr uint8_t  CRSF_CHANNELS_LEN  = 24;
constexpr uint8_t  CRSF_CHANNELS_CNT  = 16;

// ===================== СОСТОЯНИЕ =====================
Servo    weaponEsc;
uint16_t rc[CRSF_CHANNELS_CNT];
uint8_t  buf[CRSF_MAX_FRAME];
uint8_t  idx         = 0;
uint8_t  expLen      = 0;

uint32_t bootMs      = 0;
uint32_t lastByteUs  = 0;
uint32_t lastFrameMs = 0;
uint32_t lastCtrlMs  = 0;

bool     hasLink     = false;
bool     armOffSeen  = false;
bool     weaponReady = false;
int16_t  curCmd      = 0;
uint16_t lastSentUs  = 0;

// ===================== CRSF =====================
static inline bool isSync(uint8_t b) {
  return b == 0xC8 || b == 0xEE || b == 0xEA || b == 0xEC || b == 0xC0;
}

static uint8_t crc8(const uint8_t* d, uint8_t len) {
  uint8_t crc = 0;
  for (uint8_t i = 0; i < len; i++) {
    crc ^= d[i];
    for (uint8_t b = 0; b < 8; b++) {
      crc = (crc & 0x80) ? (uint8_t)((crc << 1) ^ 0xD5) : (uint8_t)(crc << 1);
    }
  }
  return crc;
}

static void unpackChannels(const uint8_t* p) {
  uint32_t bits = 0;
  uint8_t  bitCnt = 0, pos = 0;
  for (uint8_t ch = 0; ch < CRSF_CHANNELS_CNT; ch++) {
    while (bitCnt < 11) {
      bits |= ((uint32_t)p[pos++]) << bitCnt;
      bitCnt += 8;
    }
    uint16_t ticks = (uint16_t)(bits & 0x07FFU);
    bits >>= 11;
    bitCnt -= 11;

    uint16_t us = (uint16_t)((((uint32_t)ticks * 5UL) >> 3) + 880UL);
    if (us < RC_MIN_US) us = RC_MIN_US;
    if (us > RC_MAX_US) us = RC_MAX_US;
    rc[ch] = us;
  }
}

static void parseFrame(const uint8_t* f, uint8_t len) {
  if (len < 4 || f[2] != CRSF_TYPE_CHANNELS || f[1] != CRSF_CHANNELS_LEN) return;
  if (crc8(&f[2], (uint8_t)(len - 3)) != f[len - 1]) return;
  unpackChannels(&f[3]);
  lastFrameMs = millis();
  hasLink = true;
}

static void pollCrsf() {
  if (Serial.available() == 0) {
    if (idx > 0 && ((uint32_t)micros() - lastByteUs > FRAME_GAP_US)) idx = 0;
    return;
  }
  while (Serial.available() > 0) {
    uint8_t b = (uint8_t)Serial.read();
    lastByteUs = (uint32_t)micros();

    if (idx == 0) {
      if (isSync(b)) buf[idx++] = b;
      continue;
    }
    if (idx == 1) {
      if (b < 2 || b > (CRSF_MAX_FRAME - 2)) {
        idx = 0;
        if (isSync(b)) buf[idx++] = b;
        continue;
      }
      buf[idx++] = b;
      expLen = (uint8_t)(b + 2);
      continue;
    }
    buf[idx++] = b;
    if (idx >= expLen) {
      parseFrame(buf, expLen);
      idx = 0;
    }
  }
}

// ===================== БЕЗОПАСНЫЙ ВЫХОД НА ESC =====================
static inline bool isArmActive() {
  if (ARM_CHANNEL == 0) return true;
  return rc[ARM_CHANNEL - 1] >= ARM_THRESHOLD_US;
}

static uint16_t clampSafe(uint16_t us) {
  if (ESC_MODE == ESC_BIDIR_FWD) {
    if (!WEAPON_REVERSE && us < ESC_NEUTRAL_US) us = ESC_NEUTRAL_US;
    if ( WEAPON_REVERSE && us > ESC_NEUTRAL_US) us = ESC_NEUTRAL_US;
  }
  if (us < ESC_MIN_US) us = ESC_MIN_US;
  if (us > ESC_MAX_US) us = ESC_MAX_US;
  return us;
}

static void setEscUs(uint16_t us) {
  us = clampSafe(us);
  if (us != lastSentUs) {
    weaponEsc.writeMicroseconds(us);
    lastSentUs = us;
  }
}

static int16_t stickToCmd(uint16_t w) {
  uint16_t zeroCutoff = (uint16_t)(THROTTLE_ZERO_US + THROTTLE_DB_US);
  if (w <= zeroCutoff) return 0;
  int32_t span = (int32_t)RC_MAX_US - (int32_t)zeroCutoff;
  if (span <= 0) return 0;
  int32_t v = ((int32_t)(w - zeroCutoff) * CMD_MAX) / span;
  if (v < 0) v = 0;
  if (v > CMD_MAX) v = CMD_MAX;
  return (int16_t)v;
}

static uint16_t cmdToUs(int16_t cmd) {
  if (cmd <= 0) return ESC_STOP_US;
  if (cmd > CMD_MAX) cmd = CMD_MAX;

  if (ESC_MODE == ESC_UNIDIR) {
    return (uint16_t)(ESC_IDLE_US + ((int32_t)cmd * (ESC_MAX_US - ESC_IDLE_US)) / CMD_MAX);
  }
  uint16_t off = (uint16_t)(ESC_BIDIR_DB_US +
                 ((int32_t)cmd * (ESC_MAX_US - ESC_NEUTRAL_US - ESC_BIDIR_DB_US)) / CMD_MAX);
  return WEAPON_REVERSE ? (uint16_t)(ESC_NEUTRAL_US - off) : (uint16_t)(ESC_NEUTRAL_US + off);
}

static void applyRamp(int16_t target, uint32_t dtMs) {
  if (dtMs == 0) return;
  if (dtMs > MAX_DT_MS) dtMs = MAX_DT_MS;

  if (target > curCmd) {
    if (RAMP_UP_PER_MS == 0) {
      curCmd = target;
    } else {
      int32_t step = (int32_t)RAMP_UP_PER_MS * (int32_t)dtMs;
      curCmd = ((int32_t)curCmd + step >= target) ? target : (int16_t)(curCmd + step);
    }
  } else if (target < curCmd) {
    if (RAMP_DOWN_PER_MS == 0) {
      curCmd = target;
    } else {
      int32_t step = (int32_t)RAMP_DOWN_PER_MS * (int32_t)dtMs;
      curCmd = ((int32_t)curCmd - step <= target) ? target : (int16_t)(curCmd - step);
    }
  }
}

static void updateWeapon(uint32_t nowMs, uint32_t dtMs) {
  if (CALIBRATION_MODE) {
    curCmd = 0;
    weaponReady = false;
    armOffSeen = false;
    if ((nowMs - bootMs) < 3000UL) {
      setEscUs(ESC_MAX_US);
    } else {
      setEscUs(ESC_STOP_US);
    }
    return;
  }

  if ((nowMs - bootMs) < ESC_BOOT_MS) {
    curCmd = 0;
    weaponReady = false;
    armOffSeen = false;
    setEscUs(ESC_STOP_US);
    return;
  }

  int16_t target = 0;

  if (!hasLink) {
    weaponReady = false;
    armOffSeen = false;
    target = 0;
  } else {
    int16_t stick = stickToCmd(rc[WEAPON_CHANNEL - 1]);
    bool armOn = isArmActive();

    if (ARM_CHANNEL != 0) {
      if (!armOn) {
        armOffSeen = true;
        weaponReady = false;
      } else if (armOffSeen && !weaponReady && stick == 0) {
        weaponReady = true;
      }
    } else {
      if (!weaponReady && stick == 0) {
        weaponReady = true;
      }
    }

    if (weaponReady && armOn) {
      target = stick;
    } else {
      target = 0;
    }
  }

  applyRamp(target, dtMs);
  setEscUs(cmdToUs(curCmd));
}

static void updateLed(uint32_t nowMs) {
  bool on;
  if (CALIBRATION_MODE) {
    on = (nowMs / 250) % 2;
  } else if (!hasLink) {
    on = (nowMs / 100) % 2;
  } else if (curCmd != 0) {
    on = true;
  } else if (!weaponReady) {
    uint16_t ph = nowMs % 1000;
    on = (ph < 100) || (ph >= 200 && ph < 300);
  } else {
    on = (nowMs / 500) % 2;
  }
  digitalWrite(PIN_LED, on ? HIGH : LOW);
}

// ===================== SETUP & LOOP =====================
void setup() {
  pinMode(PIN_LED, OUTPUT);
  for (uint8_t i = 0; i < CRSF_CHANNELS_CNT; i++) rc[i] = RC_MIN_US;

  uint16_t initUs = CALIBRATION_MODE ? ESC_MAX_US : ESC_STOP_US;
  weaponEsc.writeMicroseconds(clampSafe(initUs));
  weaponEsc.attach(PIN_WEAPON_ESC, ESC_MIN_US, ESC_MAX_US);
  setEscUs(initUs);

  bootMs = millis();
  lastCtrlMs = bootMs;
  Serial.begin(CRSF_BAUD);
}

void loop() {
  pollCrsf();

  uint32_t nowMs = millis();
  if (hasLink && ((nowMs - lastFrameMs) > LINK_TIMEOUT_MS)) {
    hasLink = false;
  }

  uint32_t dtMs = nowMs - lastCtrlMs;
  if (dtMs >= 1) {
    lastCtrlMs = nowMs;
    updateWeapon(nowMs, dtMs);
    updateLed(nowMs);
  }
}