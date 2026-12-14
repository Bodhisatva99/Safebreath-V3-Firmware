#include <Arduino.h>
#include <SPI.h>
#include <math.h>
#include <stddef.h>
#include <string.h>
#include <LittleFS.h>
#include <esp_log.h>
#include <esp_partition.h>
#include <esp_timer.h>
#include <driver/gpio.h>
#include <bootloader_random.h>
#include <Adafruit_GFX.h>
#include <Adafruit_ST7789.h>
#include <Fonts/FreeSansBold9pt7b.h>
#include <Fonts/FreeSansBold12pt7b.h>
#include <Fonts/FreeSansBold18pt7b.h>
#include <SerialTransfer.h>
#include <rom/rtc.h>
#include <esp_task_wdt.h>
#include "SharedData.h"

// --------- HARDWARE PINOUT (FIXED) ---------
// ST7789 1.3" 240x240 IPS (No CS pin, BLK -> 3.3V)
#define TFT_SCK       18
#define TFT_MOSI      19
#define TFT_DC        14
#define TFT_RST       21
#define TFT_CS        -1
#define TFT_ROTATION  0

// 5x TTP223 Capacitive Touch Sensors (Active-HIGH)
#define BTN_UP_PIN     25
#define BTN_DOWN_PIN   26
#define BTN_LEFT_PIN   27
#define BTN_RIGHT_PIN  32
#define BTN_SELECT_PIN 33

#define BUZZER_PIN     13

// --------- TIMING & THRESHOLDS ---------
const unsigned long CO_SETTLE_DURATION     = 15000UL;  // ZE07-CO electrochemical settle
const unsigned long WARMUP_DURATION        = 300000UL; // MQ-135 / MQ-6 heater warmup
const unsigned long OVERRIDE_DURATION      = 300000UL;
const unsigned long TREND_WINDOW           = 5000UL;
const unsigned long PAGE_CYCLE_INTERVAL    = 3500UL;
const unsigned long OFFLINE_THRESHOLD      = 6000UL;
const unsigned long ZE07_OFFLINE_THRESHOLD = 9000UL;   // 5-6 retries at 1.5s poll before offline
const unsigned long ZE07_POLL_INTERVAL     = 1500UL;
const unsigned long ZE07_RESP_TIMEOUT      = 600UL;

const float DB_CO  = 2.0f;
const float DB_VOC = 10.0f;
const float DB_LPG = 50.0f;

// --------- COLOR PALETTE (RGB565) ---------
#define COL_BG        0x0842 // Deep midnight obsidian
#define COL_CARD      0x10A4 // Elevated slate glass card
#define COL_CARD_TOP  0x18E6 // Card header / track surface
#define COL_BORDER    0x2987 // Crisp muted border
#define COL_BEVEL     0x424A // Subtle 1px top glass sheen
#define COL_GRID      0x1925 // Subtle chart hairline grid
#define COL_TEXT      0xFFFF // Pure white
#define COL_SUBTEXT   0xBDF7 // Soft silver gray
#define COL_MUTED     0x8C71 // Cool slate gray
#define COL_SAFE      0x1F2B // Crisp emerald mint
#define COL_SAFE_DIM  0x0242 // Shaded green fill
#define COL_WARN      0xFD20 // Warm amber
#define COL_WARN_DIM  0x4180 // Shaded amber fill
#define COL_WARN_BG   0x3120 // Dark amber panel
#define COL_DANG      0xF8E3 // Vibrant crimson red
#define COL_DANG_BG   0x4021 // Dark crimson panel
#define COL_CYAN      0x07DF // Sky aqua
#define COL_CYAN_DIM  0x0249 // Shaded aqua fill
#define COL_BLUE      0x2C9F // Electric blue
#define COL_YELLOW    0xFFE0 // High-vis yellow

static inline uint64_t monotonicMs64() {
  int64_t us = esp_timer_get_time();
  return (us > 0) ? (uint64_t)(us / 1000LL) : 0ULL;
}

static inline bool isGasHazard(bool valid, uint8_t state) {
  return valid && (state == WARNING || state == DANGER);
}
static inline bool isGasWarning(bool valid, uint8_t state) {
  return valid && (state == WARNING);
}
static inline bool isGasDanger(bool valid, uint8_t state) {
  return valid && (state == DANGER);
}
static inline int safeScaledPx(float v, float maxScale, int minPx, int maxPx) {
  if (!isfinite(v) || !isfinite(maxScale) || maxScale <= 0.0f) return minPx;
  float clamped = fminf(fmaxf(v, 0.0f), maxScale);
  return constrain((int)(clamped * (float)maxPx / maxScale), minPx, maxPx);
}

static inline uint16_t blend565(uint16_t c0, uint16_t c1, uint8_t alpha) {
  if (alpha == 0) return c0;
  if (alpha == 255) return c1;
  uint16_t a = alpha + (alpha >> 7);
  uint16_t r0 = (c0 >> 11) & 0x1F, g0 = (c0 >> 5) & 0x3F, b0 = c0 & 0x1F;
  uint16_t r1 = (c1 >> 11) & 0x1F, g1 = (c1 >> 5) & 0x3F, b1 = c1 & 0x1F;
  uint16_t r = (uint16_t)(r0 + (((int32_t)(r1 - r0) * a) >> 8));
  uint16_t g = (uint16_t)(g0 + (((int32_t)(g1 - g0) * a) >> 8));
  uint16_t b = (uint16_t)(b0 + (((int32_t)(b1 - b0) * a) >> 8));
  return (r << 11) | (g << 5) | b;
}

static inline float clamp01(float t) {
  return (t < 0.0f) ? 0.0f : ((t > 1.0f) ? 1.0f : t);
}

static inline float easeOutCubic(float t) {
  t = clamp01(t);
  float u = 1.0f - t;
  return 1.0f - u * u * u;
}

static inline float easeOutBack(float t) {
  t = clamp01(t);
  const float c1 = 1.70158f;
  const float c3 = c1 + 1.0f;
  float u = t - 1.0f;
  return 1.0f + c3 * u * u * u + c1 * u * u;
}

SPIClass tftSPI(VSPI);
Adafruit_ST7789 tft(&tftSPI, TFT_CS, TFT_DC, TFT_RST);

// Flicker-free 240x240 16-bit virtual band canvas with translation, clip rect, and RAM alpha blending
class BandCanvas : public Adafruit_GFX {
public:
  static constexpr int16_t W = 240;
  static constexpr int16_t BAND_H = 80;
  uint16_t *buf = nullptr;
  int16_t bandY = 0;
  int16_t originX = 0, originY = 0;
  int16_t clipX0 = 0, clipY0 = 0, clipX1 = W, clipY1 = 240;

  BandCanvas() : Adafruit_GFX(240, 240) {
    buf = (uint16_t*)malloc((size_t)W * BAND_H * sizeof(uint16_t));
  }
  ~BandCanvas() {
    if (buf) free(buf);
  }
  bool ok() const { return buf != nullptr; }
  void setBand(int16_t y) { bandY = y; }
  void setOrigin(int16_t ox, int16_t oy) { originX = ox; originY = oy; }
  void setClipRect(int16_t x0, int16_t y0, int16_t x1, int16_t y1) {
    clipX0 = max((int16_t)0, x0);
    clipY0 = max((int16_t)0, y0);
    clipX1 = min(W, x1);
    clipY1 = min((int16_t)240, y1);
  }
  void resetClip() { clipX0 = 0; clipY0 = 0; clipX1 = W; clipY1 = 240; }

  bool inBand(int16_t y, int16_t h) const {
    if (originX >= W || originX <= -W) return false;
    int16_t sy0 = y + originY;
    int16_t sy1 = sy0 + h;
    int16_t vy0 = max(bandY, clipY0);
    int16_t vy1 = min((int16_t)(bandY + BAND_H), clipY1);
    return (sy1 > vy0) && (sy0 < vy1);
  }

  void blendPixel(int16_t x, int16_t y, uint16_t color, uint8_t alpha) {
    if (!buf || alpha == 0) return;
    x += originX;
    y += originY;
    int16_t vy0 = max(bandY, clipY0);
    int16_t vy1 = min((int16_t)(bandY + BAND_H), clipY1);
    if (x < clipX0 || x >= clipX1 || y < vy0 || y >= vy1) return;
    uint16_t &dst = buf[(y - bandY) * W + x];
    dst = blend565(dst, color, alpha);
  }

  void drawPixel(int16_t x, int16_t y, uint16_t color) override {
    if (!buf) return;
    x += originX;
    y += originY;
    int16_t vy0 = max(bandY, clipY0);
    int16_t vy1 = min((int16_t)(bandY + BAND_H), clipY1);
    if (x < clipX0 || x >= clipX1 || y < vy0 || y >= vy1) return;
    buf[(y - bandY) * W + x] = color;
  }
  void writePixel(int16_t x, int16_t y, uint16_t color) override {
    drawPixel(x, y, color);
  }
  void writeFastHLine(int16_t x, int16_t y, int16_t w, uint16_t color) override {
    if (!buf || w <= 0) return;
    x += originX;
    y += originY;
    int16_t vy0 = max(bandY, clipY0);
    int16_t vy1 = min((int16_t)(bandY + BAND_H), clipY1);
    if (y < vy0 || y >= vy1) return;
    int16_t x0 = max(x, clipX0);
    int16_t x1 = min((int16_t)(x + w), clipX1);
    if (x0 >= x1) return;
    uint16_t *dst = &buf[(y - bandY) * W + x0];
    for (int16_t xx = x0; xx < x1; xx++) *dst++ = color;
  }
  void drawFastHLine(int16_t x, int16_t y, int16_t w, uint16_t color) override {
    writeFastHLine(x, y, w, color);
  }
  void writeFastVLine(int16_t x, int16_t y, int16_t h, uint16_t color) override {
    if (!buf || h <= 0) return;
    x += originX;
    y += originY;
    if (x < clipX0 || x >= clipX1) return;
    int16_t y0 = max(y, max(bandY, clipY0));
    int16_t y1 = min((int16_t)(y + h), min((int16_t)(bandY + BAND_H), clipY1));
    for (int16_t yy = y0; yy < y1; yy++) buf[(yy - bandY) * W + x] = color;
  }
  void drawFastVLine(int16_t x, int16_t y, int16_t h, uint16_t color) override {
    writeFastVLine(x, y, h, color);
  }
  void fillRect(int16_t x, int16_t y, int16_t w, int16_t h, uint16_t color) override {
    if (!buf || w <= 0 || h <= 0) return;
    x += originX;
    y += originY;
    int16_t x0 = max(x, clipX0);
    int16_t x1 = min((int16_t)(x + w), clipX1);
    if (x0 >= x1) return;
    int16_t y0 = max(y, max(bandY, clipY0));
    int16_t y1 = min((int16_t)(y + h), min((int16_t)(bandY + BAND_H), clipY1));
    for (int16_t yy = y0; yy < y1; yy++) {
      uint16_t *dst = &buf[(yy - bandY) * W + x0];
      for (int16_t xx = x0; xx < x1; xx++) *dst++ = color;
    }
  }
  void writeFillRect(int16_t x, int16_t y, int16_t w, int16_t h, uint16_t color) override {
    fillRect(x, y, w, h, color);
  }
  void fillScreen(uint16_t color) override {
    if (!buf) return;
    uint32_t cc = ((uint32_t)color << 16) | color;
    uint32_t *dst32 = (uint32_t*)buf;
    const uint32_t total32 = ((uint32_t)W * BAND_H) >> 1;
    for (uint32_t i = 0; i < total32; i++) dst32[i] = cc;
  }
};

// --------- COMM & MUTEXES ---------
SerialTransfer nanoTransfer;
SerialTransfer camTransfer;

SystemPacket sysData;
StatusPacket camStatusData;
portMUX_TYPE dataMutex = portMUX_INITIALIZER_UNLOCKED;
portMUX_TYPE cmdMutex  = portMUX_INITIALIZER_UNLOCKED;

struct UiSyncState {
  bool warmedUp;
  bool coReady;
  bool overrideActive;
  uint32_t overrideRemainMs;
  uint8_t calibResult;     // 0=IDLE, 1=SUCCESS, 2=FAILED, 3=CANCELLED
  uint32_t calibElapsedMs;
  uint32_t calibNotifySeq;
  bool calibQueueFull;
  bool coDangerLatched;
  bool vocDangerLatched;
  bool lpgDangerLatched;
  bool flashHealthy;
};
UiSyncState sharedUiSync = {false, false, false, 0, 0, 0, 0, false, false, false, false, false};

// Core 1 -> Core 0 Commands
bool reqFaultReport  = false;
bool reqHealthReport = false;
uint16_t reqFreshCount = 0;
bool reqCalibStart   = false;
bool reqCalibCancel  = false;
bool reqMuteEnable   = false;
bool reqMuteDisable  = false;
uint8_t uiBeepRequest = 0;

enum CalibState { CALIB_IDLE = 0, CALIB_STARTING = 1, CALIB_ACTIVE = 2, CALIB_CANCELLING = 3 };

// --- TRUE WDT/RESET + FLASH POWER-LOSS PERSISTENCE ---
#define DEV_RTC_MAGIC    0x5AFE1244UL
#define EV_QUEUE_SIZE    65
#define URG_QUEUE_SIZE   65
#define EV_USABLE_CAP    (EV_QUEUE_SIZE - 2)
#define URG_USABLE_CAP   (URG_QUEUE_SIZE - 2)
#define CALIB_EVT_CAP    8
#define CALIB_TX_HIST    8

RTC_NOINIT_ATTR uint32_t rtcMagic;
RTC_NOINIT_ATTR bool rtcWarmedUp;
RTC_NOINIT_ATTR uint32_t devSessionID;
RTC_NOINIT_ATTR uint32_t devSequenceCounter;
RTC_NOINIT_ATTR uint32_t syncRequestCounter;
RTC_NOINIT_ATTR uint32_t rtcPendingFreshQueue;
RTC_NOINIT_ATTR bool rtcActiveSyncPending;
RTC_NOINIT_ATTR bool rtcActiveSyncSavedToFlash;
RTC_NOINIT_ATTR SystemPacket rtcActiveSyncPacket;
RTC_NOINIT_ATTR uint32_t eventSequenceCounter;
RTC_NOINIT_ATTR uint32_t persistentUptimeMs;
RTC_NOINIT_ATTR uint8_t evHead;
RTC_NOINIT_ATTR uint8_t evTail;
RTC_NOINIT_ATTR uint8_t urgHead;
RTC_NOINIT_ATTR uint8_t urgTail;
RTC_NOINIT_ATTR bool evLossLatched;
RTC_NOINIT_ATTR uint32_t qDropped;
RTC_NOINIT_ATTR bool thermalLatched;
RTC_NOINIT_ATTR bool coDangerLatched;
RTC_NOINIT_ATTR bool vocDangerLatched;
RTC_NOINIT_ATTR bool lpgDangerLatched;
RTC_NOINIT_ATTR uint8_t rtcCalibState;
RTC_NOINIT_ATTR uint32_t rtcActiveCalibTx;
RTC_NOINIT_ATTR uint32_t rtcCalibStartUptimeMs;
RTC_NOINIT_ATTR uint8_t rtcCalibResult;
RTC_NOINIT_ATTR uint32_t rtcCalibNotifySeq;
RTC_NOINIT_ATTR uint8_t calibEvtCount;
RTC_NOINIT_ATTR EventPacket calibEvents[CALIB_EVT_CAP];
RTC_NOINIT_ATTR uint8_t ackedCalibHead;
RTC_NOINIT_ATTR uint32_t ackedCalibTxs[CALIB_TX_HIST];
RTC_NOINIT_ATTR EventPacket eventQueue[EV_QUEUE_SIZE];
RTC_NOINIT_ATTR EventPacket urgentQueue[URG_QUEUE_SIZE];
RTC_NOINIT_ATTR uint32_t urgFlashGen;

unsigned long lastEventTx  = 0;
unsigned long lastUrgentTx = 0;
unsigned long lastSyncTx   = 0;

// OBC Power-Loss Durable Flash Store
bool obcFlashReady = false;
bool obcFlashHealthy = false;
bool urgFlashDirty = false;
bool urgFlashRetryBackoff = false;
unsigned long lastUrgFlashAttemptMs = 0;
char protectedObcPath[20] = "";

#define OBC_FLASH_MAGIC_V2 0x5AFE0BC2UL
#define OBC_FLASH_MAGIC_V3 0x5AFE0BC3UL
#define OBC_FLASH_MAGIC_V4 0x5AFE0BC4UL
#define OBC_FLASH_MAGIC    0x5AFE0BC5UL
#pragma pack(push, 1)
struct ObcUrgentFlashStoreV2 {
  uint32_t magic;
  uint32_t generation;
  uint8_t count;
  EventPacket items[URG_USABLE_CAP];
  uint32_t checksum;
};
struct ObcUrgentFlashStoreV3 {
  uint32_t magic;
  uint32_t generation;
  uint8_t count;
  EventPacket items[URG_USABLE_CAP];
  uint8_t calibEvtCount;
  EventPacket calibEvents[CALIB_EVT_CAP];
  uint8_t ackedCalibHead;
  uint32_t ackedCalibTxs[CALIB_TX_HIST];
  uint8_t lastCalibResult;
  uint32_t checksum;
};
struct ObcUrgentFlashStoreV4 {
  uint32_t magic;
  uint32_t generation;
  uint8_t count;
  EventPacket items[URG_USABLE_CAP];
  uint8_t normCount;
  EventPacket normItems[EV_USABLE_CAP];
  uint8_t calibEvtCount;
  EventPacket calibEvents[CALIB_EVT_CAP];
  uint8_t ackedCalibHead;
  uint32_t ackedCalibTxs[CALIB_TX_HIST];
  uint8_t lastCalibResult;
  uint32_t pendingFreshQueue;
  uint32_t activeSyncReqId;
  uint32_t checksum;
};
struct ObcUrgentFlashStore {
  uint32_t magic;
  uint32_t generation;
  uint8_t count;
  EventPacket items[URG_USABLE_CAP];
  uint8_t normCount;
  EventPacket normItems[EV_USABLE_CAP];
  uint8_t calibEvtCount;
  EventPacket calibEvents[CALIB_EVT_CAP];
  uint8_t ackedCalibHead;
  uint32_t ackedCalibTxs[CALIB_TX_HIST];
  uint8_t lastCalibResult;
  uint32_t pendingFreshQueue;
  uint8_t activeSyncPending;
  SystemPacket activeSyncPacket;
  uint32_t checksum;
};
#pragma pack(pop)

static ObcUrgentFlashStore obcWorkStore;
static ObcUrgentFlashStore obcBestStore;
static ObcUrgentFlashStore obcReadbackStore;
static union {
  ObcUrgentFlashStoreV2 v2;
  ObcUrgentFlashStoreV3 v3;
  ObcUrgentFlashStoreV4 v4;
} obcLegacyBuf;

static void removeObcIfExists(const char* path) {
  if (LittleFS.exists(path)) LittleFS.remove(path);
}

template <typename T>
static uint32_t computeObcGenericCrc(const T &st) {
  const uint8_t *p = (const uint8_t*)&st;
  uint32_t h = 2166136261UL;
  for (size_t i = 0; i < offsetof(T, checksum); i++) {
    h ^= p[i];
    h *= 16777619UL;
  }
  return h;
}

static bool isObcLittleFsPartitionBlank() {
  const esp_partition_t *part = esp_partition_find_first(
      ESP_PARTITION_TYPE_DATA, ESP_PARTITION_SUBTYPE_DATA_SPIFFS, nullptr);
  if (!part || part->size == 0) return false;
  uint8_t buf[512];
  uint32_t checked = 0;
  for (uint32_t off = 0; off < part->size; off += sizeof(buf)) {
    size_t chunk = sizeof(buf);
    if (off + chunk > part->size) chunk = part->size - off;
    if (esp_partition_read(part, off, buf, chunk) != ESP_OK) return false;
    for (size_t i = 0; i < chunk; i++) {
      if (buf[i] != 0xFF) return false;
    }
    checked += chunk;
    if ((checked & 0x7FFFU) == 0) delay(1);
  }
  return true;
}

static bool initObcLittleFsSafe() {
  if (LittleFS.begin(false)) return true;
  if (!isObcLittleFsPartitionBlank()) return false;
  return LittleFS.begin(true);
}

static bool tryReadObcFlashFile(const char* path, ObcUrgentFlashStore &outSt, bool *outMigrated = nullptr) {
  if (outMigrated) *outMigrated = false;
  File f = LittleFS.open(path, FILE_READ);
  if (!f) return false;
  size_t sz = f.size();
  if (sz == sizeof(ObcUrgentFlashStore)) {
    size_t r = f.read((uint8_t*)&outSt, sizeof(ObcUrgentFlashStore));
    f.close();
    return (r == sizeof(ObcUrgentFlashStore) &&
            outSt.magic == OBC_FLASH_MAGIC &&
            outSt.generation > 0 &&
            outSt.count <= URG_USABLE_CAP &&
            outSt.normCount <= EV_USABLE_CAP &&
            outSt.calibEvtCount <= CALIB_EVT_CAP &&
            outSt.ackedCalibHead < CALIB_TX_HIST &&
            outSt.lastCalibResult <= 3 &&
            outSt.activeSyncPending <= 1 &&
            outSt.checksum == computeObcGenericCrc(outSt));
  }
  if (sz == sizeof(ObcUrgentFlashStoreV4)) {
    size_t r = f.read((uint8_t*)&obcLegacyBuf.v4, sizeof(ObcUrgentFlashStoreV4));
    f.close();
    if (r == sizeof(ObcUrgentFlashStoreV4) &&
        obcLegacyBuf.v4.magic == OBC_FLASH_MAGIC_V4 &&
        obcLegacyBuf.v4.generation > 0 &&
        obcLegacyBuf.v4.count <= URG_USABLE_CAP &&
        obcLegacyBuf.v4.normCount <= EV_USABLE_CAP &&
        obcLegacyBuf.v4.calibEvtCount <= CALIB_EVT_CAP &&
        obcLegacyBuf.v4.ackedCalibHead < CALIB_TX_HIST &&
        obcLegacyBuf.v4.lastCalibResult <= 3 &&
        obcLegacyBuf.v4.checksum == computeObcGenericCrc(obcLegacyBuf.v4)) {
      memset(&outSt, 0, sizeof(outSt));
      outSt.magic = OBC_FLASH_MAGIC;
      outSt.generation = obcLegacyBuf.v4.generation;
      outSt.count = obcLegacyBuf.v4.count;
      for (uint8_t i = 0; i < obcLegacyBuf.v4.count; i++) outSt.items[i] = obcLegacyBuf.v4.items[i];
      outSt.normCount = obcLegacyBuf.v4.normCount;
      for (uint8_t i = 0; i < obcLegacyBuf.v4.normCount; i++) outSt.normItems[i] = obcLegacyBuf.v4.normItems[i];
      outSt.calibEvtCount = obcLegacyBuf.v4.calibEvtCount;
      for (uint8_t i = 0; i < obcLegacyBuf.v4.calibEvtCount; i++) outSt.calibEvents[i] = obcLegacyBuf.v4.calibEvents[i];
      outSt.ackedCalibHead = obcLegacyBuf.v4.ackedCalibHead;
      for (uint8_t i = 0; i < CALIB_TX_HIST; i++) outSt.ackedCalibTxs[i] = obcLegacyBuf.v4.ackedCalibTxs[i];
      outSt.lastCalibResult = obcLegacyBuf.v4.lastCalibResult;
      outSt.pendingFreshQueue = obcLegacyBuf.v4.pendingFreshQueue;
      if (obcLegacyBuf.v4.activeSyncReqId != 0 && outSt.pendingFreshQueue < 0xFFFFFFFFUL) {
        outSt.pendingFreshQueue++;
      }
      if (outMigrated) *outMigrated = true;
      return true;
    }
    return false;
  }
  if (sz == sizeof(ObcUrgentFlashStoreV3)) {
    size_t r = f.read((uint8_t*)&obcLegacyBuf.v3, sizeof(ObcUrgentFlashStoreV3));
    f.close();
    if (r == sizeof(ObcUrgentFlashStoreV3) &&
        obcLegacyBuf.v3.magic == OBC_FLASH_MAGIC_V3 &&
        obcLegacyBuf.v3.generation > 0 &&
        obcLegacyBuf.v3.count <= URG_USABLE_CAP &&
        obcLegacyBuf.v3.calibEvtCount <= CALIB_EVT_CAP &&
        obcLegacyBuf.v3.ackedCalibHead < CALIB_TX_HIST &&
        obcLegacyBuf.v3.lastCalibResult <= 3 &&
        obcLegacyBuf.v3.checksum == computeObcGenericCrc(obcLegacyBuf.v3)) {
      memset(&outSt, 0, sizeof(outSt));
      outSt.magic = OBC_FLASH_MAGIC;
      outSt.generation = obcLegacyBuf.v3.generation;
      outSt.count = obcLegacyBuf.v3.count;
      for (uint8_t i = 0; i < obcLegacyBuf.v3.count; i++) outSt.items[i] = obcLegacyBuf.v3.items[i];
      outSt.calibEvtCount = obcLegacyBuf.v3.calibEvtCount;
      for (uint8_t i = 0; i < obcLegacyBuf.v3.calibEvtCount; i++) outSt.calibEvents[i] = obcLegacyBuf.v3.calibEvents[i];
      outSt.ackedCalibHead = obcLegacyBuf.v3.ackedCalibHead;
      for (uint8_t i = 0; i < CALIB_TX_HIST; i++) outSt.ackedCalibTxs[i] = obcLegacyBuf.v3.ackedCalibTxs[i];
      outSt.lastCalibResult = obcLegacyBuf.v3.lastCalibResult;
      if (outMigrated) *outMigrated = true;
      return true;
    }
    return false;
  }
  if (sz == sizeof(ObcUrgentFlashStoreV2)) {
    size_t r = f.read((uint8_t*)&obcLegacyBuf.v2, sizeof(ObcUrgentFlashStoreV2));
    f.close();
    if (r == sizeof(ObcUrgentFlashStoreV2) &&
        obcLegacyBuf.v2.magic == OBC_FLASH_MAGIC_V2 &&
        obcLegacyBuf.v2.generation > 0 &&
        obcLegacyBuf.v2.count <= URG_USABLE_CAP &&
        obcLegacyBuf.v2.checksum == computeObcGenericCrc(obcLegacyBuf.v2)) {
      memset(&outSt, 0, sizeof(outSt));
      outSt.magic = OBC_FLASH_MAGIC;
      outSt.generation = obcLegacyBuf.v2.generation;
      outSt.count = obcLegacyBuf.v2.count;
      for (uint8_t i = 0; i < obcLegacyBuf.v2.count; i++) outSt.items[i] = obcLegacyBuf.v2.items[i];
      if (outMigrated) *outMigrated = true;
      return true;
    }
    return false;
  }
  f.close();
  return false;
}

static bool writeObcSnapshotRaw(ObcUrgentFlashStore &st, uint32_t targetGen) {
  if (!obcFlashReady) return false;

  const char* stagePath = (strcmp(protectedObcPath, "/urg_obc.tmp") == 0) ? "/urg_obc.alt" : "/urg_obc.tmp";

  size_t total = LittleFS.totalBytes();
  size_t used  = LittleFS.usedBytes();
  size_t freeB = (total >= used) ? (total - used) : 0;
  if (freeB < sizeof(ObcUrgentFlashStore) + 4096) {
    removeObcIfExists(stagePath);
    total = LittleFS.totalBytes();
    used  = LittleFS.usedBytes();
    freeB = (total >= used) ? (total - used) : 0;
    if (freeB < sizeof(ObcUrgentFlashStore) + 4096) return false;
  }

  st.magic = OBC_FLASH_MAGIC;
  st.generation = targetGen;
  st.checksum = computeObcGenericCrc(st);

  removeObcIfExists(stagePath);
  File f = LittleFS.open(stagePath, FILE_WRITE);
  if (!f) return false;
  size_t w = f.write((const uint8_t*)&st, sizeof(ObcUrgentFlashStore));
  f.flush();
  f.close();
  if (w != sizeof(ObcUrgentFlashStore)) return false;

  if (!tryReadObcFlashFile(stagePath, obcReadbackStore) || obcReadbackStore.generation != targetGen) {
    return false;
  }

  if (strcmp(protectedObcPath, "/urg_obc.bak") != 0) {
    removeObcIfExists("/urg_obc.bak");
    if (LittleFS.exists("/urg_obc.bin")) LittleFS.rename("/urg_obc.bin", "/urg_obc.bak");
  } else {
    removeObcIfExists("/urg_obc.bin");
  }

  if (LittleFS.rename(stagePath, "/urg_obc.bin")) {
    urgFlashGen = targetGen;
    protectedObcPath[0] = '\0';
    removeObcIfExists("/urg_obc.bak");
    removeObcIfExists("/urg_obc.tmp");
    removeObcIfExists("/urg_obc.alt");
    return true;
  }
  if (strcmp(protectedObcPath, "/urg_obc.bak") != 0 && LittleFS.exists("/urg_obc.bak")) {
    LittleFS.rename("/urg_obc.bak", "/urg_obc.bin");
  }
  return false;
}

static void populateObcWorkStoreFromRam(ObcUrgentFlashStore &dst) {
  memset(&dst, 0, sizeof(dst));
  uint8_t cnt = 0;
  for (uint8_t i = urgHead; i != urgTail && cnt < URG_USABLE_CAP; i = (i + 1) % URG_QUEUE_SIZE) {
    dst.items[cnt++] = urgentQueue[i];
  }
  dst.count = cnt;

  uint8_t nCnt = 0;
  for (uint8_t i = evHead; i != evTail && nCnt < EV_USABLE_CAP; i = (i + 1) % EV_QUEUE_SIZE) {
    dst.normItems[nCnt++] = eventQueue[i];
  }
  dst.normCount = nCnt;

  dst.calibEvtCount = (calibEvtCount <= CALIB_EVT_CAP) ? calibEvtCount : CALIB_EVT_CAP;
  for (uint8_t i = 0; i < dst.calibEvtCount; i++) dst.calibEvents[i] = calibEvents[i];
  dst.ackedCalibHead = (ackedCalibHead < CALIB_TX_HIST) ? ackedCalibHead : 0;
  for (uint8_t i = 0; i < CALIB_TX_HIST; i++) dst.ackedCalibTxs[i] = ackedCalibTxs[i];
  dst.lastCalibResult = (rtcCalibResult <= 3) ? rtcCalibResult : 0;
  dst.pendingFreshQueue = rtcPendingFreshQueue;
  dst.activeSyncPending = rtcActiveSyncPending ? 1 : 0;
  if (rtcActiveSyncPending) dst.activeSyncPacket = rtcActiveSyncPacket;
}

static bool saveObcStoreToFlash() {
  if (!obcFlashReady) return false;
  populateObcWorkStoreFromRam(obcWorkStore);
  return writeObcSnapshotRaw(obcWorkStore, urgFlashGen + 1);
}

static bool isValidSyncPacketStruct(const SystemPacket &p) {
  return (p.magic == PACKET_MAGIC &&
          p.version >= 0x35 && p.version <= PROTOCOL_VERSION &&
          p.devSessionID != 0 &&
          p.devSequenceID != 0 &&
          p.syncRequestId != 0);
}

static void loadUrgentFromFlashPreserveIds() {
  if (!obcFlashReady) { obcFlashHealthy = false; return; }
  const char* paths[4] = {"/urg_obc.alt", "/urg_obc.tmp", "/urg_obc.bin", "/urg_obc.bak"};
  bool anyFileExists = false;
  bool found = false;
  bool bestWasMigrated = false;
  int bestIdx = -1;

  for (int i = 0; i < 4; i++) {
    bool wasMig = false;
    if (LittleFS.exists(paths[i])) {
      anyFileExists = true;
      if (tryReadObcFlashFile(paths[i], obcWorkStore, &wasMig)) {
        if (!found || obcWorkStore.generation > obcBestStore.generation) {
          obcBestStore = obcWorkStore;
          found = true;
          bestWasMigrated = wasMig;
          bestIdx = i;
        }
      }
    }
  }
  if (!found) {
    obcFlashHealthy = !anyFileExists;
    return;
  }

  urgFlashGen = obcBestStore.generation;
  urgHead = 0;
  urgTail = 0;
  for (uint8_t i = 0; i < obcBestStore.count; i++) {
    urgentQueue[urgTail] = obcBestStore.items[i];
    urgTail = (urgTail + 1) % URG_QUEUE_SIZE;
  }
  evHead = 0;
  evTail = 0;
  for (uint8_t i = 0; i < obcBestStore.normCount; i++) {
    eventQueue[evTail] = obcBestStore.normItems[i];
    evTail = (evTail + 1) % EV_QUEUE_SIZE;
  }
  calibEvtCount = obcBestStore.calibEvtCount;
  for (uint8_t i = 0; i < calibEvtCount; i++) calibEvents[i] = obcBestStore.calibEvents[i];
  ackedCalibHead = obcBestStore.ackedCalibHead;
  for (uint8_t i = 0; i < CALIB_TX_HIST; i++) ackedCalibTxs[i] = obcBestStore.ackedCalibTxs[i];
  rtcCalibResult = obcBestStore.lastCalibResult;

  rtcPendingFreshQueue = obcBestStore.pendingFreshQueue;
  rtcActiveSyncPending = (obcBestStore.activeSyncPending == 1 &&
                          isValidSyncPacketStruct(obcBestStore.activeSyncPacket));
  if (rtcActiveSyncPending) {
    rtcActiveSyncPacket = obcBestStore.activeSyncPacket;
    rtcActiveSyncSavedToFlash = true;
  } else {
    memset(&rtcActiveSyncPacket, 0, sizeof(rtcActiveSyncPacket));
    rtcActiveSyncSavedToFlash = false;
  }

  if (bestIdx != 2 || bestWasMigrated) {
    strncpy(protectedObcPath, paths[bestIdx], sizeof(protectedObcPath) - 1);
    protectedObcPath[sizeof(protectedObcPath) - 1] = '\0';
    obcFlashHealthy = writeObcSnapshotRaw(obcBestStore, obcBestStore.generation + 1);
    if (!obcFlashHealthy) {
      urgFlashDirty = true;
      urgFlashRetryBackoff = true;
      lastUrgFlashAttemptMs = millis();
    }
  } else {
    protectedObcPath[0] = '\0';
    removeObcIfExists("/urg_obc.bak");
    removeObcIfExists("/urg_obc.tmp");
    removeObcIfExists("/urg_obc.alt");
    obcFlashHealthy = true;
  }
}

static bool isSessionUsedInRestoredQueues(uint32_t candidate) {
  if (candidate == 0) return true;
  if (rtcActiveSyncPending && rtcActiveSyncPacket.devSessionID == candidate) return true;
  for (uint8_t i = 0; i < calibEvtCount && i < CALIB_EVT_CAP; i++) {
    if (calibEvents[i].sessionID == candidate) return true;
  }
  for (uint8_t i = urgHead; i != urgTail; i = (i + 1) % URG_QUEUE_SIZE) {
    if (urgentQueue[i].sessionID == candidate) return true;
  }
  for (uint8_t i = evHead; i != evTail; i = (i + 1) % EV_QUEUE_SIZE) {
    if (eventQueue[i].sessionID == candidate) return true;
  }
  return false;
}

// --------- UI STATE & MOTION ENGINE ---------
enum UI_Mode { NORMAL_DASH, SETTINGS_MENU, INFO_SUBPAGE, CALIB_PANEL, INFO_OVERLAY };
UI_Mode currentUI = NORMAL_DASH;
UI_Mode preOverUI = NORMAL_DASH;

DashPage activeDashPage = DP_OVERVIEW;
DashPage activeInfoPage = DP_EVENT_CLOUD;
DashPage cycleList[16] = {DP_OVERVIEW};
int cycleCount = 1;
int cycleIndex = 0;
bool showTrendsPage = true;
bool autoCycleEnabled = true;
unsigned long lastPageSwitchTime = 0;

bool slideActive = false;
DashPage slideFromPage = DP_OVERVIEW;
int slideFromIdx = 0;
int slideDir = 1;
unsigned long slideStartMs = 0;
const unsigned long SLIDE_DUR_MS = 220UL;

unsigned long modalEnterMs = 0;
const unsigned long MODAL_DUR_MS = 180UL;

float menuAnimRow = 0.0f;
float menuAnimScroll = 0.0f;

float dispCO = 0.0f, dispVOC = 0.0f, dispLPG = 0.0f, dispTemp = 0.0f, dispHum = 0.0f;
bool dispInitCO = false, dispInitVOC = false, dispInitLPG = false, dispInitTH = false;

char overTitle[12] = "";
char overLine1[26] = "";
char overLine2[26] = "";
uint16_t overAccent = COL_CYAN;
unsigned long overStart = 0;

char toastMsg[32] = "";
uint16_t toastCol = COL_CYAN;
unsigned long toastStartMs = 0;
unsigned long toastDurMs = 0;
bool toastActive = false;

void triggerOverlay(const char* t, const char* l1, const char* l2,
                    UI_Mode nextUI = NORMAL_DASH, uint16_t accent = COL_CYAN) {
  strncpy(overTitle, t, sizeof(overTitle) - 1); overTitle[sizeof(overTitle) - 1] = '\0';
  strncpy(overLine1, l1, sizeof(overLine1) - 1); overLine1[sizeof(overLine1) - 1] = '\0';
  strncpy(overLine2, l2, sizeof(overLine2) - 1); overLine2[sizeof(overLine2) - 1] = '\0';
  overAccent = accent;
  overStart = millis();
  modalEnterMs = overStart;
  preOverUI = nextUI;
  currentUI = INFO_OVERLAY;
}

void triggerToast(const char* msg, uint16_t col, unsigned long durMs = 1600UL) {
  strncpy(toastMsg, msg, sizeof(toastMsg) - 1);
  toastMsg[sizeof(toastMsg) - 1] = '\0';
  toastCol = col;
  toastStartMs = millis();
  toastDurMs = durMs;
  toastActive = true;
}

const int numMenuItems = 10;
int menuIndex = 0;
int menuScroll = 0;
const int MENU_VISIBLE_ROWS = 4;

#define HIST_LEN 64
float histCO[HIST_LEN];
float histVOC[HIST_LEN];
float histLPG[HIST_LEN];
int histCount = 0;
int histHead = 0;
unsigned long lastHistUpdate = 0;

// --------- HELPERS & DUAL-LANE EVENT QUEUES ---------
byte calculateChecksum(const byte* packet) {
  byte sum = 0;
  for (int i = 1; i <= 7; i++) sum += packet[i];
  return (~sum) + 1;
}

static void sendZe07Command(byte cmdByte, byte paramByte) {
  byte cmd[9] = {0xFF, 0x01, cmdByte, paramByte, 0x00, 0x00, 0x00, 0x00, 0x00};
  cmd[8] = calculateChecksum(cmd);
  Serial2.write(cmd, 9);
}

static void sendNanoCommand(uint8_t cmdCode, uint32_t param) {
  CommandPacket cmd;
  cmd.magic = PACKET_MAGIC;
  cmd.version = PROTOCOL_VERSION;
  cmd.cmdCode = cmdCode;
  cmd.param = param;
  uint16_t len = nanoTransfer.txObj(cmd);
  nanoTransfer.sendData(len, PKT_ID_COMMAND);
}

static bool isTxInAckedCalibTxs(uint32_t tx) {
  if (tx == 0) return false;
  for (uint8_t i = 0; i < CALIB_TX_HIST; i++) {
    if (ackedCalibTxs[i] == tx) return true;
  }
  return false;
}

static uint32_t generateUniqueCalibTxId() {
  bootloader_random_enable();
  uint32_t tx = 0;
  for (uint8_t tries = 0; tries < 8; tries++) {
    tx = esp_random() ^ (uint32_t)esp_timer_get_time() ^ ((++devSequenceCounter) * 2654435761UL);
    if (tx != 0 && !isTxInAckedCalibTxs(tx)) break;
  }
  bootloader_random_disable();
  if (tx == 0) tx = 1;
  return tx;
}

static uint32_t nextUnifiedEventSeq() {
  uint32_t seq = ++eventSequenceCounter;
  if (seq == 0) seq = ++eventSequenceCounter;
  return seq;
}

static uint32_t nextSyncRequestId() {
  uint32_t id = ++syncRequestCounter;
  if (id == 0) id = ++syncRequestCounter;
  return id;
}

static void removeRingSlot(EventPacket *q, uint8_t qSize, uint8_t &tail, uint8_t victimIdx) {
  uint8_t curr = victimIdx;
  uint8_t nxt = (curr + 1) % qSize;
  while (nxt != tail) {
    q[curr] = q[nxt];
    curr = nxt;
    nxt = (nxt + 1) % qSize;
  }
  tail = curr;
}

void triggerEvent(EventCode code, uint32_t uptime, const SystemPacket& pkt) {
  uint16_t c = (uint16_t)code;
  uint8_t prio = getEventPriority(c);

  bool isSuppressible = true;
  if (c == EV_USER_FAULT_REPORT || c == EV_SYS_HEALTH_REPORT ||
      c == EV_CALIB_START || c == EV_CALIB_DONE || c == EV_CALIB_FAIL || c == EV_CALIB_CANCEL ||
      c == EV_SYS_BOOT || c == EV_SYS_READY ||
      c == EV_OVERRIDE_ON || c == EV_OVERRIDE_OFF) {
    isSuppressible = false;
  }

  if (prio == 2) {
    if (isSuppressible && urgHead != urgTail) {
      uint8_t lastIdx = (urgTail == 0) ? (URG_QUEUE_SIZE - 1) : (urgTail - 1);
      if (urgentQueue[lastIdx].eventCode == c &&
          urgentQueue[lastIdx].isOverridden == pkt.isOverridden) {
        return;
      }
    }

    uint8_t usedUrg = (urgTail >= urgHead) ? (urgTail - urgHead) : (URG_QUEUE_SIZE - urgHead + urgTail);
    if (usedUrg >= URG_USABLE_CAP) {
      uint8_t victimIdx = URG_QUEUE_SIZE;
      uint8_t scanStart = (urgHead + 1) % URG_QUEUE_SIZE;
      for (uint8_t i = scanStart; i != urgTail; i = (i + 1) % URG_QUEUE_SIZE) {
        if (urgentQueue[i].eventCode == c) { victimIdx = i; break; }
      }
      if (victimIdx == URG_QUEUE_SIZE) {
        for (uint8_t i = scanStart; i != urgTail && victimIdx == URG_QUEUE_SIZE; i = (i + 1) % URG_QUEUE_SIZE) {
          for (uint8_t j = (i + 1) % URG_QUEUE_SIZE; j != urgTail; j = (j + 1) % URG_QUEUE_SIZE) {
            if (urgentQueue[j].eventCode == urgentQueue[i].eventCode) { victimIdx = i; break; }
          }
        }
      }
      if (victimIdx != URG_QUEUE_SIZE) {
        removeRingSlot(urgentQueue, URG_QUEUE_SIZE, urgTail, victimIdx);
      } else {
        urgHead = (urgHead + 1) % URG_QUEUE_SIZE;
      }
      evLossLatched = true;
      if (qDropped < 0xFFFFFFFF) qDropped++;
    }

    urgentQueue[urgTail].magic = PACKET_MAGIC;
    urgentQueue[urgTail].version = PROTOCOL_VERSION;
    urgentQueue[urgTail].sessionID = devSessionID;
    urgentQueue[urgTail].uptimeMs = uptime;
    urgentQueue[urgTail].eventSequence = nextUnifiedEventSeq();
    urgentQueue[urgTail].eventCode = c;
    urgentQueue[urgTail].snapCO = pkt.co_valid ? pkt.co : -1.0f;
    urgentQueue[urgTail].snapVOC = pkt.voc_valid ? pkt.voc : -1.0f;
    urgentQueue[urgTail].snapLPG = pkt.lpg_valid ? pkt.lpg : -1.0f;
    urgentQueue[urgTail].isOverridden = pkt.isOverridden;
    urgTail = (urgTail + 1) % URG_QUEUE_SIZE;
    urgFlashDirty = true;
    urgFlashRetryBackoff = false;
    return;
  }

  if (isSuppressible && evHead != evTail) {
    uint8_t lastIdx = (evTail == 0) ? (EV_QUEUE_SIZE - 1) : (evTail - 1);
    if (eventQueue[lastIdx].eventCode == c &&
        eventQueue[lastIdx].isOverridden == pkt.isOverridden) {
      return;
    }
  }

  uint8_t usedSlots = (evTail >= evHead) ? (evTail - evHead) : (EV_QUEUE_SIZE - evHead + evTail);
  if (usedSlots >= EV_USABLE_CAP) {
    if (prio == 0) {
      evLossLatched = true;
      if (qDropped < 0xFFFFFFFF) qDropped++;
      return;
    }
    uint8_t victimIdx = EV_QUEUE_SIZE;
    uint8_t scanStart = (evHead + 1) % EV_QUEUE_SIZE;
    for (uint8_t idx = scanStart; idx != evTail; idx = (idx + 1) % EV_QUEUE_SIZE) {
      if (getEventPriority(eventQueue[idx].eventCode) == 0) { victimIdx = idx; break; }
    }
    if (victimIdx == EV_QUEUE_SIZE) {
      for (uint8_t i = scanStart; i != evTail; i = (i + 1) % EV_QUEUE_SIZE) {
        if (eventQueue[i].eventCode == c) { victimIdx = i; break; }
      }
    }
    if (victimIdx != EV_QUEUE_SIZE) {
      removeRingSlot(eventQueue, EV_QUEUE_SIZE, evTail, victimIdx);
    } else {
      evHead = (evHead + 1) % EV_QUEUE_SIZE;
    }
    evLossLatched = true;
    if (qDropped < 0xFFFFFFFF) qDropped++;
  }

  eventQueue[evTail].magic = PACKET_MAGIC;
  eventQueue[evTail].version = PROTOCOL_VERSION;
  eventQueue[evTail].sessionID = devSessionID;
  eventQueue[evTail].uptimeMs = uptime;
  eventQueue[evTail].eventSequence = nextUnifiedEventSeq();
  eventQueue[evTail].eventCode = c;
  eventQueue[evTail].snapCO = pkt.co_valid ? pkt.co : -1.0f;
  eventQueue[evTail].snapVOC = pkt.voc_valid ? pkt.voc : -1.0f;
  eventQueue[evTail].snapLPG = pkt.lpg_valid ? pkt.lpg : -1.0f;
  eventQueue[evTail].isOverridden = pkt.isOverridden;
  evTail = (evTail + 1) % EV_QUEUE_SIZE;
  urgFlashDirty = true;
  urgFlashRetryBackoff = false;
}

// --- ROLLOVER-SAFE NON-BLOCKING BUZZER ENGINE ---
uint16_t seqUI[16];
uint8_t seqUILen = 0;
uint8_t seqUIIdx = 0;
unsigned long seqUIStart = 0;

void triggerSound(uint8_t type) {
  if      (type == 1)  { uint16_t p[] = {50}; memcpy(seqUI, p, sizeof(p)); seqUILen = 1; }
  else if (type == 2)  { uint16_t p[] = {50, 80, 50}; memcpy(seqUI, p, sizeof(p)); seqUILen = 3; }
  else if (type == 3)  { uint16_t p[] = {45, 65, 55, 65, 95}; memcpy(seqUI, p, sizeof(p)); seqUILen = 5; }
  else if (type == 4)  { uint16_t p[] = {50, 90, 50, 90, 50}; memcpy(seqUI, p, sizeof(p)); seqUILen = 5; }
  else if (type == 5)  { uint16_t p[] = {50, 80, 100, 80, 150}; memcpy(seqUI, p, sizeof(p)); seqUILen = 5; }
  else if (type == 6)  { uint16_t p[] = {180, 180, 180, 180, 180}; memcpy(seqUI, p, sizeof(p)); seqUILen = 5; }
  else if (type == 7)  { uint16_t p[] = {50, 90, 50}; memcpy(seqUI, p, sizeof(p)); seqUILen = 3; }
  else if (type == 8)  { uint16_t p[] = {22}; memcpy(seqUI, p, sizeof(p)); seqUILen = 1; }
  else if (type == 9)  { uint16_t p[] = {35, 50, 35}; memcpy(seqUI, p, sizeof(p)); seqUILen = 3; }
  else if (type == 10) { uint16_t p[] = {30}; memcpy(seqUI, p, sizeof(p)); seqUILen = 1; }
  else if (type == 11) { uint16_t p[] = {35, 60, 45}; memcpy(seqUI, p, sizeof(p)); seqUILen = 3; }
  else if (type == 12) { uint16_t p[] = {45, 45, 45}; memcpy(seqUI, p, sizeof(p)); seqUILen = 3; }
  else if (type == 13) { uint16_t p[] = {40, 40, 40, 40}; memcpy(seqUI, p, sizeof(p)); seqUILen = 4; }
  seqUIIdx = 0;
  seqUIStart = millis();
}

static uint8_t bootResetCause = 0;

// --------- CORE 0: LOGIC & SAFETY ENGINE ---------
void core0Task(void * pvParameters) {
  esp_task_wdt_add(NULL);

  CalibState calibState = (CalibState)rtcCalibState;
  uint32_t activeCalibTransaction = rtcActiveCalibTx;
  unsigned long calibStateMs = millis();
  unsigned long lastCalibCmdMs = millis();
  unsigned long calibNanoOfflineMs = 0;
  uint32_t calibFlashFailTx = 0;
  uint8_t  calibFlashFailStreak = 0;
  uint8_t  syncFlashFailStreak = 0;

  uint32_t resetTimeMs = millis();

  enum Ze07State {
    ZE07_IDLE = 0,
    ZE07_MODE_SETTLE = 1,
    ZE07_WAIT_RESP = 2
  };
  Ze07State ze07State = ZE07_IDLE;
  bool ze07NeedModeSwitch = true;
  bool ze07PolledOnce = false;
  bool ze07SawQAResponse = false;
  bool ze07SawActiveThisFresh = false;
  uint8_t ze07ModeSwitchCount = 0;
  uint8_t ze07FailStreak = 0;
  unsigned long lastZe07Poll = 0;
  unsigned long ze07StateMs = 0;
  byte ze07Buf[9];
  uint8_t ze07RxIdx = 0;

  uint64_t lastNanoRx64 = 0, lastZe07Rx64 = 0, lastCamRx64 = 0;
  unsigned long lastSystemForward = 0;
  uint32_t lastNanoSession = 0, lastNanoSeq = 0;
  bool haveNanoSession = false;
  bool calibLostNanoPending = false;
  unsigned long calibLostNanoMs = 0;
  bool camStatusEverReceived = false;
  bool camOnline = false;
  bool camInitialReconciled = false;

  float lastCO = 0, lastVOC = 0, lastLPG = 0;
  bool trendInitCO = false, trendInitVOC = false, trendInitLPG = false;
  unsigned long lastTrendUpdateCO = 0, lastTrendUpdateVOC = 0, lastTrendUpdateLPG = 0;
  uint32_t lastLoopMillis = millis();

  bool freshSyncActive = false;
  bool freshNanoStartedOnline = false;
  bool freshNanoGotPacket = false;
  bool freshZe07GotPacket = false;
  bool freshZe07ProbeDone = false;
  bool ze07QuerySentAfterFresh = false;
  uint8_t freshZe07Retries = 0;
  uint8_t freshNanoReqRetries = 0;
  unsigned long freshWaitStartMs = 0;
  unsigned long lastFreshNanoReqMs = 0;

  SystemPacket localPkt;
  memset(&localPkt, 0, sizeof(SystemPacket));
  localPkt.magic = PACKET_MAGIC;
  localPkt.version = PROTOCOL_VERSION;
  localPkt.fwVersion = FIRMWARE_VERSION;
  localPkt.devSessionID = devSessionID;
  localPkt.resetReason = bootResetCause;
  localPkt.syncRequestId = 0;
  localPkt.co = -1.0f;
  localPkt.voc = -1.0f;
  localPkt.lpg = -1.0f;
  localPkt.temp = -1.0f;
  localPkt.hum = -1.0f;
  localPkt.stateCO = INVALID;
  localPkt.stateVOC = INVALID;
  localPkt.stateLPG = INVALID;
  localPkt.trendCO = TREND_INVALID;
  localPkt.trendVOC = TREND_INVALID;
  localPkt.trendLPG = TREND_INVALID;

  uint32_t initCalElapsed = (calibState == CALIB_ACTIVE)
    ? (uint32_t)(persistentUptimeMs - rtcCalibStartUptimeMs) : 0UL;
  if (initCalElapsed > 700000UL) initCalElapsed = 0;

  UiSyncState localUiSync = {
    rtcWarmedUp, (persistentUptimeMs >= CO_SETTLE_DURATION || rtcWarmedUp), false, 0, rtcCalibResult,
    initCalElapsed,
    rtcCalibNotifySeq,
    (calibEvtCount >= CALIB_EVT_CAP),
    coDangerLatched, vocDangerLatched, lpgDangerLatched, obcFlashHealthy
  };
  bool overrideActiveLocal = false;
  unsigned long overrideStartLocal = 0;

  bool prevCoAlarm    = coDangerLatched;
  bool prevVocAlarm   = vocDangerLatched;
  bool prevLpgAlarm   = lpgDangerLatched;
  bool prevThermAlarm = thermalLatched;

  triggerEvent(EV_SYS_BOOT, persistentUptimeMs, localPkt);

  uint8_t last_sCO = 255, last_sVOC = 255, last_sLPG = 255;
  uint8_t last_vCO = 255, last_vVOC = 255, last_vLPG = 255, last_vDHT = 255;
  uint8_t last_nano_ok = 255, last_ze07_ok = 255, last_cam_ok = 255;
  uint8_t last_wifi_ok = 255, last_sd_ok = 255, last_cloud_ok = 255;
  uint8_t last_therm = thermalLatched ? 1 : 255;

  uint8_t raw_sCO = 255, raw_sVOC = 255, raw_sLPG = 255, raw_therm = thermalLatched ? 1 : 255;
  unsigned long t_sCO = 0, t_sVOC = 0, t_sLPG = 0, t_therm = 0;
  uint8_t raw_nok = 255, raw_zok = 255, raw_cok = 255, raw_vdht = 255;
  unsigned long t_nok = 0, t_zok = 0, t_cok = 0, t_vdht = 0;
  uint8_t raw_vCO = 255, raw_vVOC = 255, raw_vLPG = 255;
  unsigned long t_vCO = 0, t_vVOC = 0, t_vLPG = 0;
  uint8_t raw_wifi = 255, raw_sd = 255, raw_cloud = 255;
  unsigned long t_wifi = 0, t_sd = 0, t_cloud = 0;

  bool wasWarmingUp = !rtcWarmedUp;
  bool coReconciled = false;
  bool firstStateReconciled = false;
  bool last_override_state = false;

  // Unified ZE07-CO frame parser supporting both Q&A (0xFF 0x86) and Active Upload (0xFF 0x04 0x03 0x01)
  auto feedZe07Byte = [&](byte b, bool &outGotQA, bool &outGotActive) {
    outGotQA = false;
    outGotActive = false;

    if (ze07RxIdx == 0) {
      if (b == 0xFF) { ze07Buf[0] = b; ze07RxIdx = 1; }
      return;
    }
    if (ze07RxIdx == 1) {
      if (b == 0x86 || b == 0x04) { ze07Buf[1] = b; ze07RxIdx = 2; }
      else if (b == 0xFF) { ze07Buf[0] = 0xFF; ze07RxIdx = 1; }
      else { ze07RxIdx = 0; }
      return;
    }

    ze07Buf[ze07RxIdx++] = b;
    if (ze07RxIdx < 9) return;

    bool validChecksum = (ze07Buf[8] == calculateChecksum(ze07Buf));
    if (validChecksum) {
      uint16_t rawCo = 0xFFFFU;
      bool isQA = (ze07Buf[1] == 0x86);
      bool isActive = (ze07Buf[1] == 0x04 && ze07Buf[2] == 0x03 && ze07Buf[3] == 0x01);

      if (isQA) rawCo = ((uint16_t)ze07Buf[2] << 8) | (uint16_t)ze07Buf[3];
      else if (isActive) rawCo = ((uint16_t)ze07Buf[4] << 8) | (uint16_t)ze07Buf[5];

      if ((isQA || isActive) && rawCo <= 6000U) {
        uint64_t rxDone64 = monotonicMs64();
        localPkt.co = fminf((float)rawCo * 0.1f, 500.0f);
        localPkt.co_valid = true;
        localPkt.ze07_online = true;
        lastZe07Rx64 = rxDone64;
        ze07FailStreak = 0;
        ze07RxIdx = 0;

        if (isQA) {
          ze07SawQAResponse = true;
          ze07ModeSwitchCount = 0;
          outGotQA = true;
          if (freshSyncActive && ze07QuerySentAfterFresh) {
            freshZe07GotPacket = true;
            freshZe07ProbeDone = true;
          }
        } else {
          outGotActive = true;
          if (freshSyncActive) ze07SawActiveThisFresh = true;
          if (ze07ModeSwitchCount < 2) {
            ze07NeedModeSwitch = true;
          }
        }
        return;
      }
    }

    uint8_t shift = 9;
    for (uint8_t k = 1; k < 9; k++) {
      if (ze07Buf[k] == 0xFF && (k == 8 || ze07Buf[k + 1] == 0x86 || ze07Buf[k + 1] == 0x04)) {
        shift = k;
        break;
      }
    }
    if (shift < 9) {
      uint8_t rem = 9 - shift;
      memmove(ze07Buf, ze07Buf + shift, rem);
      ze07RxIdx = rem;
    } else {
      ze07RxIdx = 0;
    }
  };

  auto recordLocalCalibFailure = [&](uint32_t txId) {
    if (txId != 0 && calibEvtCount < CALIB_EVT_CAP) {
      EventPacket calEvt;
      calEvt.magic = PACKET_MAGIC;
      calEvt.version = PROTOCOL_VERSION;
      calEvt.sessionID = devSessionID;
      calEvt.uptimeMs = persistentUptimeMs;
      calEvt.eventSequence = nextUnifiedEventSeq();
      calEvt.eventCode = EV_CALIB_FAIL;
      calEvt.snapCO  = localPkt.co_valid  ? localPkt.co  : -1.0f;
      calEvt.snapVOC = localPkt.voc_valid ? localPkt.voc : -1.0f;
      calEvt.snapLPG = localPkt.lpg_valid ? localPkt.lpg : -1.0f;
      calEvt.isOverridden = localPkt.isOverridden;
      calibEvents[calibEvtCount++] = calEvt;
      ackedCalibTxs[ackedCalibHead] = txId;
      ackedCalibHead = (ackedCalibHead + 1) % CALIB_TX_HIST;
      urgFlashDirty = true;
      urgFlashRetryBackoff = false;
    } else {
      triggerEvent(EV_CALIB_FAIL, persistentUptimeMs, localPkt);
    }
    rtcCalibResult = 2;
    localUiSync.calibResult = 2;
    localUiSync.calibNotifySeq = ++rtcCalibNotifySeq;
    triggerSound(6);
  };

  auto clampAge64 = [](uint64_t a) -> uint32_t {
    return (a > 2000000000ULL) ? 2000000000UL : (uint32_t)a;
  };

  auto computeSensorAgesAndStates = [&](uint64_t now64) {
    if (localPkt.nano_online && localPkt.ze07_online) {
      uint64_t aN = (now64 >= lastNanoRx64) ? (now64 - lastNanoRx64) : 0ULL;
      uint64_t aZ = (now64 >= lastZe07Rx64) ? (now64 - lastZe07Rx64) : 0ULL;
      localPkt.sampleAgeMs = clampAge64((aN > aZ) ? aN : aZ);
    } else if (localPkt.nano_online) {
      localPkt.sampleAgeMs = clampAge64((now64 >= lastNanoRx64) ? (now64 - lastNanoRx64) : 0ULL);
    } else if (localPkt.ze07_online) {
      localPkt.sampleAgeMs = clampAge64((now64 >= lastZe07Rx64) ? (now64 - lastZe07Rx64) : 0ULL);
    } else {
      uint64_t newest = (lastNanoRx64 > lastZe07Rx64) ? lastNanoRx64 : lastZe07Rx64;
      localPkt.sampleAgeMs = (newest != 0 && now64 >= newest) ? clampAge64(now64 - newest) : persistentUptimeMs;
    }
  };

  auto issueNextSyncTicket = [&](uint64_t now64, uint32_t nowMs, bool gotFreshNano, bool gotFreshZe07,
                                 bool coReadyNow, bool moxWarmedUpNow, const StatusPacket &camNow) {
    if (!rtcActiveSyncPending && rtcPendingFreshQueue > 0) {
      computeSensorAgesAndStates(now64);
      if (++devSequenceCounter == 0) devSequenceCounter = 1;
      uint32_t nextId = nextSyncRequestId();
      SystemPacket snap = localPkt;
      snap.devSessionID = devSessionID;
      snap.devSequenceID = devSequenceCounter;
      snap.syncRequestId = nextId;

      if (!gotFreshNano) {
        snap.nano_online = false;
        snap.voc_valid = false;
        snap.lpg_valid = false;
        snap.temp_valid = false;
        snap.hum_valid = false;
        snap.voc = -1.0f;
        snap.lpg = -1.0f;
        snap.temp = -1.0f;
        snap.hum = -1.0f;
        snap.stateVOC = INVALID;
        snap.stateLPG = INVALID;
        snap.trendVOC = TREND_INVALID;
        snap.trendLPG = TREND_INVALID;
      }
      if (!gotFreshZe07) {
        snap.ze07_online = false;
        snap.co_valid = false;
        snap.co = -1.0f;
        snap.stateCO = INVALID;
        snap.trendCO = TREND_INVALID;
      }

      if (snap.nano_online && snap.ze07_online) {
        uint64_t aN = (now64 >= lastNanoRx64) ? (now64 - lastNanoRx64) : 0ULL;
        uint64_t aZ = (now64 >= lastZe07Rx64) ? (now64 - lastZe07Rx64) : 0ULL;
        snap.sampleAgeMs = clampAge64((aN > aZ) ? aN : aZ);
      } else if (snap.nano_online) {
        snap.sampleAgeMs = clampAge64((now64 >= lastNanoRx64) ? (now64 - lastNanoRx64) : 0ULL);
      } else if (snap.ze07_online) {
        snap.sampleAgeMs = clampAge64((now64 >= lastZe07Rx64) ? (now64 - lastZe07Rx64) : 0ULL);
      } else {
        uint64_t newest = (lastNanoRx64 > lastZe07Rx64) ? lastNanoRx64 : lastZe07Rx64;
        snap.sampleAgeMs = (newest != 0 && now64 >= newest) ? clampAge64(now64 - newest) : persistentUptimeMs;
      }

      bool snapCoAlarm  = coReadyNow && (isGasDanger(snap.co_valid, snap.stateCO) || coDangerLatched);
      bool snapVocAlarm = moxWarmedUpNow && (isGasDanger(snap.voc_valid, snap.stateVOC) || vocDangerLatched);
      bool snapLpgAlarm = moxWarmedUpNow && (isGasDanger(snap.lpg_valid, snap.stateLPG) || lpgDangerLatched);
      snap.systemAlarm = (snapCoAlarm || snapVocAlarm || snapLpgAlarm || snap.highTempLatched);
      snap.alert_flag  = snap.isOverridden ? false : snap.systemAlarm;
      snap.systemFault = (!snap.co_valid || !snap.voc_valid || !snap.lpg_valid ||
                          !snap.temp_valid || !snap.hum_valid || !snap.nano_online ||
                          !snap.ze07_online || snap.eventLossLatched || !obcFlashHealthy ||
                          (!camNow.sdLogHealthy && snap.cam_online) ||
                          (!camNow.sdEventHealthy && snap.cam_online) ||
                          (!camNow.camFlashHealthy && snap.cam_online));

      rtcActiveSyncPacket = snap;
      rtcActiveSyncPending = true;
      rtcActiveSyncSavedToFlash = false;
      syncFlashFailStreak = 0;
      rtcPendingFreshQueue--;
      urgFlashDirty = true;
      urgFlashRetryBackoff = false;
      lastUrgFlashAttemptMs = nowMs;
      if (saveObcStoreToFlash()) {
        urgFlashDirty = false;
        obcFlashHealthy = true;
        rtcActiveSyncSavedToFlash = true;
        syncFlashFailStreak = 0;
      } else {
        urgFlashRetryBackoff = true;
        obcFlashHealthy = false;
        syncFlashFailStreak = 1;
      }
    }
  };

  for (;;) {
    esp_task_wdt_reset();
    uint32_t now = millis();
    uint64_t now64 = monotonicMs64();
    persistentUptimeMs += (now - lastLoopMillis);
    lastLoopMillis = now;
    localPkt.uptimeMs = persistentUptimeMs;
    bool stateChanged = false;

    // 1. Read UI Commands atomically
    bool doFault = false, doHealth = false;
    uint16_t newFreshReqs = 0;
    bool doCalStart = false, doCalCancel = false;
    bool doMuteOn = false, doMuteOff = false;
    uint8_t beeps = 0;

    portENTER_CRITICAL(&cmdMutex);
    doFault      = reqFaultReport;  reqFaultReport  = false;
    doHealth     = reqHealthReport; reqHealthReport = false;
    newFreshReqs = reqFreshCount;   reqFreshCount   = 0;
    doCalStart   = reqCalibStart;   reqCalibStart   = false;
    doCalCancel  = reqCalibCancel;  reqCalibCancel  = false;
    doMuteOn     = reqMuteEnable;   reqMuteEnable   = false;
    doMuteOff    = reqMuteDisable;  reqMuteDisable  = false;
    beeps        = uiBeepRequest;   uiBeepRequest   = 0;
    portEXIT_CRITICAL(&cmdMutex);

    if (beeps > 0) triggerSound(beeps);
    if (doFault)  triggerEvent(EV_USER_FAULT_REPORT, persistentUptimeMs, localPkt);
    if (doHealth) triggerEvent(EV_SYS_HEALTH_REPORT, persistentUptimeMs, localPkt);

    if (doMuteOn) {
      overrideActiveLocal = true;
      overrideStartLocal = now;
    }
    if (doMuteOff) {
      overrideActiveLocal = false;
    }

    // 2. Transactional Calibration State Machine
    if (doCalStart && calibState == CALIB_IDLE && localPkt.nano_online) {
      if (calibEvtCount >= CALIB_EVT_CAP) {
        triggerSound(6);
      } else {
        calibState = CALIB_STARTING;
        calibStateMs = now;
        lastCalibCmdMs = now;
        calibLostNanoPending = false;
        calibNanoOfflineMs = 0;
        calibFlashFailTx = 0;
        calibFlashFailStreak = 0;
        activeCalibTransaction = generateUniqueCalibTxId();
        rtcCalibState = (uint8_t)calibState;
        rtcActiveCalibTx = activeCalibTransaction;
        rtcCalibStartUptimeMs = persistentUptimeMs;
        rtcCalibResult = 0;
        localUiSync.calibElapsedMs = 0;
        localUiSync.calibResult = 0;
        sendNanoCommand(CMD_CALIB_START, activeCalibTransaction);
      }
    }

    if (calibState == CALIB_STARTING) {
      if (now - lastCalibCmdMs >= 500UL) {
        sendNanoCommand(CMD_CALIB_START, activeCalibTransaction);
        lastCalibCmdMs = now;
      }
      if (now - calibStateMs > 5000UL) {
        calibState = CALIB_CANCELLING;
        rtcCalibState = (uint8_t)calibState;
        calibStateMs = now;
        lastCalibCmdMs = now;
        sendNanoCommand(CMD_CALIB_CANCEL, activeCalibTransaction);
      }
    }

    if (calibState == CALIB_ACTIVE) {
      if (!localPkt.nano_online) {
        if (calibNanoOfflineMs == 0) calibNanoOfflineMs = now;
        else if (now - calibNanoOfflineMs >= 10000UL) {
          calibNanoOfflineMs = 0;
          calibState = CALIB_CANCELLING;
          rtcCalibState = (uint8_t)calibState;
          calibStateMs = now;
          lastCalibCmdMs = now;
          sendNanoCommand(CMD_CALIB_CANCEL, activeCalibTransaction);
        }
      } else {
        calibNanoOfflineMs = 0;
      }
      uint32_t calActiveElapsed = (uint32_t)(persistentUptimeMs - rtcCalibStartUptimeMs);
      if (calibState == CALIB_ACTIVE && (calActiveElapsed > 630000UL)) {
        calibState = CALIB_CANCELLING;
        rtcCalibState = (uint8_t)calibState;
        calibStateMs = now;
        lastCalibCmdMs = now;
        sendNanoCommand(CMD_CALIB_CANCEL, activeCalibTransaction);
      }
    } else {
      calibNanoOfflineMs = 0;
    }

    if (calibLostNanoPending && (now - calibLostNanoMs >= 3000UL)) {
      calibLostNanoPending = false;
      if (calibState != CALIB_IDLE) {
        uint32_t failedTx = activeCalibTransaction;
        calibState = CALIB_IDLE;
        rtcCalibState = CALIB_IDLE;
        rtcActiveCalibTx = 0;
        recordLocalCalibFailure(failedTx);
      }
    }

    if (doCalCancel && (calibState == CALIB_STARTING || calibState == CALIB_ACTIVE)) {
      calibLostNanoPending = false;
      calibState = CALIB_CANCELLING;
      rtcCalibState = (uint8_t)calibState;
      calibStateMs = now;
      lastCalibCmdMs = now;
      sendNanoCommand(CMD_CALIB_CANCEL, activeCalibTransaction);
    }

    if (calibState == CALIB_CANCELLING) {
      if (now - lastCalibCmdMs >= 500UL) {
        sendNanoCommand(CMD_CALIB_CANCEL, activeCalibTransaction);
        lastCalibCmdMs = now;
      }
      if (now - calibStateMs > 3000UL) {
        uint32_t failedTx = activeCalibTransaction;
        calibState = CALIB_IDLE;
        rtcCalibState = CALIB_IDLE;
        rtcActiveCalibTx = 0;
        recordLocalCalibFailure(failedTx);
      }
    }

    if (newFreshReqs > 0) {
      if (rtcPendingFreshQueue <= 0xFFFFFFFFUL - (uint32_t)newFreshReqs) {
        rtcPendingFreshQueue += (uint32_t)newFreshReqs;
      } else {
        rtcPendingFreshQueue = 0xFFFFFFFFUL;
      }
      urgFlashDirty = true;
      urgFlashRetryBackoff = false;
    }

    // 3. Process Nano UART FIRST
    uint16_t nLen;
    uint8_t nGuard = 32;
    while (nGuard-- && (nLen = nanoTransfer.available()) > 0) {
      uint8_t nId = nanoTransfer.currentPacketID();
      if ((nId == PKT_ID_NANO || nId == PKT_ID_NANO_FRESH) && nLen == sizeof(NanoPacket)) {
        NanoPacket nanoPkt;
        nanoTransfer.rxObj(nanoPkt);
        if (nanoPkt.magic == PACKET_MAGIC && nanoPkt.version == PROTOCOL_VERSION) {
          bool isNewSession = (!haveNanoSession || nanoPkt.sessionID != lastNanoSession);
          bool accept = isNewSession || (nanoPkt.sequenceID > lastNanoSeq);
          if (accept) {
            if (isNewSession && haveNanoSession && calibState != CALIB_IDLE && !calibLostNanoPending) {
              calibLostNanoPending = true;
              calibLostNanoMs = now;
            }
            haveNanoSession = true;
            lastNanoSession = nanoPkt.sessionID;
            lastNanoRx64 = monotonicMs64();
            lastNanoSeq = nanoPkt.sequenceID;
            localPkt.nanoSessionID = nanoPkt.sessionID;
            localPkt.nanoSequenceID = nanoPkt.sequenceID;
            localPkt.nano_online = true;
            localPkt.voc = nanoPkt.mq135_valid ? nanoPkt.voc : -1.0f;   localPkt.voc_valid = nanoPkt.mq135_valid;
            localPkt.lpg = nanoPkt.mq6_valid   ? nanoPkt.lpg : -1.0f;   localPkt.lpg_valid = nanoPkt.mq6_valid;
            localPkt.temp = nanoPkt.dht_valid  ? nanoPkt.temp : -1.0f;  localPkt.temp_valid = nanoPkt.dht_valid;
            localPkt.hum = nanoPkt.dht_valid   ? nanoPkt.hum : -1.0f;   localPkt.hum_valid = nanoPkt.dht_valid;
            if (freshSyncActive && nId == PKT_ID_NANO_FRESH) {
              freshNanoGotPacket = true;
            }
          }
        }
      } else if (nId == PKT_ID_EVENT && nLen == sizeof(EventPacket)) {
        EventPacket incEvt;
        nanoTransfer.rxObj(incEvt);
        if (incEvt.magic == PACKET_MAGIC && incEvt.version == PROTOCOL_VERSION && incEvt.eventSequence != 0) {
          if (incEvt.eventCode == EV_CALIB_START) {
            if ((!haveNanoSession || incEvt.sessionID == lastNanoSession) &&
                incEvt.eventSequence == activeCalibTransaction &&
                calibState == CALIB_STARTING) {
              calibState = CALIB_ACTIVE;
              rtcCalibState = (uint8_t)calibState;
              calibStateMs = now;
              calibNanoOfflineMs = 0;
              rtcCalibStartUptimeMs = persistentUptimeMs;
              triggerEvent(EV_CALIB_START, persistentUptimeMs, localPkt);
              localUiSync.calibElapsedMs = 0;
            }
          } else if (incEvt.eventCode == EV_CALIB_DONE ||
                     incEvt.eventCode == EV_CALIB_FAIL ||
                     incEvt.eventCode == EV_CALIB_CANCEL) {
            uint32_t tx = incEvt.eventSequence;

            if (isTxInAckedCalibTxs(tx)) {
              sendNanoCommand(CMD_CALIB_ACK, tx);
            } else if (calibEvtCount < CALIB_EVT_CAP) {
              uint8_t resCode = (incEvt.eventCode == EV_CALIB_DONE) ? 1 :
                                ((incEvt.eventCode == EV_CALIB_FAIL) ? 2 : 3);
              EventPacket calEvt;
              calEvt.magic = PACKET_MAGIC;
              calEvt.version = PROTOCOL_VERSION;
              calEvt.sessionID = devSessionID;
              calEvt.uptimeMs = persistentUptimeMs;
              calEvt.eventSequence = nextUnifiedEventSeq();
              calEvt.eventCode = incEvt.eventCode;
              calEvt.snapCO  = localPkt.co_valid  ? localPkt.co  : -1.0f;
              calEvt.snapVOC = localPkt.voc_valid ? localPkt.voc : -1.0f;
              calEvt.snapLPG = localPkt.lpg_valid ? localPkt.lpg : -1.0f;
              calEvt.isOverridden = localPkt.isOverridden;

              populateObcWorkStoreFromRam(obcWorkStore);
              obcWorkStore.calibEvents[obcWorkStore.calibEvtCount++] = calEvt;
              obcWorkStore.ackedCalibTxs[obcWorkStore.ackedCalibHead] = tx;
              obcWorkStore.ackedCalibHead = (obcWorkStore.ackedCalibHead + 1) % CALIB_TX_HIST;
              obcWorkStore.lastCalibResult = resCode;

              bool flashWritten = writeObcSnapshotRaw(obcWorkStore, urgFlashGen + 1);
              bool ramFallback = false;
              if (!flashWritten) {
                if (calibFlashFailTx != tx) {
                  calibFlashFailTx = tx;
                  calibFlashFailStreak = 1;
                } else if (calibFlashFailStreak < 255) {
                  calibFlashFailStreak++;
                }
                ramFallback = (!obcFlashReady || calibFlashFailStreak >= 3);
              }

              if (flashWritten || ramFallback) {
                calibEvtCount = obcWorkStore.calibEvtCount;
                for (uint8_t k = 0; k < calibEvtCount; k++) calibEvents[k] = obcWorkStore.calibEvents[k];
                ackedCalibHead = obcWorkStore.ackedCalibHead;
                for (uint8_t k = 0; k < CALIB_TX_HIST; k++) ackedCalibTxs[k] = obcWorkStore.ackedCalibTxs[k];

                calibFlashFailTx = 0;
                calibFlashFailStreak = 0;
                if (flashWritten) {
                  urgFlashDirty = false;
                  urgFlashRetryBackoff = false;
                  obcFlashHealthy = true;
                  if (rtcActiveSyncPending) rtcActiveSyncSavedToFlash = true;
                } else {
                  obcFlashHealthy = false;
                  urgFlashDirty = true;
                  urgFlashRetryBackoff = true;
                  lastUrgFlashAttemptMs = now;
                }

                if (tx == activeCalibTransaction || calibState != CALIB_IDLE) {
                  calibLostNanoPending = false;
                  calibNanoOfflineMs = 0;
                  calibState = CALIB_IDLE;
                  rtcCalibState = CALIB_IDLE;
                  rtcActiveCalibTx = 0;
                }
                rtcCalibResult = resCode;
                localUiSync.calibResult = resCode;
                localUiSync.calibNotifySeq = ++rtcCalibNotifySeq;
                triggerSound(incEvt.eventCode == EV_CALIB_DONE ? 5 :
                             (incEvt.eventCode == EV_CALIB_FAIL ? 6 : 7));
                stateChanged = true;

                sendNanoCommand(CMD_CALIB_ACK, tx);
              } else {
                obcFlashHealthy = false;
                urgFlashRetryBackoff = true;
                lastUrgFlashAttemptMs = now;
              }
            } else {
              uint8_t resCode = (incEvt.eventCode == EV_CALIB_DONE) ? 1 :
                                ((incEvt.eventCode == EV_CALIB_FAIL) ? 2 : 3);
              triggerEvent((EventCode)incEvt.eventCode, persistentUptimeMs, localPkt);
              ackedCalibTxs[ackedCalibHead] = tx;
              ackedCalibHead = (ackedCalibHead + 1) % CALIB_TX_HIST;
              calibLostNanoPending = false;
              calibNanoOfflineMs = 0;
              calibState = CALIB_IDLE;
              rtcCalibState = CALIB_IDLE;
              rtcActiveCalibTx = 0;
              rtcCalibResult = resCode;
              localUiSync.calibResult = resCode;
              localUiSync.calibNotifySeq = ++rtcCalibNotifySeq;
              urgFlashDirty = true;
              sendNanoCommand(CMD_CALIB_ACK, tx);
            }
          }
        }
      }
    }

    if (!rtcActiveSyncPending && rtcPendingFreshQueue > 0 && !freshSyncActive) {
      freshSyncActive = true;
      freshWaitStartMs = now;
      lastFreshNanoReqMs = now;
      freshNanoReqRetries = 0;
      freshNanoStartedOnline = localPkt.nano_online;
      freshNanoGotPacket = false;
      sendNanoCommand(CMD_REQ_DATA, 0);

      freshZe07GotPacket = false;
      freshZe07ProbeDone = false;
      ze07QuerySentAfterFresh = false;
      ze07SawActiveThisFresh = false;
      freshZe07Retries = 0;
    } else if (freshSyncActive && !freshNanoGotPacket && freshNanoStartedOnline &&
               localPkt.nano_online && freshNanoReqRetries < 2 &&
               (now - lastFreshNanoReqMs >= 350UL)) {
      freshNanoReqRetries++;
      lastFreshNanoReqMs = now;
      sendNanoCommand(CMD_REQ_DATA, 0);
    }

    localPkt.sysCalibState = (uint8_t)calibState;
    if (calibState == CALIB_ACTIVE) {
      uint32_t elCal = (uint32_t)(persistentUptimeMs - rtcCalibStartUptimeMs);
      localUiSync.calibElapsedMs = (elCal <= 700000UL) ? elCal : 0UL;
    } else {
      localUiSync.calibElapsedMs = 0;
    }
    localUiSync.calibQueueFull = (calibEvtCount >= CALIB_EVT_CAP);

    // 4. Process CAM UART Status & ACKs
    uint16_t cLen;
    uint8_t cGuard = 16;
    while (cGuard-- && (cLen = camTransfer.available()) > 0) {
      uint8_t cId = camTransfer.currentPacketID();
      if (cId == PKT_ID_STATUS && cLen == sizeof(StatusPacket)) {
        StatusPacket incStatus;
        camTransfer.rxObj(incStatus);
        if (incStatus.magic == PACKET_MAGIC && incStatus.version == PROTOCOL_VERSION) {
          lastCamRx64 = monotonicMs64();
          camOnline = true;
          camStatusEverReceived = true;
          portENTER_CRITICAL(&dataMutex);
          camStatusData = incStatus;
          portEXIT_CRITICAL(&dataMutex);

          while (urgHead != urgTail &&
                 urgentQueue[urgHead].sessionID == incStatus.ackUrgentSessionID &&
                 urgentQueue[urgHead].eventSequence <= incStatus.ackUrgentSeq) {
            urgHead = (urgHead + 1) % URG_QUEUE_SIZE;
            urgFlashDirty = true;
            urgFlashRetryBackoff = false;
          }
          bool normOrCalPopped = false;
          while (calibEvtCount > 0 &&
                 calibEvents[0].sessionID == incStatus.ackEventSessionID &&
                 calibEvents[0].eventSequence <= incStatus.ackEventSeq) {
            for (uint8_t k = 1; k < calibEvtCount; k++) calibEvents[k - 1] = calibEvents[k];
            calibEvtCount--;
            normOrCalPopped = true;
          }
          while (evHead != evTail &&
                 eventQueue[evHead].sessionID == incStatus.ackEventSessionID &&
                 eventQueue[evHead].eventSequence <= incStatus.ackEventSeq) {
            evHead = (evHead + 1) % EV_QUEUE_SIZE;
            normOrCalPopped = true;
          }
          if (normOrCalPopped) {
            urgFlashDirty = true;
            urgFlashRetryBackoff = false;
          }

          if (rtcActiveSyncPending &&
              incStatus.ackSyncSessionID == rtcActiveSyncPacket.devSessionID &&
              incStatus.ackSyncReqId     >= rtcActiveSyncPacket.syncRequestId) {
            rtcActiveSyncPending = false;
            rtcActiveSyncSavedToFlash = false;
            syncFlashFailStreak = 0;
            memset((void*)&rtcActiveSyncPacket, 0, sizeof(rtcActiveSyncPacket));
            urgFlashDirty = true;
            urgFlashRetryBackoff = false;
          }
        }
      }
    }

    // 5. Winsen ZE07-CO Non-Blocking Tolerant Q&A + Active-Upload Dual-Parser
    {
      bool gotQAFrame = false;
      bool gotActiveFrame = false;
      uint16_t rxGuard = 128;
      while (rxGuard-- && Serial2.available()) {
        bool q = false, a = false;
        feedZe07Byte((byte)Serial2.read(), q, a);
        if (q) gotQAFrame = true;
        if (a) gotActiveFrame = true;
      }

      if (ze07State == ZE07_IDLE) {
        bool needFreshNow = (freshSyncActive && !freshZe07ProbeDone && !ze07QuerySentAfterFresh);
        if (!ze07PolledOnce || needFreshNow || (now - lastZe07Poll >= ZE07_POLL_INTERVAL)) {
          if (ze07NeedModeSwitch) {
            sendZe07Command(0x78, 0x41);
            ze07NeedModeSwitch = false;
            if (ze07ModeSwitchCount < 255) ze07ModeSwitchCount++;
            ze07State = ZE07_MODE_SETTLE;
            ze07StateMs = now;
          } else {
            ze07RxIdx = 0;
            sendZe07Command(0x86, 0x00);
            ze07State = ZE07_WAIT_RESP;
            ze07StateMs = now;
            ze07PolledOnce = true;
            lastZe07Poll = now;
            if (freshSyncActive) ze07QuerySentAfterFresh = true;
          }
        }
      } else if (ze07State == ZE07_MODE_SETTLE) {
        if (now - ze07StateMs >= 180UL) {
          ze07RxIdx = 0;
          sendZe07Command(0x86, 0x00);
          ze07State = ZE07_WAIT_RESP;
          ze07StateMs = now;
          ze07PolledOnce = true;
          lastZe07Poll = now;
          if (freshSyncActive) ze07QuerySentAfterFresh = true;
        }
      } else if (ze07State == ZE07_WAIT_RESP) {
        if (gotQAFrame) {
          ze07State = ZE07_IDLE;
        } else if (gotActiveFrame && !freshSyncActive) {
          ze07State = ZE07_IDLE;
        } else if (now - ze07StateMs >= ZE07_RESP_TIMEOUT) {
          if (ze07FailStreak < 255) ze07FailStreak++;
          if (ze07FailStreak >= 3) ze07NeedModeSwitch = true;

          if (freshSyncActive && !freshZe07ProbeDone) {
            if (!ze07QuerySentAfterFresh) {
              lastZe07Poll = now - ZE07_POLL_INTERVAL;
            } else if (localPkt.ze07_online && freshZe07Retries < 2) {
              freshZe07Retries++;
              lastZe07Poll = now - (ZE07_POLL_INTERVAL - 80UL);
            } else {
              if (!ze07SawQAResponse && ze07SawActiveThisFresh) {
                freshZe07GotPacket = true;
              }
              freshZe07ProbeDone = true;
            }
          }
          ze07RxIdx = 0;
          ze07State = ZE07_IDLE;
        }
      }
    }

    // 6. Offline Watchdogs (64-bit monotonic), Invalid Value Scrubbing & Gas/Thermal Latch State Machine
    now64 = monotonicMs64();
    if (localPkt.nano_online && (now64 >= lastNanoRx64) && ((now64 - lastNanoRx64) > (uint64_t)OFFLINE_THRESHOLD)) {
      localPkt.nano_online = false;
      localPkt.voc_valid = false;
      localPkt.lpg_valid = false;
      localPkt.temp_valid = false;
      localPkt.hum_valid = false;
    }
    if (localPkt.ze07_online && (lastZe07Rx64 == 0 || ((now64 >= lastZe07Rx64) && ((now64 - lastZe07Rx64) > (uint64_t)ZE07_OFFLINE_THRESHOLD)))) {
      localPkt.ze07_online = false;
      localPkt.co_valid = false;
      ze07ModeSwitchCount = 0;
    }
    if (camOnline && (lastCamRx64 == 0 || ((now64 >= lastCamRx64) && ((now64 - lastCamRx64) > (uint64_t)OFFLINE_THRESHOLD)))) {
      camOnline = false;
    }

    if (!localPkt.co_valid)   localPkt.co   = -1.0f;
    if (!localPkt.voc_valid)  localPkt.voc  = -1.0f;
    if (!localPkt.lpg_valid)  localPkt.lpg  = -1.0f;
    if (!localPkt.temp_valid) localPkt.temp = -1.0f;
    if (!localPkt.hum_valid)  localPkt.hum  = -1.0f;

    computeSensorAgesAndStates(now64);

    StatusPacket snapCam;
    portENTER_CRITICAL(&dataMutex);
    snapCam = camStatusData;
    portEXIT_CRITICAL(&dataMutex);

    localPkt.cam_online = camOnline;

    bool isCoReady     = (persistentUptimeMs >= CO_SETTLE_DURATION || rtcWarmedUp);
    bool isMoxWarmedUp = (persistentUptimeMs >= WARMUP_DURATION    || rtcWarmedUp);

    if (localPkt.temp_valid && localPkt.temp >= 45.0f) thermalLatched = true;
    else if (localPkt.temp_valid && localPkt.temp < 40.0f) thermalLatched = false;
    localPkt.highTempLatched = thermalLatched;

    if (!localPkt.co_valid) {
      localPkt.stateCO = INVALID;
    } else if (isCoReady) {
      if (coDangerLatched || localPkt.stateCO == DANGER) {
        if (localPkt.co < 65.0f) { localPkt.stateCO = WARNING; coDangerLatched = false; }
        else                     { localPkt.stateCO = DANGER;  coDangerLatched = true;  }
      } else if (localPkt.stateCO == WARNING) {
        if (localPkt.co >= 70.0f)     { localPkt.stateCO = DANGER; coDangerLatched = true; }
        else if (localPkt.co < 32.0f) { localPkt.stateCO = SAFE; }
      } else {
        if (localPkt.co >= 70.0f)      { localPkt.stateCO = DANGER; coDangerLatched = true; }
        else if (localPkt.co >= 35.0f) { localPkt.stateCO = WARNING; }
        else                           { localPkt.stateCO = SAFE; }
      }
    } else {
      if (localPkt.co >= 70.0f)      localPkt.stateCO = DANGER;
      else if (localPkt.co >= 35.0f) localPkt.stateCO = WARNING;
      else                           localPkt.stateCO = SAFE;
    }

    if (!localPkt.voc_valid) {
      localPkt.stateVOC = INVALID;
    } else if (isMoxWarmedUp) {
      if (vocDangerLatched || localPkt.stateVOC == DANGER) {
        if (localPkt.voc < 380.0f) { localPkt.stateVOC = WARNING; vocDangerLatched = false; }
        else                       { localPkt.stateVOC = DANGER;  vocDangerLatched = true;  }
      } else if (localPkt.stateVOC == WARNING) {
        if (localPkt.voc >= 400.0f)     { localPkt.stateVOC = DANGER; vocDangerLatched = true; }
        else if (localPkt.voc < 180.0f) { localPkt.stateVOC = SAFE; }
      } else {
        if (localPkt.voc >= 400.0f)      { localPkt.stateVOC = DANGER; vocDangerLatched = true; }
        else if (localPkt.voc >= 200.0f) { localPkt.stateVOC = WARNING; }
        else                             { localPkt.stateVOC = SAFE; }
      }
    } else {
      if (localPkt.voc >= 400.0f)      localPkt.stateVOC = DANGER;
      else if (localPkt.voc >= 200.0f) localPkt.stateVOC = WARNING;
      else                             localPkt.stateVOC = SAFE;
    }

    if (!localPkt.lpg_valid) {
      localPkt.stateLPG = INVALID;
    } else if (isMoxWarmedUp) {
      if (lpgDangerLatched || localPkt.stateLPG == DANGER) {
        if (localPkt.lpg < 1400.0f) { localPkt.stateLPG = WARNING; lpgDangerLatched = false; }
        else                        { localPkt.stateLPG = DANGER;  lpgDangerLatched = true;  }
      } else if (localPkt.stateLPG == WARNING) {
        if (localPkt.lpg >= 1500.0f)    { localPkt.stateLPG = DANGER; lpgDangerLatched = true; }
        else if (localPkt.lpg < 450.0f) { localPkt.stateLPG = SAFE; }
      } else {
        if (localPkt.lpg >= 1500.0f)     { localPkt.stateLPG = DANGER; lpgDangerLatched = true; }
        else if (localPkt.lpg >= 500.0f) { localPkt.stateLPG = WARNING; }
        else                             { localPkt.stateLPG = SAFE; }
      }
    } else {
      if (localPkt.lpg >= 1500.0f)     localPkt.stateLPG = DANGER;
      else if (localPkt.lpg >= 500.0f) localPkt.stateLPG = WARNING;
      else                             localPkt.stateLPG = SAFE;
    }

    bool coAlarmNow    = isCoReady     && (isGasDanger(localPkt.co_valid,  localPkt.stateCO)  || coDangerLatched);
    bool vocAlarmNow   = isMoxWarmedUp && (isGasDanger(localPkt.voc_valid, localPkt.stateVOC) || vocDangerLatched);
    bool lpgAlarmNow   = isMoxWarmedUp && (isGasDanger(localPkt.lpg_valid, localPkt.stateLPG) || lpgDangerLatched);
    bool thermAlarmNow = localPkt.highTempLatched;
    bool currentAlarm  = (coAlarmNow || vocAlarmNow || lpgAlarmNow || thermAlarmNow);
    localPkt.systemAlarm = currentAlarm;

    bool newDangerEscalation = (coAlarmNow && !prevCoAlarm) ||
                               (vocAlarmNow && !prevVocAlarm) ||
                               (lpgAlarmNow && !prevLpgAlarm) ||
                               (thermAlarmNow && !prevThermAlarm);
    prevCoAlarm    = coAlarmNow;
    prevVocAlarm   = vocAlarmNow;
    prevLpgAlarm   = lpgAlarmNow;
    prevThermAlarm = thermAlarmNow;

    // 7. Buzzer Mute / Override Handling
    if (overrideActiveLocal && newDangerEscalation) {
      overrideActiveLocal = false;
      triggerSound(5);
    }

    if (overrideActiveLocal && (now - overrideStartLocal >= OVERRIDE_DURATION)) {
      overrideActiveLocal = false;
      localPkt.isOverridden = false;
      if (isCoReady) {
        if (isGasHazard(localPkt.co_valid, localPkt.stateCO)) triggerEvent(localPkt.stateCO == DANGER ? EV_CO_DANGER : EV_CO_WARNING, persistentUptimeMs, localPkt);
        else if (coDangerLatched) triggerEvent(EV_CO_DANGER, persistentUptimeMs, localPkt);
      }
      if (isMoxWarmedUp) {
        if (isGasHazard(localPkt.voc_valid, localPkt.stateVOC)) triggerEvent(localPkt.stateVOC == DANGER ? EV_VOC_DANGER : EV_VOC_WARNING, persistentUptimeMs, localPkt);
        else if (vocDangerLatched) triggerEvent(EV_VOC_DANGER, persistentUptimeMs, localPkt);
        if (isGasHazard(localPkt.lpg_valid, localPkt.stateLPG)) triggerEvent(localPkt.stateLPG == DANGER ? EV_LPG_DANGER : EV_LPG_WARNING, persistentUptimeMs, localPkt);
        else if (lpgDangerLatched) triggerEvent(EV_LPG_DANGER, persistentUptimeMs, localPkt);
        if (!localPkt.nano_online)    triggerEvent(EV_NANO_OFFLINE, persistentUptimeMs, localPkt);
        if (!localPkt.ze07_online)    triggerEvent(EV_ZE07_OFFLINE, persistentUptimeMs, localPkt);
        if (localPkt.nano_online && !localPkt.temp_valid) triggerEvent(EV_DHT_OFFLINE, persistentUptimeMs, localPkt);
        if (!camOnline)               triggerEvent(EV_CAM_OFFLINE, persistentUptimeMs, localPkt);
      }
      if (localPkt.highTempLatched) triggerEvent(EV_THERMAL_ALARM, persistentUptimeMs, localPkt);
      stateChanged = true;
    }

    localPkt.isOverridden = overrideActiveLocal;
    localPkt.alert_flag = localPkt.isOverridden ? false : currentAlarm;

    if (overrideActiveLocal && !last_override_state) {
      triggerEvent(EV_OVERRIDE_ON, persistentUptimeMs, localPkt);
      stateChanged = true;
    } else if (!overrideActiveLocal && last_override_state) {
      triggerEvent(EV_OVERRIDE_OFF, persistentUptimeMs, localPkt);
      stateChanged = true;
    }
    last_override_state = overrideActiveLocal;

    // 8a. Immediate Thermal Safety Events
    if (localPkt.highTempLatched != raw_therm) { raw_therm = localPkt.highTempLatched; t_therm = now; }
    if (now - t_therm >= 1000UL && localPkt.highTempLatched != last_therm) {
      if (last_therm != 255) {
        triggerEvent(localPkt.highTempLatched ? EV_THERMAL_ALARM : EV_THERMAL_SAFE, persistentUptimeMs, localPkt);
        stateChanged = true;
      } else if (localPkt.highTempLatched) {
        triggerEvent(EV_THERMAL_ALARM, persistentUptimeMs, localPkt);
        stateChanged = true;
      }
      last_therm = localPkt.highTempLatched ? 1 : 0;
    }

    // 8b. Electrochemical CO Safety Events & Trend (after 15s settle + 3.5s post-reset settle)
    if (isCoReady) {
      if (!coReconciled && (now - resetTimeMs > 3500UL)) {
        coReconciled = true;
        if (isGasHazard(localPkt.co_valid, localPkt.stateCO)) {
          triggerEvent(localPkt.stateCO == DANGER ? EV_CO_DANGER : EV_CO_WARNING, persistentUptimeMs, localPkt);
          stateChanged = true;
        } else if (coDangerLatched) {
          triggerEvent(EV_CO_DANGER, persistentUptimeMs, localPkt);
          stateChanged = true;
        }
        last_sCO = localPkt.stateCO;
      }

      if (coReconciled) {
        if (localPkt.stateCO != raw_sCO) { raw_sCO = localPkt.stateCO; t_sCO = now; }
        if (now - t_sCO >= 1000UL && localPkt.stateCO != last_sCO) {
          if (last_sCO != 255 && localPkt.stateCO != INVALID) {
            triggerEvent(localPkt.stateCO == DANGER ? EV_CO_DANGER : (localPkt.stateCO == WARNING ? EV_CO_WARNING : EV_CO_SAFE), persistentUptimeMs, localPkt);
            stateChanged = true;
          }
          last_sCO = localPkt.stateCO;
        }
      }

      if (!localPkt.co_valid) {
        trendInitCO = false;
        localPkt.trendCO = TREND_INVALID;
      } else if (!trendInitCO) {
        lastCO = localPkt.co;
        lastTrendUpdateCO = now;
        trendInitCO = true;
        localPkt.trendCO = TREND_STABLE;
      } else if (now - lastTrendUpdateCO >= TREND_WINDOW) {
        localPkt.trendCO = (localPkt.co - lastCO > DB_CO) ? TREND_RISING :
                           ((lastCO - localPkt.co > DB_CO) ? TREND_FALLING : TREND_STABLE);
        lastCO = localPkt.co;
        lastTrendUpdateCO = now;
      }
    } else {
      trendInitCO = false;
      localPkt.trendCO = TREND_INVALID;
    }

    // 8c. Post-Warmup MOX (VOC/LPG) & Link Health Events
    if (isMoxWarmedUp) {
      if (rtcWarmedUp && !firstStateReconciled && !wasWarmingUp && (now - resetTimeMs > 3500UL)) {
        firstStateReconciled = true;
        if (!localPkt.nano_online) triggerEvent(EV_NANO_OFFLINE, persistentUptimeMs, localPkt);
        else {
          if (!localPkt.voc_valid)  triggerEvent(EV_VOC_INVALID, persistentUptimeMs, localPkt);
          if (!localPkt.lpg_valid)  triggerEvent(EV_LPG_INVALID, persistentUptimeMs, localPkt);
          if (!localPkt.temp_valid) triggerEvent(EV_DHT_OFFLINE, persistentUptimeMs, localPkt);
        }
        if (!localPkt.ze07_online) triggerEvent(EV_ZE07_OFFLINE, persistentUptimeMs, localPkt);
        else if (!localPkt.co_valid) triggerEvent(EV_CO_INVALID, persistentUptimeMs, localPkt);
        if (!camOnline)            triggerEvent(EV_CAM_OFFLINE, persistentUptimeMs, localPkt);

        if (isGasHazard(localPkt.voc_valid, localPkt.stateVOC)) triggerEvent(localPkt.stateVOC == DANGER ? EV_VOC_DANGER : EV_VOC_WARNING, persistentUptimeMs, localPkt);
        else if (vocDangerLatched) triggerEvent(EV_VOC_DANGER, persistentUptimeMs, localPkt);
        if (isGasHazard(localPkt.lpg_valid, localPkt.stateLPG)) triggerEvent(localPkt.stateLPG == DANGER ? EV_LPG_DANGER : EV_LPG_WARNING, persistentUptimeMs, localPkt);
        else if (lpgDangerLatched) triggerEvent(EV_LPG_DANGER, persistentUptimeMs, localPkt);

        last_sVOC = localPkt.stateVOC; last_sLPG = localPkt.stateLPG;
        last_nano_ok = localPkt.nano_online; last_ze07_ok = localPkt.ze07_online; last_cam_ok = camOnline;
        last_vCO = localPkt.co_valid; last_vVOC = localPkt.voc_valid; last_vLPG = localPkt.lpg_valid; last_vDHT = localPkt.temp_valid;
      }

      if (wasWarmingUp) {
        triggerEvent(EV_SYS_READY, persistentUptimeMs, localPkt);
        wasWarmingUp = false;
        rtcWarmedUp = true;
        firstStateReconciled = true;
        triggerSound(4);

        if (isGasHazard(localPkt.voc_valid, localPkt.stateVOC)) triggerEvent(localPkt.stateVOC == DANGER ? EV_VOC_DANGER : EV_VOC_WARNING, persistentUptimeMs, localPkt);
        if (isGasHazard(localPkt.lpg_valid, localPkt.stateLPG)) triggerEvent(localPkt.stateLPG == DANGER ? EV_LPG_DANGER : EV_LPG_WARNING, persistentUptimeMs, localPkt);

        if (!localPkt.nano_online) triggerEvent(EV_NANO_OFFLINE, persistentUptimeMs, localPkt);
        else {
          if (!localPkt.voc_valid)  triggerEvent(EV_VOC_INVALID, persistentUptimeMs, localPkt);
          if (!localPkt.lpg_valid)  triggerEvent(EV_LPG_INVALID, persistentUptimeMs, localPkt);
          if (!localPkt.temp_valid) triggerEvent(EV_DHT_OFFLINE, persistentUptimeMs, localPkt);
        }
        if (!localPkt.ze07_online) triggerEvent(EV_ZE07_OFFLINE, persistentUptimeMs, localPkt);
        else if (!localPkt.co_valid) triggerEvent(EV_CO_INVALID, persistentUptimeMs, localPkt);
        if (!camOnline) triggerEvent(EV_CAM_OFFLINE, persistentUptimeMs, localPkt);

        last_sVOC = localPkt.stateVOC; last_sLPG = localPkt.stateLPG;
        last_nano_ok = localPkt.nano_online; last_ze07_ok = localPkt.ze07_online; last_cam_ok = camOnline;
        last_vCO = localPkt.co_valid; last_vVOC = localPkt.voc_valid; last_vLPG = localPkt.lpg_valid; last_vDHT = localPkt.temp_valid;
      }

      if (!camInitialReconciled && camStatusEverReceived && camOnline) {
        camInitialReconciled = true;
        bool cur_sd = (snapCam.sdMounted && snapCam.sdLogHealthy && snapCam.sdEventHealthy);
        if (!cur_sd)                triggerEvent(EV_SD_OFFLINE, persistentUptimeMs, localPkt);
        if (!snapCam.wifiConnected) triggerEvent(EV_WIFI_OFFLINE, persistentUptimeMs, localPkt);
        if (!snapCam.cloudOnline)   triggerEvent(EV_CLOUD_OFFLINE, persistentUptimeMs, localPkt);
        last_wifi_ok  = snapCam.wifiConnected;
        last_sd_ok    = cur_sd;
        last_cloud_ok = snapCam.cloudOnline;
      }

      if (localPkt.stateVOC != raw_sVOC) { raw_sVOC = localPkt.stateVOC; t_sVOC = now; }
      if (now - t_sVOC >= 1000UL && localPkt.stateVOC != last_sVOC) {
        if (last_sVOC != 255 && localPkt.stateVOC != INVALID) {
          triggerEvent(localPkt.stateVOC == DANGER ? EV_VOC_DANGER : (localPkt.stateVOC == WARNING ? EV_VOC_WARNING : EV_VOC_SAFE), persistentUptimeMs, localPkt);
          stateChanged = true;
        }
        last_sVOC = localPkt.stateVOC;
      }

      if (localPkt.stateLPG != raw_sLPG) { raw_sLPG = localPkt.stateLPG; t_sLPG = now; }
      if (now - t_sLPG >= 1000UL && localPkt.stateLPG != last_sLPG) {
        if (last_sLPG != 255 && localPkt.stateLPG != INVALID) {
          triggerEvent(localPkt.stateLPG == DANGER ? EV_LPG_DANGER : (localPkt.stateLPG == WARNING ? EV_LPG_WARNING : EV_LPG_SAFE), persistentUptimeMs, localPkt);
          stateChanged = true;
        }
        last_sLPG = localPkt.stateLPG;
      }

      if (localPkt.nano_online != raw_nok) { raw_nok = localPkt.nano_online; t_nok = now; }
      if (now - t_nok >= 1000UL && localPkt.nano_online != last_nano_ok) {
        if (last_nano_ok != 255) { triggerEvent(localPkt.nano_online ? EV_NANO_ONLINE : EV_NANO_OFFLINE, persistentUptimeMs, localPkt); stateChanged = true; }
        last_nano_ok = localPkt.nano_online;
        last_vVOC = localPkt.voc_valid; last_vLPG = localPkt.lpg_valid; last_vDHT = localPkt.temp_valid;
      }

      if (localPkt.ze07_online != raw_zok) { raw_zok = localPkt.ze07_online; t_zok = now; }
      unsigned long ze07DebounceMs = localPkt.ze07_online ? 1000UL : 2000UL;
      if (now - t_zok >= ze07DebounceMs && localPkt.ze07_online != last_ze07_ok) {
        if (last_ze07_ok != 255) { triggerEvent(localPkt.ze07_online ? EV_ZE07_ONLINE : EV_ZE07_OFFLINE, persistentUptimeMs, localPkt); stateChanged = true; }
        last_ze07_ok = localPkt.ze07_online;
        last_vCO = localPkt.co_valid;
      }

      if (camOnline != raw_cok) { raw_cok = camOnline; t_cok = now; }
      if (now - t_cok >= 1000UL && camOnline != last_cam_ok) {
        if (last_cam_ok != 255) { triggerEvent(camOnline ? EV_CAM_ONLINE : EV_CAM_OFFLINE, persistentUptimeMs, localPkt); stateChanged = true; }
        last_cam_ok = camOnline;
      }

      if (localPkt.nano_online) {
        if (localPkt.temp_valid != raw_vdht) { raw_vdht = localPkt.temp_valid; t_vdht = now; }
        if (now - t_vdht >= 1000UL && localPkt.temp_valid != last_vDHT) {
          if (last_vDHT != 255) { triggerEvent(localPkt.temp_valid ? EV_DHT_ONLINE : EV_DHT_OFFLINE, persistentUptimeMs, localPkt); stateChanged = true; }
          last_vDHT = localPkt.temp_valid;
        }
        if (localPkt.voc_valid != raw_vVOC) { raw_vVOC = localPkt.voc_valid; t_vVOC = now; }
        if (now - t_vVOC >= 1000UL && localPkt.voc_valid != last_vVOC) {
          if (last_vVOC != 255) { triggerEvent(localPkt.voc_valid ? EV_VOC_VALID : EV_VOC_INVALID, persistentUptimeMs, localPkt); stateChanged = true; }
          last_vVOC = localPkt.voc_valid;
        }
        if (localPkt.lpg_valid != raw_vLPG) { raw_vLPG = localPkt.lpg_valid; t_vLPG = now; }
        if (now - t_vLPG >= 1000UL && localPkt.lpg_valid != last_vLPG) {
          if (last_vLPG != 255) { triggerEvent(localPkt.lpg_valid ? EV_LPG_VALID : EV_LPG_INVALID, persistentUptimeMs, localPkt); stateChanged = true; }
          last_vLPG = localPkt.lpg_valid;
        }
      }
      if (localPkt.ze07_online) {
        if (localPkt.co_valid != raw_vCO) { raw_vCO = localPkt.co_valid; t_vCO = now; }
        if (now - t_vCO >= 1500UL && localPkt.co_valid != last_vCO) {
          if (last_vCO != 255) { triggerEvent(localPkt.co_valid ? EV_CO_VALID : EV_CO_INVALID, persistentUptimeMs, localPkt); stateChanged = true; }
          last_vCO = localPkt.co_valid;
        }
      }

      if (camInitialReconciled && camOnline) {
        bool cur_wifi = snapCam.wifiConnected;
        if (cur_wifi != raw_wifi) { raw_wifi = cur_wifi; t_wifi = now; }
        if (now - t_wifi >= 1000UL && cur_wifi != last_wifi_ok) {
          if (last_wifi_ok != 255) { triggerEvent(cur_wifi ? EV_WIFI_ONLINE : EV_WIFI_OFFLINE, persistentUptimeMs, localPkt); stateChanged = true; }
          last_wifi_ok = cur_wifi;
        }
        bool cur_sd = (snapCam.sdMounted && snapCam.sdLogHealthy && snapCam.sdEventHealthy);
        if (cur_sd != raw_sd) { raw_sd = cur_sd; t_sd = now; }
        if (now - t_sd >= 1000UL && cur_sd != last_sd_ok) {
          if (last_sd_ok != 255) { triggerEvent(cur_sd ? EV_SD_ONLINE : EV_SD_OFFLINE, persistentUptimeMs, localPkt); stateChanged = true; }
          last_sd_ok = cur_sd;
        }
        bool cur_cloud = snapCam.cloudOnline;
        if (cur_cloud != raw_cloud) { raw_cloud = cur_cloud; t_cloud = now; }
        if (now - t_cloud >= 1000UL && cur_cloud != last_cloud_ok) {
          if (last_cloud_ok != 255) { triggerEvent(cur_cloud ? EV_CLOUD_ONLINE : EV_CLOUD_OFFLINE, persistentUptimeMs, localPkt); stateChanged = true; }
          last_cloud_ok = cur_cloud;
        }
      }

      if (!localPkt.voc_valid) {
        trendInitVOC = false;
        localPkt.trendVOC = TREND_INVALID;
      } else if (!trendInitVOC) {
        lastVOC = localPkt.voc;
        lastTrendUpdateVOC = now;
        trendInitVOC = true;
        localPkt.trendVOC = TREND_STABLE;
      } else if (now - lastTrendUpdateVOC >= TREND_WINDOW) {
        localPkt.trendVOC = (localPkt.voc - lastVOC > DB_VOC) ? TREND_RISING :
                            ((lastVOC - localPkt.voc > DB_VOC) ? TREND_FALLING : TREND_STABLE);
        lastVOC = localPkt.voc;
        lastTrendUpdateVOC = now;
      }

      if (!localPkt.lpg_valid) {
        trendInitLPG = false;
        localPkt.trendLPG = TREND_INVALID;
      } else if (!trendInitLPG) {
        lastLPG = localPkt.lpg;
        lastTrendUpdateLPG = now;
        trendInitLPG = true;
        localPkt.trendLPG = TREND_STABLE;
      } else if (now - lastTrendUpdateLPG >= TREND_WINDOW) {
        localPkt.trendLPG = (localPkt.lpg - lastLPG > DB_LPG) ? TREND_RISING :
                            ((lastLPG - localPkt.lpg > DB_LPG) ? TREND_FALLING : TREND_STABLE);
        lastLPG = localPkt.lpg;
        lastTrendUpdateLPG = now;
      }
    } else {
      trendInitVOC = false; trendInitLPG = false;
      localPkt.trendVOC = TREND_INVALID;
      localPkt.trendLPG = TREND_INVALID;
    }

    uint8_t usedNorm = (evTail >= evHead) ? (evTail - evHead) : (EV_QUEUE_SIZE - evHead + evTail);
    uint8_t usedUrg  = (urgTail >= urgHead) ? (urgTail - urgHead) : (URG_QUEUE_SIZE - urgHead + urgTail);
    uint16_t totalQ  = (uint16_t)usedNorm + (uint16_t)usedUrg + (uint16_t)calibEvtCount;

    auto refreshFaultFlags = [&]() {
      localPkt.systemFault = (!localPkt.co_valid || !localPkt.voc_valid || !localPkt.lpg_valid ||
                              !localPkt.temp_valid || !localPkt.hum_valid || !localPkt.nano_online ||
                              !localPkt.ze07_online || evLossLatched || !obcFlashHealthy ||
                              (!snapCam.sdLogHealthy && camOnline) || (!snapCam.sdEventHealthy && camOnline) ||
                              (!snapCam.camFlashHealthy && camOnline));
      localPkt.systemDegraded = (!camOnline || !snapCam.wifiConnected || !snapCam.sdMounted ||
                                 !snapCam.cloudOnline || !snapCam.cloudAlertOnline);
      localPkt.eventLossLatched = evLossLatched;
      localPkt.droppedEvents = qDropped;
      localPkt.queuedEvents = (totalQ > 255) ? 255 : (uint8_t)totalQ;
      localUiSync.flashHealthy = obcFlashHealthy;
    };

    refreshFaultFlags();

    if (freshSyncActive && !rtcActiveSyncPending && rtcPendingFreshQueue > 0) {
      bool nanoProbeDone = freshNanoGotPacket ||
                           (!freshNanoStartedOnline && (now - freshWaitStartMs >= 350UL)) ||
                           (!localPkt.nano_online && (now - freshWaitStartMs >= 350UL));
      bool ze07ProbeDone = freshZe07GotPacket || freshZe07ProbeDone;
      if ((nanoProbeDone && ze07ProbeDone) || (now - freshWaitStartMs >= 5500UL)) {
        bool gotN = freshNanoGotPacket;
        bool gotZ = freshZe07GotPacket || (!ze07SawQAResponse && ze07SawActiveThisFresh);
        freshSyncActive = false;
        freshNanoStartedOnline = false;
        freshNanoGotPacket = false;
        freshNanoReqRetries = 0;
        freshZe07GotPacket = false;
        freshZe07ProbeDone = false;
        ze07QuerySentAfterFresh = false;
        ze07SawActiveThisFresh = false;
        freshZe07Retries = 0;
        issueNextSyncTicket(now64, now, gotN, gotZ, isCoReady, isMoxWarmedUp, snapCam);
        refreshFaultFlags();
      }
    } else if (rtcActiveSyncPending || rtcPendingFreshQueue == 0) {
      freshSyncActive = false;
      freshNanoStartedOnline = false;
      freshNanoGotPacket = false;
      freshNanoReqRetries = 0;
      freshZe07GotPacket = false;
      freshZe07ProbeDone = false;
      ze07QuerySentAfterFresh = false;
      ze07SawActiveThisFresh = false;
      freshZe07Retries = 0;
    }

    if (urgFlashDirty && (!urgFlashRetryBackoff || (now - lastUrgFlashAttemptMs >= 2000UL))) {
      lastUrgFlashAttemptMs = now;
      if (saveObcStoreToFlash()) {
        urgFlashDirty = false;
        urgFlashRetryBackoff = false;
        obcFlashHealthy = true;
        syncFlashFailStreak = 0;
        if (rtcActiveSyncPending) rtcActiveSyncSavedToFlash = true;
      } else {
        urgFlashRetryBackoff = true;
        obcFlashHealthy = false;
        if (rtcActiveSyncPending && syncFlashFailStreak < 255) syncFlashFailStreak++;
      }
      refreshFaultFlags();
    }

    localUiSync.warmedUp = isMoxWarmedUp;
    localUiSync.coReady = isCoReady;
    localUiSync.overrideActive = overrideActiveLocal;
    localUiSync.overrideRemainMs = overrideActiveLocal
      ? ((now - overrideStartLocal < OVERRIDE_DURATION) ? (OVERRIDE_DURATION - (now - overrideStartLocal)) : 0)
      : 0;
    localUiSync.coDangerLatched  = coDangerLatched;
    localUiSync.vocDangerLatched = vocDangerLatched;
    localUiSync.lpgDangerLatched = lpgDangerLatched;

    if (stateChanged || (now - lastSystemForward >= 200UL)) {
      if (++devSequenceCounter == 0) devSequenceCounter = 1;
      localPkt.devSequenceID = devSequenceCounter;
      portENTER_CRITICAL(&dataMutex);
      sysData = localPkt;
      sharedUiSync = localUiSync;
      portEXIT_CRITICAL(&dataMutex);
      uint16_t sLen = camTransfer.txObj(localPkt);
      camTransfer.sendData(sLen, PKT_ID_SYSTEM);
      lastSystemForward = now;
    } else {
      portENTER_CRITICAL(&dataMutex);
      sysData = localPkt;
      sharedUiSync = localUiSync;
      portEXIT_CRITICAL(&dataMutex);
    }

    if (rtcActiveSyncPending && (rtcActiveSyncSavedToFlash || !obcFlashReady || syncFlashFailStreak >= 3) && (now - lastSyncTx >= 120UL)) {
      SystemPacket syncOut = rtcActiveSyncPacket;
      uint16_t syLen = camTransfer.txObj(syncOut);
      camTransfer.sendData(syLen, PKT_ID_SYNC);
      lastSyncTx = now;
    }

    if (urgHead != urgTail && (now - lastUrgentTx >= 100UL)) {
      uint16_t uLen = camTransfer.txObj(urgentQueue[urgHead]);
      camTransfer.sendData(uLen, PKT_ID_URGENT_EVENT);
      lastUrgentTx = now;
    }
    if ((calibEvtCount > 0 || evHead != evTail) && (now - lastEventTx >= 120UL)) {
      EventPacket *nextNorm = nullptr;
      if (calibEvtCount > 0 && evHead != evTail) {
        bool calOld = (calibEvents[0].sessionID != devSessionID);
        bool evOld  = (eventQueue[evHead].sessionID != devSessionID);
        if (calOld && !evOld) nextNorm = &calibEvents[0];
        else if (evOld && !calOld) nextNorm = &eventQueue[evHead];
        else if (calibEvents[0].sessionID == eventQueue[evHead].sessionID) {
          nextNorm = (calibEvents[0].eventSequence <= eventQueue[evHead].eventSequence)
                       ? &calibEvents[0] : &eventQueue[evHead];
        } else {
          bool calSessInEvQueue = false;
          for (uint8_t i = evHead; i != evTail; i = (i + 1) % EV_QUEUE_SIZE) {
            if (eventQueue[i].sessionID == calibEvents[0].sessionID) {
              calSessInEvQueue = true;
              break;
            }
          }
          nextNorm = calSessInEvQueue ? &eventQueue[evHead] : &calibEvents[0];
        }
      } else if (calibEvtCount > 0) {
        nextNorm = &calibEvents[0];
      } else {
        nextNorm = &eventQueue[evHead];
      }
      uint16_t eLen = camTransfer.txObj(*nextNorm);
      camTransfer.sendData(eLen, PKT_ID_EVENT);
      lastEventTx = now;
    }

    // 9. Rollover-Safe Priority Buzzer Engine
    bool uiBuzzerActive = false;
    if (seqUILen > 0) {
      uiBuzzerActive = (seqUIIdx % 2 == 0);
      if (now - seqUIStart >= seqUI[seqUIIdx]) {
        seqUIIdx++;
        if (seqUIIdx >= seqUILen) {
          seqUILen = 0;
          uiBuzzerActive = false;
        } else {
          seqUIStart = now;
          uiBuzzerActive = (seqUIIdx % 2 == 0);
        }
      }
    }

    bool driveBuzzer = false;
    if (!localPkt.isOverridden) {
      bool hasCoWarning  = isCoReady     && isGasWarning(localPkt.co_valid,  localPkt.stateCO);
      bool hasMoxWarning = isMoxWarmedUp && (isGasWarning(localPkt.voc_valid, localPkt.stateVOC) ||
                                             isGasWarning(localPkt.lpg_valid, localPkt.stateLPG));
      if (currentAlarm) {
        driveBuzzer = true;
      } else if (hasCoWarning || hasMoxWarning) {
        driveBuzzer = ((now % 2000) < 100) || uiBuzzerActive;
      } else if (isMoxWarmedUp && localPkt.systemFault) {
        driveBuzzer = ((now % 5000) < 60) || uiBuzzerActive;
      } else {
        driveBuzzer = uiBuzzerActive;
      }
    } else {
      driveBuzzer = uiBuzzerActive;
    }
    digitalWrite(BUZZER_PIN, driveBuzzer ? HIGH : LOW);

    vTaskDelay(10 / portTICK_PERIOD_MS);
  }
}

// --------- CORE 1: REFINED 240x240 ST7789 IPS UI & HIGH-RATE TTP223 ENGINE ---------
struct TouchBtn {
  uint8_t pin;
  bool rawState;
  bool stableState;
  bool pendingTap;
  bool pendingRelease;
  bool lastReleaseHoldFired;
  bool lastReleaseStuck;
  unsigned long lastChangeMs;
  unsigned long pressStartMs;
  bool holdFired;
  bool stuckIgnored;
  bool ignoreUntilRelease;
  unsigned long lastRepeatMs;
};

static void initTouchBtn(TouchBtn &b, uint8_t pin) {
  b.pin = pin;
  b.rawState = false;
  b.stableState = false;
  b.pendingTap = false;
  b.pendingRelease = false;
  b.lastReleaseHoldFired = false;
  b.lastReleaseStuck = false;
  b.lastChangeMs = 0;
  b.pressStartMs = 0;
  b.holdFired = false;
  b.stuckIgnored = false;
  b.ignoreUntilRelease = false;
  b.lastRepeatMs = 0;
  pinMode(pin, INPUT_PULLDOWN);
}

static void sampleTouchBtn(TouchBtn &b, unsigned long now) {
  bool r = (digitalRead(b.pin) == HIGH);
  if (r != b.rawState) {
    b.rawState = r;
    b.lastChangeMs = now;
  }
  if (!b.stableState && b.rawState && (now - b.lastChangeMs >= 20UL)) {
    b.stableState = true;
    b.pressStartMs = now;
    b.holdFired = false;
    b.stuckIgnored = b.ignoreUntilRelease;
    b.lastRepeatMs = now;
    if (!b.stuckIgnored) b.pendingTap = true;
  } else if (b.stableState && !b.rawState && (now - b.lastChangeMs >= 20UL)) {
    b.stableState = false;
    b.pendingRelease = true;
    b.lastReleaseHoldFired = b.holdFired;
    b.lastReleaseStuck = b.stuckIgnored;
    b.stuckIgnored = false;
    b.ignoreUntilRelease = false;
  } else if (!b.rawState && !b.stableState && b.ignoreUntilRelease) {
    b.stuckIgnored = false;
    b.ignoreUntilRelease = false;
  }
}

static void updateTouchBtn(TouchBtn &b, unsigned long now, bool allowRepeat, unsigned long holdMs,
                           bool &outTap, bool &outHold) {
  outTap = false;
  outHold = false;
  sampleTouchBtn(b, now);

  if (holdMs == 0) {
    if (b.pendingTap) {
      outTap = true;
      b.pendingTap = false;
    }
    b.pendingRelease = false;
  } else {
    b.pendingTap = false;
    if (b.pendingRelease) {
      if (!b.lastReleaseHoldFired && !b.lastReleaseStuck) outTap = true;
      b.pendingRelease = false;
    }
  }

  if (b.stableState && !b.stuckIgnored) {
    if (now - b.pressStartMs >= 15000UL) {
      b.stuckIgnored = true;
    } else if (holdMs > 0 && !b.holdFired && (now - b.pressStartMs >= holdMs)) {
      b.holdFired = true;
      outHold = true;
    } else if (allowRepeat && (now - b.pressStartMs >= 450UL) && (now - b.lastRepeatMs >= 160UL)) {
      b.lastRepeatMs = now;
      outTap = true;
    }
  }
}

static uint16_t stateColor(uint8_t state) {
  if (state == SAFE)    return COL_SAFE;
  if (state == WARNING) return COL_WARN;
  if (state == DANGER)  return COL_DANG;
  return COL_MUTED;
}

static const char* stateShort(uint8_t state) {
  if (state == SAFE)    return "SAFE";
  if (state == WARNING) return "WARN";
  if (state == DANGER)  return "DANG";
  return "ERR";
}

static const char* trendWord(uint8_t tr) {
  if (tr == TREND_RISING)  return "RISING";
  if (tr == TREND_FALLING) return "FALLING";
  if (tr == TREND_STABLE)  return "STABLE";
  return "--";
}

static const char* pageHeaderTitle(DashPage dp) {
  switch (dp) {
    case DP_OVERVIEW:  return "HOME";
    case DP_CO:        return "CO";
    case DP_VOC:       return "VOC";
    case DP_LPG:       return "LPG";
    case DP_TH:        return "CLIMATE";
    case DP_TREND_CO:  return "CO 5M";
    case DP_TREND_VOC: return "VOC 5M";
    case DP_TREND_LPG: return "LPG 5M";
    case DP_SYS:       return "SYSTEM";
    case DP_FAULT:     return "FAULT";
    default:           return "HOME";
  }
}

static void fillHGradientRect(BandCanvas &g, int16_t x, int16_t y, int16_t w, int16_t h,
                              uint16_t c0, uint16_t c1) {
  if (!g.inBand(y, h) || w <= 0 || h <= 0) return;
  uint8_t r0 = (c0 >> 11) & 0x1F, g0 = (c0 >> 5) & 0x3F, b0 = c0 & 0x1F;
  uint8_t r1 = (c1 >> 11) & 0x1F, g1 = (c1 >> 5) & 0x3F, b1 = c1 & 0x1F;
  for (int16_t i = 0; i < w; i++) {
    uint8_t r  = r0 + (int16_t)(r1 - r0) * i / max((int16_t)1, (int16_t)(w - 1));
    uint8_t gr = g0 + (int16_t)(g1 - g0) * i / max((int16_t)1, (int16_t)(w - 1));
    uint8_t b  = b0 + (int16_t)(b1 - b0) * i / max((int16_t)1, (int16_t)(w - 1));
    uint16_t col = ((uint16_t)r << 11) | ((uint16_t)gr << 5) | b;
    g.drawFastVLine(x + i, y, h, col);
  }
}

static void fillAADisc(BandCanvas &g, float cx, float cy, float r, uint16_t col, uint8_t maxAlpha = 255) {
  int16_t ir = (int16_t)ceilf(r) + 1;
  if (!g.inBand((int16_t)floorf(cy) - ir, ir * 2 + 2)) return;
  int16_t y0 = (int16_t)floorf(cy - r - 1.0f);
  int16_t y1 = (int16_t)ceilf(cy + r + 1.0f);
  int16_t x0 = (int16_t)floorf(cx - r - 1.0f);
  int16_t x1 = (int16_t)ceilf(cx + r + 1.0f);
  int16_t vy0 = max(g.bandY, g.clipY0) - g.originY;
  int16_t vy1 = min((int16_t)(g.bandY + BandCanvas::BAND_H), g.clipY1) - g.originY;
  y0 = max(y0, vy0); y1 = min(y1, (int16_t)(vy1 - 1));
  x0 = max(x0, (int16_t)(g.clipX0 - g.originX));
  x1 = min(x1, (int16_t)(g.clipX1 - g.originX - 1));
  for (int16_t yy = y0; yy <= y1; yy++) {
    float dy = (float)yy - cy;
    for (int16_t xx = x0; xx <= x1; xx++) {
      float dx = (float)xx - cx;
      float d = sqrtf(dx * dx + dy * dy);
      if (d < r + 0.5f) {
        float cov = clamp01(r + 0.5f - d);
        uint8_t a = (uint8_t)(cov * (float)maxAlpha);
        if (a > 0) g.blendPixel(xx, yy, col, a);
      }
    }
  }
}

static void drawAARingArc(BandCanvas &g, int16_t cx, int16_t cy, float rMid, float halfW,
                          float frac, uint16_t trackCol, uint16_t colStart, uint16_t colEnd,
                          bool pulseOrb, unsigned long now) {
  float rIn = rMid - halfW;
  float rOut = rMid + halfW;
  int16_t rMax = (int16_t)ceilf(rOut) + 3;
  if (!g.inBand(cy - rMax, rMax * 2 + 1)) return;

  int16_t vy0 = max(g.bandY, g.clipY0) - g.originY;
  int16_t vy1 = min((int16_t)(g.bandY + BandCanvas::BAND_H), g.clipY1) - g.originY;
  int16_t y0 = max((int16_t)(cy - rMax), vy0);
  int16_t y1 = min((int16_t)(cy + rMax), (int16_t)(vy1 - 1));
  int16_t x0 = max((int16_t)(cx - rMax), (int16_t)(g.clipX0 - g.originX));
  int16_t x1 = min((int16_t)(cx + rMax), (int16_t)(g.clipX1 - g.originX - 1));

  int32_t rInBound2 = (int32_t)floorf((rIn - 1.5f) * (rIn - 1.5f));
  if (rInBound2 < 0) rInBound2 = 0;
  int32_t rOutBound2 = (int32_t)ceilf((rOut + 1.5f) * (rOut + 1.5f));

  frac = clamp01(frac);
  float sweep = frac * 6.2831853f;
  bool fullCircle = (frac >= 0.998f);

  for (int16_t yy = y0; yy <= y1; yy++) {
    int16_t dy = yy - cy;
    int32_t dy2 = (int32_t)dy * dy;
    int16_t sy = yy + g.originY;
    uint16_t *rowBase = &g.buf[(sy - g.bandY) * BandCanvas::W];
    for (int16_t xx = x0; xx <= x1; xx++) {
      int16_t dx = xx - cx;
      int32_t d2 = (int32_t)dx * dx + dy2;
      if (d2 < rInBound2 || d2 > rOutBound2) continue;

      float dist = sqrtf((float)d2);
      float radCov = clamp01(halfW + 0.55f - fabsf(dist - rMid));
      if (radCov <= 0.01f) continue;

      uint8_t trackA = (uint8_t)(radCov * 255.0f);
      int16_t sx = xx + g.originX;
      uint16_t px = blend565(rowBase[sx], trackCol, trackA);

      if (frac > 0.005f) {
        if (fullCircle) {
          float ang = atan2f((float)dy, (float)dx) + 1.5707963f;
          if (ang < 0.0f) ang += 6.2831853f;
          uint8_t gc = (uint8_t)(clamp01(ang / 6.2831853f) * 255.0f);
          uint16_t arcCol = blend565(colStart, colEnd, gc);
          px = blend565(px, arcCol, trackA);
        } else {
          float ang = atan2f((float)dy, (float)dx) + 1.5707963f;
          if (ang < 0.0f) ang += 6.2831853f;
          if (ang <= sweep) {
            uint8_t gc = (uint8_t)(clamp01(ang / max(0.01f, sweep)) * 255.0f);
            uint16_t arcCol = blend565(colStart, colEnd, gc);
            px = blend565(px, arcCol, trackA);
          }
        }
      }
      rowBase[sx] = px;
    }
  }

  if (frac > 0.005f) {
    if (fullCircle) {
      fillAADisc(g, (float)cx, (float)cy - rMid, halfW, colEnd, 255);
      if (pulseOrb) {
        float breath = 0.5f + 0.5f * sinf((float)now * 0.006f);
        fillAADisc(g, (float)cx, (float)cy - rMid, halfW + 3.0f + breath * 1.5f, colEnd, (uint8_t)(55 + breath * 45));
      }
      fillAADisc(g, (float)cx, (float)cy - rMid, halfW * 0.45f, COL_TEXT, 220);
    } else {
      fillAADisc(g, (float)cx, (float)cy - rMid, halfW, colStart, 255);
      float endAng = -1.5707963f + sweep;
      float ex = (float)cx + cosf(endAng) * rMid;
      float ey = (float)cy + sinf(endAng) * rMid;
      if (pulseOrb) {
        float breath = 0.5f + 0.5f * sinf((float)now * 0.006f);
        fillAADisc(g, ex, ey, halfW + 3.5f + breath * 1.5f, colEnd, (uint8_t)(55 + breath * 45));
      }
      fillAADisc(g, ex, ey, halfW, colEnd, 255);
      fillAADisc(g, ex, ey, halfW * 0.45f, COL_TEXT, 220);
    }
  }
}

static void drawFontCentered(Adafruit_GFX &g, const GFXfont *font, int16_t cx, int16_t cy,
                             const char* txt, uint16_t col) {
  g.setFont(font);
  g.setTextSize(1);
  int16_t x1, y1;
  uint16_t w, h;
  g.getTextBounds(txt, 0, 0, &x1, &y1, &w, &h);
  g.setTextColor(col);
  g.setCursor(cx - (x1 + (int16_t)w / 2), cy - (y1 + (int16_t)h / 2));
  g.print(txt);
  g.setFont(nullptr);
}

static int16_t drawFontLeftTop(Adafruit_GFX &g, const GFXfont *font, int16_t leftX, int16_t topY,
                               const char* txt, uint16_t col) {
  g.setFont(font);
  g.setTextSize(1);
  int16_t x1, y1;
  uint16_t w, h;
  g.getTextBounds(txt, 0, 0, &x1, &y1, &w, &h);
  g.setTextColor(col);
  g.setCursor(leftX - x1, topY - y1);
  g.print(txt);
  g.setFont(nullptr);
  return leftX + (int16_t)w;
}

static void drawTrendIcon(Adafruit_GFX &g, int16_t x, int16_t y, uint8_t tr, uint16_t col) {
  if (tr == TREND_RISING) {
    g.fillTriangle(x + 4, y, x, y + 7, x + 8, y + 7, col);
  } else if (tr == TREND_FALLING) {
    g.fillTriangle(x, y, x + 8, y, x + 4, y + 7, col);
  } else if (tr == TREND_STABLE) {
    g.fillRoundRect(x, y + 3, 8, 2, 1, col);
  } else {
    g.drawCircle(x + 4, y + 4, 2, COL_MUTED);
  }
}

static void drawMenuIcon(BandCanvas &g, int idx, int16_t x, int16_t y, uint16_t col) {
  switch (idx) {
    case 0:
      g.drawLine(x, y + 8, x + 3, y + 4, col);
      g.drawLine(x + 3, y + 4, x + 6, y + 7, col);
      g.drawLine(x + 6, y + 7, x + 10, y + 1, col);
      g.fillCircle(x + 10, y + 1, 1, col);
      break;
    case 1:
      g.drawCircle(x + 5, y + 5, 4, col);
      g.fillTriangle(x + 8, y + 2, x + 11, y + 5, x + 7, y + 6, col);
      break;
    case 2:
      g.fillRect(x, y + 3, 3, 4, col);
      g.fillTriangle(x + 3, y + 3, x + 7, y, x + 7, y + 10, col);
      g.drawFastVLine(x + 9, y + 2, 6, col);
      break;
    case 3:
      g.drawCircle(x + 5, y + 5, 4, col);
      g.drawFastHLine(x, y + 5, 11, col);
      g.drawFastVLine(x + 5, y, 11, col);
      break;
    case 4:
      g.fillRoundRect(x + 4, y + 1, 3, 9, 1, COL_SAFE);
      g.fillRoundRect(x + 1, y + 4, 9, 3, 1, COL_SAFE);
      break;
    case 5:
      g.drawTriangle(x + 5, y + 1, x, y + 10, x + 10, y + 10, COL_WARN);
      g.drawFastVLine(x + 5, y + 4, 3, COL_WARN);
      g.drawPixel(x + 5, y + 8, COL_WARN);
      break;
    case 6:
      g.drawFastHLine(x + 1, y + 3, 7, COL_CYAN);
      g.fillTriangle(x + 7, y + 1, x + 10, y + 3, x + 7, y + 5, COL_CYAN);
      g.drawFastHLine(x + 3, y + 7, 7, COL_CYAN);
      g.fillTriangle(x + 3, y + 5, x, y + 7, x + 3, y + 9, COL_CYAN);
      break;
    case 7:
      g.fillCircle(x + 4, y + 6, 3, col);
      g.fillCircle(x + 7, y + 5, 3, col);
      g.fillRoundRect(x + 1, y + 5, 9, 4, 2, col);
      break;
    case 8:
      g.drawRect(x + 2, y + 2, 7, 7, col);
      g.fillRect(x + 4, y + 4, 3, 3, col);
      g.drawPixel(x + 1, y + 3, col); g.drawPixel(x + 1, y + 7, col);
      g.drawPixel(x + 9, y + 3, col); g.drawPixel(x + 9, y + 7, col);
      break;
    default:
      g.drawCircle(x + 5, y + 5, 5, col);
      g.drawPixel(x + 5, y + 3, col);
      g.drawFastVLine(x + 5, y + 5, 3, col);
      break;
  }
}

static void drawHudCorners(BandCanvas &g, int16_t m, int16_t len, uint16_t col) {
  if (g.inBand(m, len)) {
    g.drawFastHLine(m, m, len, col);
    g.drawFastVLine(m, m, len, col);
    g.drawFastHLine(240 - m - len, m, len, col);
    g.drawFastVLine(239 - m, m, len, col);
  }
  if (g.inBand(240 - m - len, len)) {
    g.drawFastHLine(m, 239 - m, len, col);
    g.drawFastVLine(m, 240 - m - len, len, col);
    g.drawFastHLine(240 - m - len, 239 - m, len, col);
    g.drawFastVLine(239 - m, 240 - m - len, len, col);
  }
}

static void drawStatusPill(Adafruit_GFX &g, int16_t x, int16_t y, const char* lbl, uint16_t bgCol) {
  g.fillRoundRect(x, y, 15, 16, 4, bgCol);
  g.setTextSize(1);
  g.setTextColor(COL_BG);
  g.setCursor(x + 5, y + 4);
  g.print(lbl);
}

static const char* cloudHealthLabel(const SystemPacket &pkt, const StatusPacket &cam, uint16_t &outCol) {
  if (!pkt.cam_online) { outCol = COL_MUTED; return "--"; }
  if (!cam.wifiConnected) { outCol = COL_WARN; return "NO WIFI"; }
  if (cam.cloudOnline && cam.cloudAlertOnline) { outCol = COL_SAFE; return "ONLINE"; }
  if (!cam.cloudOnline && cam.cloudAlertOnline) { outCol = COL_WARN; return "TEL ERR"; }
  if (cam.cloudOnline && !cam.cloudAlertOnline) { outCol = COL_WARN; return "ALRT ERR"; }
  outCol = COL_DANG;
  return "OFFLINE";
}

static void drawHeaderBar(BandCanvas &g, const char* title, const SystemPacket &pkt,
                          const StatusPacket &cam, const UiSyncState &sync, bool showAuto,
                          float autoProgressFrac, unsigned long now) {
  if (!g.inBand(0, 30)) return;

  g.fillRect(0, 0, 240, 29, COL_CARD_TOP);
  g.drawFastHLine(0, 29, 240, COL_BORDER);

  float breath = 0.5f + 0.5f * sinf((float)now * 0.0045f);
  uint16_t hbCol = pkt.systemFault ? COL_DANG : (pkt.systemDegraded ? COL_WARN : COL_SAFE);
  fillAADisc(g, 9.0f, 14.0f, 4.5f + breath * 1.5f, hbCol, (uint8_t)(40 + breath * 60));
  fillAADisc(g, 9.0f, 14.0f, 2.5f + breath * 0.8f, blend565(COL_MUTED, hbCol, (uint8_t)(120 + breath * 135)), 255);

  drawFontLeftTop(g, &FreeSansBold9pt7b, 19, 8, title, COL_TEXT);

  uint16_t cN = pkt.nano_online ? COL_SAFE : COL_DANG;
  uint16_t cZ = pkt.ze07_online ? COL_SAFE : COL_DANG;
  uint16_t cW = pkt.cam_online ? (cam.wifiConnected ? COL_SAFE : COL_WARN) : COL_MUTED;
  uint16_t cS = pkt.cam_online ? ((cam.sdMounted && cam.sdLogHealthy && cam.sdEventHealthy && cam.camFlashHealthy) ? COL_SAFE : COL_DANG) : COL_MUTED;
  uint16_t cC = COL_MUTED;
  if (pkt.cam_online) {
    if (!cam.wifiConnected) cC = COL_WARN;
    else if (cam.cloudOnline && cam.cloudAlertOnline) cC = COL_SAFE;
    else if (cam.cloudOnline || cam.cloudAlertOnline) cC = COL_WARN;
    else cC = COL_DANG;
  }

  drawStatusPill(g, 150, 6, "N", cN);
  drawStatusPill(g, 167, 6, "Z", cZ);
  drawStatusPill(g, 184, 6, "W", cW);
  drawStatusPill(g, 201, 6, "S", cS);
  drawStatusPill(g, 218, 6, "C", cC);

  if (sync.overrideActive) {
    uint8_t pulseA = (uint8_t)(180 + 75 * (0.5f + 0.5f * sinf((float)now * 0.008f)));
    g.fillRoundRect(112, 6, 34, 16, 4, blend565(COL_WARN, COL_YELLOW, pulseA));
    g.setTextSize(1); g.setTextColor(COL_BG);
    g.setCursor(117, 10); g.print("MUTE");
  } else if (showAuto) {
    g.fillRoundRect(118, 6, 28, 16, 4, COL_BLUE);
    g.setTextSize(1); g.setTextColor(COL_TEXT);
    g.setCursor(123, 10); g.print("AUT");
    if (autoProgressFrac >= 0.0f) {
      int16_t pw = constrain((int)(clamp01(autoProgressFrac) * 240.0f), 0, 240);
      if (pw > 0) g.fillRect(0, 27, pw, 2, COL_CYAN);
    }
  }
}

static bool isToastActiveNow(unsigned long now) {
  if (!toastActive) return false;
  if (now - toastStartMs >= toastDurMs) {
    toastActive = false;
    return false;
  }
  return (toastMsg[0] != '\0');
}

static void drawDynamicToastOverlay(BandCanvas &g, unsigned long now) {
  if (!isToastActiveNow(now)) return;
  unsigned long el = now - toastStartMs;
  unsigned long rem = toastDurMs - el;
  float yOffset = 0.0f;
  if (el < 190UL) {
    yOffset = (1.0f - easeOutBack((float)el / 190.0f)) * 32.0f;
  } else if (rem < 170UL) {
    yOffset = (1.0f - easeOutCubic((float)rem / 170.0f)) * 32.0f;
  }
  int16_t ty = 212 + (int16_t)roundf(yOffset);
  if (!g.inBand(ty - 1, 26)) return;

  g.fillRoundRect(16, ty, 208, 24, 12, COL_CARD_TOP);
  g.drawRoundRect(16, ty, 208, 24, 12, toastCol);
  fillAADisc(g, 30.0f, (float)(ty + 12), 3.5f, toastCol, 255);
  g.setTextSize(1); g.setTextColor(COL_TEXT);
  int16_t tw = (int16_t)strlen(toastMsg) * 6;
  int16_t tx = max((int16_t)40, (int16_t)(124 - tw / 2));
  g.setCursor(tx, ty + 8); g.print(toastMsg);
}

static void drawFooterBar(BandCanvas &g, const char* leftTxt, const char* rightTxt) {
  if (!g.inBand(219, 21)) return;
  g.fillRect(0, 220, 240, 20, COL_CARD);
  g.drawFastHLine(0, 219, 240, COL_BORDER);
  g.setTextSize(1); g.setTextColor(COL_MUTED);
  g.setCursor(8, 226); g.print(leftTxt);
  if (rightTxt[0] != '\0') {
    int16_t rx = 232 - (int16_t)strlen(rightTxt) * 6;
    g.setCursor(max((int16_t)8, rx), 226);
    g.print(rightTxt);
  }
}

static void drawFooterWithDots(BandCanvas &g, int count, float animIdx, const char* hint) {
  if (!g.inBand(219, 21)) return;
  g.fillRect(0, 220, 240, 20, COL_CARD);
  g.drawFastHLine(0, 219, 240, COL_BORDER);
  g.setTextSize(1); g.setTextColor(COL_MUTED);
  g.setCursor(8, 226); g.print(hint);

  int dots = min(count, 10);
  if (dots > 1) {
    float clampedIdx = constrain(animIdx, 0.0f, (float)(dots - 1));
    int16_t startX = 230 - ((dots - 1) * 9 + 10);
    int16_t curX = startX;
    for (int i = 0; i < dots; i++) {
      float dist = fabsf((float)i - clampedIdx);
      float wWeight = clamp01(1.0f - dist);
      int16_t pillW = 4 + (int16_t)roundf(wWeight * 8.0f);
      uint16_t col = blend565(COL_BORDER, COL_CYAN, (uint8_t)(wWeight * 255.0f));
      g.fillRoundRect(curX, 228, pillW, 4, 2, col);
      curX += pillW + 4;
    }
  }
}

static void drawGasCard(BandCanvas &g, int16_t x, int16_t y, const char* name, float val,
                        bool valid, bool dangerLatched, uint8_t state, uint8_t trend,
                        float warnThresh, float dangThresh, float maxScale,
                        uint16_t accentCol, unsigned long now) {
  if (!g.inBand(y, 85)) return;
  bool hazard = isGasHazard(valid, state) || dangerLatched;
  uint16_t sc = dangerLatched ? COL_DANG : (valid ? stateColor(state) : COL_MUTED);
  uint16_t hdrStripCol = dangerLatched ? COL_DANG_BG : ((valid && state == WARNING) ? COL_WARN_BG : COL_CARD_TOP);
  const char* pillTxt = (dangerLatched && !valid) ? "LATCH" : (valid ? stateShort(state) : "ERR");

  uint16_t borderCol = COL_BORDER;
  if (hazard) {
    float p = 0.5f + 0.5f * sinf((float)now * 0.008f);
    borderCol = blend565(COL_BORDER, sc, (uint8_t)(160 + p * 95));
  }

  g.fillRoundRect(x, y, 111, 85, 7, COL_CARD);
  g.fillRoundRect(x + 1, y + 1, 109, 22, 6, hdrStripCol);
  g.drawRoundRect(x, y, 111, 85, 7, borderCol);
  g.drawFastHLine(x + 6, y + 1, 99, hazard ? borderCol : COL_BEVEL);
  g.fillRect(x + 1, y + 23, 3, 52, hazard ? sc : (valid ? accentCol : COL_DANG));

  drawFontLeftTop(g, &FreeSansBold9pt7b, x + 8, y + 6, name, COL_TEXT);

  g.fillRoundRect(x + 61, y + 4, 44, 15, 4, sc);
  g.setTextSize(1); g.setTextColor(COL_BG);
  int16_t pillW = (int16_t)strlen(pillTxt) * 6;
  g.setCursor(x + 83 - pillW / 2, y + 8);
  g.print(pillTxt);

  if (valid && isfinite(val)) {
    char vBuf[16];
    if (val >= 10000.0f) snprintf(vBuf, sizeof(vBuf), ">9999");
    else if (val >= 100.0f) snprintf(vBuf, sizeof(vBuf), "%.0f", val);
    else snprintf(vBuf, sizeof(vBuf), "%.1f", val);
    drawFontLeftTop(g, &FreeSansBold12pt7b, x + 9, y + 29, vBuf, COL_TEXT);
  } else {
    drawFontLeftTop(g, &FreeSansBold9pt7b, x + 9, y + 32, dangerLatched ? "LATCH!" : "FAULT", COL_DANG);
  }

  g.setTextSize(1); g.setTextColor(COL_MUTED);
  g.setCursor(x + 9, y + 54); g.print(valid ? "ppm" : "sensor err");

  if (valid) {
    uint16_t trCol = (trend == TREND_RISING)  ? COL_WARN :
                     (trend == TREND_FALLING) ? COL_CYAN :
                     (trend == TREND_STABLE)  ? COL_SAFE : COL_MUTED;
    drawTrendIcon(g, x + 64, y + 54, trend, trCol);
    g.setTextColor(trCol);
    g.setCursor(x + 76, y + 54);
    g.print(trend == TREND_RISING ? "UP" :
            (trend == TREND_FALLING ? "DN" :
             (trend == TREND_STABLE ? "OK" : "--")));
  }

  g.fillRoundRect(x + 9, y + 71, 93, 6, 3, COL_BG);
  if (valid) {
    int16_t mw = (int16_t)safeScaledPx(val, maxScale, 3, 93);
    g.fillRoundRect(x + 9, y + 71, mw, 6, 3, sc);
  } else if (dangerLatched) {
    g.fillRoundRect(x + 9, y + 71, 93, 6, 3, COL_DANG);
  }
  int16_t wTick = x + 9 + (int16_t)safeScaledPx(warnThresh, maxScale, 2, 91);
  int16_t dTick = x + 9 + (int16_t)safeScaledPx(dangThresh, maxScale, 2, 91);
  g.drawFastVLine(wTick, y + 70, 8, COL_WARN);
  g.drawFastVLine(dTick, y + 70, 8, COL_DANG);
}

struct GraphBounds {
  float minV, maxV, rawMin, rawMax;
  bool hasValid;
};

static GraphBounds computeGraphBounds(float* data, int count, int head, float defaultSpan) {
  GraphBounds b = {0.0f, defaultSpan, 0.0f, 0.0f, false};
  int pts = min(count, HIST_LEN);
  float maxVal = -999999.0f, minVal = 999999.0f;
  for (int i = 0; i < pts; i++) {
    int idx = (head - pts + i + HIST_LEN) % HIST_LEN;
    if (isfinite(data[idx]) && data[idx] >= 0.0f) {
      if (data[idx] > maxVal) maxVal = data[idx];
      if (data[idx] < minVal) minVal = data[idx];
    }
  }
  if (minVal > maxVal) return b;

  b.hasValid = true;
  b.rawMin = minVal;
  b.rawMax = maxVal;
  float range = maxVal - minVal;
  float minSpan = defaultSpan * 0.1f;
  if (range < minSpan) {
    float mid = (maxVal + minVal) * 0.5f;
    maxVal = mid + minSpan * 0.5f;
    minVal = max(0.0f, mid - minSpan * 0.5f);
    if (maxVal <= minVal) maxVal = minVal + minSpan;
  } else {
    float pad = range * 0.1f;
    maxVal += pad;
    minVal = max(0.0f, minVal - pad);
  }
  b.minV = minVal;
  b.maxV = maxVal;
  return b;
}

static void drawShadedGraph(BandCanvas &g, int16_t px0, int16_t py0, int16_t pw, int16_t ph,
                            float* data, int count, int head, float minVal, float range,
                            uint16_t lineCol, unsigned long now) {
  if (!g.inBand(py0 - 5, ph + 10) || range <= 0.0f) return;
  int pts = min(count, HIST_LEN);
  if (pts < 2) return;

  int lastX = -1, lastY = -1;
  int16_t bottomY = py0 + ph;

  for (int i = 0; i < pts; i++) {
    int idx = (head - pts + i + HIST_LEN) % HIST_LEN;
    if (!isfinite(data[idx]) || data[idx] < 0.0f) { lastX = -1; lastY = -1; continue; }
    int gx = px0 + (i * pw / (pts - 1));
    int gy = bottomY - safeScaledPx(data[idx] - minVal, range, 0, ph);

    if (lastX != -1) {
      int dx = gx - lastX;
      if (dx > 0) {
        bool drawEndCol = (i == pts - 1);
        if (!drawEndCol) {
          int nextIdx = (head - pts + (i + 1) + HIST_LEN) % HIST_LEN;
          drawEndCol = (!isfinite(data[nextIdx]) || data[nextIdx] < 0.0f);
        }
        int endX = drawEndCol ? gx : (gx - 1);
        for (int sx = lastX; sx <= endX; sx++) {
          int sy = lastY + (gy - lastY) * (sx - lastX) / dx;
          int span = bottomY - sy;
          if (span > 1) {
            for (int yy = sy + 1; yy < bottomY; yy++) {
              uint8_t gradA = (uint8_t)(105L * (bottomY - yy) / span);
              g.blendPixel(sx, yy, lineCol, gradA);
            }
          }
        }
      }
      g.drawLine(lastX, lastY, gx, gy, lineCol);
      g.drawLine(lastX, max((int)py0, lastY - 1), gx, max((int)py0, gy - 1), lineCol);
    }
    lastX = gx; lastY = gy;
  }

  if (lastX != -1) {
    float p = 0.5f + 0.5f * sinf((float)now * 0.007f);
    fillAADisc(g, (float)lastX, (float)lastY, 5.5f + p * 2.0f, lineCol, (uint8_t)(55 + p * 60));
    fillAADisc(g, (float)lastX, (float)lastY, 3.0f, lineCol, 255);
    fillAADisc(g, (float)lastX, (float)lastY, 1.5f, COL_TEXT, 255);
  }
}

static void drawFullGraph(BandCanvas &g, float* data, int count, int head,
                          float warnThresh, float dangThresh, float currentVal, bool valid,
                          uint16_t accentCol, const GraphBounds &gb, unsigned long now) {
  const int16_t gx = 48, gy = 36, gw = 184, gh = 142;
  int pts = min(count, HIST_LEN);

  if (g.inBand(gy, gh + 14)) {
    g.fillRoundRect(gx, gy, gw, gh, 5, COL_CARD);
    g.drawRoundRect(gx, gy, gw, gh, 5, COL_BORDER);
    g.drawFastHLine(gx + 1, gy + gh / 4, gw - 2, COL_GRID);
    g.drawFastHLine(gx + 1, gy + gh / 2, gw - 2, COL_GRID);
    g.drawFastHLine(gx + 1, gy + (gh * 3) / 4, gw - 2, COL_GRID);

    if (pts < 2) {
      g.setTextSize(1); g.setTextColor(COL_MUTED);
      g.setCursor(gx + 46, gy + 66); g.print("GATHERING DATA...");
    } else if (!gb.hasValid) {
      g.setTextSize(1); g.setTextColor(COL_DANG);
      g.setCursor(gx + 52, gy + 66); g.print("NO VALID DATA");
    } else {
      float range = gb.maxV - gb.minV;
      if (warnThresh > gb.minV && warnThresh < gb.maxV) {
        int16_t wy = (gy + gh - 4) - safeScaledPx(warnThresh - gb.minV, range, 0, gh - 8);
        for (int16_t dx = gx + 3; dx < gx + gw - 3; dx += 6) g.drawFastHLine(dx, wy, 3, COL_WARN_DIM);
        g.setTextSize(1); g.setTextColor(COL_WARN); g.setCursor(gx + 4, wy - 7); g.print("W");
      }
      if (dangThresh > gb.minV && dangThresh < gb.maxV) {
        int16_t dy = (gy + gh - 4) - safeScaledPx(dangThresh - gb.minV, range, 0, gh - 8);
        for (int16_t dx = gx + 3; dx < gx + gw - 3; dx += 6) g.drawFastHLine(dx, dy, 3, COL_DANG_BG);
        g.setTextSize(1); g.setTextColor(COL_DANG); g.setCursor(gx + 4, dy - 7); g.print("D");
      }

      auto printAxisVal = [&](int16_t yy, float v) {
        char aBuf[10];
        if (v >= 10000.0f) snprintf(aBuf, sizeof(aBuf), "%.0fk", v / 1000.0f);
        else if (v >= 100.0f) snprintf(aBuf, sizeof(aBuf), "%.0f", v);
        else if (v >= 10.0f) snprintf(aBuf, sizeof(aBuf), "%.1f", v);
        else snprintf(aBuf, sizeof(aBuf), "%.2f", v);
        int16_t wPx = (int16_t)strlen(aBuf) * 6;
        g.setTextSize(1); g.setTextColor(COL_MUTED);
        g.setCursor(max((int16_t)2, (int16_t)(gx - 4 - wPx)), yy);
        g.print(aBuf);
      };
      printAxisVal(gy, gb.maxV);
      printAxisVal(gy + gh / 2 - 4, (gb.maxV + gb.minV) * 0.5f);
      printAxisVal(gy + gh - 8, gb.minV);

      drawShadedGraph(g, gx + 4, gy + 4, gw - 8, gh - 8, data, count, head, gb.minV, range, accentCol, now);
    }

    g.setTextSize(1); g.setTextColor(COL_MUTED);
    g.setCursor(gx, gy + gh + 3); g.print("-5m");
    g.setCursor(gx + gw / 2 - 12, gy + gh + 3); g.print("-2.5m");
    g.setCursor(gx + gw - 18, gy + gh + 3); g.print("NOW");
  }

  if (pts >= 2 && g.inBand(193, 21)) {
    auto statPill = [&](int16_t x, const char* lbl, float v, bool ok, uint16_t col) {
      g.fillRoundRect(x, 193, 72, 21, 5, COL_CARD);
      g.drawRoundRect(x, 193, 72, 21, 5, COL_BORDER);
      g.setTextSize(1); g.setTextColor(COL_MUTED); g.setCursor(x + 5, 200); g.print(lbl);
      g.setTextColor(ok ? col : COL_DANG); g.setCursor(x + 31, 200);
      if (!ok || !isfinite(v)) g.print("--");
      else if (v >= 10000.0f) g.print(">9999");
      else if (v >= 100.0f) g.printf("%.0f", v);
      else g.printf("%.1f", v);
    };
    statPill(6,   "MIN", gb.rawMin, gb.hasValid, COL_CYAN);
    statPill(84,  "MAX", gb.rawMax, gb.hasValid, COL_WARN);
    statPill(162, "NOW", currentVal, valid,      accentCol);
  }
}

static void drawGasDetail(BandCanvas &g, const char* fullName,
                          float val, bool valid, bool dangerLatched, uint8_t state, uint8_t trend,
                          float warnThresh, float dangThresh, float maxScale,
                          float* hist, int hCount, int hHead, const GraphBounds &gb,
                          uint16_t accentCol, unsigned long now) {
  uint16_t sc = dangerLatched ? COL_DANG : (valid ? stateColor(state) : COL_DANG);
  if (g.inBand(34, 84)) {
    g.fillRoundRect(6, 34, 228, 84, 7, COL_CARD);
    g.drawRoundRect(6, 34, 228, 84, 7, dangerLatched ? COL_DANG : COL_BORDER);
    g.drawFastHLine(14, 35, 212, COL_BEVEL);
    g.fillRect(7, 42, 3, 68, sc);

    g.setTextSize(1); g.setTextColor(COL_MUTED);
    g.setCursor(16, 41); g.print(fullName);

    const char* badgeStr = (dangerLatched && !valid) ? "LATCH" :
                           (valid ? (state == SAFE ? "SAFE" : (state == WARNING ? "WARNING" : "DANGER")) : "INVALID");
    g.fillRoundRect(164, 39, 62, 16, 4, sc);
    g.setTextColor(COL_BG);
    g.setCursor(195 - (int16_t)strlen(badgeStr) * 3, 43);
    g.print(badgeStr);

    if (valid && isfinite(val)) {
      char vBuf[16];
      if (val >= 10000.0f) snprintf(vBuf, sizeof(vBuf), ">9999");
      else if (val >= 1000.0f) snprintf(vBuf, sizeof(vBuf), "%.0f", val);
      else snprintf(vBuf, sizeof(vBuf), "%.1f", val);
      int16_t endX = drawFontLeftTop(g, &FreeSansBold18pt7b, 16, 59, vBuf, COL_TEXT);
      drawFontLeftTop(g, &FreeSansBold9pt7b, min((int16_t)186, (int16_t)(endX + 8)), 71, "ppm", COL_MUTED);
    } else {
      drawFontLeftTop(g, &FreeSansBold12pt7b, 16, 64,
                      dangerLatched ? "DANGER LATCH" : "SENSOR FAULT", COL_DANG);
    }

    uint16_t trCol = (trend == TREND_RISING) ? COL_WARN : ((trend == TREND_FALLING) ? COL_CYAN : (trend == TREND_STABLE ? COL_SAFE : COL_MUTED));
    drawTrendIcon(g, 16, 98, valid ? trend : TREND_INVALID, trCol);
    g.setTextSize(1); g.setTextColor(valid ? trCol : COL_MUTED);
    g.setCursor(28, 98); g.printf("TREND: %s", valid ? trendWord(trend) : "N/A");

    g.setTextColor(COL_MUTED);
    g.setCursor(138, 98);
    g.printf("W:%.0f D:%.0f", warnThresh, dangThresh);
  }

  if (g.inBand(123, 26)) {
    g.fillRoundRect(6, 123, 228, 26, 5, COL_CARD);
    g.drawRoundRect(6, 123, 228, 26, 5, COL_BORDER);
    int16_t bx = 12, by = 132, bw = 216, bh = 10;
    int16_t wx = (int16_t)safeScaledPx(warnThresh, maxScale, 0, bw);
    int16_t dx = (int16_t)safeScaledPx(dangThresh, maxScale, 0, bw);
    g.fillRect(bx, by, wx, bh, COL_SAFE_DIM);
    g.fillRect(bx + wx, by, dx - wx, bh, COL_WARN_DIM);
    g.fillRect(bx + dx, by, bw - dx, bh, COL_DANG_BG);
    if (valid) {
      int fillW = safeScaledPx(val, maxScale, 0, bw);
      g.fillRect(bx, by, fillW, bh, sc);
      int16_t ptrX = bx + fillW;
      g.fillTriangle(ptrX - 3, by - 5, ptrX + 3, by - 5, ptrX, by - 1, COL_TEXT);
    }
    g.drawFastVLine(bx + wx, by - 2, bh + 4, COL_WARN);
    g.drawFastVLine(bx + dx, by - 2, bh + 4, COL_DANG);
  }

  if (g.inBand(154, 59)) {
    g.fillRoundRect(6, 154, 228, 59, 6, COL_CARD);
    g.drawRoundRect(6, 154, 228, 59, 6, COL_BORDER);
    if (min(hCount, HIST_LEN) < 2) {
      g.setTextSize(1); g.setTextColor(COL_MUTED);
      g.setCursor(78, 179); g.print("GATHERING...");
    } else if (!gb.hasValid) {
      g.setTextSize(1); g.setTextColor(COL_DANG);
      g.setCursor(74, 179); g.print("NO VALID DATA");
    } else {
      float range = gb.maxV - gb.minV;
      if (warnThresh > gb.minV && warnThresh < gb.maxV) {
        int16_t wy = 207 - safeScaledPx(warnThresh - gb.minV, range, 0, 47);
        for (int16_t dx = 12; dx < 226; dx += 6) g.drawFastHLine(dx, wy, 3, COL_WARN_DIM);
      }
      bool alertCol = isGasHazard(valid, state) || dangerLatched;
      drawShadedGraph(g, 12, 160, 216, 47, hist, hCount, hHead, gb.minV, range,
                      alertCol ? sc : accentCol, now);
      g.setTextSize(1); g.setTextColor(COL_SUBTEXT);
      g.setCursor(14, 157);
      if (gb.rawMax >= 10000.0f) g.print("PK >9999");
      else if (gb.rawMax >= 100.0f) g.printf("PK %.0f", gb.rawMax);
      else g.printf("PK %.1f", gb.rawMax);
    }
  }
}

static void drawCenteredText(Adafruit_GFX &g, int16_t cy, const char* txt, uint16_t col, uint8_t preferredSize) {
  size_t len = strlen(txt);
  if (preferredSize == 2 && len <= 15) {
    drawFontCentered(g, &FreeSansBold9pt7b, 120, cy + 6, txt, col);
  } else {
    int16_t w = (int16_t)(len * 6);
    g.setTextSize(1); g.setTextColor(col);
    g.setCursor(max((int16_t)20, (int16_t)(120 - w / 2)), cy + 4);
    g.print(txt);
  }
}

static void renderDashContent(BandCanvas &g, DashPage dashPage, const SystemPacket &pkt,
                              const StatusPacket &cam, const UiSyncState &sync,
                              const GraphBounds &gbCO, const GraphBounds &gbVOC, const GraphBounds &gbLPG,
                              unsigned long now) {
  switch (dashPage) {
    case DP_OVERVIEW: {
      drawGasCard(g, 6,   34, "CO",  dispInitCO  ? dispCO  : pkt.co,  pkt.co_valid,  sync.coDangerLatched,  pkt.stateCO,  pkt.trendCO,  35.0f,  70.0f,  100.0f,  COL_CYAN, now);
      drawGasCard(g, 123, 34, "VOC", dispInitVOC ? dispVOC : pkt.voc, pkt.voc_valid, sync.vocDangerLatched, pkt.stateVOC, pkt.trendVOC, 200.0f, 400.0f, 500.0f,  COL_SAFE, now);
      drawGasCard(g, 6,  124, "LPG", dispInitLPG ? dispLPG : pkt.lpg, pkt.lpg_valid, sync.lpgDangerLatched, pkt.stateLPG, pkt.trendLPG, 500.0f, 1500.0f, 2000.0f, COL_WARN, now);

      if (g.inBand(124, 85)) {
        bool thOk = pkt.temp_valid && pkt.hum_valid && isfinite(pkt.temp) && isfinite(pkt.hum);
        float showT = dispInitTH ? dispTemp : pkt.temp;
        float showH = dispInitTH ? dispHum  : pkt.hum;
        uint16_t envBorder = pkt.highTempLatched ? COL_DANG : COL_BORDER;
        g.fillRoundRect(123, 124, 111, 85, 7, COL_CARD);
        g.fillRoundRect(124, 125, 109, 22, 6, pkt.highTempLatched ? COL_DANG_BG : COL_CARD_TOP);
        g.drawRoundRect(123, 124, 111, 85, 7, envBorder);
        g.drawFastHLine(129, 125, 99, pkt.highTempLatched ? COL_DANG : COL_BEVEL);
        g.fillRect(124, 147, 3, 52, pkt.highTempLatched ? COL_DANG : COL_BLUE);
        drawFontLeftTop(g, &FreeSansBold9pt7b, 131, 130, "ENV", COL_TEXT);
        g.fillRoundRect(195, 128, 33, 15, 4, thOk ? (pkt.highTempLatched ? COL_DANG : COL_SAFE) : COL_MUTED);
        g.setTextSize(1); g.setTextColor(COL_BG); g.setCursor(203, 132); g.print(thOk ? (pkt.highTempLatched ? "HOT" : "OK") : "ER");

        if (thOk) {
          char tBuf[12], hBuf[12];
          snprintf(tBuf, sizeof(tBuf), "%.1f", showT);
          int16_t endX = drawFontLeftTop(g, &FreeSansBold12pt7b, 132, 153, tBuf, COL_TEXT);
          g.drawCircle(endX + 4, 156, 2, COL_TEXT);
          drawFontLeftTop(g, &FreeSansBold9pt7b, endX + 9, 157, "C", COL_MUTED);

          snprintf(hBuf, sizeof(hBuf), "%.0f%% RH", showH);
          g.setTextSize(1); g.setTextColor(COL_CYAN);
          g.setCursor(132, 178); g.print(hBuf);
        } else {
          drawFontLeftTop(g, &FreeSansBold9pt7b, 132, 156, "FAULT", COL_DANG);
          g.setTextSize(1); g.setTextColor(COL_MUTED);
          g.setCursor(132, 178); g.print("DHT22 err");
        }

        g.fillRoundRect(132, 195, 93, 6, 3, COL_BG);
        if (thOk) {
          int16_t tw = (int16_t)safeScaledPx(showT, 60.0f, 3, 93);
          g.fillRoundRect(132, 195, tw, 6, 3, pkt.highTempLatched ? COL_DANG : COL_BLUE);
        }
        int16_t tTick = 132 + (int16_t)safeScaledPx(45.0f, 60.0f, 2, 91);
        g.drawFastVLine(tTick, 194, 8, COL_DANG);
      }
      break;
    }

    case DP_CO:
      drawGasDetail(g, "CARBON MONOXIDE", dispInitCO ? dispCO : pkt.co, pkt.co_valid, sync.coDangerLatched, pkt.stateCO, pkt.trendCO,
                    35.0f, 70.0f, 100.0f, histCO, histCount, histHead, gbCO, COL_CYAN, now);
      break;

    case DP_VOC:
      drawGasDetail(g, "VOLATILE ORGANICS", dispInitVOC ? dispVOC : pkt.voc, pkt.voc_valid, sync.vocDangerLatched, pkt.stateVOC, pkt.trendVOC,
                    200.0f, 400.0f, 500.0f, histVOC, histCount, histHead, gbVOC, COL_SAFE, now);
      break;

    case DP_LPG:
      drawGasDetail(g, "LIQUID PETROLEUM", dispInitLPG ? dispLPG : pkt.lpg, pkt.lpg_valid, sync.lpgDangerLatched, pkt.stateLPG, pkt.trendLPG,
                    500.0f, 1500.0f, 2000.0f, histLPG, histCount, histHead, gbLPG, COL_WARN, now);
      break;

    case DP_TH: {
      bool thOk = pkt.temp_valid && pkt.hum_valid && isfinite(pkt.temp) && isfinite(pkt.hum);
      float showT = dispInitTH ? dispTemp : pkt.temp;
      float showH = dispInitTH ? dispHum  : pkt.hum;

      if (g.inBand(36, 70)) {
        g.fillRoundRect(8, 36, 224, 70, 7, COL_CARD);
        g.drawRoundRect(8, 36, 224, 70, 7, pkt.highTempLatched ? COL_DANG : COL_BORDER);
        g.fillRect(9, 44, 3, 54, pkt.highTempLatched ? COL_DANG : COL_WARN);
        g.setTextSize(1); g.setTextColor(COL_MUTED); g.setCursor(18, 43); g.print("TEMPERATURE (DHT22)");
        if (thOk) {
          char tBuf[12];
          snprintf(tBuf, sizeof(tBuf), "%.1f", showT);
          int16_t endX = drawFontLeftTop(g, &FreeSansBold18pt7b, 18, 62, tBuf, COL_TEXT);
          g.drawCircle(endX + 6, 67, 3, COL_TEXT);
          drawFontLeftTop(g, &FreeSansBold12pt7b, endX + 13, 66, "C", COL_MUTED);
          g.setTextSize(1); g.setTextColor(pkt.highTempLatched ? COL_DANG : COL_SAFE);
          g.setCursor(152, 86);
          if (pkt.highTempLatched) g.print("LATCH >=45C");
          else g.printf("+%.1fC left", max(0.0f, 45.0f - showT));
        } else {
          drawFontLeftTop(g, &FreeSansBold12pt7b, 18, 66, "DHT22 FAULT", COL_DANG);
        }
      }

      if (g.inBand(112, 62)) {
        g.fillRoundRect(8, 112, 224, 62, 7, COL_CARD);
        g.drawRoundRect(8, 112, 224, 62, 7, COL_BORDER);
        g.fillRect(9, 120, 3, 46, COL_CYAN);
        g.setTextSize(1); g.setTextColor(COL_MUTED); g.setCursor(18, 119); g.print("RELATIVE HUMIDITY");
        if (thOk) {
          char hBuf[14];
          snprintf(hBuf, sizeof(hBuf), "%.1f %%", showH);
          drawFontLeftTop(g, &FreeSansBold18pt7b, 18, 136, hBuf, COL_CYAN);
          const char* comfort = (showH < 30.0f) ? "DRY" : ((showH <= 65.0f) ? "COMFORT" : "HUMID");
          uint16_t cCol = (showH < 30.0f) ? COL_WARN : ((showH <= 65.0f) ? COL_SAFE : COL_BLUE);
          g.fillRoundRect(166, 138, 56, 18, 4, cCol);
          g.setTextSize(1); g.setTextColor(COL_BG);
          g.setCursor(194 - (int16_t)strlen(comfort) * 3, 143); g.print(comfort);
        } else {
          drawFontLeftTop(g, &FreeSansBold12pt7b, 18, 139, "---", COL_DANG);
        }
      }

      if (g.inBand(180, 32)) {
        g.fillRoundRect(8, 180, 224, 32, 5, pkt.highTempLatched ? COL_DANG_BG : COL_CARD);
        g.drawRoundRect(8, 180, 224, 32, 5, pkt.highTempLatched ? COL_DANG : COL_BORDER);
        if (thOk) {
          int16_t tw = (int16_t)safeScaledPx(showT, 60.0f, 0, 208);
          int16_t limX = 16 + (int)(45.0f * 208.0f / 60.0f);
          g.fillRect(16, 187, 208, 6, COL_BG);
          g.fillRect(16, 187, tw, 6, pkt.highTempLatched ? COL_DANG : COL_SAFE);
          g.drawFastVLine(limX, 185, 10, COL_DANG);
        }
        g.setTextSize(1); g.setTextColor(pkt.highTempLatched ? COL_DANG : COL_SAFE);
        g.setCursor(16, 198);
        g.print(pkt.highTempLatched ? "THERMAL LATCH ACTIVE (>=45C)" : "THERMAL NORMAL (LATCH AT 45C)");
      }
      break;
    }

    case DP_TREND_CO:
      drawFullGraph(g, histCO, histCount, histHead, 35.0f, 70.0f, pkt.co, pkt.co_valid, COL_CYAN, gbCO, now);
      break;

    case DP_TREND_VOC:
      drawFullGraph(g, histVOC, histCount, histHead, 200.0f, 400.0f, pkt.voc, pkt.voc_valid, COL_SAFE, gbVOC, now);
      break;

    case DP_TREND_LPG:
      drawFullGraph(g, histLPG, histCount, histHead, 500.0f, 1500.0f, pkt.lpg, pkt.lpg_valid, COL_WARN, gbLPG, now);
      break;

    case DP_SYS: {
      auto sysRow = [&](int16_t x, int16_t y, int16_t w, const char* lbl, const char* val, uint16_t c) {
        if (!g.inBand(y, 40)) return;
        g.fillRoundRect(x, y, w, 40, 6, COL_CARD);
        g.drawRoundRect(x, y, w, 40, 6, COL_BORDER);
        g.fillRect(x + 1, y + 6, 3, 28, c);
        g.setTextSize(1); g.setTextColor(COL_MUTED); g.setCursor(x + 9, y + 5); g.print(lbl);
        drawFontLeftTop(g, &FreeSansBold9pt7b, x + 9, y + 18, val, c);
      };
      uint16_t cldCol = COL_MUTED;
      const char* cldTxt = cloudHealthLabel(pkt, cam, cldCol);

      sysRow(6,   34, 111, "MASTER",   pkt.systemFault ? "FAULT" : "OK", pkt.systemFault ? COL_DANG : COL_SAFE);
      sysRow(123, 34, 111, "GATEWAY",  pkt.cam_online ? "ONLINE" : "OFF", pkt.cam_online ? COL_SAFE : COL_DANG);
      sysRow(6,   78, 111, "NANO",     pkt.nano_online ? "ONLINE" : "OFF", pkt.nano_online ? COL_SAFE : COL_DANG);
      sysRow(123, 78, 111, "ZE07 CO",  pkt.ze07_online ? "ONLINE" : "OFF", pkt.ze07_online ? COL_SAFE : COL_DANG);
      sysRow(6,  122, 111, "WIFI",     pkt.cam_online ? (cam.wifiConnected ? "ONLINE" : "OFF") : "--", (pkt.cam_online && cam.wifiConnected) ? COL_SAFE : COL_WARN);
      sysRow(123,122, 111, "SD/FLASH", pkt.cam_online ? ((cam.sdMounted && cam.sdLogHealthy && cam.sdEventHealthy && cam.camFlashHealthy) ? "OK" : "ERR") : "--", (pkt.cam_online && cam.sdLogHealthy && cam.sdEventHealthy && cam.camFlashHealthy) ? COL_SAFE : COL_DANG);

      char evtBuf[16];
      snprintf(evtBuf, sizeof(evtBuf), "%u Q", pkt.queuedEvents);
      sysRow(6,  166, 111, "CLOUD", cldTxt, cldCol);
      sysRow(123,166, 111, pkt.eventLossLatched ? "EVT LOSS" : (!sync.flashHealthy ? "FLSH ERR" : "EVT QUEUE"), evtBuf, (pkt.eventLossLatched || !sync.flashHealthy) ? COL_DANG : COL_CYAN);
      break;
    }

    case DP_FAULT: {
      auto fRow = [&](int16_t y, const char* k, bool isOk, uint16_t badgeCol, const char* badgeTxt) {
        if (!g.inBand(y, 32)) return;
        g.fillRoundRect(8, y, 224, 32, 6, COL_CARD);
        g.drawRoundRect(8, y, 224, 32, 6, isOk ? COL_BORDER : badgeCol);
        drawFontLeftTop(g, &FreeSansBold9pt7b, 16, y + 9, k, COL_TEXT);
        g.fillRoundRect(160, y + 6, 66, 20, 4, badgeCol);
        g.setTextSize(1); g.setTextColor(COL_BG);
        int16_t bx = 193 - (int16_t)strlen(badgeTxt) * 3;
        g.setCursor(bx, y + 12); g.print(badgeTxt);
      };
      bool mqOk     = pkt.nano_online && pkt.voc_valid && pkt.lpg_valid;
      const char* mqBadge = !pkt.nano_online ? "OFFLINE" :
                            (!pkt.voc_valid && !pkt.lpg_valid) ? "MQ ERR" :
                            (!pkt.voc_valid ? "VOC ERR" : (!pkt.lpg_valid ? "LPG ERR" : "OK"));
      bool coOk     = pkt.ze07_online && pkt.co_valid;
      const char* coBadge = !pkt.ze07_online ? "OFFLINE" : (pkt.co_valid ? "OK" : "FAULT");
      bool dhtOk    = pkt.nano_online && pkt.temp_valid && pkt.hum_valid;
      bool camStoOk = pkt.cam_online && cam.sdMounted && cam.sdLogHealthy && cam.sdEventHealthy && cam.camFlashHealthy;
      bool obcOk    = (!pkt.eventLossLatched && sync.flashHealthy);

      fRow(34,  "Nano / MQ", mqOk,     mqOk ? COL_SAFE : COL_DANG,  mqBadge);
      fRow(70,  "ZE07 CO",   coOk,     coOk ? COL_SAFE : COL_DANG,  coBadge);
      fRow(106, "DHT22 T/H", dhtOk,    dhtOk ? COL_SAFE : COL_DANG, dhtOk ? "OK" : "ERROR");
      fRow(142, "CAM Stor",  camStoOk || !pkt.cam_online,
           !pkt.cam_online ? COL_WARN : (camStoOk ? COL_SAFE : COL_DANG),
           !pkt.cam_online ? "CAM OFF" : (camStoOk ? "OK" : (!cam.camFlashHealthy ? "CAM FLSH" : "SD ERR")));
      fRow(178, "OBC Flash", obcOk,    obcOk ? COL_SAFE : COL_DANG, obcOk ? "OK" : (!sync.flashHealthy ? "FLSH ERR" : "DROPPED"));
      break;
    }

    default:
      break;
  }
}

static void renderFrame(BandCanvas &g, UI_Mode mode, DashPage dashPage, DashPage infoPage,
                        const SystemPacket &pkt, const StatusPacket &cam, const UiSyncState &sync,
                        bool autoCycle, float autoProgFrac, bool showTrends, int mIdx, int mScroll,
                        bool warmupPreview, bool isDangerLocked, float muteHoldFrac, float calHoldFrac,
                        int pageCount, int pageIdx, const GraphBounds &gbCO,
                        const GraphBounds &gbVOC, const GraphBounds &gbLPG, unsigned long now) {
  g.resetClip();
  g.setOrigin(0, 0);
  g.fillScreen(COL_BG);

  // 1. Active Danger / Warning Lockout Screen
  if (isDangerLocked) {
    bool isDanger = pkt.systemAlarm;
    float pulse = 0.5f + 0.5f * sinf((float)now * (isDanger ? 0.011f : 0.006f));
    uint8_t pulseA = (uint8_t)(pulse * 255.0f);
    uint16_t hdrBg = isDanger ? blend565(COL_DANG_BG, COL_DANG, pulseA) : blend565(COL_WARN_BG, COL_WARN, pulseA);
    uint16_t hdrFg = isDanger ? COL_TEXT : blend565(COL_TEXT, COL_BG, pulseA);

    if (g.inBand(0, 32)) {
      g.fillRect(0, 0, 240, 32, hdrBg);
      drawFontCentered(g, &FreeSansBold9pt7b, 120, 16,
                       isDanger ? "! DANGER ALARM !" : "! GAS WARNING !", hdrFg);
    }

    int16_t y = 35;
    auto hazardRow = [&](const char* name, const char* valStr, uint16_t col, const char* tag) {
      if (y > 125) return;
      if (g.inBand(y, 27)) {
        g.fillRoundRect(8, y, 224, 27, 5, COL_CARD);
        g.drawRoundRect(8, y, 224, 27, 5, blend565(COL_BORDER, col, (uint8_t)(160 + pulse * 95)));
        g.fillRect(9, y + 4, 3, 19, col);
        drawFontLeftTop(g, &FreeSansBold9pt7b, 16, y + 6, name, col);
        drawFontLeftTop(g, &FreeSansBold9pt7b, 66, y + 6, valStr, COL_TEXT);
        g.fillRoundRect(174, y + 4, 52, 18, 4, col);
        g.setTextSize(1); g.setTextColor(COL_BG);
        g.setCursor(182, y + 9); g.print(tag);
      }
      y += 30;
    };

    char vbuf[20];
    if (sync.coReady && (isGasHazard(pkt.co_valid, pkt.stateCO) || sync.coDangerLatched)) {
      if (pkt.co_valid && isfinite(pkt.co)) snprintf(vbuf, sizeof(vbuf), "%.1f ppm", pkt.co);
      else snprintf(vbuf, sizeof(vbuf), "FAULT");
      hazardRow("CO", vbuf, (sync.coDangerLatched || pkt.stateCO == DANGER) ? COL_DANG : COL_WARN,
                (!pkt.co_valid && sync.coDangerLatched) ? "LATCH" : (pkt.stateCO == DANGER ? "DANGER" : "WARN"));
    }
    if (sync.warmedUp && (isGasHazard(pkt.voc_valid, pkt.stateVOC) || sync.vocDangerLatched)) {
      if (pkt.voc_valid && isfinite(pkt.voc)) snprintf(vbuf, sizeof(vbuf), "%.1f ppm", pkt.voc);
      else snprintf(vbuf, sizeof(vbuf), "FAULT");
      hazardRow("VOC", vbuf, (sync.vocDangerLatched || pkt.stateVOC == DANGER) ? COL_DANG : COL_WARN,
                (!pkt.voc_valid && sync.vocDangerLatched) ? "LATCH" : (pkt.stateVOC == DANGER ? "DANGER" : "WARN"));
    }
    if (sync.warmedUp && (isGasHazard(pkt.lpg_valid, pkt.stateLPG) || sync.lpgDangerLatched)) {
      if (pkt.lpg_valid && isfinite(pkt.lpg)) snprintf(vbuf, sizeof(vbuf), "%.0f ppm", pkt.lpg);
      else snprintf(vbuf, sizeof(vbuf), "FAULT");
      hazardRow("LPG", vbuf, (sync.lpgDangerLatched || pkt.stateLPG == DANGER) ? COL_DANG : COL_WARN,
                (!pkt.lpg_valid && sync.lpgDangerLatched) ? "LATCH" : (pkt.stateLPG == DANGER ? "DANGER" : "WARN"));
    }
    if (pkt.highTempLatched) {
      if (pkt.temp_valid && isfinite(pkt.temp)) snprintf(vbuf, sizeof(vbuf), "%.1f C", pkt.temp);
      else snprintf(vbuf, sizeof(vbuf), "LATCHED");
      hazardRow("TEMP", vbuf, COL_DANG, " >45C ");
    }

    if (g.inBand(158, 56)) {
      g.fillRoundRect(8, 158, 224, 56, 6, sync.overrideActive ? COL_WARN_BG : COL_DANG_BG);
      g.drawRoundRect(8, 158, 224, 56, 6, sync.overrideActive ? COL_YELLOW : COL_DANG);
      g.setTextSize(1);
      g.setTextColor(COL_TEXT);
      g.setCursor(16, 166);
      g.print(isDanger ? "EVACUATE & VENTILATE IMMEDIATELY!" : "VENTILATE AREA & CHECK SOURCE!");

      if (sync.overrideActive) {
        uint32_t s = sync.overrideRemainMs / 1000UL;
        g.setTextColor(COL_YELLOW);
        g.setCursor(16, 181);
        g.printf("BUZZER MUTED (%02lu:%02lu) - CLOUD ON", s / 60, s % 60);
        g.setTextColor(COL_MUTED);
        g.setCursor(16, 196);
        g.print("Hold [SELECT] 2.5s to Unmute");
      } else {
        g.setTextColor(COL_CYAN);
        g.setCursor(16, 181);
        g.print("CLOUD SAFETY ALERTS ACTIVE");
        g.setTextColor(COL_MUTED);
        g.setCursor(16, 196);
        g.print("Hold [SELECT] 2.5s to Mute Buzzer");
      }
    }

    if (muteHoldFrac > 0.01f) {
      if (g.inBand(220, 20)) {
        g.fillRect(0, 220, 240, 20, COL_CARD);
        int w = constrain((int)(muteHoldFrac * 228.0f), 0, 228);
        g.fillRoundRect(6, 223, w, 14, 4, COL_YELLOW);
        g.setTextSize(1); g.setTextColor(COL_BG);
        g.setCursor(52, 226); g.print(sync.overrideActive ? "RELEASING MUTE..." : "MUTING BUZZER...");
      }
    } else {
      drawFooterBar(g, sync.overrideActive ? "Hold [SEL] 2.5s: Unmute" : "Hold [SEL] 2.5s: Mute Buzzer", "");
    }

    if (isDanger) {
      uint16_t edgeCol = blend565(COL_DANG_BG, COL_DANG, pulseA);
      g.drawRect(0, 0, 240, 240, edgeCol);
      g.drawRect(1, 1, 238, 238, edgeCol);
    }
    return;
  }

  // 2. Warmup Screen
  if (!sync.warmedUp) {
    uint32_t warmElapsed = min((uint32_t)WARMUP_DURATION, pkt.uptimeMs);
    if (warmupPreview) {
      drawHeaderBar(g, "PREVIEW", pkt, cam, sync, false, -1.0f, now);
      if (g.inBand(34, 22)) {
        const char* pMsg = "MOX WARMUP - CO/TEMP ALARMS LIVE";
        g.fillRoundRect(6, 34, 228, 22, 5, COL_WARN_BG);
        g.drawRoundRect(6, 34, 228, 22, 5, COL_WARN);
        g.setTextSize(1); g.setTextColor(COL_WARN);
        g.setCursor(120 - (int16_t)strlen(pMsg) * 3, 41); g.print(pMsg);
      }

      auto row = [&](int16_t y, const char* lbl, bool ok, const char* unit, float v) {
        if (!g.inBand(y, 33)) return;
        g.fillRoundRect(6, y, 228, 33, 6, COL_CARD);
        g.drawRoundRect(6, y, 228, 33, 6, ok ? COL_BORDER : COL_DANG);
        drawFontLeftTop(g, &FreeSansBold9pt7b, 14, y + 10, lbl, COL_MUTED);
        if (ok && isfinite(v)) {
          char vStr[24];
          snprintf(vStr, sizeof(vStr), "%.1f %s", v, unit);
          drawFontLeftTop(g, &FreeSansBold9pt7b, 84, y + 10, vStr, COL_TEXT);
        } else {
          drawFontLeftTop(g, &FreeSansBold9pt7b, 84, y + 10, "INVALID", COL_DANG);
        }
      };
      row(61,  "CO",  pkt.co_valid,  "ppm", pkt.co);
      row(98,  "VOC", pkt.voc_valid, "ppm", pkt.voc);
      row(135, "LPG", pkt.lpg_valid, "ppm", pkt.lpg);
      if (g.inBand(172, 38)) {
        bool thOk = pkt.temp_valid && pkt.hum_valid && isfinite(pkt.temp) && isfinite(pkt.hum);
        g.fillRoundRect(6, 172, 228, 38, 6, COL_CARD);
        g.drawRoundRect(6, 172, 228, 38, 6, thOk ? COL_BORDER : COL_DANG);
        drawFontLeftTop(g, &FreeSansBold9pt7b, 14, 184, "T / H", COL_MUTED);
        if (thOk) {
          char thStr[24];
          snprintf(thStr, sizeof(thStr), "%.1f C   %.0f%%", pkt.temp, pkt.hum);
          drawFontLeftTop(g, &FreeSansBold9pt7b, 84, 184, thStr, COL_TEXT);
        } else {
          drawFontLeftTop(g, &FreeSansBold9pt7b, 84, 184, "INVALID", COL_DANG);
        }
      }
      drawFooterBar(g, "[SEL] Back to Warmup Timer", "");
    } else {
      drawHeaderBar(g, "WARMUP", pkt, cam, sync, false, -1.0f, now);
      float frac = constrain((float)warmElapsed / (float)WARMUP_DURATION, 0.0f, 1.0f);
      drawAARingArc(g, 120, 96, 50.0f, 5.5f, frac, COL_CARD_TOP, COL_BLUE, COL_CYAN, true, now);

      if (g.inBand(70, 54)) {
        unsigned long rem = (WARMUP_DURATION - warmElapsed) / 1000UL;
        char tBuf[12];
        snprintf(tBuf, sizeof(tBuf), "%02lu:%02lu", rem / 60, rem % 60);
        drawFontCentered(g, &FreeSansBold12pt7b, 120, 88, tBuf, COL_TEXT);
        char hBuf[24];
        snprintf(hBuf, sizeof(hBuf), "HEATING %d%%", (int)(frac * 100.0f));
        g.setTextSize(1); g.setTextColor(COL_CYAN);
        g.setCursor(120 - (int16_t)strlen(hBuf) * 3, 110); g.print(hBuf);
      }

      if (g.inBand(155, 58)) {
        char liveBuf[40];
        if (sync.coReady && pkt.co_valid && pkt.temp_valid) {
          snprintf(liveBuf, sizeof(liveBuf), "CO %.1fppm | %.1fC LIVE", pkt.co, pkt.temp);
        } else if (sync.coReady) {
          snprintf(liveBuf, sizeof(liveBuf), "MOX HEATING (CO/TEMP ARMED)");
        } else {
          uint32_t coRem = (warmElapsed < CO_SETTLE_DURATION) ? ((CO_SETTLE_DURATION - warmElapsed) / 1000UL + 1UL) : 0;
          snprintf(liveBuf, sizeof(liveBuf), "CO ARMS IN %lus (TEMP ARMED)", (unsigned long)coRem);
        }
        g.setTextSize(1); g.setTextColor(sync.coReady ? COL_SAFE : COL_WARN);
        g.setCursor(120 - (int16_t)strlen(liveBuf) * 3, 160);
        g.print(liveBuf);

        auto nPill = [&](int16_t x, const char* lbl, bool ok) {
          g.fillRoundRect(x, 178, 70, 26, 5, COL_CARD);
          g.drawRoundRect(x, 178, 70, 26, 5, ok ? COL_SAFE : COL_BORDER);
          g.setTextSize(1); g.setTextColor(ok ? COL_SAFE : COL_MUTED);
          g.setCursor(x + 8, 187); g.printf("%s:%s", lbl, ok ? "OK" : "--");
        };
        nPill(10,  "NANO", pkt.nano_online);
        nPill(85,  "ZE07", pkt.ze07_online);
        nPill(160, "CAM",  pkt.cam_online);
      }
      drawFooterBar(g, "[SEL] Toggle Live Preview", "");
    }
    return;
  }

  float modalT = clamp01((float)(now - modalEnterMs) / (float)MODAL_DUR_MS);
  int16_t modalOffY = (int16_t)roundf((1.0f - easeOutCubic(modalT)) * 28.0f);

  // 3. Modal Info Overlay
  if (mode == INFO_OVERLAY) {
    drawHeaderBar(g, overTitle, pkt, cam, sync, false, -1.0f, now);
    g.setClipRect(0, 30, 240, 219);
    float popT = clamp01((float)(now - overStart) / 210.0f);
    int16_t oy = (int16_t)roundf((1.0f - easeOutBack(popT)) * 30.0f);
    g.setOrigin(0, oy);
    if (g.inBand(50, 140)) {
      g.fillRoundRect(16, 50, 208, 140, 10, COL_CARD);
      g.drawRoundRect(16, 50, 208, 140, 10, overAccent);
      g.drawFastHLine(24, 51, 192, blend565(overAccent, COL_TEXT, 70));
      fillAADisc(g, 120.0f, 78.0f, 16.0f, overAccent, 255);
      g.drawLine(113, 78, 118, 83, COL_BG);
      g.drawLine(118, 83, 128, 72, COL_BG);
      g.drawLine(113, 79, 118, 84, COL_BG);
      g.drawLine(118, 84, 128, 73, COL_BG);
      drawCenteredText(g, 108, overLine1, COL_TEXT, 2);
      drawCenteredText(g, 138, overLine2, overAccent, 2);

      float remFrac = 1.0f - clamp01((float)(now - overStart) / 1600.0f);
      int16_t cw = (int16_t)roundf(remFrac * 184.0f);
      g.fillRoundRect(28, 176, 184, 4, 2, COL_BG);
      if (cw > 2) g.fillRoundRect(28, 176, cw, 4, 2, overAccent);
    }
    g.resetClip();
    g.setOrigin(0, 0);
    drawFooterBar(g, "Returning automatically...", "");
    return;
  }

  // 4. Settings Menu (Gliding pill + Vector Icons + Animated Scrollbar)
  if (mode == SETTINGS_MENU) {
    drawHeaderBar(g, "MENU", pkt, cam, sync, false, -1.0f, now);

    g.setClipRect(0, 30, 240, 219);
    g.setOrigin(0, modalOffY);

    char itemBuf[20];
    int firstRow = max(0, (int)floorf(menuAnimScroll));
    int lastRow  = min(numMenuItems - 1, firstRow + MENU_VISIBLE_ROWS + 1);

    for (int idx = firstRow; idx <= lastRow; idx++) {
      float relY = (float)idx - menuAnimScroll;
      int16_t ry = 34 + (int16_t)roundf(relY * 44.0f);
      if (!g.inBand(ry, 40)) continue;
      g.fillRoundRect(6, ry, 220, 40, 7, COL_CARD);
      g.drawRoundRect(6, ry, 220, 40, 7, COL_BORDER);
    }

    float selRelY = menuAnimRow - menuAnimScroll;
    int16_t selY = 34 + (int16_t)roundf(selRelY * 44.0f);
    if (g.inBand(selY, 40)) {
      g.fillRoundRect(6, selY, 220, 40, 7, COL_BLUE);
      g.drawRoundRect(6, selY, 220, 40, 7, COL_CYAN);
      g.drawFastHLine(12, selY + 1, 208, blend565(COL_BLUE, COL_TEXT, 90));
      g.fillRect(7, selY + 7, 3, 26, COL_CYAN);
    }

    for (int idx = firstRow; idx <= lastRow; idx++) {
      float relY = (float)idx - menuAnimScroll;
      int16_t ry = 34 + (int16_t)roundf(relY * 44.0f);
      if (!g.inBand(ry, 40)) continue;

      bool sel = (idx == mIdx);
      const char* badge = "";
      uint16_t bCol = COL_MUTED;
      bool hasChevron = false;

      if (idx == 0) {
        strcpy(itemBuf, "Show Trends");
        badge = showTrends ? "ON" : "OFF";
        bCol = showTrends ? COL_SAFE : COL_MUTED;
      } else if (idx == 1) {
        strcpy(itemBuf, "Auto-Cycle");
        badge = autoCycle ? "ON" : "OFF";
        bCol = autoCycle ? COL_SAFE : COL_MUTED;
      } else if (idx == 2) {
        strcpy(itemBuf, sync.overrideActive ? "Unmute Buzz" : "Mute Buzzer");
        if (sync.overrideActive) { badge = "MUTED"; bCol = COL_YELLOW; }
      } else if (idx == 3) {
        strcpy(itemBuf, "Calibrate");
        hasChevron = true;
      } else if (idx == 4) {
        strcpy(itemBuf, "Health Report");
      } else if (idx == 5) {
        strcpy(itemBuf, "Fault Report");
      } else if (idx == 6) {
        strcpy(itemBuf, "Sync Fresh");
      } else if (idx == 7) {
        strcpy(itemBuf, "Cloud Status");
        hasChevron = true;
      } else if (idx == 8) {
        strcpy(itemBuf, "Node Status");
        hasChevron = true;
      } else {
        strcpy(itemBuf, "About System");
        hasChevron = true;
      }

      drawMenuIcon(g, idx, 16, ry + 15, sel ? COL_TEXT : COL_CYAN);
      drawFontLeftTop(g, &FreeSansBold9pt7b, 33, ry + 13, itemBuf, COL_TEXT);

      if (badge[0] != '\0') {
        int16_t bw = (int16_t)strlen(badge) * 6 + 14;
        g.fillRoundRect(218 - bw, ry + 10, bw, 20, 5, bCol);
        g.setTextSize(1); g.setTextColor(COL_BG);
        g.setCursor(225 - bw, ry + 16); g.print(badge);
      } else if (hasChevron) {
        drawFontLeftTop(g, &FreeSansBold9pt7b, 206, ry + 13, ">", sel ? COL_CYAN : COL_MUTED);
      }
    }

    if (g.inBand(34, 172)) {
      int16_t sbH = 172;
      int16_t thumbH = max(24, sbH * MENU_VISIBLE_ROWS / numMenuItems);
      int16_t thumbY = 34 + (int16_t)roundf((float)(sbH - thumbH) * menuAnimScroll / (float)max(1, numMenuItems - MENU_VISIBLE_ROWS));
      g.fillRoundRect(232, 34, 4, sbH, 2, COL_CARD);
      g.fillRoundRect(232, thumbY, 4, thumbH, 2, COL_CYAN);
    }

    g.resetClip();
    g.setOrigin(0, 0);
    drawFooterBar(g, "^/v Move  [SEL] Enter", "< Back");
    drawDynamicToastOverlay(g, now);
    return;
  }

  // 5. Calibration Panel
  if (mode == CALIB_PANEL) {
    drawHeaderBar(g, "CALIB", pkt, cam, sync, false, -1.0f, now);
    g.setClipRect(0, 30, 240, 219);
    g.setOrigin(0, modalOffY);

    if (pkt.sysCalibState == 0) {
      if (g.inBand(36, 174)) {
        g.fillRoundRect(8, 36, 224, 174, 9, COL_CARD);
        g.drawRoundRect(8, 36, 224, 174, 9, sync.calibQueueFull ? COL_WARN : COL_CYAN);
        g.drawFastHLine(16, 37, 208, COL_BEVEL);
        drawFontLeftTop(g, &FreeSansBold9pt7b, 22, 52, "NANO BASELINE", COL_TEXT);
        g.setTextSize(1); g.setTextColor(COL_MUTED);
        g.setCursor(22, 82); g.print("Place in clean air (<50 ppm)");
        g.setCursor(22, 96); g.print("Duration: 10 minutes");

        const char* stStr = "IDLE";
        uint16_t stCol = COL_MUTED;
        if (sync.calibResult == 1)      { stStr = "COMPLETE";  stCol = COL_SAFE; }
        else if (sync.calibResult == 2) { stStr = "FAILED";    stCol = COL_DANG; }
        else if (sync.calibResult == 3) { stStr = "CANCELLED"; stCol = COL_WARN; }

        g.fillRoundRect(22, 122, 196, 32, 6, COL_BG);
        char lBuf[24];
        snprintf(lBuf, sizeof(lBuf), "LAST: %s", stStr);
        drawFontCentered(g, &FreeSansBold9pt7b, 120, 138, lBuf, stCol);

        g.setTextSize(1);
        if (sync.calibQueueFull) {
          g.setTextColor(COL_WARN);
          g.setCursor(22, 172); g.print("CALIB QUEUE FULL - SYNC CAM");
        } else {
          g.setTextColor(pkt.nano_online ? COL_SAFE : COL_DANG);
          g.setCursor(22, 172);
          g.print(pkt.nano_online ? "Nano Online - Ready" : "Nano Offline - Cannot Start");
        }
      }
      g.resetClip();
      g.setOrigin(0, 0);
      drawFooterBar(g, sync.calibQueueFull ? "Sync CAM to free slot" : "[SEL] Start 10m", "< Back");
    } else if (pkt.sysCalibState == 1) {
      if (g.inBand(36, 174)) {
        g.fillRoundRect(8, 36, 224, 174, 9, COL_CARD);
        g.drawRoundRect(8, 36, 224, 174, 9, COL_YELLOW);
        drawFontCentered(g, &FreeSansBold12pt7b, 120, 120, "STARTING...", COL_YELLOW);
      }
      g.resetClip();
      g.setOrigin(0, 0);
      drawFooterBar(g, "< Hide to Dash", "");
    } else if (pkt.sysCalibState == 2) {
      long elapsedS = (long)(sync.calibElapsedMs / 1000UL);
      long remain = 600L - elapsedS;
      if (remain < 0) remain = 0;
      float frac = constrain((float)elapsedS / 600.0f, 0.0f, 1.0f);
      drawAARingArc(g, 120, 96, 50.0f, 5.5f, frac, COL_CARD_TOP, COL_CYAN, COL_SAFE, true, now);
      if (g.inBand(70, 54)) {
        char tBuf[12];
        snprintf(tBuf, sizeof(tBuf), "%02ld:%02ld", remain / 60, remain % 60);
        drawFontCentered(g, &FreeSansBold12pt7b, 120, 88, tBuf, COL_TEXT);
        char cBuf[20];
        snprintf(cBuf, sizeof(cBuf), "CALIB %d%%", (int)(frac * 100.0f));
        g.setTextSize(1); g.setTextColor(COL_SAFE);
        g.setCursor(120 - (int16_t)strlen(cBuf) * 3, 110); g.print(cBuf);
      }
      if (g.inBand(168, 44)) {
        bool dhtOk = pkt.temp_valid && pkt.hum_valid;
        bool cleanAir = dhtOk && pkt.voc_valid && pkt.lpg_valid &&
                        isfinite(pkt.voc) && isfinite(pkt.lpg) &&
                        pkt.voc <= 50.0f && pkt.lpg <= 50.0f;
        g.fillRoundRect(16, 168, 208, 22, 5, COL_CARD);
        g.drawRoundRect(16, 168, 208, 22, 5, cleanAir ? COL_BORDER : COL_WARN);
        g.setTextSize(1); g.setTextColor(cleanAir ? COL_CYAN : COL_WARN);
        g.setCursor(24, 175);
        if (!dhtOk) {
          g.print("WAITING FOR DHT22 T/RH...");
        } else if (pkt.voc_valid && pkt.lpg_valid && isfinite(pkt.voc) && isfinite(pkt.lpg)) {
          g.printf("VOC:%.1f  LPG:%.1f  (<50)", pkt.voc, pkt.lpg);
        } else {
          g.print("WAITING FOR NANO SENSORS...");
        }
        g.setTextColor(COL_MUTED);
        g.setCursor(38, 198); g.print("Hold [SELECT] 2s to Cancel");
      }
      g.resetClip();
      g.setOrigin(0, 0);
      if (calHoldFrac > 0.01f) {
        if (g.inBand(220, 20)) {
          g.fillRect(0, 220, 240, 20, COL_CARD);
          int w = constrain((int)(calHoldFrac * 228.0f), 0, 228);
          g.fillRoundRect(6, 223, w, 14, 4, COL_WARN);
          g.setTextSize(1); g.setTextColor(COL_BG);
          g.setCursor(44, 226); g.print("CANCELLING CALIB...");
        }
      } else {
        drawFooterBar(g, "Hold [SEL] Cancel", "< Hide");
      }
    } else {
      if (g.inBand(36, 174)) {
        g.fillRoundRect(8, 36, 224, 174, 9, COL_CARD);
        g.drawRoundRect(8, 36, 224, 174, 9, COL_WARN);
        drawFontCentered(g, &FreeSansBold12pt7b, 120, 120, "CANCELLING...", COL_WARN);
      }
      g.resetClip();
      g.setOrigin(0, 0);
      drawFooterBar(g, "< Hide to Dash", "");
    }
    return;
  }

  // 6. Info Subpages
  if (mode == INFO_SUBPAGE) {
    char syncAgeStr[16];
    if (cam.cloudEverSucceeded) snprintf(syncAgeStr, sizeof(syncAgeStr), "%lu s", (unsigned long)(cam.msSinceLastCloudSuccess / 1000));
    else snprintf(syncAgeStr, sizeof(syncAgeStr), "N/A");

    auto infoRow = [&](int16_t y, const char* k, const char* v, uint16_t col) {
      if (!g.inBand(y, 28)) return;
      g.fillRoundRect(8, y, 224, 28, 5, COL_CARD);
      g.drawRoundRect(8, y, 224, 28, 5, COL_BORDER);
      g.setTextSize(1); g.setTextColor(COL_MUTED); g.setCursor(16, y + 10); g.print(k);
      g.setTextColor(col);
      int16_t vx = 224 - (int16_t)strlen(v) * 6;
      g.setCursor(max((int16_t)100, vx), y + 10); g.print(v);
    };

    auto boldNodeRow = [&](int16_t y, const char* k, bool isOk, uint16_t bCol, const char* bTxt) {
      if (!g.inBand(y, 32)) return;
      g.fillRoundRect(8, y, 224, 32, 6, COL_CARD);
      g.drawRoundRect(8, y, 224, 32, 6, isOk ? COL_BORDER : bCol);
      drawFontLeftTop(g, &FreeSansBold9pt7b, 16, y + 9, k, COL_TEXT);
      g.fillRoundRect(160, y + 6, 66, 20, 4, bCol);
      g.setTextSize(1); g.setTextColor(COL_BG);
      int16_t bx = 193 - (int16_t)strlen(bTxt) * 3;
      g.setCursor(bx, y + 12); g.print(bTxt);
    };

    if (infoPage == DP_EVENT_CLOUD) {
      drawHeaderBar(g, "CLOUD", pkt, cam, sync, false, -1.0f, now);
      g.setClipRect(0, 30, 240, 219);
      g.setOrigin(0, modalOffY);
      uint32_t validAckNorm = (cam.ackEventSessionID  == pkt.devSessionID) ? cam.ackEventSeq  : 0UL;
      uint32_t validAckUrg  = (cam.ackUrgentSessionID == pkt.devSessionID) ? cam.ackUrgentSeq : 0UL;
      char sdFlshBuf[28], qBuf[28], ackBuf[32], cldBuf[28];
      uint16_t cldCol = COL_MUTED;
      if (pkt.cam_online) {
        snprintf(sdFlshBuf, sizeof(sdFlshBuf), "SD:%s FLSH:%s",
                 (cam.sdMounted && cam.sdLogHealthy && cam.sdEventHealthy) ? "OK" : "ERR",
                 cam.camFlashHealthy ? "OK" : "ERR");
        snprintf(qBuf, sizeof(qBuf), "OBC:%u CAM:%u/32", pkt.queuedEvents, cam.camAlertCount);
        snprintf(ackBuf, sizeof(ackBuf), "U:%lu N:%lu%s",
                 (unsigned long)validAckUrg, (unsigned long)validAckNorm,
                 pkt.eventLossLatched ? "!" : "");
        if (!cam.wifiConnected) {
          snprintf(cldBuf, sizeof(cldBuf), "WIFI OFF");
          cldCol = COL_WARN;
        } else {
          snprintf(cldBuf, sizeof(cldBuf), "T:%s A:%s",
                   cam.cloudOnline ? "OK" : "ERR",
                   cam.cloudAlertOnline ? "OK" : "ERR");
          cldCol = (cam.cloudOnline && cam.cloudAlertOnline) ? COL_SAFE :
                   ((cam.cloudOnline || cam.cloudAlertOnline) ? COL_WARN : COL_DANG);
        }
      } else {
        snprintf(sdFlshBuf, sizeof(sdFlshBuf), "CAM OFFLINE");
        snprintf(qBuf, sizeof(qBuf), "OBC:%u CAM:--", pkt.queuedEvents);
        snprintf(ackBuf, sizeof(ackBuf), "CAM OFF%s", pkt.eventLossLatched ? "!" : "");
        snprintf(cldBuf, sizeof(cldBuf), "CAM OFF");
      }
      infoRow(34,  "WiFi",       pkt.cam_online ? (cam.wifiConnected ? "ONLINE" : "OFFLINE") : "CAM OFF", pkt.cam_online && cam.wifiConnected ? COL_SAFE : COL_WARN);
      infoRow(66,  "SD / Flash", sdFlshBuf, (pkt.cam_online && cam.sdLogHealthy && cam.sdEventHealthy && cam.camFlashHealthy) ? COL_SAFE : COL_DANG);
      infoRow(98,  "Telem/Alrt", cldBuf, cldCol);
      infoRow(130, "Queues",     qBuf, (pkt.queuedEvents > 80 || cam.camAlertCount >= 24) ? COL_WARN : COL_CYAN);
      infoRow(162, "Ack (U/N)",  ackBuf, pkt.eventLossLatched ? COL_DANG : COL_TEXT);
      infoRow(194, "Telem Sync", syncAgeStr, COL_CYAN);
    } else if (infoPage == DP_SENSOR_STAT) {
      drawHeaderBar(g, "NODES", pkt, cam, sync, false, -1.0f, now);
      g.setClipRect(0, 30, 240, 219);
      g.setOrigin(0, modalOffY);
      boldNodeRow(34,  "Nano Node", pkt.nano_online, pkt.nano_online ? COL_SAFE : COL_DANG, pkt.nano_online ? "ONLINE" : "OFFLINE");
      boldNodeRow(70,  "ZE07 CO",   pkt.ze07_online && pkt.co_valid, (pkt.ze07_online && pkt.co_valid) ? COL_SAFE : COL_DANG, (pkt.ze07_online && pkt.co_valid) ? "OK" : "FAULT");
      boldNodeRow(106, "MQ135 VOC", pkt.voc_valid, pkt.voc_valid ? COL_SAFE : COL_DANG, pkt.voc_valid ? "OK" : "FAULT");
      boldNodeRow(142, "MQ6 LPG",   pkt.lpg_valid, pkt.lpg_valid ? COL_SAFE : COL_DANG, pkt.lpg_valid ? "OK" : "FAULT");
      boldNodeRow(178, "DHT22 T/H", pkt.temp_valid && pkt.hum_valid, (pkt.temp_valid && pkt.hum_valid) ? COL_SAFE : COL_DANG, (pkt.temp_valid && pkt.hum_valid) ? "OK" : "FAULT");
    } else {
      drawHeaderBar(g, "ABOUT", pkt, cam, sync, false, -1.0f, now);
      g.setClipRect(0, 30, 240, 219);
      g.setOrigin(0, modalOffY);
      if (g.inBand(36, 174)) {
        g.fillRoundRect(8, 36, 224, 174, 9, COL_CARD);
        g.drawRoundRect(8, 36, 224, 174, 9, COL_BORDER);
        g.drawFastHLine(16, 37, 208, COL_BEVEL);
        drawFontLeftTop(g, &FreeSansBold12pt7b, 20, 48, "SafeBreath V3", COL_CYAN);
        uint32_t upSec = pkt.uptimeMs / 1000UL;
        uint32_t upHr  = upSec / 3600UL;
        uint32_t upMin = (upSec % 3600UL) / 60UL;
        g.setTextSize(1); g.setTextColor(COL_TEXT);
        g.setCursor(20, 82);  g.print("Build: f3.0rev4.0");
        g.setCursor(20, 100); g.printf("FW Version: %u   Proto: 0x%02X", FIRMWARE_VERSION, PROTOCOL_VERSION);
        g.setCursor(20, 118); g.printf("Dev Sess:  0x%08lX", (unsigned long)pkt.devSessionID);
        g.setCursor(20, 136); g.printf("Nano Sess: 0x%08lX", (unsigned long)pkt.nanoSessionID);
        g.setCursor(20, 154); g.printf("Up: %luh %02lum  OBC Flash: %s", (unsigned long)upHr, (unsigned long)upMin, sync.flashHealthy ? "OK" : "ERR");
        g.setTextColor(COL_MUTED);
        g.setCursor(20, 180); g.print("Display: ST7789 240x240 IPS");
      }
    }
    g.resetClip();
    g.setOrigin(0, 0);
    drawFooterBar(g, "< / [SEL] Return to Menu", "");
    return;
  }

  // 7. Normal Dashboard Pages (with horizontal push-slide transition & pinned chrome)
  float slideT = 1.0f;
  DashPage hdrPage = dashPage;
  float animDot = (float)pageIdx;

  if (slideActive) {
    slideT = clamp01((float)(now - slideStartMs) / (float)SLIDE_DUR_MS);
    float e = easeOutCubic(slideT);
    int16_t dx = (int16_t)roundf((1.0f - e) * 240.0f) * slideDir;

    g.setClipRect(0, 30, 240, 219);
    g.setOrigin(dx - slideDir * 240, 0);
    renderDashContent(g, slideFromPage, pkt, cam, sync, gbCO, gbVOC, gbLPG, now);

    g.setOrigin(dx, 0);
    renderDashContent(g, dashPage, pkt, cam, sync, gbCO, gbVOC, gbLPG, now);

    if (slideT < 0.35f) hdrPage = slideFromPage;
    float clampedFrom = (float)constrain(slideFromIdx, 0, max(0, pageCount - 1));
    animDot = clampedFrom + ((float)pageIdx - clampedFrom) * e;
  } else {
    g.setClipRect(0, 30, 240, 219);
    g.setOrigin(0, 0);
    renderDashContent(g, dashPage, pkt, cam, sync, gbCO, gbVOC, gbLPG, now);
  }

  g.resetClip();
  g.setOrigin(0, 0);
  drawHeaderBar(g, pageHeaderTitle(hdrPage), pkt, cam, sync, autoCycle, autoProgFrac, now);

  drawFooterWithDots(g, pageCount, animDot, "< > Page  [SEL] Menu");
  drawDynamicToastOverlay(g, now);
}

static void drawDirectFallback(Adafruit_ST7789 &d, const SystemPacket &pkt, bool dangerLocked) {
  bool isDanger = pkt.systemAlarm;
  d.fillScreen(dangerLocked ? (isDanger ? COL_DANG_BG : COL_WARN_BG) : COL_BG);
  d.setTextWrap(false);
  d.setTextSize(2);
  d.setTextColor(dangerLocked ? (isDanger ? COL_DANG : COL_WARN) : COL_CYAN);
  d.setCursor(16, 16);
  d.print(dangerLocked ? (isDanger ? "! DANGER !" : "! WARNING !") : "SAFEBREATH");
  d.setTextColor(COL_TEXT);
  d.setCursor(16, 56);  if (pkt.co_valid && isfinite(pkt.co))     d.printf("CO:  %.1f", pkt.co);   else d.print("CO:  ERR");
  d.setCursor(16, 86);  if (pkt.voc_valid && isfinite(pkt.voc))   d.printf("VOC: %.1f", pkt.voc);  else d.print("VOC: ERR");
  d.setCursor(16, 116); if (pkt.lpg_valid && isfinite(pkt.lpg))   d.printf("LPG: %.0f", pkt.lpg);  else d.print("LPG: ERR");
  d.setCursor(16, 146); if (pkt.temp_valid && isfinite(pkt.temp)) d.printf("TMP: %.1fC", pkt.temp); else d.print("TMP: ERR");
}

void core1Task(void * pvParameters) {
  esp_task_wdt_add(NULL);

  tftSPI.begin(TFT_SCK, -1, TFT_MOSI, -1);
  tft.init(240, 240, SPI_MODE3);
  tft.setSPISpeed(27000000);
  tft.setRotation(TFT_ROTATION);
  tft.fillScreen(COL_BG);

  BandCanvas canvas;
  canvas.setTextWrap(false);

  TouchBtn btnUp, btnDown, btnLeft, btnRight, btnSel;
  initTouchBtn(btnUp,    BTN_UP_PIN);
  initTouchBtn(btnDown,  BTN_DOWN_PIN);
  initTouchBtn(btnLeft,  BTN_LEFT_PIN);
  initTouchBtn(btnRight, BTN_RIGHT_PIN);
  initTouchBtn(btnSel,   BTN_SELECT_PIN);

  auto sampleAllTouchBtns = [&]() {
    unsigned long ts = millis();
    sampleTouchBtn(btnUp, ts);
    sampleTouchBtn(btnDown, ts);
    sampleTouchBtn(btnLeft, ts);
    sampleTouchBtn(btnRight, ts);
    sampleTouchBtn(btnSel, ts);
  };

  const unsigned long BOOT_MS = 2200UL;
  unsigned long bootStart = millis();
  portENTER_CRITICAL(&cmdMutex); uiBeepRequest = 3; portEXIT_CRITICAL(&cmdMutex);

  while (millis() - bootStart < BOOT_MS) {
    esp_task_wdt_reset();
    unsigned long elapsed = millis() - bootStart;
    float p = clamp01((float)elapsed / (float)BOOT_MS);

    bool bufOk = canvas.ok();
    bool padHigh = (digitalRead(BTN_UP_PIN) == HIGH || digitalRead(BTN_DOWN_PIN) == HIGH ||
                    digitalRead(BTN_LEFT_PIN) == HIGH || digitalRead(BTN_RIGHT_PIN) == HIGH ||
                    digitalRead(BTN_SELECT_PIN) == HIGH);
    bool touchSettled = (elapsed > 650UL);
    SystemPacket bootPkt;
    portENTER_CRITICAL(&dataMutex); bootPkt = sysData; portEXIT_CRITICAL(&dataMutex);
    bool busLive = (bootPkt.nano_online || bootPkt.ze07_online || bootPkt.cam_online);

    if (bufOk) {
      const char* statusTxt = (p < 0.34f) ? "INIT DISPLAY BUFFER..." :
                              (p < 0.68f) ? (padHigh ? "TOUCH LINE ACTIVE HI..." : "SAMPLING TOUCH PADS...") :
                              (busLive ? "UART NODE LINK ACTIVE" : "AWAITING UART LINK...");

      float orbAng = (-90.0f + p * 720.0f) * 0.01745329f;
      float orbX = 120.0f + cosf(orbAng) * 34.0f;
      float orbY = 64.0f  + sinf(orbAng) * 34.0f;
      float reveal = easeOutCubic(clamp01(p * 1.35f));

      for (int16_t by = 0; by < 240; by += BandCanvas::BAND_H) {
        canvas.setBand(by);
        canvas.resetClip();
        canvas.setOrigin(0, 0);
        canvas.fillScreen(COL_BG);
        drawHudCorners(canvas, 8, 18, COL_CYAN);

        if (canvas.inBand(22, 88)) {
          int16_t r1 = 18 + (int16_t)(fmodf(p * 2.0f, 1.0f) * 24.0f);
          int16_t r2 = 18 + (int16_t)(fmodf(p * 2.0f + 0.5f, 1.0f) * 24.0f);
          canvas.drawCircle(120, 64, r1, COL_CYAN_DIM);
          canvas.drawCircle(120, 64, r2, COL_GRID);
          canvas.drawCircle(120, 64, 34, COL_BORDER);
          canvas.drawCircle(120, 64, 28, COL_CYAN);
          fillAADisc(canvas, orbX, orbY, 4.5f, COL_CYAN, 110);
          fillAADisc(canvas, orbX, orbY, 2.5f, COL_TEXT, 255);

          canvas.fillTriangle(104, 50, 136, 50, 120, 82, COL_BLUE);
          canvas.drawTriangle(104, 50, 136, 50, 120, 82, COL_CYAN);
          if (p > 0.22f) {
            canvas.drawLine(110, 62, 117, 69, COL_TEXT);
            canvas.drawLine(110, 63, 117, 70, COL_TEXT);
          }
          if (p > 0.42f) {
            canvas.drawLine(117, 69, 130, 56, COL_SAFE);
            canvas.drawLine(117, 70, 130, 57, COL_SAFE);
          }
        }

        if (canvas.inBand(102, 74)) {
          drawFontCentered(canvas, &FreeSansBold12pt7b, 120, 116, "SafeBreath", COL_TEXT);
          int16_t lineW = (int16_t)(reveal * 184.0f);
          fillHGradientRect(canvas, 120 - lineW / 2, 131, max((int16_t)4, lineW), 2, COL_CYAN, COL_SAFE);
          canvas.setTextSize(1); canvas.setTextColor(COL_MUTED);
          canvas.setCursor(62, 138); canvas.print("SMART AIR SAFETY");
          canvas.fillRoundRect(68, 151, 104, 15, 5, COL_CARD_TOP);
          canvas.setTextColor(COL_CYAN);
          canvas.setCursor(82, 155); canvas.print("v3.0  rev 4.0");
        }

        if (canvas.inBand(172, 54)) {
          auto diagChip = [&](int16_t x, const char* lbl, uint16_t fg, uint16_t bg) {
            canvas.fillRoundRect(x, 174, 58, 15, 4, bg);
            canvas.drawRoundRect(x, 174, 58, 15, 4, fg);
            canvas.setTextSize(1); canvas.setTextColor(fg);
            canvas.setCursor(x + 7, 178); canvas.print(lbl);
          };
          diagChip(24, "BUF OK", COL_SAFE, COL_SAFE_DIM);
          diagChip(91, !touchSettled ? "PAD..." : (padHigh ? "PAD HI" : "PAD LO"),
                   !touchSettled ? COL_CYAN : (padHigh ? COL_WARN : COL_SAFE),
                   !touchSettled ? COL_CARD : (padHigh ? COL_WARN_DIM : COL_SAFE_DIM));
          diagChip(158, busLive ? "BUS OK" : "WAIT..",
                   busLive ? COL_SAFE : COL_WARN,
                   busLive ? COL_SAFE_DIM : COL_WARN_DIM);

          canvas.setTextSize(1); canvas.setTextColor(COL_MUTED);
          canvas.setCursor(24, 196); canvas.print(statusTxt);
          canvas.setTextColor(COL_CYAN);
          canvas.setCursor(184, 196); canvas.printf("%3d%%", (int)(p * 100.0f));

          int16_t pw = constrain((int)(easeOutCubic(p) * 192.0f), 0, 192);
          canvas.drawRoundRect(24, 208, 192, 12, 5, COL_BORDER);
          if (pw > 4) {
            fillHGradientRect(canvas, 26, 210, pw - 4, 8, COL_CYAN, COL_SAFE);
            fillAADisc(canvas, (float)(26 + pw - 4), 214.0f, 3.5f, COL_TEXT, 255);
          }
        }

        tft.drawRGBBitmap(0, by, canvas.buf, BandCanvas::W, BandCanvas::BAND_H);
      }
    }
    vTaskDelay(10 / portTICK_PERIOD_MS);
  }

  auto settleTouchBoot = [&](TouchBtn &b) {
    bool pressed = (digitalRead(b.pin) == HIGH);
    b.rawState = pressed;
    b.stableState = pressed;
    b.pendingTap = false;
    b.pendingRelease = false;
    b.lastChangeMs = millis();
    b.ignoreUntilRelease = pressed;
    b.stuckIgnored = pressed;
  };
  settleTouchBoot(btnUp);
  settleTouchBoot(btnDown);
  settleTouchBoot(btnLeft);
  settleTouchBoot(btnRight);
  settleTouchBoot(btnSel);

  for (int i = 0; i < HIST_LEN; i++) {
    histCO[i] = -1.0f; histVOC[i] = -1.0f; histLPG[i] = -1.0f;
  }

  bool warmupPreview = false;
  bool core1WarmedUp = false;
  bool wasDangerLocked = false;
  uint32_t prevCalibNotifySeq = 0;
  bool calibNotifyInit = false;
  unsigned long lastRenderMs = 0;
  unsigned long lastSmoothMs = millis();
  bool uiDirty = true;

  auto startDashSlide = [&](DashPage fromP, int fromIdx, int dir, unsigned long ts) {
    slideFromPage = fromP;
    slideFromIdx = fromIdx;
    slideDir = dir;
    slideStartMs = ts;
    slideActive = true;
  };

  for (;;) {
    esp_task_wdt_reset();
    unsigned long now = millis();

    SystemPacket uiPkt;
    StatusPacket camStat;
    UiSyncState uiSync;
    portENTER_CRITICAL(&dataMutex);
    uiPkt = sysData;
    camStat = camStatusData;
    uiSync = sharedUiSync;
    portEXIT_CRITICAL(&dataMutex);

    float dtMs = (float)(now - lastSmoothMs);
    lastSmoothMs = now;
    float sAlpha = clamp01(dtMs / 120.0f);
    if (uiPkt.co_valid && isfinite(uiPkt.co)) {
      if (!dispInitCO) { dispCO = uiPkt.co; dispInitCO = true; }
      else dispCO += (uiPkt.co - dispCO) * sAlpha;
    } else {
      dispInitCO = false;
    }
    if (uiPkt.voc_valid && isfinite(uiPkt.voc)) {
      if (!dispInitVOC) { dispVOC = uiPkt.voc; dispInitVOC = true; }
      else dispVOC += (uiPkt.voc - dispVOC) * sAlpha;
    } else {
      dispInitVOC = false;
    }
    if (uiPkt.lpg_valid && isfinite(uiPkt.lpg)) {
      if (!dispInitLPG) { dispLPG = uiPkt.lpg; dispInitLPG = true; }
      else dispLPG += (uiPkt.lpg - dispLPG) * sAlpha;
    } else {
      dispInitLPG = false;
    }
    if (uiPkt.temp_valid && uiPkt.hum_valid && isfinite(uiPkt.temp) && isfinite(uiPkt.hum)) {
      if (!dispInitTH) { dispTemp = uiPkt.temp; dispHum = uiPkt.hum; dispInitTH = true; }
      else {
        dispTemp += (uiPkt.temp - dispTemp) * sAlpha;
        dispHum  += (uiPkt.hum  - dispHum)  * sAlpha;
      }
    } else {
      dispInitTH = false;
    }

    if (!calibNotifyInit) {
      prevCalibNotifySeq = uiSync.calibNotifySeq;
      calibNotifyInit = true;
    }

    if (!core1WarmedUp && uiSync.warmedUp) {
      core1WarmedUp = true;
      warmupPreview = false;
      lastHistUpdate = now - 5000UL;
      activeDashPage = DP_OVERVIEW;
      cycleIndex = 0;
      slideActive = false;
      lastPageSwitchTime = now;
      uiDirty = true;
    }

    if (core1WarmedUp && (now - lastHistUpdate >= 5000UL)) {
      histCO[histHead]  = (uiPkt.co_valid  && isfinite(uiPkt.co))  ? uiPkt.co  : -1.0f;
      histVOC[histHead] = (uiPkt.voc_valid && isfinite(uiPkt.voc)) ? uiPkt.voc : -1.0f;
      histLPG[histHead] = (uiPkt.lpg_valid && isfinite(uiPkt.lpg)) ? uiPkt.lpg : -1.0f;
      histHead = (histHead + 1) % HIST_LEN;
      if (histCount < HIST_LEN) histCount++;
      lastHistUpdate = now;
      uiDirty = true;
    }

    bool isDangerLocked = uiPkt.systemAlarm ||
                          (uiSync.coReady  && isGasWarning(uiPkt.co_valid,  uiPkt.stateCO)) ||
                          (uiSync.warmedUp && (isGasWarning(uiPkt.voc_valid, uiPkt.stateVOC) ||
                                               isGasWarning(uiPkt.lpg_valid, uiPkt.stateLPG)));

    if (uiSync.calibNotifySeq != prevCalibNotifySeq) {
      if (currentUI != INFO_OVERLAY) {
        prevCalibNotifySeq = uiSync.calibNotifySeq;
        if (currentUI != CALIB_PANEL && !isDangerLocked) {
          UI_Mode returnUI = (currentUI == SETTINGS_MENU || currentUI == INFO_SUBPAGE) ? currentUI : NORMAL_DASH;
          if (uiSync.calibResult == 1)      triggerOverlay("CALIB", "CALIBRATION", "COMPLETE",  returnUI, COL_SAFE);
          else if (uiSync.calibResult == 2) triggerOverlay("CALIB", "CALIBRATION", "FAILED",    returnUI, COL_DANG);
          else if (uiSync.calibResult == 3) triggerOverlay("CALIB", "CALIBRATION", "CANCELLED", returnUI, COL_WARN);
        }
        uiDirty = true;
      }
    }

    if (isDangerLocked) {
      if (!wasDangerLocked) {
        toastActive = false;
        slideActive = false;
        if (btnSel.stableState || btnSel.rawState || digitalRead(BTN_SELECT_PIN) == HIGH) {
          btnSel.stuckIgnored = true;
          btnSel.ignoreUntilRelease = true;
          btnSel.pendingTap = false;
          btnSel.pendingRelease = false;
        }
        if (currentUI == CALIB_PANEL || uiPkt.sysCalibState == 1 || uiPkt.sysCalibState == 2) {
          portENTER_CRITICAL(&cmdMutex); reqCalibCancel = true; portEXIT_CRITICAL(&cmdMutex);
        }
        currentUI = NORMAL_DASH;
        uiDirty = true;
      }
      wasDangerLocked = true;
    } else if (wasDangerLocked) {
      wasDangerLocked = false;
      if (btnSel.stableState || btnSel.rawState || digitalRead(BTN_SELECT_PIN) == HIGH) {
        btnSel.stuckIgnored = true;
        btnSel.ignoreUntilRelease = true;
        btnSel.pendingTap = false;
        btnSel.pendingRelease = false;
      }
      activeDashPage = DP_OVERVIEW;
      cycleIndex = 0;
      slideActive = false;
      lastPageSwitchTime = now;
      uiDirty = true;
    }

    bool tapU, holdU, tapD, holdD, tapL, holdL, tapR, holdR, tapS, holdS;
    bool inMenu = (currentUI == SETTINGS_MENU);
    unsigned long selHoldMs = isDangerLocked ? 2500UL : 2000UL;

    updateTouchBtn(btnUp,    now, inMenu, 0, tapU, holdU);
    updateTouchBtn(btnDown,  now, inMenu, 0, tapD, holdD);
    updateTouchBtn(btnLeft,  now, false,  0, tapL, holdL);
    updateTouchBtn(btnRight, now, false,  0, tapR, holdR);
    updateTouchBtn(btnSel,   now, false,  selHoldMs, tapS, holdS);

    float muteHoldFrac = 0.0f;
    if (isDangerLocked && btnSel.stableState && !btnSel.holdFired && !btnSel.stuckIgnored) {
      muteHoldFrac = clamp01((float)(now - btnSel.pressStartMs) / (float)selHoldMs);
      uiDirty = true;
    }

    float calHoldFrac = 0.0f;
    if (!isDangerLocked && currentUI == CALIB_PANEL &&
        (uiPkt.sysCalibState == 1 || uiPkt.sysCalibState == 2) &&
        btnSel.stableState && !btnSel.holdFired && !btnSel.stuckIgnored) {
      calHoldFrac = clamp01((float)(now - btnSel.pressStartMs) / (float)selHoldMs);
      uiDirty = true;
    }

    if (isDangerLocked) {
      if (holdS) {
        portENTER_CRITICAL(&cmdMutex);
        if (uiSync.overrideActive) reqMuteDisable = true;
        else reqMuteEnable = true;
        uiBeepRequest = 2;
        portEXIT_CRITICAL(&cmdMutex);
        uiDirty = true;
      }
    } else if (!uiSync.warmedUp) {
      if (tapS) {
        warmupPreview = !warmupPreview;
        portENTER_CRITICAL(&cmdMutex); uiBeepRequest = 8; portEXIT_CRITICAL(&cmdMutex);
        uiDirty = true;
      }
    } else if (currentUI == INFO_OVERLAY) {
      if (now - overStart > 1600UL || tapL || tapS) {
        currentUI = preOverUI;
        if (currentUI == NORMAL_DASH) lastPageSwitchTime = now;
        else modalEnterMs = now;
        uiDirty = true;
      }
    } else if (currentUI == SETTINGS_MENU) {
      if (tapU) {
        menuIndex = (menuIndex == 0) ? (numMenuItems - 1) : (menuIndex - 1);
        if (menuIndex < menuScroll) menuScroll = menuIndex;
        else if (menuIndex >= menuScroll + MENU_VISIBLE_ROWS) menuScroll = menuIndex - MENU_VISIBLE_ROWS + 1;
        portENTER_CRITICAL(&cmdMutex); uiBeepRequest = 8; portEXIT_CRITICAL(&cmdMutex);
        uiDirty = true;
      } else if (tapD) {
        menuIndex = (menuIndex + 1) % numMenuItems;
        if (menuIndex >= menuScroll + MENU_VISIBLE_ROWS) menuScroll = menuIndex - MENU_VISIBLE_ROWS + 1;
        else if (menuIndex < menuScroll) menuScroll = menuIndex;
        portENTER_CRITICAL(&cmdMutex); uiBeepRequest = 8; portEXIT_CRITICAL(&cmdMutex);
        uiDirty = true;
      } else if (tapL) {
        currentUI = NORMAL_DASH;
        lastPageSwitchTime = now;
        portENTER_CRITICAL(&cmdMutex); uiBeepRequest = 11; portEXIT_CRITICAL(&cmdMutex);
        uiDirty = true;
      } else if (tapS) {
        if (menuIndex == 0) {
          showTrendsPage = !showTrendsPage;
          portENTER_CRITICAL(&cmdMutex); uiBeepRequest = 10; portEXIT_CRITICAL(&cmdMutex);
          triggerToast(showTrendsPage ? "TREND PAGES: ON" : "TREND PAGES: OFF",
                       showTrendsPage ? COL_SAFE : COL_WARN);
        } else if (menuIndex == 1) {
          autoCycleEnabled = !autoCycleEnabled;
          portENTER_CRITICAL(&cmdMutex); uiBeepRequest = 10; portEXIT_CRITICAL(&cmdMutex);
          triggerToast(autoCycleEnabled ? "AUTO-CYCLE: ON" : "AUTO-CYCLE: OFF",
                       autoCycleEnabled ? COL_SAFE : COL_WARN);
        } else if (menuIndex == 2) {
          if (uiSync.overrideActive) {
            portENTER_CRITICAL(&cmdMutex); reqMuteDisable = true; uiBeepRequest = 10; portEXIT_CRITICAL(&cmdMutex);
            triggerOverlay("MUTE", "BUZZER RESUMED", "ALARM ACTIVE", NORMAL_DASH, COL_SAFE);
          } else {
            portENTER_CRITICAL(&cmdMutex); reqMuteEnable = true; uiBeepRequest = 10; portEXIT_CRITICAL(&cmdMutex);
            triggerOverlay("MUTE", "BUZZER MUTED", "CLOUD ALERTS ON", NORMAL_DASH, COL_YELLOW);
          }
        } else if (menuIndex == 3) {
          currentUI = CALIB_PANEL;
          modalEnterMs = now;
          portENTER_CRITICAL(&cmdMutex); uiBeepRequest = 10; portEXIT_CRITICAL(&cmdMutex);
        } else if (menuIndex == 4) {
          portENTER_CRITICAL(&cmdMutex); reqHealthReport = true; uiBeepRequest = 10; portEXIT_CRITICAL(&cmdMutex);
          triggerOverlay("HEALTH", "HEALTH REPORT", "QUEUED FOR CLOUD", NORMAL_DASH, COL_SAFE);
        } else if (menuIndex == 5) {
          portENTER_CRITICAL(&cmdMutex); reqFaultReport = true; uiBeepRequest = 10; portEXIT_CRITICAL(&cmdMutex);
          triggerOverlay("FAULT", "FAULT REPORT", "QUEUED FOR CLOUD", NORMAL_DASH, COL_WARN);
        } else if (menuIndex == 6) {
          portENTER_CRITICAL(&cmdMutex); if (reqFreshCount < 65535U) reqFreshCount++; uiBeepRequest = 2; portEXIT_CRITICAL(&cmdMutex);
          triggerOverlay("SYNC", "FRESH DATA", "REQUESTED", NORMAL_DASH, COL_CYAN);
        } else if (menuIndex == 7) {
          activeInfoPage = DP_EVENT_CLOUD; currentUI = INFO_SUBPAGE; modalEnterMs = now;
          portENTER_CRITICAL(&cmdMutex); uiBeepRequest = 12; portEXIT_CRITICAL(&cmdMutex);
        } else if (menuIndex == 8) {
          activeInfoPage = DP_SENSOR_STAT; currentUI = INFO_SUBPAGE; modalEnterMs = now;
          portENTER_CRITICAL(&cmdMutex); uiBeepRequest = 12; portEXIT_CRITICAL(&cmdMutex);
        } else if (menuIndex == 9) {
          activeInfoPage = DP_ABOUT; currentUI = INFO_SUBPAGE; modalEnterMs = now;
          portENTER_CRITICAL(&cmdMutex); uiBeepRequest = 12; portEXIT_CRITICAL(&cmdMutex);
        }
        uiDirty = true;
      }
    } else if (currentUI == INFO_SUBPAGE) {
      if (tapL || tapS) {
        currentUI = SETTINGS_MENU;
        modalEnterMs = now;
        portENTER_CRITICAL(&cmdMutex); uiBeepRequest = 8; portEXIT_CRITICAL(&cmdMutex);
        uiDirty = true;
      }
    } else if (currentUI == CALIB_PANEL) {
      if (tapL) {
        currentUI = NORMAL_DASH;
        lastPageSwitchTime = now;
        portENTER_CRITICAL(&cmdMutex); uiBeepRequest = 11; portEXIT_CRITICAL(&cmdMutex);
        uiDirty = true;
      } else if (tapS && uiPkt.sysCalibState == 0) {
        if (uiSync.calibQueueFull) {
          triggerOverlay("CALIB", "QUEUE FULL (8/8)", "CONNECT CAM SYNC", CALIB_PANEL, COL_WARN);
        } else if (uiPkt.nano_online) {
          portENTER_CRITICAL(&cmdMutex); reqCalibStart = true; uiBeepRequest = 2; portEXIT_CRITICAL(&cmdMutex);
        } else {
          triggerOverlay("CALIB", "START FAILED", "NANO OFFLINE", CALIB_PANEL, COL_DANG);
        }
        uiDirty = true;
      } else if (holdS && (uiPkt.sysCalibState == 1 || uiPkt.sysCalibState == 2)) {
        portENTER_CRITICAL(&cmdMutex); reqCalibCancel = true; uiBeepRequest = 7; portEXIT_CRITICAL(&cmdMutex);
        uiDirty = true;
      }
    } else {
      cycleCount = 0;
      cycleList[cycleCount++] = DP_OVERVIEW;
      if (uiPkt.systemFault) cycleList[cycleCount++] = DP_FAULT;
      cycleList[cycleCount++] = DP_CO;
      cycleList[cycleCount++] = DP_VOC;
      cycleList[cycleCount++] = DP_LPG;
      cycleList[cycleCount++] = DP_TH;
      cycleList[cycleCount++] = DP_SYS;
      if (showTrendsPage) {
        if (uiPkt.co_valid  && uiPkt.stateCO  == SAFE) cycleList[cycleCount++] = DP_TREND_CO;
        if (uiPkt.voc_valid && uiPkt.stateVOC == SAFE) cycleList[cycleCount++] = DP_TREND_VOC;
        if (uiPkt.lpg_valid && uiPkt.stateLPG == SAFE) cycleList[cycleCount++] = DP_TREND_LPG;
      }

      // Lock cycleIndex onto activeDashPage across dynamic fault/trend list rebuilds
      int foundIdx = -1;
      for (int i = 0; i < cycleCount; i++) {
        if (cycleList[i] == activeDashPage) { foundIdx = i; break; }
      }
      cycleIndex = (foundIdx >= 0) ? foundIdx : 0;

      if (tapL) {
        DashPage oldP = activeDashPage;
        int oldIdx = cycleIndex;
        cycleIndex = (cycleIndex == 0) ? (cycleCount - 1) : (cycleIndex - 1);
        activeDashPage = cycleList[cycleIndex];
        startDashSlide(oldP, oldIdx, -1, now);
        lastPageSwitchTime = now;
        portENTER_CRITICAL(&cmdMutex); uiBeepRequest = 8; portEXIT_CRITICAL(&cmdMutex);
        uiDirty = true;
      } else if (tapR) {
        DashPage oldP = activeDashPage;
        int oldIdx = cycleIndex;
        cycleIndex = (cycleIndex + 1) % cycleCount;
        activeDashPage = cycleList[cycleIndex];
        startDashSlide(oldP, oldIdx, +1, now);
        lastPageSwitchTime = now;
        portENTER_CRITICAL(&cmdMutex); uiBeepRequest = 8; portEXIT_CRITICAL(&cmdMutex);
        uiDirty = true;
      } else if (tapU) {
        autoCycleEnabled = !autoCycleEnabled;
        lastPageSwitchTime = now;
        portENTER_CRITICAL(&cmdMutex); uiBeepRequest = 10; portEXIT_CRITICAL(&cmdMutex);
        triggerToast(autoCycleEnabled ? "AUTO-CYCLE: ON" : "AUTO-CYCLE: PAUSED",
                     autoCycleEnabled ? COL_SAFE : COL_WARN);
        uiDirty = true;
      } else if (tapD) {
        portENTER_CRITICAL(&cmdMutex); if (reqFreshCount < 65535U) reqFreshCount++; uiBeepRequest = 2; portEXIT_CRITICAL(&cmdMutex);
        triggerToast("CLOUD SYNC REQUESTED", COL_CYAN);
        uiDirty = true;
      } else if (tapS) {
        currentUI = SETTINGS_MENU;
        modalEnterMs = now;
        menuAnimRow = (float)menuIndex;
        menuAnimScroll = (float)menuScroll;
        slideActive = false;
        portENTER_CRITICAL(&cmdMutex); uiBeepRequest = 9; portEXIT_CRITICAL(&cmdMutex);
        uiDirty = true;
      } else if (autoCycleEnabled && (now - lastPageSwitchTime >= PAGE_CYCLE_INTERVAL)) {
        DashPage oldP = activeDashPage;
        int oldIdx = cycleIndex;
        cycleIndex = (cycleIndex + 1) % cycleCount;
        activeDashPage = cycleList[cycleIndex];
        startDashSlide(oldP, oldIdx, +1, now);
        lastPageSwitchTime = now;
        uiDirty = true;
      }

      activeDashPage = cycleList[cycleIndex];
    }

    float menuLerp = clamp01(dtMs / 105.0f);
    menuAnimRow += ((float)menuIndex - menuAnimRow) * menuLerp;
    menuAnimScroll += ((float)menuScroll - menuAnimScroll) * menuLerp;
    if (fabsf((float)menuIndex - menuAnimRow) < 0.01f) menuAnimRow = (float)menuIndex;
    if (fabsf((float)menuScroll - menuAnimScroll) < 0.01f) menuAnimScroll = (float)menuScroll;

    if (slideActive && (now - slideStartMs >= SLIDE_DUR_MS)) {
      slideActive = false;
    }

    bool animating = slideActive ||
                     isToastActiveNow(now) ||
                     (now - modalEnterMs < MODAL_DUR_MS) ||
                     (currentUI == INFO_OVERLAY) ||
                     (currentUI == SETTINGS_MENU && (fabsf((float)menuIndex - menuAnimRow) > 0.01f || fabsf((float)menuScroll - menuAnimScroll) > 0.01f)) ||
                     isDangerLocked ||
                     (muteHoldFrac > 0.01f) ||
                     (calHoldFrac > 0.01f);

    unsigned long renderInterval = canvas.ok() ? (animating ? 33UL : 50UL) : 500UL;
    if (uiDirty || (now - lastRenderMs >= renderInterval)) {
      if (canvas.ok()) {
        GraphBounds gbCO  = computeGraphBounds(histCO,  histCount, histHead, 10.0f);
        GraphBounds gbVOC = computeGraphBounds(histVOC, histCount, histHead, 50.0f);
        GraphBounds gbLPG = computeGraphBounds(histLPG, histCount, histHead, 100.0f);

        float autoProgFrac = (currentUI == NORMAL_DASH && autoCycleEnabled && uiSync.warmedUp && !isDangerLocked)
          ? clamp01((float)(now - lastPageSwitchTime) / (float)PAGE_CYCLE_INTERVAL)
          : -1.0f;

        for (int16_t by = 0; by < 240; by += BandCanvas::BAND_H) {
          canvas.setBand(by);
          renderFrame(canvas, currentUI, activeDashPage, activeInfoPage,
                      uiPkt, camStat, uiSync, autoCycleEnabled, autoProgFrac, showTrendsPage,
                      menuIndex, menuScroll, warmupPreview, isDangerLocked,
                      muteHoldFrac, calHoldFrac, cycleCount, cycleIndex, gbCO, gbVOC, gbLPG, now);
          tft.drawRGBBitmap(0, by, canvas.buf, BandCanvas::W, BandCanvas::BAND_H);
          sampleAllTouchBtns();
        }
      } else {
        drawDirectFallback(tft, uiPkt, isDangerLocked);
      }
      lastRenderMs = millis();
      uiDirty = false;
    }

    vTaskDelay((animating ? 8 : 14) / portTICK_PERIOD_MS);
  }
}

void setup() {
  esp_log_level_set("*", ESP_LOG_NONE);
  Serial.setDebugOutput(false);
  Serial.setRxBufferSize(1024);
  Serial.begin(115200);
  gpio_set_pull_mode(GPIO_NUM_3, GPIO_PULLUP_ONLY);

  Serial1.setRxBufferSize(1024);
  Serial1.begin(115200, SERIAL_8N1, 23, 22);
  gpio_set_pull_mode(GPIO_NUM_23, GPIO_PULLUP_ONLY);

  Serial2.setRxBufferSize(256);
  Serial2.begin(9600, SERIAL_8N1, 16, 17);
  gpio_set_pull_mode(GPIO_NUM_16, GPIO_PULLUP_ONLY);

  nanoTransfer.begin(Serial, false);
  camTransfer.begin(Serial1, false);
  pinMode(BUZZER_PIN, OUTPUT);
  digitalWrite(BUZZER_PIN, LOW);

  obcFlashReady = initObcLittleFsSafe();
  obcFlashHealthy = obcFlashReady;

  bootResetCause = rtc_get_reset_reason(0);
  if (bootResetCause == 1 || rtcMagic != DEV_RTC_MAGIC || devSessionID == 0 ||
      evHead >= EV_QUEUE_SIZE || evTail >= EV_QUEUE_SIZE ||
      urgHead >= URG_QUEUE_SIZE || urgTail >= URG_QUEUE_SIZE ||
      calibEvtCount > CALIB_EVT_CAP || ackedCalibHead >= CALIB_TX_HIST ||
      rtcCalibState > CALIB_CANCELLING ||
      (rtcCalibState != CALIB_IDLE && rtcActiveCalibTx == 0)) {
    rtcMagic = DEV_RTC_MAGIC;
    rtcWarmedUp = false;
    persistentUptimeMs = 0;
    devSequenceCounter = 0;
    syncRequestCounter = 0;
    rtcPendingFreshQueue = 0;
    rtcActiveSyncPending = false;
    rtcActiveSyncSavedToFlash = false;
    memset((void*)&rtcActiveSyncPacket, 0, sizeof(rtcActiveSyncPacket));
    eventSequenceCounter = 0;
    evHead = 0; evTail = 0;
    urgHead = 0; urgTail = 0;
    evLossLatched = false;
    qDropped = 0;
    thermalLatched = false;
    coDangerLatched = false;
    vocDangerLatched = false;
    lpgDangerLatched = false;
    rtcCalibState = CALIB_IDLE;
    rtcActiveCalibTx = 0;
    rtcCalibStartUptimeMs = 0;
    rtcCalibResult = 0;
    rtcCalibNotifySeq = 0;
    calibEvtCount = 0;
    memset(calibEvents, 0, sizeof(calibEvents));
    ackedCalibHead = 0;
    memset(ackedCalibTxs, 0, sizeof(ackedCalibTxs));
    urgFlashGen = 0;

    loadUrgentFromFlashPreserveIds();

    bootloader_random_enable();
    delay(2);
    uint32_t rnd = 0;
    for (uint8_t tries = 0; tries < 16; tries++) {
      rnd = (esp_random() ^ (esp_random() << 13) ^
             (uint32_t)esp_timer_get_time() ^ ((urgFlashGen + tries) * 2654435761UL)) & 0x7FFFFFFFUL;
      if (rnd != 0 && !isSessionUsedInRestoredQueues(rnd)) break;
    }
    bootloader_random_disable();
    while (rnd == 0 || isSessionUsedInRestoredQueues(rnd)) {
      rnd = (rnd + 1UL) & 0x7FFFFFFFUL;
    }
    devSessionID = rnd;
  } else {
    if (rtcActiveSyncPending && !isValidSyncPacketStruct(rtcActiveSyncPacket)) {
      rtcActiveSyncPending = false;
      rtcActiveSyncSavedToFlash = false;
      memset((void*)&rtcActiveSyncPacket, 0, sizeof(rtcActiveSyncPacket));
      if (obcFlashReady) {
        const char* paths[4] = {"/urg_obc.alt", "/urg_obc.tmp", "/urg_obc.bin", "/urg_obc.bak"};
        uint32_t bestSyncGen = 0;
        for (int i = 0; i < 4; i++) {
          if (LittleFS.exists(paths[i]) && tryReadObcFlashFile(paths[i], obcWorkStore)) {
            if (obcWorkStore.generation > bestSyncGen &&
                obcWorkStore.activeSyncPending == 1 &&
                isValidSyncPacketStruct(obcWorkStore.activeSyncPacket)) {
              bestSyncGen = obcWorkStore.generation;
              rtcActiveSyncPacket = obcWorkStore.activeSyncPacket;
              rtcActiveSyncPending = true;
              rtcActiveSyncSavedToFlash = (i == 2);
            }
          }
        }
      }
    }
    if (obcFlashReady) {
      const char* paths[4] = {"/urg_obc.alt", "/urg_obc.tmp", "/urg_obc.bin", "/urg_obc.bak"};
      for (int i = 0; i < 4; i++) {
        if (LittleFS.exists(paths[i]) && tryReadObcFlashFile(paths[i], obcWorkStore)) {
          if (obcWorkStore.generation > urgFlashGen) urgFlashGen = obcWorkStore.generation;
        }
      }
      if (!LittleFS.exists("/urg_obc.bin") && rtcActiveSyncPending) {
        rtcActiveSyncSavedToFlash = false;
      }
      urgFlashDirty = true;
    }
  }

  bool migratedAnyPkt = false;
  for (uint8_t i = urgHead; i != urgTail; i = (i + 1) % URG_QUEUE_SIZE) {
    if (urgentQueue[i].magic == PACKET_MAGIC && urgentQueue[i].version != PROTOCOL_VERSION &&
        urgentQueue[i].version >= 0x35 && urgentQueue[i].version <= PROTOCOL_VERSION) {
      urgentQueue[i].version = PROTOCOL_VERSION;
      migratedAnyPkt = true;
    }
  }
  for (uint8_t i = evHead; i != evTail; i = (i + 1) % EV_QUEUE_SIZE) {
    if (eventQueue[i].magic == PACKET_MAGIC && eventQueue[i].version != PROTOCOL_VERSION &&
        eventQueue[i].version >= 0x35 && eventQueue[i].version <= PROTOCOL_VERSION) {
      eventQueue[i].version = PROTOCOL_VERSION;
      migratedAnyPkt = true;
    }
  }
  for (uint8_t i = 0; i < calibEvtCount && i < CALIB_EVT_CAP; i++) {
    if (calibEvents[i].magic == PACKET_MAGIC && calibEvents[i].version != PROTOCOL_VERSION &&
        calibEvents[i].version >= 0x35 && calibEvents[i].version <= PROTOCOL_VERSION) {
      calibEvents[i].version = PROTOCOL_VERSION;
      migratedAnyPkt = true;
    }
  }
  if (rtcActiveSyncPending && rtcActiveSyncPacket.magic == PACKET_MAGIC &&
      rtcActiveSyncPacket.version != PROTOCOL_VERSION &&
      rtcActiveSyncPacket.version >= 0x35 && rtcActiveSyncPacket.version <= PROTOCOL_VERSION) {
    rtcActiveSyncPacket.version = PROTOCOL_VERSION;
    migratedAnyPkt = true;
  }
  if (migratedAnyPkt) {
    urgFlashDirty = true;
    urgFlashRetryBackoff = false;
    if (rtcActiveSyncPending) {
      rtcActiveSyncSavedToFlash = false;
      lastUrgFlashAttemptMs = millis();
      if (saveObcStoreToFlash()) {
        urgFlashDirty = false;
        obcFlashHealthy = true;
        rtcActiveSyncSavedToFlash = true;
      } else {
        urgFlashRetryBackoff = true;
        obcFlashHealthy = false;
      }
    }
  }

  sharedUiSync.warmedUp = rtcWarmedUp;
  sharedUiSync.coReady = (persistentUptimeMs >= CO_SETTLE_DURATION || rtcWarmedUp);
  sharedUiSync.flashHealthy = obcFlashHealthy;
  sysData.magic = PACKET_MAGIC;
  sysData.version = PROTOCOL_VERSION;
  sysData.fwVersion = FIRMWARE_VERSION;
  sysData.devSessionID = devSessionID;
  sysData.co = -1.0f;
  sysData.voc = -1.0f;
  sysData.lpg = -1.0f;
  sysData.temp = -1.0f;
  sysData.hum = -1.0f;
  sysData.stateCO = INVALID;
  sysData.stateVOC = INVALID;
  sysData.stateLPG = INVALID;
  sysData.trendCO = TREND_INVALID;
  sysData.trendVOC = TREND_INVALID;
  sysData.trendLPG = TREND_INVALID;

  esp_task_wdt_init(15, true);
  xTaskCreatePinnedToCore(core0Task, "Logic", 12288, NULL, 1, NULL, 0);
  xTaskCreatePinnedToCore(core1Task, "UI",    12288, NULL, 1, NULL, 1);
}

void loop() {
  vTaskDelete(NULL);
}