#include <Arduino.h>
#include <WiFi.h>
#include <WiFiClientSecure.h>
#include <HTTPClient.h>
#include <SerialTransfer.h>
#include <esp_log.h>
#include <esp_task_wdt.h>
#include <esp_partition.h>
#include <esp_timer.h>
#include <driver/gpio.h>
#include <rom/rtc.h>
#include <bootloader_random.h>
#include "FS.h"
#include "SD_MMC.h"
#include "LittleFS.h"
#include "SharedData.h"
#include "secrets.h"
#include <time.h>
#include <sys/time.h>
#include <string.h>
#include <strings.h>
#include <ctype.h>
#include <math.h>
#include <stddef.h>

#define CAM_FLASH_LED_PIN 4

const char* ssid = WIFI_SSID;
const char* pass = WIFI_PASS;
const char* supabase_url = SUPABASE_URL;
const char* supabase_alert_url = SUPABASE_ALERT_URL;
const char* supabase_key = SUPABASE_KEY;

static char supabasePlainUrl[192] = "";
static char supabaseAlertPlainUrl[192] = "";
static char supabaseHttpHostUrl[128] = "";

extern const uint8_t x509_crt_bundle_start[] asm("_binary_data_cert_x509_crt_bundle_bin_start");

void uartTask(void * pvParameters);
void sdTask(void * pvParameters);
void networkTask(void * pvParameters);
void urgentNetTask(void * pvParameters);

SerialTransfer devTransfer;
SystemPacket liveData;
portMUX_TYPE dataMutex   = portMUX_INITIALIZER_UNLOCKED;
portMUX_TYPE statusMutex = portMUX_INITIALIZER_UNLOCKED;
SemaphoreHandle_t queueTxMutex = nullptr;
SemaphoreHandle_t tlsMutex     = nullptr;
bool littleFsReady = false;
volatile bool camFlashHealthy = false;
volatile bool flashNeedsRecoverySync = false;
uint8_t flashWriteFailStreak = 0;
volatile bool timeReady = false;
uint32_t bootHardwareEntropy = 0;

volatile bool wifiConnected = false;
volatile bool sdMounted = false;
volatile bool sdLogHealthy = false;
volatile bool sdEventHealthy = false;

volatile bool cloudOnline = false;
volatile bool cloudAlertFailed = false;
volatile bool cloudAlertOnline = false;
volatile bool cloudAlertEverSucceeded = false;
volatile bool cloudEverSucceeded = false;
volatile uint64_t lastCloudSuccessMs64 = 0;
volatile uint64_t lastAlertFailMs64 = 0;
volatile uint8_t alertFailStreak = 0;
volatile bool urgentRetryBackoffActive = false;
volatile uint8_t transportFailStreak = 0;

volatile bool usePlainAlertFallback = false;
volatile uint64_t plainAlertFallbackSince64 = 0;
volatile bool useInt4AlertClamped = false;

volatile uint32_t lastAckedEventSessionID = 0;
volatile uint32_t lastAckedEventSeq = 0;
volatile uint32_t lastAckedUrgentSessionID = 0;
volatile uint32_t lastAckedUrgentSeq = 0;

#define CAM_RTC_MAGIC 0x5AFE99AAUL
RTC_NOINIT_ATTR uint32_t camRtcMagic;

RTC_NOINIT_ATTR uint32_t lastAckedSyncSessionID;
RTC_NOINIT_ATTR uint32_t lastAckedSyncReqId;
RTC_NOINIT_ATTR uint32_t legacyPendingSyncCount;

RTC_NOINIT_ATTR uint32_t lastQueuedNormalSessionID;
RTC_NOINIT_ATTR uint32_t lastQueuedNormalSeq;
RTC_NOINIT_ATTR bool haveQueuedNormal;

RTC_NOINIT_ATTR uint32_t lastQueuedUrgentSessionID;
RTC_NOINIT_ATTR uint32_t lastQueuedUrgentSeq;
RTC_NOINIT_ATTR bool haveQueuedUrgent;

RTC_NOINIT_ATTR uint32_t lastWrittenNormalSessionID;
RTC_NOINIT_ATTR uint32_t lastWrittenNormalSeq;
RTC_NOINIT_ATTR bool haveWrittenNormal;

RTC_NOINIT_ATTR uint32_t lastWrittenUrgentSessionID;
RTC_NOINIT_ATTR uint32_t lastWrittenUrgentSeq;
RTC_NOINIT_ATTR bool haveWrittenUrgent;

struct SessionWatermark {
  uint32_t sessionID;
  uint32_t maxSeq;
  uint32_t lastTick;
  bool used;
};
#define RECENT_ALERT_WM_SLOTS 8
#define RECENT_SD_WM_SLOTS    16
#define SD_PEND_CAP           16
#define SYNC_JOB_CAP          8

RTC_NOINIT_ATTR SessionWatermark recentUrgentWatermarks[RECENT_ALERT_WM_SLOTS];
RTC_NOINIT_ATTR uint32_t recentUrgentWmTick;
RTC_NOINIT_ATTR SessionWatermark recentNormalWatermarks[RECENT_ALERT_WM_SLOTS];
RTC_NOINIT_ATTR uint32_t recentNormalWmTick;
RTC_NOINIT_ATTR SessionWatermark recentSyncWatermarks[RECENT_ALERT_WM_SLOTS];
RTC_NOINIT_ATTR uint32_t recentSyncWmTick;
RTC_NOINIT_ATTR SessionWatermark sdUrgentWatermarks[RECENT_SD_WM_SLOTS];
RTC_NOINIT_ATTR uint32_t sdUrgentWmTick;
RTC_NOINIT_ATTR SessionWatermark sdNormalWatermarks[RECENT_SD_WM_SLOTS];
RTC_NOINIT_ATTR uint32_t sdNormalWmTick;

RTC_NOINIT_ATTR uint8_t sdRotState; // 0=IDLE, 1=SHIFT, 2=GAP_CLEAN, 3=COMMIT
RTC_NOINIT_ATTR int rotStep;
RTC_NOINIT_ATTR uint8_t rotFile; // 0=log, 1=events
RTC_NOINIT_ATTR int pendingGap;
RTC_NOINIT_ATTR long pendingTargetEpochDay;
RTC_NOINIT_ATTR uint32_t currentCardID;
RTC_NOINIT_ATTR uint32_t offlineRotElapsedMs;

volatile uint64_t lastDevRx64 = 0;
volatile bool devLinkLive = false;
volatile bool haveDevSession = false;
volatile uint32_t lastDevSessionID = 0xFFFFFFFF;
volatile uint32_t lastDevSequenceID = 0;
uint32_t lastPostedUptime = 0;
uint32_t lastPostedSessionID = 0xFFFFFFFF;

struct AlertJob {
  uint32_t sessionID;
  uint32_t eventSequence;
  uint32_t uptimeMs;
  uint16_t eventCode;
  float co, voc, lpg;
  bool serverAccepted;
};

#define ALERT_QUEUE_SIZE 33
#define ALERT_NORMAL_CAP 24
RTC_NOINIT_ATTR AlertJob alertQueue[ALERT_QUEUE_SIZE];
RTC_NOINIT_ATTR uint8_t alertHead;
RTC_NOINIT_ATTR uint8_t alertTail;

struct SdPendingEvent {
  uint32_t sessionID;
  uint32_t eventSequence;
  uint32_t uptimeMs;
  uint16_t eventCode;
  bool isOverridden;
};
RTC_NOINIT_ATTR uint8_t sdPendCount;
RTC_NOINIT_ATTR SdPendingEvent sdPendQueue[SD_PEND_CAP];

struct SyncJob {
  uint32_t sessionID;
  uint32_t syncRequestId;
  uint64_t rxMs64;
  uint32_t rxEpochSec;
  uint32_t basePriorAgeMs;
  uint32_t rtcLastKnownAgeMs;
  bool rxValidThisBoot;
  bool serverAccepted;
  SystemPacket pkt;
};
RTC_NOINIT_ATTR uint8_t syncJobCount;
RTC_NOINIT_ATTR SyncJob syncJobQueue[SYNC_JOB_CAP];

struct SdMailboxItem {
  bool pending;
  bool alertOk;
  EventPacket pkt;
};
SdMailboxItem sdUrgMailbox  = {false, false, {}};
SdMailboxItem sdNormMailbox = {false, false, {}};

volatile bool sdHeadersAndWmReady = false;
unsigned long lastSdPendFlashRetryMs = 0;
bool sdPendFlashRetryBackoff = false;

uint32_t alertStoreGen = 0;
char protectedAlertPath[20] = "";
#define FLASH_ALERT_MAGIC_V1 0x5AFEFA13UL
#define FLASH_ALERT_MAGIC_V2 0x5AFEFA14UL
#define FLASH_ALERT_MAGIC_V3 0x5AFEFA15UL
#define FLASH_ALERT_MAGIC_V4 0x5AFEFA16UL
#define FLASH_ALERT_MAGIC_V5 0x5AFEFA18UL
#define FLASH_ALERT_MAGIC    0x5AFEFA19UL
#pragma pack(push, 1)
struct FlashAlertRecord {
  uint32_t sessionID;
  uint32_t eventSequence;
  uint32_t uptimeMs;
  uint16_t eventCode;
  float co, voc, lpg;
};
struct FlashSessionWm {
  uint32_t sessionID;
  uint32_t maxSeq;
};
struct FlashSdPendRecord {
  uint32_t sessionID;
  uint32_t eventSequence;
  uint32_t uptimeMs;
  uint16_t eventCode;
  uint8_t isOverridden;
};
struct FlashSyncJobRecordV5 {
  uint32_t sessionID;
  uint32_t syncRequestId;
  uint32_t rxEpochSec;
  SystemPacket pkt;
};
struct FlashSyncJobRecord {
  uint32_t sessionID;
  uint32_t syncRequestId;
  uint32_t rxEpochSec;
  uint32_t priorAgeMs;
  SystemPacket pkt;
};
struct FlashAlertStoreV1 {
  uint32_t magic;
  uint32_t generation;
  uint32_t queuedNormSess;
  uint32_t queuedNormSeq;
  uint32_t queuedUrgSess;
  uint32_t queuedUrgSeq;
  uint8_t  haveQNorm;
  uint8_t  haveQUrg;
  uint8_t  count;
  FlashAlertRecord items[32];
  uint32_t checksum;
};
struct FlashAlertStoreV2 {
  uint32_t magic;
  uint32_t generation;
  uint32_t queuedNormSess;
  uint32_t queuedNormSeq;
  uint32_t queuedUrgSess;
  uint32_t queuedUrgSeq;
  uint8_t  haveQNorm;
  uint8_t  haveQUrg;
  uint8_t  count;
  FlashAlertRecord items[32];
  FlashSessionWm recentUrg[RECENT_ALERT_WM_SLOTS];
  uint32_t checksum;
};
struct FlashAlertStoreV3 {
  uint32_t magic;
  uint32_t generation;
  uint32_t queuedNormSess;
  uint32_t queuedNormSeq;
  uint32_t queuedUrgSess;
  uint32_t queuedUrgSeq;
  uint8_t  haveQNorm;
  uint8_t  haveQUrg;
  uint8_t  count;
  FlashAlertRecord items[32];
  FlashSessionWm recentUrg[RECENT_ALERT_WM_SLOTS];
  uint8_t sdPendCount;
  FlashSdPendRecord sdPend[SD_PEND_CAP];
  uint32_t checksum;
};
struct FlashAlertStoreV4 {
  uint32_t magic;
  uint32_t generation;
  uint32_t queuedNormSess;
  uint32_t queuedNormSeq;
  uint32_t queuedUrgSess;
  uint32_t queuedUrgSeq;
  uint8_t  haveQNorm;
  uint8_t  haveQUrg;
  uint8_t  count;
  FlashAlertRecord items[32];
  FlashSessionWm recentUrg[RECENT_ALERT_WM_SLOTS];
  uint8_t sdPendCount;
  FlashSdPendRecord sdPend[SD_PEND_CAP];
  uint32_t syncDevSess;
  uint32_t lastSeenSyncReqId;
  uint32_t pendingForceSyncCount;
  uint32_t checksum;
};
struct FlashAlertStoreV5 {
  uint32_t magic;
  uint32_t generation;
  uint32_t queuedNormSess;
  uint32_t queuedNormSeq;
  uint32_t queuedUrgSess;
  uint32_t queuedUrgSeq;
  uint8_t  haveQNorm;
  uint8_t  haveQUrg;
  uint8_t  count;
  FlashAlertRecord items[32];
  FlashSessionWm recentUrg[RECENT_ALERT_WM_SLOTS];
  FlashSessionWm recentNorm[RECENT_ALERT_WM_SLOTS];
  FlashSessionWm recentSync[RECENT_ALERT_WM_SLOTS];
  uint8_t sdPendCount;
  FlashSdPendRecord sdPend[SD_PEND_CAP];
  uint32_t lastAckedSyncSessionID;
  uint32_t lastAckedSyncReqId;
  uint32_t legacyPendingSyncCount;
  uint8_t syncJobCount;
  FlashSyncJobRecordV5 syncJobs[SYNC_JOB_CAP];
  uint32_t checksum;
};
struct FlashAlertStore {
  uint32_t magic;
  uint32_t generation;
  uint32_t queuedNormSess;
  uint32_t queuedNormSeq;
  uint32_t queuedUrgSess;
  uint32_t queuedUrgSeq;
  uint8_t  haveQNorm;
  uint8_t  haveQUrg;
  uint8_t  count;
  FlashAlertRecord items[32];
  FlashSessionWm recentUrg[RECENT_ALERT_WM_SLOTS];
  FlashSessionWm recentNorm[RECENT_ALERT_WM_SLOTS];
  FlashSessionWm recentSync[RECENT_ALERT_WM_SLOTS];
  uint8_t sdPendCount;
  FlashSdPendRecord sdPend[SD_PEND_CAP];
  uint32_t lastAckedSyncSessionID;
  uint32_t lastAckedSyncReqId;
  uint32_t legacyPendingSyncCount;
  uint8_t syncJobCount;
  FlashSyncJobRecord syncJobs[SYNC_JOB_CAP];
  uint32_t checksum;
};
#pragma pack(pop)

static FlashAlertStore flashWorkStore;
static FlashAlertStore flashBestStore;
static FlashAlertStore flashReadbackStore;
static union {
  FlashAlertStoreV1 v1;
  FlashAlertStoreV2 v2;
  FlashAlertStoreV3 v3;
  FlashAlertStoreV4 v4;
  FlashAlertStoreV5 v5;
} flashLegacyBuf;

static char netTelPayloadBuf[1024];

static inline uint64_t monotonicMs64() {
  int64_t us = esp_timer_get_time();
  return (us > 0) ? (uint64_t)(us / 1000LL) : 0ULL;
}

static bool containsIgnoreCase(const char* hay, const char* needle) {
  if (!hay || !needle || !*needle) return false;
  size_t nLen = strlen(needle);
  for (const char* p = hay; *p; p++) {
    size_t i = 0;
    while (i < nLen && p[i] && tolower((unsigned char)p[i]) == tolower((unsigned char)needle[i])) {
      i++;
    }
    if (i == nLen) return true;
  }
  return false;
}

static void readBoundedHttpBody(HTTPClient &http, char* outBuf, size_t maxLen) {
  if (!outBuf || maxLen == 0) return;
  outBuf[0] = '\0';
  int expectedLen = http.getSize();
  if (expectedLen == 0) return;
  WiFiClient *stream = http.getStreamPtr();
  if (!stream) return;
  unsigned long startMs = millis();
  size_t pos = 0;
  size_t limit = maxLen - 1;
  if (expectedLen > 0 && (size_t)expectedLen < limit) limit = (size_t)expectedLen;
  while (pos < limit && (millis() - startMs < 250UL)) {
    while (stream->available() && pos < limit) {
      int c = stream->read();
      if (c >= 0) outBuf[pos++] = (char)c;
    }
    if (pos >= limit) break;
    if (!stream->connected() && !stream->available()) break;
    vTaskDelay(2 / portTICK_PERIOD_MS);
  }
  outBuf[pos] = '\0';
}

static void addSupabaseAuthHeaders(HTTPClient &http) {
  http.addHeader("apikey", supabase_key);
  if (strncmp(supabase_key, "eyJ", 3) == 0) {
    char authBuf[640];
    int n = snprintf(authBuf, sizeof(authBuf), "Bearer %s", supabase_key);
    if (n > 0 && n < (int)sizeof(authBuf)) {
      http.addHeader("Authorization", authBuf);
    }
  }
}

static bool isBodyDuplicateSuccess(const char* body) {
  if (!body || !*body) return false;
  return (containsIgnoreCase(body, "23505") ||
          containsIgnoreCase(body, "duplicate key") ||
          containsIgnoreCase(body, "duplicate event") ||
          containsIgnoreCase(body, "duplicate alert") ||
          containsIgnoreCase(body, "duplicate entry") ||
          containsIgnoreCase(body, "duplicate row") ||
          containsIgnoreCase(body, "already exists") ||
          containsIgnoreCase(body, "already processed") ||
          containsIgnoreCase(body, "already recorded") ||
          containsIgnoreCase(body, "already sent"));
}

static unsigned long nextBackoffMs(unsigned long currentMs, unsigned long baseMs, unsigned long maxMs, bool retryWait) {
  if (!retryWait) return baseMs;
  unsigned long doubled = currentMs * 2UL;
  if (doubled < baseMs) return baseMs;
  return (doubled > maxMs) ? maxMs : doubled;
}

static void removeLittleFsIfExists(const char* path) {
  if (LittleFS.exists(path)) LittleFS.remove(path);
}

static bool removeSdIfExists(const char* path) {
  if (!SD_MMC.exists(path)) return true;
  if (!SD_MMC.remove(path)) return false;
  return !SD_MMC.exists(path);
}

static bool isSessionSeqCovered(const SessionWatermark *tbl, uint8_t slots, uint32_t sess, uint32_t seq) {
  for (uint8_t i = 0; i < slots; i++) {
    if (tbl[i].used && tbl[i].sessionID == sess && seq <= tbl[i].maxSeq) return true;
  }
  return false;
}

static bool getSessionMaxSeq(const SessionWatermark *tbl, uint8_t slots, uint32_t sess, uint32_t &outMaxSeq) {
  for (uint8_t i = 0; i < slots; i++) {
    if (tbl[i].used && tbl[i].sessionID == sess) {
      outMaxSeq = tbl[i].maxSeq;
      return true;
    }
  }
  return false;
}

static void recordSessionSeq(SessionWatermark *tbl, uint8_t slots, uint32_t &tickCounter, uint32_t sess, uint32_t seq) {
  if (sess == 0 || seq == 0) return;
  if (++tickCounter == 0) {
    for (uint8_t i = 0; i < slots; i++) tbl[i].lastTick = 0;
    tickCounter = 1;
  }
  uint8_t freeIdx = slots;
  uint8_t lruIdx = 0;
  uint32_t minTick = 0xFFFFFFFFUL;
  for (uint8_t i = 0; i < slots; i++) {
    if (tbl[i].used && tbl[i].sessionID == sess) {
      if (seq > tbl[i].maxSeq) tbl[i].maxSeq = seq;
      tbl[i].lastTick = tickCounter;
      return;
    }
    if (!tbl[i].used && freeIdx == slots) freeIdx = i;
    if (tbl[i].used && tbl[i].lastTick <= minTick) {
      minTick = tbl[i].lastTick;
      lruIdx = i;
    }
  }
  uint8_t target = (freeIdx < slots) ? freeIdx : lruIdx;
  tbl[target].sessionID = sess;
  tbl[target].maxSeq = seq;
  tbl[target].lastTick = tickCounter;
  tbl[target].used = true;
}

template <typename T>
static uint32_t computeGenericCrc(const T &st) {
  const uint8_t *p = (const uint8_t*)&st;
  uint32_t h = 2166136261UL;
  for (size_t i = 0; i < offsetof(T, checksum); i++) {
    h ^= p[i];
    h *= 16777619UL;
  }
  return h;
}

static bool isCamLittleFsPartitionBlank() {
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
    if ((checked & 0xFFFFU) == 0) delay(1);
  }
  return true;
}

static bool initCamLittleFsSafe() {
  if (LittleFS.begin(false)) return true;
  if (!isCamLittleFsPartitionBlank()) return false;
  return LittleFS.begin(true);
}

static bool tryReadFlashAlertFile(const char* path, FlashAlertStore &outSt, bool *outMigrated = nullptr) {
  if (outMigrated) *outMigrated = false;
  File f = LittleFS.open(path, FILE_READ);
  if (!f) return false;
  size_t sz = f.size();
  if (sz == sizeof(FlashAlertStore)) {
    size_t r = f.read((uint8_t*)&outSt, sizeof(FlashAlertStore));
    f.close();
    return (r == sizeof(FlashAlertStore) &&
            outSt.magic == FLASH_ALERT_MAGIC &&
            outSt.generation > 0 &&
            outSt.count <= 32 &&
            outSt.sdPendCount <= SD_PEND_CAP &&
            outSt.syncJobCount <= SYNC_JOB_CAP &&
            outSt.checksum == computeGenericCrc(outSt));
  }
  if (sz == sizeof(FlashAlertStoreV5)) {
    size_t r = f.read((uint8_t*)&flashLegacyBuf.v5, sizeof(FlashAlertStoreV5));
    f.close();
    if (r == sizeof(FlashAlertStoreV5) &&
        flashLegacyBuf.v5.magic == FLASH_ALERT_MAGIC_V5 &&
        flashLegacyBuf.v5.generation > 0 &&
        flashLegacyBuf.v5.count <= 32 &&
        flashLegacyBuf.v5.sdPendCount <= SD_PEND_CAP &&
        flashLegacyBuf.v5.syncJobCount <= SYNC_JOB_CAP &&
        flashLegacyBuf.v5.checksum == computeGenericCrc(flashLegacyBuf.v5)) {
      memset(&outSt, 0, sizeof(outSt));
      outSt.magic = FLASH_ALERT_MAGIC;
      outSt.generation = flashLegacyBuf.v5.generation;
      outSt.queuedNormSess = flashLegacyBuf.v5.queuedNormSess;
      outSt.queuedNormSeq = flashLegacyBuf.v5.queuedNormSeq;
      outSt.queuedUrgSess = flashLegacyBuf.v5.queuedUrgSess;
      outSt.queuedUrgSeq = flashLegacyBuf.v5.queuedUrgSeq;
      outSt.haveQNorm = flashLegacyBuf.v5.haveQNorm;
      outSt.haveQUrg = flashLegacyBuf.v5.haveQUrg;
      outSt.count = flashLegacyBuf.v5.count;
      for (uint8_t i = 0; i < flashLegacyBuf.v5.count; i++) outSt.items[i] = flashLegacyBuf.v5.items[i];
      for (uint8_t i = 0; i < RECENT_ALERT_WM_SLOTS; i++) {
        outSt.recentUrg[i]  = flashLegacyBuf.v5.recentUrg[i];
        outSt.recentNorm[i] = flashLegacyBuf.v5.recentNorm[i];
        outSt.recentSync[i] = flashLegacyBuf.v5.recentSync[i];
      }
      outSt.sdPendCount = flashLegacyBuf.v5.sdPendCount;
      for (uint8_t i = 0; i < flashLegacyBuf.v5.sdPendCount; i++) outSt.sdPend[i] = flashLegacyBuf.v5.sdPend[i];
      outSt.lastAckedSyncSessionID = flashLegacyBuf.v5.lastAckedSyncSessionID;
      outSt.lastAckedSyncReqId     = flashLegacyBuf.v5.lastAckedSyncReqId;
      outSt.legacyPendingSyncCount = flashLegacyBuf.v5.legacyPendingSyncCount;
      outSt.syncJobCount           = flashLegacyBuf.v5.syncJobCount;
      for (uint8_t i = 0; i < flashLegacyBuf.v5.syncJobCount; i++) {
        outSt.syncJobs[i].sessionID     = flashLegacyBuf.v5.syncJobs[i].sessionID;
        outSt.syncJobs[i].syncRequestId = flashLegacyBuf.v5.syncJobs[i].syncRequestId;
        outSt.syncJobs[i].rxEpochSec    = flashLegacyBuf.v5.syncJobs[i].rxEpochSec;
        outSt.syncJobs[i].priorAgeMs    = 0;
        outSt.syncJobs[i].pkt           = flashLegacyBuf.v5.syncJobs[i].pkt;
      }
      if (outMigrated) *outMigrated = true;
      return true;
    }
    return false;
  }
  if (sz == sizeof(FlashAlertStoreV4)) {
    size_t r = f.read((uint8_t*)&flashLegacyBuf.v4, sizeof(FlashAlertStoreV4));
    f.close();
    if (r == sizeof(FlashAlertStoreV4) &&
        flashLegacyBuf.v4.magic == FLASH_ALERT_MAGIC_V4 &&
        flashLegacyBuf.v4.generation > 0 &&
        flashLegacyBuf.v4.count <= 32 &&
        flashLegacyBuf.v4.sdPendCount <= SD_PEND_CAP &&
        flashLegacyBuf.v4.checksum == computeGenericCrc(flashLegacyBuf.v4)) {
      memset(&outSt, 0, sizeof(outSt));
      outSt.magic = FLASH_ALERT_MAGIC;
      outSt.generation = flashLegacyBuf.v4.generation;
      outSt.queuedNormSess = flashLegacyBuf.v4.queuedNormSess;
      outSt.queuedNormSeq = flashLegacyBuf.v4.queuedNormSeq;
      outSt.queuedUrgSess = flashLegacyBuf.v4.queuedUrgSess;
      outSt.queuedUrgSeq = flashLegacyBuf.v4.queuedUrgSeq;
      outSt.haveQNorm = flashLegacyBuf.v4.haveQNorm;
      outSt.haveQUrg = flashLegacyBuf.v4.haveQUrg;
      outSt.count = flashLegacyBuf.v4.count;
      for (uint8_t i = 0; i < flashLegacyBuf.v4.count; i++) outSt.items[i] = flashLegacyBuf.v4.items[i];
      for (uint8_t i = 0; i < RECENT_ALERT_WM_SLOTS; i++) outSt.recentUrg[i] = flashLegacyBuf.v4.recentUrg[i];
      outSt.sdPendCount = flashLegacyBuf.v4.sdPendCount;
      for (uint8_t i = 0; i < flashLegacyBuf.v4.sdPendCount; i++) outSt.sdPend[i] = flashLegacyBuf.v4.sdPend[i];
      outSt.lastAckedSyncSessionID = flashLegacyBuf.v4.syncDevSess;
      outSt.lastAckedSyncReqId     = flashLegacyBuf.v4.lastSeenSyncReqId;
      outSt.legacyPendingSyncCount = flashLegacyBuf.v4.pendingForceSyncCount;
      if (outMigrated) *outMigrated = true;
      return true;
    }
    return false;
  }
  if (sz == sizeof(FlashAlertStoreV3)) {
    size_t r = f.read((uint8_t*)&flashLegacyBuf.v3, sizeof(FlashAlertStoreV3));
    f.close();
    if (r == sizeof(FlashAlertStoreV3) &&
        flashLegacyBuf.v3.magic == FLASH_ALERT_MAGIC_V3 &&
        flashLegacyBuf.v3.generation > 0 &&
        flashLegacyBuf.v3.count <= 32 &&
        flashLegacyBuf.v3.sdPendCount <= SD_PEND_CAP &&
        flashLegacyBuf.v3.checksum == computeGenericCrc(flashLegacyBuf.v3)) {
      memset(&outSt, 0, sizeof(outSt));
      outSt.magic = FLASH_ALERT_MAGIC;
      outSt.generation = flashLegacyBuf.v3.generation;
      outSt.queuedNormSess = flashLegacyBuf.v3.queuedNormSess;
      outSt.queuedNormSeq = flashLegacyBuf.v3.queuedNormSeq;
      outSt.queuedUrgSess = flashLegacyBuf.v3.queuedUrgSess;
      outSt.queuedUrgSeq = flashLegacyBuf.v3.queuedUrgSeq;
      outSt.haveQNorm = flashLegacyBuf.v3.haveQNorm;
      outSt.haveQUrg = flashLegacyBuf.v3.haveQUrg;
      outSt.count = flashLegacyBuf.v3.count;
      for (uint8_t i = 0; i < flashLegacyBuf.v3.count; i++) outSt.items[i] = flashLegacyBuf.v3.items[i];
      for (uint8_t i = 0; i < RECENT_ALERT_WM_SLOTS; i++) outSt.recentUrg[i] = flashLegacyBuf.v3.recentUrg[i];
      outSt.sdPendCount = flashLegacyBuf.v3.sdPendCount;
      for (uint8_t i = 0; i < flashLegacyBuf.v3.sdPendCount; i++) outSt.sdPend[i] = flashLegacyBuf.v3.sdPend[i];
      if (outMigrated) *outMigrated = true;
      return true;
    }
    return false;
  }
  if (sz == sizeof(FlashAlertStoreV2)) {
    size_t r = f.read((uint8_t*)&flashLegacyBuf.v2, sizeof(FlashAlertStoreV2));
    f.close();
    if (r == sizeof(FlashAlertStoreV2) &&
        flashLegacyBuf.v2.magic == FLASH_ALERT_MAGIC_V2 &&
        flashLegacyBuf.v2.generation > 0 &&
        flashLegacyBuf.v2.count <= 32 &&
        flashLegacyBuf.v2.checksum == computeGenericCrc(flashLegacyBuf.v2)) {
      memset(&outSt, 0, sizeof(outSt));
      outSt.magic = FLASH_ALERT_MAGIC;
      outSt.generation = flashLegacyBuf.v2.generation;
      outSt.queuedNormSess = flashLegacyBuf.v2.queuedNormSess;
      outSt.queuedNormSeq = flashLegacyBuf.v2.queuedNormSeq;
      outSt.queuedUrgSess = flashLegacyBuf.v2.queuedUrgSess;
      outSt.queuedUrgSeq = flashLegacyBuf.v2.queuedUrgSeq;
      outSt.haveQNorm = flashLegacyBuf.v2.haveQNorm;
      outSt.haveQUrg = flashLegacyBuf.v2.haveQUrg;
      outSt.count = flashLegacyBuf.v2.count;
      for (uint8_t i = 0; i < flashLegacyBuf.v2.count; i++) outSt.items[i] = flashLegacyBuf.v2.items[i];
      for (uint8_t i = 0; i < RECENT_ALERT_WM_SLOTS; i++) outSt.recentUrg[i] = flashLegacyBuf.v2.recentUrg[i];
      if (outMigrated) *outMigrated = true;
      return true;
    }
    return false;
  }
  if (sz == sizeof(FlashAlertStoreV1)) {
    size_t r = f.read((uint8_t*)&flashLegacyBuf.v1, sizeof(FlashAlertStoreV1));
    f.close();
    if (r == sizeof(FlashAlertStoreV1) &&
        flashLegacyBuf.v1.magic == FLASH_ALERT_MAGIC_V1 &&
        flashLegacyBuf.v1.generation > 0 &&
        flashLegacyBuf.v1.count <= 32 &&
        flashLegacyBuf.v1.checksum == computeGenericCrc(flashLegacyBuf.v1)) {
      memset(&outSt, 0, sizeof(outSt));
      outSt.magic = FLASH_ALERT_MAGIC;
      outSt.generation = flashLegacyBuf.v1.generation;
      outSt.queuedNormSess = flashLegacyBuf.v1.queuedNormSess;
      outSt.queuedNormSeq = flashLegacyBuf.v1.queuedNormSeq;
      outSt.queuedUrgSess = flashLegacyBuf.v1.queuedUrgSess;
      outSt.queuedUrgSeq = flashLegacyBuf.v1.queuedUrgSeq;
      outSt.haveQNorm = flashLegacyBuf.v1.haveQNorm;
      outSt.haveQUrg = flashLegacyBuf.v1.haveQUrg;
      outSt.count = flashLegacyBuf.v1.count;
      for (uint8_t i = 0; i < flashLegacyBuf.v1.count; i++) outSt.items[i] = flashLegacyBuf.v1.items[i];
      if (flashLegacyBuf.v1.haveQUrg && flashLegacyBuf.v1.queuedUrgSess != 0) {
        outSt.recentUrg[0].sessionID = flashLegacyBuf.v1.queuedUrgSess;
        outSt.recentUrg[0].maxSeq = flashLegacyBuf.v1.queuedUrgSeq;
      }
      if (outMigrated) *outMigrated = true;
      return true;
    }
    return false;
  }
  f.close();
  return false;
}

static void exportWmsOrdered(const SessionWatermark *src, FlashSessionWm *dst) {
  memset(dst, 0, sizeof(FlashSessionWm) * RECENT_ALERT_WM_SLOTS);
  uint8_t idxs[RECENT_ALERT_WM_SLOTS];
  uint8_t n = 0;
  for (uint8_t i = 0; i < RECENT_ALERT_WM_SLOTS; i++) {
    if (src[i].used && src[i].sessionID != 0) idxs[n++] = i;
  }
  for (uint8_t i = 1; i < n; i++) {
    uint8_t key = idxs[i];
    int j = (int)i - 1;
    while (j >= 0 && src[idxs[j]].lastTick > src[key].lastTick) {
      idxs[j + 1] = idxs[j];
      j--;
    }
    idxs[j + 1] = key;
  }
  for (uint8_t k = 0; k < n; k++) {
    dst[k].sessionID = src[idxs[k]].sessionID;
    dst[k].maxSeq    = src[idxs[k]].maxSeq;
  }
}

static void appendWmToFlashArray(FlashSessionWm *arr, uint32_t sess, uint32_t seq) {
  if (sess == 0 || seq == 0) return;
  for (uint8_t k = 0; k < RECENT_ALERT_WM_SLOTS; k++) {
    if (arr[k].sessionID == sess) {
      if (seq > arr[k].maxSeq) arr[k].maxSeq = seq;
      return;
    }
  }
  for (uint8_t k = 0; k < RECENT_ALERT_WM_SLOTS; k++) {
    if (arr[k].sessionID == 0) {
      arr[k].sessionID = sess;
      arr[k].maxSeq = seq;
      return;
    }
  }
  for (uint8_t k = 1; k < RECENT_ALERT_WM_SLOTS; k++) arr[k - 1] = arr[k];
  arr[RECENT_ALERT_WM_SLOTS - 1].sessionID = sess;
  arr[RECENT_ALERT_WM_SLOTS - 1].maxSeq = seq;
}

static void populateFlashStoreLocked(FlashAlertStore &st) {
  memset(&st, 0, sizeof(st));
  st.queuedNormSess = lastQueuedNormalSessionID;
  st.queuedNormSeq  = lastQueuedNormalSeq;
  st.haveQNorm      = haveQueuedNormal ? 1 : 0;
  st.queuedUrgSess  = lastQueuedUrgentSessionID;
  st.queuedUrgSeq   = lastQueuedUrgentSeq;
  st.haveQUrg       = haveQueuedUrgent ? 1 : 0;
  exportWmsOrdered(recentUrgentWatermarks, st.recentUrg);
  exportWmsOrdered(recentNormalWatermarks, st.recentNorm);
  exportWmsOrdered(recentSyncWatermarks,   st.recentSync);

  uint8_t cnt = 0;
  for (uint8_t i = alertHead; i != alertTail && cnt < 32; i = (i + 1) % ALERT_QUEUE_SIZE) {
    if (alertQueue[i].serverAccepted) continue;
    st.items[cnt].sessionID     = alertQueue[i].sessionID;
    st.items[cnt].eventSequence = alertQueue[i].eventSequence;
    st.items[cnt].uptimeMs      = alertQueue[i].uptimeMs;
    st.items[cnt].eventCode     = alertQueue[i].eventCode;
    st.items[cnt].co            = alertQueue[i].co;
    st.items[cnt].voc           = alertQueue[i].voc;
    st.items[cnt].lpg           = alertQueue[i].lpg;
    cnt++;
  }
  st.count = cnt;

  st.sdPendCount = (sdPendCount <= SD_PEND_CAP) ? sdPendCount : SD_PEND_CAP;
  for (uint8_t i = 0; i < st.sdPendCount; i++) {
    st.sdPend[i].sessionID     = sdPendQueue[i].sessionID;
    st.sdPend[i].eventSequence = sdPendQueue[i].eventSequence;
    st.sdPend[i].uptimeMs      = sdPendQueue[i].uptimeMs;
    st.sdPend[i].eventCode     = sdPendQueue[i].eventCode;
    st.sdPend[i].isOverridden  = sdPendQueue[i].isOverridden ? 1 : 0;
  }

  st.lastAckedSyncSessionID = lastAckedSyncSessionID;
  st.lastAckedSyncReqId     = lastAckedSyncReqId;
  st.legacyPendingSyncCount = legacyPendingSyncCount;
  uint8_t sCnt = 0;
  for (uint8_t i = 0; i < syncJobCount && i < SYNC_JOB_CAP; i++) {
    if (syncJobQueue[i].serverAccepted) continue;
    st.syncJobs[sCnt].sessionID     = syncJobQueue[i].sessionID;
    st.syncJobs[sCnt].syncRequestId = syncJobQueue[i].syncRequestId;
    st.syncJobs[sCnt].rxEpochSec    = syncJobQueue[i].rxEpochSec;
    st.syncJobs[sCnt].priorAgeMs    = syncJobQueue[i].rtcLastKnownAgeMs;
    st.syncJobs[sCnt].pkt           = syncJobQueue[i].pkt;
    sCnt++;
  }
  st.syncJobCount = sCnt;
}

static void compactAcceptedQueuesLocked() {
  static AlertJob compactedAlerts[ALERT_QUEUE_SIZE];
  uint8_t newTail = 0;
  for (uint8_t i = alertHead; i != alertTail; i = (i + 1) % ALERT_QUEUE_SIZE) {
    if (!alertQueue[i].serverAccepted) {
      compactedAlerts[newTail++] = alertQueue[i];
    }
  }
  for (uint8_t k = 0; k < newTail; k++) alertQueue[k] = compactedAlerts[k];
  alertHead = 0;
  alertTail = newTail;

  static SyncJob compactedSyncs[SYNC_JOB_CAP];
  uint8_t newSyncCnt = 0;
  for (uint8_t i = 0; i < syncJobCount && i < SYNC_JOB_CAP; i++) {
    if (!syncJobQueue[i].serverAccepted) {
      compactedSyncs[newSyncCnt++] = syncJobQueue[i];
    }
  }
  for (uint8_t k = 0; k < newSyncCnt; k++) syncJobQueue[k] = compactedSyncs[k];
  syncJobCount = newSyncCnt;
}

static bool writeFlashAlertRaw(FlashAlertStore &st, uint32_t targetGen) {
  if (!littleFsReady) {
    if (flashWriteFailStreak < 255) flashWriteFailStreak++;
    return false;
  }

  const char* stagePath = (strcmp(protectedAlertPath, "/alerts.tmp") == 0) ? "/alerts.alt" : "/alerts.tmp";

  size_t total = LittleFS.totalBytes();
  size_t used  = LittleFS.usedBytes();
  size_t freeB = (total >= used) ? (total - used) : 0;
  if (freeB < sizeof(FlashAlertStore) + 4096) {
    removeLittleFsIfExists(stagePath);
    total = LittleFS.totalBytes();
    used  = LittleFS.usedBytes();
    freeB = (total >= used) ? (total - used) : 0;
    if (freeB < sizeof(FlashAlertStore) + 4096) {
      if (flashWriteFailStreak < 255) flashWriteFailStreak++;
      return false;
    }
  }

  st.magic = FLASH_ALERT_MAGIC;
  st.generation = targetGen;
  st.checksum = computeGenericCrc(st);

  removeLittleFsIfExists(stagePath);
  File f = LittleFS.open(stagePath, FILE_WRITE);
  if (!f) {
    if (flashWriteFailStreak < 255) flashWriteFailStreak++;
    return false;
  }
  size_t w = f.write((const uint8_t*)&st, sizeof(FlashAlertStore));
  f.flush();
  f.close();

  if (w != sizeof(FlashAlertStore) || !tryReadFlashAlertFile(stagePath, flashReadbackStore) || flashReadbackStore.generation != targetGen) {
    if (flashWriteFailStreak < 255) flashWriteFailStreak++;
    return false;
  }

  if (strcmp(protectedAlertPath, "/alerts.bak") != 0) {
    removeLittleFsIfExists("/alerts.bak");
    if (LittleFS.exists("/alerts.bin")) LittleFS.rename("/alerts.bin", "/alerts.bak");
  } else {
    removeLittleFsIfExists("/alerts.bin");
  }

  if (LittleFS.rename(stagePath, "/alerts.bin")) {
    alertStoreGen = targetGen;
    protectedAlertPath[0] = '\0';
    removeLittleFsIfExists("/alerts.bak");
    removeLittleFsIfExists("/alerts.tmp");
    removeLittleFsIfExists("/alerts.alt");
    flashWriteFailStreak = 0;
    return true;
  }
  if (strcmp(protectedAlertPath, "/alerts.bak") != 0 && LittleFS.exists("/alerts.bak")) {
    LittleFS.rename("/alerts.bak", "/alerts.bin");
  }
  if (flashWriteFailStreak < 255) flashWriteFailStreak++;
  return false;
}

static void loadAlertsFromFlash(bool wasColdRtcInit) {
  if (!littleFsReady) {
    if (!wasColdRtcInit) {
      portENTER_CRITICAL(&statusMutex);
      for (uint8_t i = 0; i < syncJobCount && i < SYNC_JOB_CAP; i++) {
        syncJobQueue[i].basePriorAgeMs = syncJobQueue[i].rtcLastKnownAgeMs;
        syncJobQueue[i].rxMs64 = 0;
        syncJobQueue[i].rxValidThisBoot = false;
        syncJobQueue[i].serverAccepted = false;
      }
      if (alertHead != alertTail || sdPendCount > 0 || syncJobCount > 0 ||
          lastAckedSyncReqId != 0 || legacyPendingSyncCount > 0) {
        flashNeedsRecoverySync = true;
      }
      portEXIT_CRITICAL(&statusMutex);
    }
    camFlashHealthy = false;
    return;
  }

  const char* paths[4] = {"/alerts.alt", "/alerts.tmp", "/alerts.bin", "/alerts.bak"};
  bool anyExists = false;
  bool found = false;
  bool bestWasMigrated = false;
  int bestIdx = -1;

  for (int i = 0; i < 4; i++) {
    bool wasMig = false;
    if (LittleFS.exists(paths[i])) {
      anyExists = true;
      if (tryReadFlashAlertFile(paths[i], flashWorkStore, &wasMig)) {
        if (!found || flashWorkStore.generation > flashBestStore.generation) {
          flashBestStore = flashWorkStore;
          found = true;
          bestWasMigrated = wasMig;
          bestIdx = i;
        }
      }
    }
  }
  if (!found) {
    bool hasRtcState = false;
    if (!wasColdRtcInit) {
      portENTER_CRITICAL(&statusMutex);
      for (uint8_t i = 0; i < syncJobCount && i < SYNC_JOB_CAP; i++) {
        syncJobQueue[i].basePriorAgeMs = syncJobQueue[i].rtcLastKnownAgeMs;
        syncJobQueue[i].rxMs64 = 0;
        syncJobQueue[i].rxValidThisBoot = false;
        syncJobQueue[i].serverAccepted = false;
      }
      hasRtcState = (alertHead != alertTail || sdPendCount > 0 || syncJobCount > 0 ||
                     lastAckedSyncReqId != 0 || legacyPendingSyncCount > 0 ||
                     haveQueuedNormal || haveQueuedUrgent);
      if (hasRtcState) flashNeedsRecoverySync = true;
      portEXIT_CRITICAL(&statusMutex);
    }
    camFlashHealthy = (!anyExists && !hasRtcState);
    return;
  }

  alertStoreGen = flashBestStore.generation;
  portENTER_CRITICAL(&statusMutex);
  SyncJob oldRtcSyncs[SYNC_JOB_CAP];
  uint8_t oldRtcSyncCount = (!wasColdRtcInit && syncJobCount <= SYNC_JOB_CAP) ? syncJobCount : 0;
  for (uint8_t i = 0; i < oldRtcSyncCount; i++) oldRtcSyncs[i] = syncJobQueue[i];

  alertHead = 0;
  alertTail = 0;
  for (uint8_t i = 0; i < flashBestStore.count; i++) {
    alertQueue[alertTail].sessionID      = flashBestStore.items[i].sessionID;
    alertQueue[alertTail].eventSequence  = flashBestStore.items[i].eventSequence;
    alertQueue[alertTail].uptimeMs       = flashBestStore.items[i].uptimeMs;
    alertQueue[alertTail].eventCode      = flashBestStore.items[i].eventCode;
    alertQueue[alertTail].co             = flashBestStore.items[i].co;
    alertQueue[alertTail].voc            = flashBestStore.items[i].voc;
    alertQueue[alertTail].lpg            = flashBestStore.items[i].lpg;
    alertQueue[alertTail].serverAccepted = false;
    alertTail = (alertTail + 1) % ALERT_QUEUE_SIZE;
  }
  haveQueuedNormal          = (flashBestStore.haveQNorm != 0);
  lastQueuedNormalSessionID = flashBestStore.queuedNormSess;
  lastQueuedNormalSeq       = flashBestStore.queuedNormSeq;
  haveQueuedUrgent          = (flashBestStore.haveQUrg != 0);
  lastQueuedUrgentSessionID = flashBestStore.queuedUrgSess;
  lastQueuedUrgentSeq       = flashBestStore.queuedUrgSeq;

  for (uint8_t i = 0; i < RECENT_ALERT_WM_SLOTS; i++) {
    if (flashBestStore.recentUrg[i].sessionID != 0 && flashBestStore.recentUrg[i].maxSeq != 0) {
      recordSessionSeq(recentUrgentWatermarks, RECENT_ALERT_WM_SLOTS, recentUrgentWmTick,
                       flashBestStore.recentUrg[i].sessionID, flashBestStore.recentUrg[i].maxSeq);
    }
    if (flashBestStore.recentNorm[i].sessionID != 0 && flashBestStore.recentNorm[i].maxSeq != 0) {
      recordSessionSeq(recentNormalWatermarks, RECENT_ALERT_WM_SLOTS, recentNormalWmTick,
                       flashBestStore.recentNorm[i].sessionID, flashBestStore.recentNorm[i].maxSeq);
    }
    if (flashBestStore.recentSync[i].sessionID != 0 && flashBestStore.recentSync[i].maxSeq != 0) {
      recordSessionSeq(recentSyncWatermarks, RECENT_ALERT_WM_SLOTS, recentSyncWmTick,
                       flashBestStore.recentSync[i].sessionID, flashBestStore.recentSync[i].maxSeq);
    }
  }
  if (haveQueuedUrgent && lastQueuedUrgentSessionID != 0) {
    recordSessionSeq(recentUrgentWatermarks, RECENT_ALERT_WM_SLOTS, recentUrgentWmTick,
                     lastQueuedUrgentSessionID, lastQueuedUrgentSeq);
  }
  if (haveQueuedNormal && lastQueuedNormalSessionID != 0) {
    recordSessionSeq(recentNormalWatermarks, RECENT_ALERT_WM_SLOTS, recentNormalWmTick,
                     lastQueuedNormalSessionID, lastQueuedNormalSeq);
  }

  sdPendCount = (flashBestStore.sdPendCount <= SD_PEND_CAP) ? flashBestStore.sdPendCount : 0;
  for (uint8_t i = 0; i < sdPendCount; i++) {
    sdPendQueue[i].sessionID     = flashBestStore.sdPend[i].sessionID;
    sdPendQueue[i].eventSequence = flashBestStore.sdPend[i].eventSequence;
    sdPendQueue[i].uptimeMs      = flashBestStore.sdPend[i].uptimeMs;
    sdPendQueue[i].eventCode     = flashBestStore.sdPend[i].eventCode;
    sdPendQueue[i].isOverridden  = (flashBestStore.sdPend[i].isOverridden != 0);
  }

  lastAckedSyncSessionID = flashBestStore.lastAckedSyncSessionID;
  lastAckedSyncReqId     = flashBestStore.lastAckedSyncReqId;
  legacyPendingSyncCount = flashBestStore.legacyPendingSyncCount;
  if (lastAckedSyncSessionID != 0 && lastAckedSyncReqId != 0) {
    recordSessionSeq(recentSyncWatermarks, RECENT_ALERT_WM_SLOTS, recentSyncWmTick,
                     lastAckedSyncSessionID, lastAckedSyncReqId);
  }
  syncJobCount = (flashBestStore.syncJobCount <= SYNC_JOB_CAP) ? flashBestStore.syncJobCount : 0;
  for (uint8_t i = 0; i < syncJobCount; i++) {
    uint32_t prior = flashBestStore.syncJobs[i].priorAgeMs;
    if (!wasColdRtcInit && flashBestStore.syncJobs[i].rxEpochSec == 0) {
      for (uint8_t r = 0; r < oldRtcSyncCount; r++) {
        if (oldRtcSyncs[r].sessionID == flashBestStore.syncJobs[i].sessionID &&
            oldRtcSyncs[r].syncRequestId == flashBestStore.syncJobs[i].syncRequestId &&
            oldRtcSyncs[r].rtcLastKnownAgeMs > prior) {
          prior = oldRtcSyncs[r].rtcLastKnownAgeMs;
          flashNeedsRecoverySync = true;
        }
      }
    }
    syncJobQueue[i].sessionID         = flashBestStore.syncJobs[i].sessionID;
    syncJobQueue[i].syncRequestId     = flashBestStore.syncJobs[i].syncRequestId;
    syncJobQueue[i].rxMs64            = 0;
    syncJobQueue[i].rxEpochSec        = flashBestStore.syncJobs[i].rxEpochSec;
    syncJobQueue[i].basePriorAgeMs    = prior;
    syncJobQueue[i].rtcLastKnownAgeMs = prior;
    syncJobQueue[i].rxValidThisBoot   = false;
    syncJobQueue[i].serverAccepted    = false;
    syncJobQueue[i].pkt               = flashBestStore.syncJobs[i].pkt;
  }
  portEXIT_CRITICAL(&statusMutex);

  if (bestIdx != 2 || bestWasMigrated) {
    strncpy(protectedAlertPath, paths[bestIdx], sizeof(protectedAlertPath) - 1);
    protectedAlertPath[sizeof(protectedAlertPath) - 1] = '\0';
    bool promoted = writeFlashAlertRaw(flashBestStore, flashBestStore.generation + 1);
    camFlashHealthy = promoted;
    if (!promoted) flashNeedsRecoverySync = true;
  } else {
    protectedAlertPath[0] = '\0';
    removeLittleFsIfExists("/alerts.bak");
    removeLittleFsIfExists("/alerts.tmp");
    removeLittleFsIfExists("/alerts.alt");
    camFlashHealthy = true;
  }
}

static inline float safeJsonFloat(float v) {
  if (!isfinite(v)) return -1.0f;
  if (v > 99999.9f) return 99999.9f;
  if (v < -999.9f)  return -999.9f;
  if (v > -0.05f && v < 0.0f) return 0.0f;
  return v;
}

static inline uint32_t clampInt4Ms(uint32_t v) {
  return (v > 2000000000UL) ? 2000000000UL : v;
}

void trimRight(char* str) {
  size_t len = strlen(str);
  while (len > 0 && (str[len - 1] == '\r' || str[len - 1] == '\n' || str[len - 1] == ' ')) {
    str[len - 1] = '\0';
    len--;
  }
}

static int parseMonth3(const char* m) {
  static const char* months[12] = {"Jan","Feb","Mar","Apr","May","Jun","Jul","Aug","Sep","Oct","Nov","Dec"};
  for (int i = 0; i < 12; i++) {
    if (strncasecmp(m, months[i], 3) == 0) return i + 1;
  }
  return 0;
}

static int daysInMonth(int month, int year) {
  static const int dim[12] = {31,28,31,30,31,30,31,31,30,31,30,31};
  if (month == 2) {
    bool leap = ((year % 4 == 0 && year % 100 != 0) || (year % 400 == 0));
    return leap ? 29 : 28;
  }
  return (month >= 1 && month <= 12) ? dim[month - 1] : 0;
}

static bool parseHttpDateToUtc(const char* hdr, time_t &outUtc) {
  const char* comma = strchr(hdr, ',');
  const char* p = comma ? (comma + 1) : hdr;
  while (*p == ' ') p++;
  int day = 0, year = 0, hh = 0, mm = 0, ss = 0;
  char monStr[8] = {0};
  if (sscanf(p, "%d %3s %d %d:%d:%d", &day, monStr, &year, &hh, &mm, &ss) != 6) return false;
  int month = parseMonth3(monStr);
  if (month < 1 || month > 12 || year < 2025 || year > 2055) return false;
  if (day < 1 || day > daysInMonth(month, year)) return false;
  if (hh < 0 || hh > 23 || mm < 0 || mm > 59 || ss < 0 || ss > 60) return false;

  int y = year - (month <= 2 ? 1 : 0);
  long era = y / 400;
  long yoe = y - era * 400;
  long doy = (153 * (month + (month > 2 ? -3 : 9)) + 2) / 5 + day - 1;
  long doe = yoe * 365 + yoe / 4 - yoe / 100 + doy;
  long days = era * 146097L + doe - 719468L;
  outUtc = (time_t)(days * 86400LL + hh * 3600LL + mm * 60LL + ss);
  return (outUtc >= 1735689600L);
}

static bool syncTimeViaHttpDate() {
  const char* urls[3] = {
    "http://clients3.google.com/generate_204",
    "http://connectivitycheck.gstatic.com/generate_204",
    (supabaseHttpHostUrl[0] != '\0') ? supabaseHttpHostUrl : "http://clients3.google.com/generate_204"
  };
  int urlCount = (supabaseHttpHostUrl[0] != '\0') ? 3 : 2;
  const char* hdrKeys[1] = {"Date"};

  for (int i = 0; i < urlCount; i++) {
    WiFiClient plainClient;
    HTTPClient httpTime;
    httpTime.setReuse(false);
    httpTime.setFollowRedirects(HTTPC_DISABLE_FOLLOW_REDIRECTS);
    httpTime.setConnectTimeout(3500);
    httpTime.setTimeout(3500);
    if (httpTime.begin(plainClient, urls[i])) {
      httpTime.collectHeaders(hdrKeys, 1);
      esp_task_wdt_reset();
      int code = httpTime.sendRequest("HEAD");
      esp_task_wdt_reset();
      if (code >= 200 && code < 500 && httpTime.hasHeader("Date")) {
        String dateHdr = httpTime.header("Date");
        time_t utc = 0;
        if (parseHttpDateToUtc(dateHdr.c_str(), utc)) {
          struct timeval tv;
          tv.tv_sec = utc;
          tv.tv_usec = 0;
          settimeofday(&tv, nullptr);
          httpTime.end();
          plainClient.stop();
          return true;
        }
      }
      httpTime.end();
    }
    plainClient.stop();
    esp_task_wdt_reset();
  }
  return false;
}

static void backfillSyncJobEpochs(time_t tNow, uint64_t now64,
                                  bool snapLinkLive, uint64_t snapDevRx64, const SystemPacket &liveSnap) {
  if (tNow < 1700000000L || !queueTxMutex) return;
  if (xSemaphoreTake(queueTxMutex, pdMS_TO_TICKS(5000)) != pdTRUE) return;

  bool changed = false;
  portENTER_CRITICAL(&statusMutex);
  for (uint8_t i = 0; i < syncJobCount && i < SYNC_JOB_CAP; i++) {
    if (!syncJobQueue[i].serverAccepted && syncJobQueue[i].rxEpochSec == 0) {
      uint64_t knownAge64 = syncJobQueue[i].rxValidThisBoot
        ? ((now64 >= syncJobQueue[i].rxMs64) ? (now64 - syncJobQueue[i].rxMs64) : 0ULL)
        : ((uint64_t)syncJobQueue[i].basePriorAgeMs + now64);
      if (snapLinkLive && (now64 >= snapDevRx64) && ((now64 - snapDevRx64) <= 5000ULL) &&
          liveSnap.magic == PACKET_MAGIC &&
          liveSnap.devSessionID == syncJobQueue[i].pkt.devSessionID &&
          liveSnap.uptimeMs >= syncJobQueue[i].pkt.uptimeMs) {
        uint64_t devDiff = (uint64_t)(liveSnap.uptimeMs - syncJobQueue[i].pkt.uptimeMs);
        uint64_t rxLag   = now64 - snapDevRx64;
        uint64_t devMeasured = devDiff + rxLag;
        if (devMeasured > knownAge64) knownAge64 = devMeasured;
      }
      uint64_t elSec64 = knownAge64 / 1000ULL;
      time_t est = ((uint64_t)tNow > elSec64) ? (time_t)((uint64_t)tNow - elSec64) : (time_t)1700000000L;
      if (est < 1700000000L) est = 1700000000L;
      syncJobQueue[i].rxEpochSec = (uint32_t)est;
      changed = true;
    }
  }
  if (changed) populateFlashStoreLocked(flashWorkStore);
  portEXIT_CRITICAL(&statusMutex);

  if (changed) {
    bool flashOk = writeFlashAlertRaw(flashWorkStore, alertStoreGen + 1);
    portENTER_CRITICAL(&statusMutex);
    camFlashHealthy = flashOk;
    if (!flashOk) flashNeedsRecoverySync = true;
    portEXIT_CRITICAL(&statusMutex);
  }
  xSemaphoreGive(queueTxMutex);
}

static bool commitAcceptedToFlash(const AlertJob *acceptedAlert, const SyncJob *acceptedSync,
                                  bool consumeLegacySync, bool isAlertAccept = true,
                                  bool markAlertHealthy = true) {
  if (!queueTxMutex) return false;
  if (xSemaphoreTake(queueTxMutex, pdMS_TO_TICKS(5000)) != pdTRUE) return false;

  bool needFlashWrite = false;

  portENTER_CRITICAL(&statusMutex);
  if (acceptedAlert != nullptr && isAlertAccept) {
    if (markAlertHealthy) {
      alertFailStreak = 0;
      cloudAlertFailed = false;
      cloudAlertEverSucceeded = true;
      cloudAlertOnline = wifiConnected;
    }
    for (uint8_t i = alertHead; i != alertTail; i = (i + 1) % ALERT_QUEUE_SIZE) {
      if (alertQueue[i].sessionID == acceptedAlert->sessionID &&
          alertQueue[i].eventSequence == acceptedAlert->eventSequence &&
          alertQueue[i].eventCode == acceptedAlert->eventCode) {
        alertQueue[i].serverAccepted = true;
        break;
      }
    }
  }
  if (acceptedSync != nullptr) {
    for (uint8_t i = 0; i < syncJobCount && i < SYNC_JOB_CAP; i++) {
      if (syncJobQueue[i].sessionID == acceptedSync->sessionID &&
          syncJobQueue[i].syncRequestId == acceptedSync->syncRequestId) {
        syncJobQueue[i].serverAccepted = true;
        break;
      }
    }
  }
  if (consumeLegacySync && legacyPendingSyncCount > 0) {
    legacyPendingSyncCount--;
    needFlashWrite = true;
  }
  for (uint8_t i = alertHead; i != alertTail; i = (i + 1) % ALERT_QUEUE_SIZE) {
    if (alertQueue[i].serverAccepted) { needFlashWrite = true; break; }
  }
  if (!needFlashWrite) {
    for (uint8_t i = 0; i < syncJobCount && i < SYNC_JOB_CAP; i++) {
      if (syncJobQueue[i].serverAccepted) { needFlashWrite = true; break; }
    }
  }
  if (flashNeedsRecoverySync) needFlashWrite = true;
  if (needFlashWrite) populateFlashStoreLocked(flashWorkStore);
  portEXIT_CRITICAL(&statusMutex);

  bool result = true;
  if (needFlashWrite) {
    bool flashOk = writeFlashAlertRaw(flashWorkStore, alertStoreGen + 1);
    portENTER_CRITICAL(&statusMutex);
    camFlashHealthy = flashOk;
    if (flashOk) {
      flashNeedsRecoverySync = false;
      compactAcceptedQueuesLocked();
    } else if (!littleFsReady || flashWriteFailStreak >= 3) {
      flashNeedsRecoverySync = true;
      compactAcceptedQueuesLocked();
      result = false;
    } else {
      flashNeedsRecoverySync = true;
      result = false;
    }
    portEXIT_CRITICAL(&statusMutex);
  }

  xSemaphoreGive(queueTxMutex);
  return result;
}

static void recordAlertFailureLocked(bool isHardAuthOrRouteErr) {
  lastAlertFailMs64 = monotonicMs64();
  if (alertFailStreak < 255) alertFailStreak++;
  uint8_t threshold = isHardAuthOrRouteErr ? 2 : 3;
  if (alertFailStreak >= threshold) {
    cloudAlertFailed = true;
    cloudAlertOnline = false;
  }
}

static bool tryHandleAlertHttpError(int httpCode, const char* errBody,
                                    bool &outTreatAsAccepted, bool &outTriggeredFallback) {
  outTreatAsAccepted = false;
  outTriggeredFallback = false;
  if (httpCode < 400) return false;

  if ((httpCode == 400 || httpCode == 422 || httpCode == 500) && isBodyDuplicateSuccess(errBody)) {
    outTreatAsAccepted = true;
    return true;
  }

  if (httpCode == 400) {
    bool wantPlain = (supabaseAlertPlainUrl[0] != '\0' &&
                      strcmp(supabaseAlertPlainUrl, supabase_alert_url) != 0 &&
                      (containsIgnoreCase(errBody, "42P10") ||
                       containsIgnoreCase(errBody, "ON CONFLICT") ||
                       containsIgnoreCase(errBody, "constraint") ||
                       containsIgnoreCase(errBody, "unique")));
    bool wantClamp = (containsIgnoreCase(errBody, "22003") ||
                      containsIgnoreCase(errBody, "out of range"));

    if (wantPlain || wantClamp) {
      bool didFallback = false;
      portENTER_CRITICAL(&statusMutex);
      if (wantPlain && !usePlainAlertFallback) {
        usePlainAlertFallback = true;
        plainAlertFallbackSince64 = monotonicMs64();
        didFallback = true;
      }
      if (wantClamp && !useInt4AlertClamped) {
        useInt4AlertClamped = true;
        didFallback = true;
      }
      portEXIT_CRITICAL(&statusMutex);
      if (didFallback) {
        outTriggeredFallback = true;
        return true;
      }
    }
  }
  return false;
}

// --------- DEDICATED CORE 0 TASK: PRIORITY-2 URGENT ALERTS ---------
void urgentNetTask(void * pvParameters) {
  esp_task_wdt_add(NULL);

  WiFiClientSecure urgentClient;
  urgentClient.setCACertBundle(x509_crt_bundle_start);
  urgentClient.setTimeout(10);
  urgentClient.setHandshakeTimeout(10);

  unsigned long lastUrgentAttemptMs = 0;
  unsigned long urgentBackoffMs = 3000UL;
  unsigned long lastFlashFlushRetryMs = 0;
  unsigned long lastPreNtpAgeCheckpointMs = 0;
  bool urgentRetryWait = false;

  uint32_t poisonUrgSess = 0;
  uint32_t poisonUrgSeq  = 0;
  uint8_t  poisonUrg4xx  = 0;

  for (;;) {
    esp_task_wdt_reset();
    unsigned long now = millis();

    bool doPreNtpCheckpoint = false;
    if (now - lastPreNtpAgeCheckpointMs >= 60000UL) {
      lastPreNtpAgeCheckpointMs = now;
      doPreNtpCheckpoint = true;
    }

    bool hasPendingFlush = false;
    bool hasUrgent = false;
    bool wConn = false, tOk = false;
    bool snapPlainAlert = false, snapClampAlert = false;
    AlertJob urgentJob;
    portENTER_CRITICAL(&statusMutex);
    wConn = wifiConnected;
    tOk = timeReady;
    snapPlainAlert = usePlainAlertFallback;
    snapClampAlert = useInt4AlertClamped;
    if (doPreNtpCheckpoint) {
      for (uint8_t i = 0; i < syncJobCount && i < SYNC_JOB_CAP; i++) {
        if (!syncJobQueue[i].serverAccepted && syncJobQueue[i].rxEpochSec == 0 &&
            syncJobQueue[i].rtcLastKnownAgeMs > 0) {
          flashNeedsRecoverySync = true;
          break;
        }
      }
    }
    if (flashNeedsRecoverySync) hasPendingFlush = true;
    for (uint8_t i = alertHead; i != alertTail; i = (i + 1) % ALERT_QUEUE_SIZE) {
      if (alertQueue[i].serverAccepted) {
        hasPendingFlush = true;
      } else if (!hasUrgent && getEventPriority(alertQueue[i].eventCode) == 2) {
        urgentJob = alertQueue[i];
        hasUrgent = true;
      }
    }
    for (uint8_t i = 0; i < syncJobCount && i < SYNC_JOB_CAP; i++) {
      if (syncJobQueue[i].serverAccepted) { hasPendingFlush = true; break; }
    }
    urgentRetryBackoffActive = (wConn && tOk && hasUrgent && urgentRetryWait && (now - lastUrgentAttemptMs < urgentBackoffMs));
    portEXIT_CRITICAL(&statusMutex);

    if (hasPendingFlush && (now - lastFlashFlushRetryMs >= 2000UL)) {
      lastFlashFlushRetryMs = now;
      commitAcceptedToFlash(nullptr, nullptr, false);
    }

    if (!wConn || !tOk) {
      urgentRetryWait = false;
      urgentBackoffMs = 3000UL;
      vTaskDelay(100 / portTICK_PERIOD_MS);
      continue;
    }

    if (hasUrgent && (!urgentRetryWait || (now - lastUrgentAttemptMs >= urgentBackoffMs))) {
      portENTER_CRITICAL(&statusMutex);
      urgentRetryBackoffActive = false;
      snapPlainAlert = usePlainAlertFallback;
      snapClampAlert = useInt4AlertClamped;
      portEXIT_CRITICAL(&statusMutex);

      if (ESP.getFreeHeap() < 44000UL || ESP.getMaxAllocHeap() < 31000UL || !tlsMutex ||
          xSemaphoreTake(tlsMutex, pdMS_TO_TICKS(1500)) != pdTRUE) {
        vTaskDelay(50 / portTICK_PERIOD_MS);
        continue;
      }

      int httpCode = -1;
      bool payloadOk = false;
      char errBody[384];
      errBody[0] = '\0';

      const char* targetAlertUrl = (snapPlainAlert && supabaseAlertPlainUrl[0] != '\0')
                                     ? supabaseAlertPlainUrl : supabase_alert_url;

      HTTPClient httpUrg;
      httpUrg.setReuse(false);
      httpUrg.setConnectTimeout(7000);
      httpUrg.setTimeout(10000);
      if (httpUrg.begin(urgentClient, targetAlertUrl)) {
        esp_task_wdt_reset();
        char idemKey[32];
        snprintf(idemKey, sizeof(idemKey), "%lu-%lu",
                 (unsigned long)urgentJob.sessionID, (unsigned long)urgentJob.eventSequence);
        addSupabaseAuthHeaders(httpUrg);
        httpUrg.addHeader("Content-Type", "application/json");
        httpUrg.addHeader("Idempotency-Key", idemKey);

        uint32_t outSess = snapClampAlert ? (urgentJob.sessionID & 0x7FFFFFFFUL) : urgentJob.sessionID;
        if (outSess == 0 && urgentJob.sessionID != 0) outSess = 1;

        char aPayload[256];
        int n = snprintf(aPayload, sizeof(aPayload),
           "{\"session_id\":%lu,\"event_seq\":%lu,\"uptime_ms\":%lu,\"event_code\":%u,\"co_ppm\":%.1f,\"voc_ppm\":%.1f,\"lpg_ppm\":%.1f}",
           (unsigned long)outSess, (unsigned long)urgentJob.eventSequence,
           (unsigned long)clampInt4Ms(urgentJob.uptimeMs), urgentJob.eventCode,
           safeJsonFloat(urgentJob.co), safeJsonFloat(urgentJob.voc), safeJsonFloat(urgentJob.lpg));

        if (n > 0 && n < (int)sizeof(aPayload)) {
          payloadOk = true;
          esp_task_wdt_reset();
          httpCode = httpUrg.POST((uint8_t*)aPayload, (size_t)n);
          esp_task_wdt_reset();
          if (httpCode >= 400) {
            readBoundedHttpBody(httpUrg, errBody, sizeof(errBody));
          }
        }
        httpUrg.end();
      }
      urgentClient.stop();
      esp_task_wdt_reset();
      xSemaphoreGive(tlsMutex);

      portENTER_CRITICAL(&statusMutex);
      if (payloadOk && httpCode > 0) {
        transportFailStreak = 0;
      } else if (transportFailStreak < 255) {
        transportFailStreak++;
      }
      portEXIT_CRITICAL(&statusMutex);

      bool treatDupAccept = false;
      bool triggeredFallback = false;
      if (payloadOk) {
        tryHandleAlertHttpError(httpCode, errBody, treatDupAccept, triggeredFallback);
      }

      if (payloadOk && (((httpCode >= 200 && httpCode < 300) || httpCode == 409) || treatDupAccept)) {
        poisonUrg4xx = 0;
        commitAcceptedToFlash(&urgentJob, nullptr, false, true, true);
        urgentRetryWait = false;
        urgentBackoffMs = 3000UL;
        portENTER_CRITICAL(&statusMutex);
        urgentRetryBackoffActive = false;
        portEXIT_CRITICAL(&statusMutex);
      } else if (triggeredFallback) {
        poisonUrg4xx = 0;
        urgentRetryWait = false;
        urgentBackoffMs = 3000UL;
        portENTER_CRITICAL(&statusMutex);
        urgentRetryBackoffActive = false;
        portEXIT_CRITICAL(&statusMutex);
      } else if (payloadOk && (httpCode == 400 || httpCode == 422)) {
        if (poisonUrgSess != urgentJob.sessionID || poisonUrgSeq != urgentJob.eventSequence) {
          poisonUrgSess = urgentJob.sessionID;
          poisonUrgSeq  = urgentJob.eventSequence;
          poisonUrg4xx  = 1;
        } else {
          poisonUrg4xx++;
        }
        if (poisonUrg4xx >= 6) {
          poisonUrg4xx = 0;
          commitAcceptedToFlash(&urgentJob, nullptr, false, true, false);
          urgentRetryWait = false;
          urgentBackoffMs = 3000UL;
          portENTER_CRITICAL(&statusMutex);
          cloudAlertFailed = true;
          cloudAlertOnline = false;
          lastAlertFailMs64 = monotonicMs64();
          urgentRetryBackoffActive = false;
          portEXIT_CRITICAL(&statusMutex);
        } else {
          urgentBackoffMs = 3000UL;
          urgentRetryWait = true;
          lastUrgentAttemptMs = millis();
          portENTER_CRITICAL(&statusMutex);
          recordAlertFailureLocked(false);
          urgentRetryBackoffActive = true;
          portEXIT_CRITICAL(&statusMutex);
        }
      } else {
        poisonUrg4xx = 0;
        bool isHardAuthErr = (payloadOk && (httpCode == 401 || httpCode == 403 || httpCode == 404));
        urgentBackoffMs = isHardAuthErr
          ? nextBackoffMs(urgentBackoffMs, 15000UL, 30000UL, urgentRetryWait)
          : nextBackoffMs(urgentBackoffMs, 3000UL,  15000UL, urgentRetryWait);
        urgentRetryWait = true;
        lastUrgentAttemptMs = millis();
        portENTER_CRITICAL(&statusMutex);
        recordAlertFailureLocked(isHardAuthErr);
        urgentRetryBackoffActive = true;
        portEXIT_CRITICAL(&statusMutex);
      }
    }

    vTaskDelay(25 / portTICK_PERIOD_MS);
  }
}

// --------- CORE 0: WI-FI, CLOCK SYNC, NORMAL ALERTS & TELEMETRY ---------
void networkTask(void * pvParameters) {
  esp_task_wdt_add(NULL);

  WiFi.persistent(false);
  WiFi.mode(WIFI_STA);
  WiFi.setAutoReconnect(true);
  WiFi.setSleep(false);
  WiFi.begin(ssid, pass);

  unsigned long lastWiFiCheck = millis();
  unsigned long lastWiFiRecoveryMs = 0;
  bool hasKickedWifiOnce = false;
  unsigned long lastPost = 0;
  bool hasPostedOnce = false;
  unsigned long lastNormalAttemptMs = 0;
  unsigned long normalBackoffMs = 5000UL;
  bool normalRetryWait = false;
  unsigned long lastTelemetryFailMs = 0;
  unsigned long telemetryBackoffMs = 3000UL;
  bool telemetryRetryWait = false;
  unsigned long ntpStartTime = 0;

  bool usePlainTelFallback = false;
  unsigned long plainFallbackSinceMs = 0;
  bool useInt4ClampedPayload = false;

  uint32_t poisonSyncSess = 0;
  uint32_t poisonSyncReqId = 0;
  uint8_t poisonSync4xxCount = 0;

  uint32_t poisonNormSess = 0;
  uint32_t poisonNormSeq  = 0;
  uint8_t  poisonNorm4xx  = 0;

  uint8_t telemetrySuccessCount = 0;
  uint8_t telemetryFailCount = 0;
  uint8_t ntpFailStreak = 0;

  WiFiClientSecure secureClient;
  secureClient.setCACertBundle(x509_crt_bundle_start);
  secureClient.setTimeout(10);
  secureClient.setHandshakeTimeout(10);
  bool sntpRequested = false;

  for (;;) {
    esp_task_wdt_reset();
    unsigned long now = millis();
    uint64_t now64 = monotonicMs64();
    bool wConn = (WiFi.status() == WL_CONNECTED) && (WiFi.localIP() != IPAddress((uint32_t)0));
    portENTER_CRITICAL(&statusMutex); wifiConnected = wConn; portEXIT_CRITICAL(&statusMutex);

    if (!wConn) {
      portENTER_CRITICAL(&statusMutex);
      cloudOnline = false;
      cloudAlertOnline = false;
      cloudAlertFailed = false;
      alertFailStreak = 0;
      lastAlertFailMs64 = 0;
      timeReady = false;
      transportFailStreak = 0;
      portEXIT_CRITICAL(&statusMutex);
      telemetrySuccessCount = 0;
      telemetryFailCount = 0;
      ntpFailStreak = 0;
      telemetryRetryWait = false;
      telemetryBackoffMs = 3000UL;
      normalRetryWait = false;
      normalBackoffMs = 5000UL;
      hasPostedOnce = false;
      if ((now - lastWiFiCheck >= 25000UL) &&
          tlsMutex && xSemaphoreTake(tlsMutex, pdMS_TO_TICKS(1500)) == pdTRUE) {
        WiFi.disconnect(false);
        vTaskDelay(100 / portTICK_PERIOD_MS);
        WiFi.begin(ssid, pass);
        lastWiFiCheck = millis();
        sntpRequested = false;
        xSemaphoreGive(tlsMutex);
      }
      vTaskDelay(1000 / portTICK_PERIOD_MS);
      continue;
    }

    if (!sntpRequested) {
      configTime(0, 0, "pool.ntp.org", "time.google.com", "time.cloudflare.com");
      setenv("TZ", "IST-5:30", 1);
      tzset();
      sntpRequested = true;
      ntpStartTime = millis();
    }

    time_t t_now;
    time(&t_now);
    if (t_now < 1700000000L) {
      portENTER_CRITICAL(&statusMutex); timeReady = false; portEXIT_CRITICAL(&statusMutex);
      if (millis() - ntpStartTime < 3000UL) {
        vTaskDelay(200 / portTICK_PERIOD_MS);
        continue;
      }
      if (!syncTimeViaHttpDate()) {
        if (ntpFailStreak < 255) ntpFailStreak++;
        if (ntpFailStreak >= 6 &&
            (!hasKickedWifiOnce || (millis() - lastWiFiRecoveryMs >= 60000UL)) &&
            tlsMutex && xSemaphoreTake(tlsMutex, pdMS_TO_TICKS(1500)) == pdTRUE) {
          WiFi.disconnect(false);
          vTaskDelay(100 / portTICK_PERIOD_MS);
          WiFi.begin(ssid, pass);
          lastWiFiRecoveryMs = millis();
          lastWiFiCheck = lastWiFiRecoveryMs;
          hasKickedWifiOnce = true;
          ntpFailStreak = 0;
          portENTER_CRITICAL(&statusMutex);
          transportFailStreak = 0;
          portEXIT_CRITICAL(&statusMutex);
          xSemaphoreGive(tlsMutex);
        }
        sntpRequested = false;
        ntpStartTime = 0;
        vTaskDelay(2000 / portTICK_PERIOD_MS);
        continue;
      }
      time(&t_now);
    }
    ntpFailStreak = 0;
    portENTER_CRITICAL(&statusMutex); timeReady = true; portEXIT_CRITICAL(&statusMutex);

    now = millis();
    now64 = monotonicMs64();
    if (usePlainTelFallback && (now - plainFallbackSinceMs >= 600000UL)) {
      usePlainTelFallback = false;
    }
    portENTER_CRITICAL(&statusMutex);
    if (usePlainAlertFallback && (now64 >= plainAlertFallbackSince64) &&
        ((now64 - plainAlertFallbackSince64) >= 600000ULL)) {
      usePlainAlertFallback = false;
    }
    portEXIT_CRITICAL(&statusMutex);

    bool needEpochBackfill = false;
    bool bfLinkLive = false;
    uint64_t bfDevRx64 = 0;
    portENTER_CRITICAL(&statusMutex);
    bfLinkLive = devLinkLive;
    bfDevRx64 = lastDevRx64;
    for (uint8_t i = 0; i < syncJobCount && i < SYNC_JOB_CAP; i++) {
      if (!syncJobQueue[i].serverAccepted && syncJobQueue[i].rxEpochSec == 0) {
        needEpochBackfill = true;
        break;
      }
    }
    portEXIT_CRITICAL(&statusMutex);
    if (needEpochBackfill) {
      SystemPacket bfSnap;
      portENTER_CRITICAL(&dataMutex);
      bfSnap = liveData;
      portEXIT_CRITICAL(&dataMutex);
      backfillSyncJobEpochs(t_now, monotonicMs64(), bfLinkLive, bfDevRx64, bfSnap);
    }

    bool snapCloudOnline, snapCloudEverSucceeded;
    uint64_t snapLastCloudSuccess64;
    portENTER_CRITICAL(&statusMutex);
    snapCloudOnline = cloudOnline;
    snapCloudEverSucceeded = cloudEverSucceeded;
    snapLastCloudSuccess64 = lastCloudSuccessMs64;
    portEXIT_CRITICAL(&statusMutex);

    now64 = monotonicMs64();
    if (snapCloudOnline && snapCloudEverSucceeded &&
        (now64 >= snapLastCloudSuccess64) && ((now64 - snapLastCloudSuccess64) > 20000ULL)) {
      portENTER_CRITICAL(&statusMutex);
      cloudOnline = false;
      cloudAlertOnline = (!cloudAlertFailed && cloudAlertEverSucceeded && wifiConnected);
      portEXIT_CRITICAL(&statusMutex);
      telemetrySuccessCount = 0;
    }

    bool urgentQueued = false;
    bool urgentBackoffSnap = false;
    bool hasNormal = false;
    bool snapPlainAlert = false, snapClampAlert = false;
    AlertJob normalJob;
    uint64_t snapDevRx64 = 0;
    bool snapDevLinkLive = false;
    bool snapHaveDevSession = false;
    bool hasSyncJob = false;
    bool hasLegacySync = false;
    SyncJob syncJob;

    portENTER_CRITICAL(&statusMutex);
    urgentBackoffSnap = urgentRetryBackoffActive;
    snapPlainAlert = usePlainAlertFallback;
    snapClampAlert = useInt4AlertClamped;
    for (uint8_t i = alertHead; i != alertTail; i = (i + 1) % ALERT_QUEUE_SIZE) {
      if (!alertQueue[i].serverAccepted) {
        if (getEventPriority(alertQueue[i].eventCode) == 2) {
          urgentQueued = true;
        } else if (!hasNormal) {
          normalJob = alertQueue[i];
          hasNormal = true;
        }
      }
    }
    if (cloudAlertFailed && !urgentQueued && !hasNormal &&
        cloudOnline && wifiConnected &&
        (now64 >= lastAlertFailMs64) && ((now64 - lastAlertFailMs64) >= 15000ULL)) {
      cloudAlertFailed = false;
      alertFailStreak = 0;
      cloudAlertOnline = true;
    }
    snapDevRx64 = lastDevRx64;
    snapDevLinkLive = devLinkLive && (now64 >= snapDevRx64) && ((now64 - snapDevRx64) <= 3000ULL);
    snapHaveDevSession = haveDevSession;
    hasLegacySync = (legacyPendingSyncCount > 0);
    for (uint8_t i = 0; i < syncJobCount && i < SYNC_JOB_CAP; i++) {
      if (!syncJobQueue[i].serverAccepted) {
        syncJob = syncJobQueue[i];
        hasSyncJob = true;
        break;
      }
    }
    portEXIT_CRITICAL(&statusMutex);

    if (urgentQueued && !urgentBackoffSnap) {
      vTaskDelay(50 / portTICK_PERIOD_MS);
      continue;
    }

    SystemPacket localPkt;
    if (hasSyncJob) {
      localPkt = syncJob.pkt;
    } else {
      portENTER_CRITICAL(&dataMutex);
      localPkt = liveData;
      portEXIT_CRITICAL(&dataMutex);
    }

    bool isNewReading = (localPkt.devSessionID != lastPostedSessionID) || (localPkt.uptimeMs != lastPostedUptime);
    bool canSendSyncJob = (hasSyncJob && localPkt.magic == PACKET_MAGIC);
    bool canSendLive = (!hasSyncJob && snapDevLinkLive && snapHaveDevSession &&
                        localPkt.magic == PACKET_MAGIC && isNewReading &&
                        (hasLegacySync || !hasPostedOnce || (now - lastPost > 2000UL)));
    bool telemetryBackoffOk = (!telemetryRetryWait || (now - lastTelemetryFailMs >= telemetryBackoffMs));
    bool prioritizeTelemetry = telemetryBackoffOk &&
                               (canSendSyncJob || (canSendLive && (!hasPostedOnce || (now - lastPost >= 5000UL))));

    bool alertAttemptedThisLoop = false;
    if (!prioritizeTelemetry && hasNormal && (!normalRetryWait || (now - lastNormalAttemptMs >= normalBackoffMs))) {
      if (ESP.getFreeHeap() >= 44000UL && ESP.getMaxAllocHeap() >= 31000UL && tlsMutex &&
          xSemaphoreTake(tlsMutex, pdMS_TO_TICKS(1500)) == pdTRUE) {
        alertAttemptedThisLoop = true;
        int httpCode = -1;
        bool payloadOk = false;
        char errBody[384];
        errBody[0] = '\0';

        const char* targetAlertUrl = (snapPlainAlert && supabaseAlertPlainUrl[0] != '\0')
                                       ? supabaseAlertPlainUrl : supabase_alert_url;

        HTTPClient httpAlert;
        httpAlert.setReuse(false);
        httpAlert.setConnectTimeout(7000);
        httpAlert.setTimeout(10000);
        if (httpAlert.begin(secureClient, targetAlertUrl)) {
          esp_task_wdt_reset();
          char idemKey[32];
          snprintf(idemKey, sizeof(idemKey), "%lu-%lu",
                   (unsigned long)normalJob.sessionID, (unsigned long)normalJob.eventSequence);
          addSupabaseAuthHeaders(httpAlert);
          httpAlert.addHeader("Content-Type", "application/json");
          httpAlert.addHeader("Idempotency-Key", idemKey);

          uint32_t outSess = snapClampAlert ? (normalJob.sessionID & 0x7FFFFFFFUL) : normalJob.sessionID;
          if (outSess == 0 && normalJob.sessionID != 0) outSess = 1;

          char aPayload[256];
          int n = snprintf(aPayload, sizeof(aPayload),
             "{\"session_id\":%lu,\"event_seq\":%lu,\"uptime_ms\":%lu,\"event_code\":%u,\"co_ppm\":%.1f,\"voc_ppm\":%.1f,\"lpg_ppm\":%.1f}",
             (unsigned long)outSess, (unsigned long)normalJob.eventSequence,
             (unsigned long)clampInt4Ms(normalJob.uptimeMs), normalJob.eventCode,
             safeJsonFloat(normalJob.co), safeJsonFloat(normalJob.voc), safeJsonFloat(normalJob.lpg));

          if (n > 0 && n < (int)sizeof(aPayload)) {
            payloadOk = true;
            esp_task_wdt_reset();
            httpCode = httpAlert.POST((uint8_t*)aPayload, (size_t)n);
            esp_task_wdt_reset();
            if (httpCode >= 400) {
              readBoundedHttpBody(httpAlert, errBody, sizeof(errBody));
            }
          }
          httpAlert.end();
        }
        secureClient.stop();
        esp_task_wdt_reset();
        xSemaphoreGive(tlsMutex);

        portENTER_CRITICAL(&statusMutex);
        if (payloadOk && httpCode > 0) {
          transportFailStreak = 0;
        } else if (transportFailStreak < 255) {
          transportFailStreak++;
        }
        portEXIT_CRITICAL(&statusMutex);

        bool treatDupAccept = false;
        bool triggeredFallback = false;
        if (payloadOk) {
          tryHandleAlertHttpError(httpCode, errBody, treatDupAccept, triggeredFallback);
        }

        if (payloadOk && (((httpCode >= 200 && httpCode < 300) || httpCode == 409) || treatDupAccept)) {
          poisonNorm4xx = 0;
          commitAcceptedToFlash(&normalJob, nullptr, false, true, true);
          normalRetryWait = false;
          normalBackoffMs = 5000UL;
        } else if (triggeredFallback) {
          poisonNorm4xx = 0;
          normalRetryWait = false;
          normalBackoffMs = 5000UL;
        } else if (payloadOk && (httpCode == 400 || httpCode == 422)) {
          if (poisonNormSess != normalJob.sessionID || poisonNormSeq != normalJob.eventSequence) {
            poisonNormSess = normalJob.sessionID;
            poisonNormSeq  = normalJob.eventSequence;
            poisonNorm4xx  = 1;
          } else {
            poisonNorm4xx++;
          }
          if (poisonNorm4xx >= 6) {
            poisonNorm4xx = 0;
            commitAcceptedToFlash(&normalJob, nullptr, false, true, false);
            normalRetryWait = false;
            normalBackoffMs = 5000UL;
            portENTER_CRITICAL(&statusMutex);
            cloudAlertFailed = true;
            cloudAlertOnline = false;
            lastAlertFailMs64 = monotonicMs64();
            portEXIT_CRITICAL(&statusMutex);
          } else {
            normalBackoffMs = 5000UL;
            normalRetryWait = true;
            lastNormalAttemptMs = millis();
            portENTER_CRITICAL(&statusMutex);
            recordAlertFailureLocked(false);
            portEXIT_CRITICAL(&statusMutex);
          }
        } else {
          poisonNorm4xx = 0;
          bool isHardAuthErr = (payloadOk && (httpCode == 401 || httpCode == 403 || httpCode == 404));
          normalBackoffMs = isHardAuthErr
            ? nextBackoffMs(normalBackoffMs, 15000UL, 30000UL, normalRetryWait)
            : nextBackoffMs(normalBackoffMs, 5000UL,  20000UL, normalRetryWait);
          normalRetryWait = true;
          lastNormalAttemptMs = millis();
          portENTER_CRITICAL(&statusMutex);
          recordAlertFailureLocked(isHardAuthErr);
          portEXIT_CRITICAL(&statusMutex);
        }
      }
    }

    urgentQueued = false;
    portENTER_CRITICAL(&statusMutex);
    urgentBackoffSnap = urgentRetryBackoffActive;
    for (uint8_t i = alertHead; i != alertTail; i = (i + 1) % ALERT_QUEUE_SIZE) {
      if (!alertQueue[i].serverAccepted && getEventPriority(alertQueue[i].eventCode) == 2) { urgentQueued = true; break; }
    }
    portEXIT_CRITICAL(&statusMutex);
    if (urgentQueued && !urgentBackoffSnap) {
      vTaskDelay(20 / portTICK_PERIOD_MS);
      continue;
    }

    if (!alertAttemptedThisLoop && telemetryBackoffOk && (canSendSyncJob || canSendLive)) {
      if (ESP.getFreeHeap() >= 44000UL && ESP.getMaxAllocHeap() >= 31000UL && tlsMutex &&
          xSemaphoreTake(tlsMutex, pdMS_TO_TICKS(1500)) == pdTRUE) {
        int httpCode = -1;
        bool payloadOk = false;
        char errBody[384];
        errBody[0] = '\0';

        const char* targetUrl = (usePlainTelFallback && supabasePlainUrl[0] != '\0')
                                  ? supabasePlainUrl : supabase_url;

        HTTPClient http;
        http.setReuse(false);
        http.setConnectTimeout(6500);
        http.setTimeout(6500);

        if (http.begin(secureClient, targetUrl)) {
          esp_task_wdt_reset();
          addSupabaseAuthHeaders(http);
          http.addHeader("Content-Type", "application/json");
          http.addHeader("Prefer", usePlainTelFallback
                                     ? "return=minimal"
                                     : "resolution=ignore-duplicates,return=minimal");

          uint32_t transitAgeMs = 0;
          now64 = monotonicMs64();
          if (hasSyncJob) {
            if (syncJob.rxValidThisBoot) {
              uint64_t diff64 = (now64 >= syncJob.rxMs64) ? (now64 - syncJob.rxMs64) : 0ULL;
              transitAgeMs = (diff64 > 2000000000ULL) ? 2000000000UL : (uint32_t)diff64;
            } else if (syncJob.rxEpochSec >= 1700000000UL) {
              if (t_now >= (time_t)syncJob.rxEpochSec) {
                uint64_t diffMs = (uint64_t)(t_now - (time_t)syncJob.rxEpochSec) * 1000ULL;
                transitAgeMs = (diffMs > 2000000000ULL) ? 2000000000UL : (uint32_t)diffMs;
              } else {
                transitAgeMs = 0;
              }
            } else {
              uint64_t sum64 = (uint64_t)syncJob.basePriorAgeMs + now64;
              transitAgeMs = (sum64 > 2000000000ULL) ? 2000000000UL : (uint32_t)sum64;
            }
            SystemPacket liveSnap;
            portENTER_CRITICAL(&dataMutex);
            liveSnap = liveData;
            portEXIT_CRITICAL(&dataMutex);
            if (snapDevLinkLive && (now64 >= snapDevRx64) && ((now64 - snapDevRx64) <= 5000ULL) &&
                liveSnap.magic == PACKET_MAGIC &&
                liveSnap.devSessionID == syncJob.pkt.devSessionID &&
                liveSnap.uptimeMs >= syncJob.pkt.uptimeMs) {
              uint64_t devDiff = (uint64_t)(liveSnap.uptimeMs - syncJob.pkt.uptimeMs);
              uint64_t rxLag   = now64 - snapDevRx64;
              uint64_t devMeasured64 = devDiff + rxLag;
              uint32_t devMeasured = (devMeasured64 > 2000000000ULL) ? 2000000000UL : (uint32_t)devMeasured64;
              if (devMeasured > transitAgeMs) transitAgeMs = devMeasured;
            }
          } else {
            transitAgeMs = (now64 >= snapDevRx64) ? (uint32_t)min((uint64_t)2000000000ULL, now64 - snapDevRx64) : 0UL;
          }

          uint32_t ageMs = (localPkt.sampleAgeMs <= 2000000000UL - transitAgeMs)
                             ? (localPkt.sampleAgeMs + transitAgeMs)
                             : 2000000000UL;
          uint32_t safeDrop = clampInt4Ms(localPkt.droppedEvents);
          uint32_t outDevSess  = useInt4ClampedPayload ? (localPkt.devSessionID  & 0x7FFFFFFFUL) : localPkt.devSessionID;
          uint32_t outNanoSess = useInt4ClampedPayload ? (localPkt.nanoSessionID & 0x7FFFFFFFUL) : localPkt.nanoSessionID;
          if (outDevSess == 0 && localPkt.devSessionID != 0) outDevSess = 1;
          if (outNanoSess == 0 && localPkt.nanoSessionID != 0) outNanoSess = 1;
          bool dhtOkOut = localPkt.temp_valid && localPkt.hum_valid;

          int n = snprintf(netTelPayloadBuf, sizeof(netTelPayloadBuf),
            "{\"session_id\":%lu,\"nano_session_id\":%lu,\"uptime_ms\":%lu,\"seq_id\":%lu,\"dev_seq_id\":%lu,"
            "\"data_age_ms\":%lu,\"co_ppm\":%.1f,\"co_valid\":%s,\"state_co\":%u,\"trend_co\":%u,"
            "\"voc_ppm\":%.1f,\"voc_valid\":%s,\"state_voc\":%u,\"trend_voc\":%u,"
            "\"lpg_ppm\":%.1f,\"lpg_valid\":%s,\"state_lpg\":%u,\"trend_lpg\":%u,"
            "\"temp\":%.1f,\"hum\":%.1f,\"dht_valid\":%s,\"alert_flag\":%s,\"system_alarm\":%s,"
            "\"system_fault\":%s,\"system_degraded\":%s,\"thermal_latched\":%s,\"nano_online\":%s,"
            "\"ze07_online\":%s,\"reset_reason\":%u,\"ev_loss\":%s,\"dropped_events\":%lu}",
            (unsigned long)outDevSess, (unsigned long)outNanoSess,
            (unsigned long)clampInt4Ms(localPkt.uptimeMs),
            (unsigned long)localPkt.nanoSequenceID, (unsigned long)localPkt.devSequenceID,
            (unsigned long)ageMs,
            safeJsonFloat(localPkt.co),  localPkt.co_valid  ? "true" : "false", localPkt.stateCO,  localPkt.trendCO,
            safeJsonFloat(localPkt.voc), localPkt.voc_valid ? "true" : "false", localPkt.stateVOC, localPkt.trendVOC,
            safeJsonFloat(localPkt.lpg), localPkt.lpg_valid ? "true" : "false", localPkt.stateLPG, localPkt.trendLPG,
            safeJsonFloat(localPkt.temp), safeJsonFloat(localPkt.hum), dhtOkOut ? "true" : "false",
            localPkt.alert_flag ? "true" : "false", localPkt.systemAlarm ? "true" : "false",
            localPkt.systemFault ? "true" : "false", localPkt.systemDegraded ? "true" : "false",
            localPkt.highTempLatched ? "true" : "false", localPkt.nano_online ? "true" : "false",
            localPkt.ze07_online ? "true" : "false", localPkt.resetReason,
            localPkt.eventLossLatched ? "true" : "false", (unsigned long)safeDrop);

          if (n > 0 && n < (int)sizeof(netTelPayloadBuf)) {
            payloadOk = true;
            esp_task_wdt_reset();
            httpCode = http.POST((uint8_t*)netTelPayloadBuf, (size_t)n);
            esp_task_wdt_reset();
            if (httpCode >= 400) {
              readBoundedHttpBody(http, errBody, sizeof(errBody));
            }
          }
          http.end();
        }
        secureClient.stop();
        esp_task_wdt_reset();
        xSemaphoreGive(tlsMutex);

        portENTER_CRITICAL(&statusMutex);
        if (payloadOk && httpCode > 0) {
          transportFailStreak = 0;
        } else if (transportFailStreak < 255) {
          transportFailStreak++;
        }
        portEXIT_CRITICAL(&statusMutex);

        bool telDupAccept = (payloadOk && (httpCode == 400 || httpCode == 422 || httpCode == 500) &&
                             isBodyDuplicateSuccess(errBody));

        if (payloadOk && ((httpCode >= 200 && httpCode < 300) || httpCode == 409 || telDupAccept)) {
          telemetryRetryWait = false;
          telemetryBackoffMs = 3000UL;
          telemetryFailCount = 0;
          poisonSync4xxCount = 0;
          if (telemetrySuccessCount < 255) telemetrySuccessCount++;

          if (!hasSyncJob) {
            lastPostedUptime = localPkt.uptimeMs;
            lastPostedSessionID = localPkt.devSessionID;
          }

          portENTER_CRITICAL(&statusMutex);
          if (telemetrySuccessCount >= 1) {
            cloudOnline = true;
            if (!cloudAlertFailed) cloudAlertOnline = true;
          }
          cloudEverSucceeded = true;
          lastCloudSuccessMs64 = monotonicMs64();
          portEXIT_CRITICAL(&statusMutex);

          if (hasSyncJob) {
            commitAcceptedToFlash(nullptr, &syncJob, false, false);
          } else if (hasLegacySync) {
            commitAcceptedToFlash(nullptr, nullptr, true, false);
          }
        } else {
          bool triggeredAdaptiveFallback = false;
          if (payloadOk && httpCode == 400) {
            if (!usePlainTelFallback && supabasePlainUrl[0] != '\0' &&
                (containsIgnoreCase(errBody, "42P10") ||
                 containsIgnoreCase(errBody, "ON CONFLICT") ||
                 containsIgnoreCase(errBody, "constraint") ||
                 containsIgnoreCase(errBody, "unique"))) {
              usePlainTelFallback = true;
              plainFallbackSinceMs = millis();
              triggeredAdaptiveFallback = true;
            }
            if (!useInt4ClampedPayload &&
                (containsIgnoreCase(errBody, "22003") ||
                 containsIgnoreCase(errBody, "out of range"))) {
              useInt4ClampedPayload = true;
              triggeredAdaptiveFallback = true;
            }
          }

          if (triggeredAdaptiveFallback) {
            telemetryRetryWait = false;
            telemetryBackoffMs = 3000UL;
            poisonSync4xxCount = 0;
          } else {
            if (hasSyncJob && payloadOk && (httpCode == 400 || httpCode == 404 || httpCode == 422)) {
              if (poisonSyncSess != syncJob.sessionID || poisonSyncReqId != syncJob.syncRequestId) {
                poisonSyncSess = syncJob.sessionID;
                poisonSyncReqId = syncJob.syncRequestId;
                poisonSync4xxCount = 1;
              } else if (++poisonSync4xxCount >= 4) {
                poisonSync4xxCount = 0;
                commitAcceptedToFlash(nullptr, &syncJob, false, false);
              }
            } else if (!hasSyncJob) {
              poisonSync4xxCount = 0;
            }

            bool isServerBusy = (httpCode == 429 || httpCode >= 500);
            telemetryBackoffMs = isServerBusy
              ? nextBackoffMs(telemetryBackoffMs, 5000UL, 20000UL, telemetryRetryWait)
              : nextBackoffMs(telemetryBackoffMs, 3000UL, 12000UL, telemetryRetryWait);
            telemetryRetryWait = true;
            lastTelemetryFailMs = millis();
            telemetrySuccessCount = 0;
            if (telemetryFailCount < 255) telemetryFailCount++;
            if (telemetryFailCount >= 3) {
              portENTER_CRITICAL(&statusMutex);
              cloudOnline = false;
              cloudAlertOnline = (!cloudAlertFailed && cloudAlertEverSucceeded && wifiConnected);
              portEXIT_CRITICAL(&statusMutex);
            }
          }
        }
        hasPostedOnce = true;
        lastPost = millis();
      }
    } else if (!hasSyncJob && !hasLegacySync && (!hasPostedOnce || (now - lastPost > 2000UL)) &&
               snapDevLinkLive && snapHaveDevSession && !isNewReading) {
      hasPostedOnce = true;
      lastPost = millis();
    }

    // Shared watchdog across urgentNetTask + networkTask: recover wedged STA after 20+ TLS/TCP failures
    bool doWifiKick = false;
    portENTER_CRITICAL(&statusMutex);
    if (transportFailStreak >= 20) doWifiKick = true;
    portEXIT_CRITICAL(&statusMutex);

    if (doWifiKick &&
        (!hasKickedWifiOnce || (now - lastWiFiRecoveryMs >= 60000UL)) &&
        tlsMutex && xSemaphoreTake(tlsMutex, pdMS_TO_TICKS(1500)) == pdTRUE) {
      WiFi.disconnect(false);
      vTaskDelay(100 / portTICK_PERIOD_MS);
      WiFi.begin(ssid, pass);
      lastWiFiRecoveryMs = millis();
      lastWiFiCheck = lastWiFiRecoveryMs;
      hasKickedWifiOnce = true;
      portENTER_CRITICAL(&statusMutex);
      transportFailStreak = 0;
      cloudOnline = false;
      cloudAlertOnline = false;
      cloudAlertFailed = false;
      alertFailStreak = 0;
      lastAlertFailMs64 = 0;
      timeReady = false;
      portEXIT_CRITICAL(&statusMutex);
      telemetrySuccessCount = 0;
      telemetryFailCount = 0;
      ntpFailStreak = 0;
      sntpRequested = false;
      xSemaphoreGive(tlsMutex);
    }

    vTaskDelay(10 / portTICK_PERIOD_MS);
  }
}

// --------- SHARED ALERT / SD-PEND / SYNC STAGING HELPERS ---------
static bool isInSdPendingLocked(uint32_t sess, uint32_t seq) {
  for (uint8_t i = 0; i < sdPendCount; i++) {
    if (sdPendQueue[i].sessionID == sess && sdPendQueue[i].eventSequence == seq) return true;
  }
  return false;
}

static bool stageAlertIfCritical(const EventPacket &evPkt, bool isUrgentLane) {
  if (!isCriticalEvent(evPkt.eventCode)) return true;
  if (!queueTxMutex || xSemaphoreTake(queueTxMutex, pdMS_TO_TICKS(5000)) != pdTRUE) return false;

  bool alertProcessed = false;
  bool alreadyQueuedOrSeen = false;
  uint8_t used = 0;
  uint8_t cap  = isUrgentLane ? (ALERT_QUEUE_SIZE - 1) : ALERT_NORMAL_CAP;

  portENTER_CRITICAL(&statusMutex);
  if (isUrgentLane) {
    if ((haveQueuedUrgent && evPkt.sessionID == lastQueuedUrgentSessionID && evPkt.eventSequence <= lastQueuedUrgentSeq) ||
        isSessionSeqCovered(recentUrgentWatermarks, RECENT_ALERT_WM_SLOTS, evPkt.sessionID, evPkt.eventSequence)) {
      alreadyQueuedOrSeen = true;
    }
  } else {
    if ((haveQueuedNormal && evPkt.sessionID == lastQueuedNormalSessionID && evPkt.eventSequence <= lastQueuedNormalSeq) ||
        isSessionSeqCovered(recentNormalWatermarks, RECENT_ALERT_WM_SLOTS, evPkt.sessionID, evPkt.eventSequence)) {
      alreadyQueuedOrSeen = true;
    }
  }
  if (!alreadyQueuedOrSeen) {
    for (uint8_t i = alertHead; i != alertTail; i = (i + 1) % ALERT_QUEUE_SIZE) {
      if (alertQueue[i].sessionID == evPkt.sessionID &&
          alertQueue[i].eventSequence == evPkt.eventSequence) {
        alreadyQueuedOrSeen = true;
        break;
      }
    }
  }
  used = (alertTail >= alertHead) ? (alertTail - alertHead) : (ALERT_QUEUE_SIZE - alertHead + alertTail);
  portEXIT_CRITICAL(&statusMutex);

  if (alreadyQueuedOrSeen) {
    alertProcessed = true;
  } else if (used < cap) {
    portENTER_CRITICAL(&statusMutex);
    populateFlashStoreLocked(flashWorkStore);
    portEXIT_CRITICAL(&statusMutex);

    uint8_t cnt = flashWorkStore.count;
    if (cnt < 32) {
      flashWorkStore.items[cnt].sessionID     = evPkt.sessionID;
      flashWorkStore.items[cnt].eventSequence = evPkt.eventSequence;
      flashWorkStore.items[cnt].uptimeMs      = evPkt.uptimeMs;
      flashWorkStore.items[cnt].eventCode     = evPkt.eventCode;
      flashWorkStore.items[cnt].co            = evPkt.snapCO;
      flashWorkStore.items[cnt].voc           = evPkt.snapVOC;
      flashWorkStore.items[cnt].lpg           = evPkt.snapLPG;
      cnt++;
      flashWorkStore.count = cnt;

      if (isUrgentLane) {
        flashWorkStore.haveQUrg = 1;
        flashWorkStore.queuedUrgSess = evPkt.sessionID;
        flashWorkStore.queuedUrgSeq = evPkt.eventSequence;
        appendWmToFlashArray(flashWorkStore.recentUrg, evPkt.sessionID, evPkt.eventSequence);
      } else {
        flashWorkStore.haveQNorm = 1;
        flashWorkStore.queuedNormSess = evPkt.sessionID;
        flashWorkStore.queuedNormSeq = evPkt.eventSequence;
        appendWmToFlashArray(flashWorkStore.recentNorm, evPkt.sessionID, evPkt.eventSequence);
      }

      bool flashOk = writeFlashAlertRaw(flashWorkStore, alertStoreGen + 1);
      bool allowRamFallback = (!flashOk && (!littleFsReady || flashWriteFailStreak >= 3));

      portENTER_CRITICAL(&statusMutex);
      camFlashHealthy = flashOk;
      if (flashOk || allowRamFallback) {
        if (flashOk) {
          flashNeedsRecoverySync = false;
          compactAcceptedQueuesLocked();
        } else {
          flashNeedsRecoverySync = true;
        }
        uint8_t postUsed = (alertTail >= alertHead) ? (alertTail - alertHead) : (ALERT_QUEUE_SIZE - alertHead + alertTail);
        if (postUsed < (ALERT_QUEUE_SIZE - 1)) {
          alertQueue[alertTail].sessionID      = evPkt.sessionID;
          alertQueue[alertTail].eventSequence  = evPkt.eventSequence;
          alertQueue[alertTail].uptimeMs       = evPkt.uptimeMs;
          alertQueue[alertTail].eventCode      = evPkt.eventCode;
          alertQueue[alertTail].co             = evPkt.snapCO;
          alertQueue[alertTail].voc            = evPkt.snapVOC;
          alertQueue[alertTail].lpg            = evPkt.snapLPG;
          alertQueue[alertTail].serverAccepted = false;
          alertTail = (alertTail + 1) % ALERT_QUEUE_SIZE;
          if (isUrgentLane) {
            haveQueuedUrgent = true;
            lastQueuedUrgentSessionID = evPkt.sessionID;
            lastQueuedUrgentSeq = evPkt.eventSequence;
            recordSessionSeq(recentUrgentWatermarks, RECENT_ALERT_WM_SLOTS, recentUrgentWmTick,
                             evPkt.sessionID, evPkt.eventSequence);
          } else {
            haveQueuedNormal = true;
            lastQueuedNormalSessionID = evPkt.sessionID;
            lastQueuedNormalSeq = evPkt.eventSequence;
            recordSessionSeq(recentNormalWatermarks, RECENT_ALERT_WM_SLOTS, recentNormalWmTick,
                             evPkt.sessionID, evPkt.eventSequence);
          }
          alertProcessed = true;
        }
      }
      portEXIT_CRITICAL(&statusMutex);
    }
  }
  xSemaphoreGive(queueTxMutex);
  return alertProcessed;
}

static bool stageEventToSdPend(const EventPacket &evPkt) {
  if (!isDurableCalibEvent(evPkt.eventCode) && !isCriticalEvent(evPkt.eventCode)) return false;
  if (!queueTxMutex || xSemaphoreTake(queueTxMutex, pdMS_TO_TICKS(5000)) != pdTRUE) return false;

  bool sdProcessed = false;
  bool alreadyPending = false;
  bool canStage = false;
  uint8_t evictIdx = SD_PEND_CAP;

  portENTER_CRITICAL(&statusMutex);
  alreadyPending = isInSdPendingLocked(evPkt.sessionID, evPkt.eventSequence);
  if (!alreadyPending) {
    if (sdPendCount < SD_PEND_CAP) {
      populateFlashStoreLocked(flashWorkStore);
      flashWorkStore.sdPend[flashWorkStore.sdPendCount].sessionID     = evPkt.sessionID;
      flashWorkStore.sdPend[flashWorkStore.sdPendCount].eventSequence = evPkt.eventSequence;
      flashWorkStore.sdPend[flashWorkStore.sdPendCount].uptimeMs      = evPkt.uptimeMs;
      flashWorkStore.sdPend[flashWorkStore.sdPendCount].eventCode     = evPkt.eventCode;
      flashWorkStore.sdPend[flashWorkStore.sdPendCount].isOverridden  = evPkt.isOverridden ? 1 : 0;
      flashWorkStore.sdPendCount++;
      canStage = true;
    } else if (isDurableCalibEvent(evPkt.eventCode)) {
      for (uint8_t i = 0; i < sdPendCount; i++) {
        if (!isDurableCalibEvent(sdPendQueue[i].eventCode)) {
          evictIdx = i;
          break;
        }
      }
      if (evictIdx < sdPendCount) {
        populateFlashStoreLocked(flashWorkStore);
        for (uint8_t i = evictIdx + 1; i < flashWorkStore.sdPendCount; i++) {
          flashWorkStore.sdPend[i - 1] = flashWorkStore.sdPend[i];
        }
        uint8_t lastSlot = flashWorkStore.sdPendCount - 1;
        flashWorkStore.sdPend[lastSlot].sessionID     = evPkt.sessionID;
        flashWorkStore.sdPend[lastSlot].eventSequence = evPkt.eventSequence;
        flashWorkStore.sdPend[lastSlot].uptimeMs      = evPkt.uptimeMs;
        flashWorkStore.sdPend[lastSlot].eventCode     = evPkt.eventCode;
        flashWorkStore.sdPend[lastSlot].isOverridden  = evPkt.isOverridden ? 1 : 0;
        canStage = true;
      }
    }
  }
  portEXIT_CRITICAL(&statusMutex);

  if (alreadyPending) {
    sdProcessed = true;
  } else if (canStage) {
    bool flashOk = writeFlashAlertRaw(flashWorkStore, alertStoreGen + 1);
    bool allowRamFallback = (!flashOk && (!littleFsReady || flashWriteFailStreak >= 3));
    portENTER_CRITICAL(&statusMutex);
    camFlashHealthy = flashOk;
    if (flashOk || allowRamFallback) {
      if (!flashOk) flashNeedsRecoverySync = true;
      if (evictIdx < sdPendCount) {
        for (uint8_t i = evictIdx + 1; i < sdPendCount; i++) sdPendQueue[i - 1] = sdPendQueue[i];
        sdPendCount--;
      }
      sdPendQueue[sdPendCount].sessionID     = evPkt.sessionID;
      sdPendQueue[sdPendCount].eventSequence = evPkt.eventSequence;
      sdPendQueue[sdPendCount].uptimeMs      = evPkt.uptimeMs;
      sdPendQueue[sdPendCount].eventCode     = evPkt.eventCode;
      sdPendQueue[sdPendCount].isOverridden  = evPkt.isOverridden;
      sdPendCount++;
      sdPendFlashRetryBackoff = false;
      sdProcessed = true;
    }
    portEXIT_CRITICAL(&statusMutex);
  }
  xSemaphoreGive(queueTxMutex);
  return sdProcessed;
}

static void handleIncomingSyncPacket(const SystemPacket &syncPkt, uint64_t now64) {
  if (syncPkt.magic != PACKET_MAGIC || syncPkt.version != PROTOCOL_VERSION ||
      syncPkt.devSessionID == 0 || syncPkt.devSequenceID == 0 || syncPkt.syncRequestId == 0) return;

  bool alreadySeen = false;
  uint32_t maxWmSeq = 0;

  portENTER_CRITICAL(&statusMutex);
  if (isSessionSeqCovered(recentSyncWatermarks, RECENT_ALERT_WM_SLOTS, syncPkt.devSessionID, syncPkt.syncRequestId)) {
    alreadySeen = true;
    getSessionMaxSeq(recentSyncWatermarks, RECENT_ALERT_WM_SLOTS, syncPkt.devSessionID, maxWmSeq);
    if (lastAckedSyncSessionID != syncPkt.devSessionID || lastAckedSyncReqId < maxWmSeq) {
      lastAckedSyncSessionID = syncPkt.devSessionID;
      lastAckedSyncReqId     = maxWmSeq;
    }
  }
  portEXIT_CRITICAL(&statusMutex);

  if (alreadySeen) return;

  if (!queueTxMutex || xSemaphoreTake(queueTxMutex, pdMS_TO_TICKS(5000)) != pdTRUE) return;

  bool dup = false;
  bool canStage = false;
  uint32_t rxEpoch = 0;
  time_t t_rx;
  time(&t_rx);
  if (t_rx >= 1700000000L) rxEpoch = (uint32_t)t_rx;

  portENTER_CRITICAL(&statusMutex);
  if (isSessionSeqCovered(recentSyncWatermarks, RECENT_ALERT_WM_SLOTS, syncPkt.devSessionID, syncPkt.syncRequestId)) {
    dup = true;
    getSessionMaxSeq(recentSyncWatermarks, RECENT_ALERT_WM_SLOTS, syncPkt.devSessionID, maxWmSeq);
    lastAckedSyncSessionID = syncPkt.devSessionID;
    lastAckedSyncReqId     = maxWmSeq;
  } else {
    for (uint8_t i = 0; i < syncJobCount && i < SYNC_JOB_CAP; i++) {
      if (syncJobQueue[i].sessionID == syncPkt.devSessionID &&
          syncJobQueue[i].syncRequestId == syncPkt.syncRequestId) {
        dup = true;
        break;
      }
    }
  }
  if (!dup && syncJobCount < SYNC_JOB_CAP) {
    populateFlashStoreLocked(flashWorkStore);
    flashWorkStore.syncJobs[flashWorkStore.syncJobCount].sessionID     = syncPkt.devSessionID;
    flashWorkStore.syncJobs[flashWorkStore.syncJobCount].syncRequestId = syncPkt.syncRequestId;
    flashWorkStore.syncJobs[flashWorkStore.syncJobCount].rxEpochSec    = rxEpoch;
    flashWorkStore.syncJobs[flashWorkStore.syncJobCount].priorAgeMs    = 0;
    flashWorkStore.syncJobs[flashWorkStore.syncJobCount].pkt           = syncPkt;
    flashWorkStore.syncJobCount++;
    flashWorkStore.lastAckedSyncSessionID = syncPkt.devSessionID;
    flashWorkStore.lastAckedSyncReqId     = syncPkt.syncRequestId;
    appendWmToFlashArray(flashWorkStore.recentSync, syncPkt.devSessionID, syncPkt.syncRequestId);
    canStage = true;
  }
  portEXIT_CRITICAL(&statusMutex);

  if (canStage) {
    bool flashOk = writeFlashAlertRaw(flashWorkStore, alertStoreGen + 1);
    bool allowRamFallback = (!flashOk && (!littleFsReady || flashWriteFailStreak >= 3));
    portENTER_CRITICAL(&statusMutex);
    camFlashHealthy = flashOk;
    if (flashOk || allowRamFallback) {
      if (!flashOk) flashNeedsRecoverySync = true;
      syncJobQueue[syncJobCount].sessionID         = syncPkt.devSessionID;
      syncJobQueue[syncJobCount].syncRequestId     = syncPkt.syncRequestId;
      syncJobQueue[syncJobCount].rxMs64            = now64;
      syncJobQueue[syncJobCount].rxEpochSec        = rxEpoch;
      syncJobQueue[syncJobCount].basePriorAgeMs    = 0;
      syncJobQueue[syncJobCount].rtcLastKnownAgeMs = 0;
      syncJobQueue[syncJobCount].rxValidThisBoot   = true;
      syncJobQueue[syncJobCount].serverAccepted    = false;
      syncJobQueue[syncJobCount].pkt               = syncPkt;
      syncJobCount++;
      recordSessionSeq(recentSyncWatermarks, RECENT_ALERT_WM_SLOTS, recentSyncWmTick,
                       syncPkt.devSessionID, syncPkt.syncRequestId);
      lastAckedSyncSessionID = syncPkt.devSessionID;
      lastAckedSyncReqId     = syncPkt.syncRequestId;
    }
    portEXIT_CRITICAL(&statusMutex);
  }
  xSemaphoreGive(queueTxMutex);
}

static void handleIncomingEventUart(const EventPacket &evPkt, bool isUrgentLane) {
  if (evPkt.sessionID == 0 || evPkt.eventSequence == 0) return;

  bool alertOk = stageAlertIfCritical(evPkt, isUrgentLane);

  bool alreadyAcked = false;
  bool sdCanWriteNow = false;
  bool sdUnavailable = false;
  bool handoffToSd = false;

  portENTER_CRITICAL(&statusMutex);
  alreadyAcked = isUrgentLane
    ? (evPkt.sessionID == lastAckedUrgentSessionID && evPkt.eventSequence <= lastAckedUrgentSeq)
    : (evPkt.sessionID == lastAckedEventSessionID  && evPkt.eventSequence <= lastAckedEventSeq);

  if (!alreadyAcked) {
    SdMailboxItem &mb = isUrgentLane ? sdUrgMailbox : sdNormMailbox;
    if (mb.pending) {
      if (mb.pkt.sessionID == evPkt.sessionID && mb.pkt.eventSequence == evPkt.eventSequence &&
          alertOk && !mb.alertOk) {
        mb.alertOk = true;
      }
      portEXIT_CRITICAL(&statusMutex);
      return;
    }

    sdCanWriteNow = (sdMounted && sdEventHealthy && sdRotState == 0 && sdHeadersAndWmReady);
    if (sdCanWriteNow) {
      mb.pkt = evPkt;
      mb.alertOk = alertOk;
      mb.pending = true;
      handoffToSd = true;
    } else {
      sdUnavailable = (!sdMounted || !sdEventHealthy);
    }
  }
  portEXIT_CRITICAL(&statusMutex);

  if (alreadyAcked || handoffToSd) return;

  bool sdProcessed = stageEventToSdPend(evPkt);
  bool sdBypassForAlert   = (isCriticalEvent(evPkt.eventCode) && sdUnavailable);
  bool allowAckWhenSdDown = (!isCriticalEvent(evPkt.eventCode) && !isDurableCalibEvent(evPkt.eventCode) && sdUnavailable);

  if (alertOk && (sdProcessed || sdBypassForAlert || allowAckWhenSdDown)) {
    portENTER_CRITICAL(&statusMutex);
    if (isUrgentLane) {
      if (evPkt.sessionID != lastAckedUrgentSessionID || evPkt.eventSequence > lastAckedUrgentSeq) {
        lastAckedUrgentSessionID = evPkt.sessionID;
        lastAckedUrgentSeq = evPkt.eventSequence;
      }
    } else {
      if (evPkt.sessionID != lastAckedEventSessionID || evPkt.eventSequence > lastAckedEventSeq) {
        lastAckedEventSessionID = evPkt.sessionID;
        lastAckedEventSeq = evPkt.eventSequence;
      }
    }
    portEXIT_CRITICAL(&statusMutex);
  }
}

// --------- CORE 1 (HIGH PRIO): DEDICATED UART RX/TX & HEARTBEAT ---------
void uartTask(void * pvParameters) {
  esp_task_wdt_add(NULL);

  unsigned long lastStatusTx = 0;
  unsigned long lastSyncAgeTickMs = 0;

  for (;;) {
    esp_task_wdt_reset();
    unsigned long now = millis();
    uint64_t now64 = monotonicMs64();

    uint16_t rxLen;
    uint8_t rxGuard = 64;
    while (rxGuard-- && (rxLen = devTransfer.available()) > 0) {
      uint8_t id = devTransfer.currentPacketID();

      if (id == PKT_ID_SYSTEM && rxLen == sizeof(SystemPacket)) {
        SystemPacket incPkt;
        devTransfer.rxObj(incPkt);
        if (incPkt.magic == PACKET_MAGIC && incPkt.version == PROTOCOL_VERSION &&
            incPkt.devSessionID != 0 && incPkt.devSequenceID != 0) {
          uint32_t snapDevSess, snapDevSeq;
          bool snapHaveSess;
          portENTER_CRITICAL(&statusMutex);
          snapDevSess = lastDevSessionID;
          snapDevSeq = lastDevSequenceID;
          snapHaveSess = haveDevSession;
          portEXIT_CRITICAL(&statusMutex);

          bool isNewSess = (!snapHaveSess || incPkt.devSessionID != snapDevSess);
          if (isNewSess || incPkt.devSequenceID > snapDevSeq) {
            portENTER_CRITICAL(&dataMutex);
            liveData = incPkt;
            portEXIT_CRITICAL(&dataMutex);

            portENTER_CRITICAL(&statusMutex);
            haveDevSession = true;
            devLinkLive = true;
            lastDevSessionID = incPkt.devSessionID;
            lastDevSequenceID = incPkt.devSequenceID;
            lastDevRx64 = monotonicMs64();
            portEXIT_CRITICAL(&statusMutex);
          }
        }
      } else if (id == PKT_ID_SYNC && rxLen == sizeof(SystemPacket)) {
        SystemPacket syncPkt;
        devTransfer.rxObj(syncPkt);
        handleIncomingSyncPacket(syncPkt, monotonicMs64());
      } else if (id == PKT_ID_URGENT_EVENT && rxLen == sizeof(EventPacket)) {
        EventPacket evPkt;
        devTransfer.rxObj(evPkt);
        if (evPkt.magic == PACKET_MAGIC && evPkt.version == PROTOCOL_VERSION) {
          handleIncomingEventUart(evPkt, true);
        }
      } else if (id == PKT_ID_EVENT && rxLen == sizeof(EventPacket)) {
        EventPacket evPkt;
        devTransfer.rxObj(evPkt);
        if (evPkt.magic == PACKET_MAGIC && evPkt.version == PROTOCOL_VERSION) {
          handleIncomingEventUart(evPkt, false);
        }
      }
    }

    // Expire devLinkLive cleanly after 3s without RX (rollover-safe)
    now64 = monotonicMs64();
    portENTER_CRITICAL(&statusMutex);
    if (devLinkLive && (now64 >= lastDevRx64) && ((now64 - lastDevRx64) > 3000ULL)) {
      devLinkLive = false;
    }
    portEXIT_CRITICAL(&statusMutex);

    if (now - lastSyncAgeTickMs >= 1000UL) {
      lastSyncAgeTickMs = now;
      bool linkLiveSnap = false;
      uint64_t devRxSnap64 = 0;
      portENTER_CRITICAL(&statusMutex);
      linkLiveSnap = devLinkLive && (now64 >= lastDevRx64) && ((now64 - lastDevRx64) <= 5000ULL);
      devRxSnap64 = lastDevRx64;
      portEXIT_CRITICAL(&statusMutex);

      SystemPacket liveSnap;
      bool snapOk = false;
      if (linkLiveSnap) {
        portENTER_CRITICAL(&dataMutex);
        liveSnap = liveData;
        portEXIT_CRITICAL(&dataMutex);
        snapOk = (liveSnap.magic == PACKET_MAGIC);
      }

      portENTER_CRITICAL(&statusMutex);
      for (uint8_t i = 0; i < syncJobCount && i < SYNC_JOB_CAP; i++) {
        if (!syncJobQueue[i].serverAccepted && syncJobQueue[i].rxEpochSec == 0) {
          uint64_t cur64 = syncJobQueue[i].rxValidThisBoot
            ? ((now64 >= syncJobQueue[i].rxMs64) ? (now64 - syncJobQueue[i].rxMs64) : 0ULL)
            : ((uint64_t)syncJobQueue[i].basePriorAgeMs + now64);
          if (snapOk && liveSnap.devSessionID == syncJobQueue[i].pkt.devSessionID &&
              liveSnap.uptimeMs >= syncJobQueue[i].pkt.uptimeMs) {
            uint64_t devDiff = (uint64_t)(liveSnap.uptimeMs - syncJobQueue[i].pkt.uptimeMs);
            uint64_t rxLag   = (now64 >= devRxSnap64) ? (now64 - devRxSnap64) : 0ULL;
            uint64_t devMeasured = devDiff + rxLag;
            if (devMeasured > cur64) cur64 = devMeasured;
          }
          uint32_t cur = (cur64 > 2000000000ULL) ? 2000000000UL : (uint32_t)cur64;
          if (cur > syncJobQueue[i].rtcLastKnownAgeMs) {
            syncJobQueue[i].rtcLastKnownAgeMs = cur;
          }
        }
      }
      portEXIT_CRITICAL(&statusMutex);
    }

    if (now - lastStatusTx >= 250UL) {
      StatusPacket returnPkt;
      returnPkt.magic = PACKET_MAGIC;
      returnPkt.version = PROTOCOL_VERSION;
      portENTER_CRITICAL(&statusMutex);
      returnPkt.wifiConnected = wifiConnected;
      returnPkt.sdMounted = sdMounted;
      returnPkt.sdLogHealthy = sdLogHealthy;
      returnPkt.sdEventHealthy = sdEventHealthy;
      returnPkt.cloudOnline = cloudOnline;
      returnPkt.cloudAlertOnline = cloudAlertOnline;
      returnPkt.cloudEverSucceeded = cloudEverSucceeded;
      returnPkt.camFlashHealthy = camFlashHealthy;
      uint8_t activeAlerts = 0;
      for (uint8_t i = alertHead; i != alertTail; i = (i + 1) % ALERT_QUEUE_SIZE) {
        if (!alertQueue[i].serverAccepted) activeAlerts++;
      }
      returnPkt.camAlertCount = activeAlerts;
      if (cloudEverSucceeded && now64 >= lastCloudSuccessMs64) {
        uint64_t age64 = now64 - lastCloudSuccessMs64;
        returnPkt.msSinceLastCloudSuccess = (age64 >= 0xFFFFFFFFULL) ? 0xFFFFFFFFUL : (uint32_t)age64;
      } else {
        returnPkt.msSinceLastCloudSuccess = 0xFFFFFFFFUL;
      }
      returnPkt.ackEventSessionID  = lastAckedEventSessionID;
      returnPkt.ackEventSeq        = lastAckedEventSeq;
      returnPkt.ackUrgentSessionID = lastAckedUrgentSessionID;
      returnPkt.ackUrgentSeq       = lastAckedUrgentSeq;
      returnPkt.ackSyncSessionID   = lastAckedSyncSessionID;
      returnPkt.ackSyncReqId       = lastAckedSyncReqId;
      portEXIT_CRITICAL(&statusMutex);

      uint16_t stLen = devTransfer.txObj(returnPkt);
      devTransfer.sendData(stLen, PKT_ID_STATUS);
      lastStatusTx = now;
    }

    vTaskDelay(8 / portTICK_PERIOD_MS);
  }
}

// --------- CORE 1: NON-DESTRUCTIVE SD LOGGING, CRASH-SAFE ROTATION JOURNAL & 7-DAY WATERMARKS ---------
long lastSavedEpochDay = -1;
long currentEpochDay = -1;
bool hasReadSavedDate = false;
bool hasReadSavedRotMs = false;
bool hasReadSavedRotJournal = false;
bool timeSynced = false;
bool wasMounted = false;
uint8_t rotFailCount = 0;

static bool renameToUniqueBackup(const char* srcPath, const char* prefix) {
  char bak[40];
  for (int n = 1; n <= 99; n++) {
    snprintf(bak, sizeof(bak), "%s_%d.bak", prefix, n);
    if (!SD_MMC.exists(bak)) {
      return SD_MMC.rename(srcPath, bak);
    }
  }
  return false;
}

enum HeaderReadResult { HR_IO_ERR = 0, HR_EMPTY = 1, HR_MISMATCH_OR_LONG = 2, HR_LINE_OK = 3 };

static HeaderReadResult readFirstLineExact(File &f, size_t fsize, char* buf, size_t maxLen) {
  if (fsize == 0) return HR_EMPTY;
  size_t len = 0;
  bool hitNewline = false;
  while (f.available()) {
    int ch = f.read();
    if (ch < 0 || ch == 0) return HR_IO_ERR;
    if (ch == '\n') { hitNewline = true; break; }
    if (len < maxLen - 1) {
      buf[len++] = (char)ch;
    } else {
      return HR_MISMATCH_OR_LONG;
    }
  }
  if (!hitNewline && f.position() != fsize) return HR_IO_ERR;
  buf[len] = '\0';
  trimRight(buf);
  return HR_LINE_OK;
}

static bool ensureTrailingNewline(const char* filepath) {
  File f = SD_MMC.open(filepath, FILE_READ);
  if (!f) return false;
  size_t fsize = f.size();
  if (fsize == 0) { f.close(); return true; }
  if (!f.seek(fsize - 1)) { f.close(); return false; }
  int lastCh = f.read();
  f.close();
  if (lastCh < 0) return false;
  if (lastCh == '\n') return true;
  File fa = SD_MMC.open(filepath, FILE_APPEND);
  if (!fa) return false;
  size_t w = fa.print("\n");
  fa.flush();
  fa.close();
  return (w == 1);
}

static bool scanEventsFileForWatermarks(const char* path) {
  if (!SD_MMC.exists(path)) return true;
  File f = SD_MMC.open(path, FILE_READ);
  if (!f) return false;
  size_t expectedSize = f.size();
  size_t totalBytesRead = 0;

  auto processCsvLine = [&](const char* line) {
    unsigned long sess = 0, up = 0, seq = 0;
    unsigned int code = 0;
    int ovr = 0;
    char trail = 0;
    if (sscanf(line, "%lu,%lu,%lu,%u,%d%c", &sess, &up, &seq, &code, &ovr, &trail) == 5 &&
        sess != 0 && seq != 0 && (ovr == 0 || ovr == 1)) {
      if (getEventPriority((uint16_t)code) == 2) {
        recordSessionSeq(sdUrgentWatermarks, RECENT_SD_WM_SLOTS, sdUrgentWmTick, (uint32_t)sess, (uint32_t)seq);
        haveWrittenUrgent = true;
        lastWrittenUrgentSessionID = (uint32_t)sess;
        lastWrittenUrgentSeq = (uint32_t)seq;
      } else {
        recordSessionSeq(sdNormalWatermarks, RECENT_SD_WM_SLOTS, sdNormalWmTick, (uint32_t)sess, (uint32_t)seq);
        haveWrittenNormal = true;
        lastWrittenNormalSessionID = (uint32_t)sess;
        lastWrittenNormalSeq = (uint32_t)seq;
      }
    }
  };

  static uint8_t rbuf[1024];
  char line[96];
  size_t len = 0;
  bool skipLongLine = false;
  uint16_t lineCount = 0;

  while (true) {
    size_t nRead = f.read(rbuf, sizeof(rbuf));
    if (nRead == 0 || nRead > sizeof(rbuf)) break;
    totalBytesRead += nRead;
    for (size_t i = 0; i < nRead; i++) {
      uint8_t ch = rbuf[i];
      if (ch == '\r') continue;
      if (ch == '\n') {
        if (!skipLongLine && len > 0) {
          line[len] = '\0';
          processCsvLine(line);
        }
        len = 0;
        skipLongLine = false;
        if (++lineCount >= 100) {
          lineCount = 0;
          esp_task_wdt_reset();
        }
      } else if (!skipLongLine) {
        if (len < sizeof(line) - 1) {
          line[len++] = (char)ch;
        } else {
          skipLongLine = true;
        }
      }
    }
    esp_task_wdt_reset();
  }
  if (!skipLongLine && len > 0) {
    line[len] = '\0';
    processCsvLine(line);
  }
  f.close();
  return (totalBytesRead == expectedSize);
}

static bool rebuildSdWatermarksFromCard() {
  for (int k = 6; k >= 1; k--) {
    char ep[32];
    snprintf(ep, sizeof(ep), "/events_%d.csv", k);
    if (!scanEventsFileForWatermarks(ep)) return false;
    esp_task_wdt_reset();
  }
  if (!scanEventsFileForWatermarks("/events.csv")) return false;
  esp_task_wdt_reset();
  return true;
}

bool formatSDFile(const char* filepath, const char* header, const char* validationHeader, bool isEventFile) {
  bool needsCreate = false;

  if (!SD_MMC.exists(filepath)) {
    needsCreate = true;
  } else {
    File f = SD_MMC.open(filepath, FILE_READ);
    if (!f) return false;
    size_t fsize = f.size();
    char buf[256];
    HeaderReadResult hRes = readFirstLineExact(f, fsize, buf, sizeof(buf));
    f.close();
    if (hRes == HR_IO_ERR) return false;

    char expBuf[256];
    strncpy(expBuf, validationHeader, sizeof(expBuf) - 1);
    expBuf[sizeof(expBuf) - 1] = '\0';
    trimRight(expBuf);

    if (hRes == HR_EMPTY) {
      if (!SD_MMC.remove(filepath)) return false;
      needsCreate = true;
    } else if (hRes == HR_MISMATCH_OR_LONG || strcmp(buf, expBuf) != 0) {
      if (!renameToUniqueBackup(filepath, isEventFile ? "/events_legacy" : "/log_legacy")) {
        return false;
      }
      needsCreate = true;
    }
  }

  if (!needsCreate) {
    return ensureTrailingNewline(filepath);
  }

  File f = SD_MMC.open(filepath, FILE_WRITE);
  if (!f) return false;

  size_t w = f.print(header);
  f.flush();
  f.close();

  if (w != strlen(header)) return false;
  return true;
}

static void keepFlashLedOff() {
  pinMode(CAM_FLASH_LED_PIN, OUTPUT);
  digitalWrite(CAM_FLASH_LED_PIN, LOW);
}

void mountSD() {
  // 1-bit mode at 20 MHz (20000 kHz) avoids high-speed SDMMC trace CRC errors
  bool mounted = SD_MMC.begin("/sdcard", true, false, 20000);
  keepFlashLedOff();
  if (mounted) {
    bool writeTestPassed = false;
    removeSdIfExists("/sd_test.tmp");
    File tmp = SD_MMC.open("/sd_test.tmp", FILE_WRITE);
    if (tmp) {
      size_t w = tmp.print("test");
      tmp.flush();
      tmp.close();
      if (w == 4) writeTestPassed = true;
      removeSdIfExists("/sd_test.tmp");
    }
    portENTER_CRITICAL(&statusMutex);
    sdMounted = mounted;
    sdLogHealthy = writeTestPassed;
    sdEventHealthy = writeTestPassed;
    portEXIT_CRITICAL(&statusMutex);
  } else {
    SD_MMC.end();
    keepFlashLedOff();
    portENTER_CRITICAL(&statusMutex);
    sdMounted = false;
    sdLogHealthy = false;
    sdEventHealthy = false;
    portEXIT_CRITICAL(&statusMutex);
  }
}

void ensureSDHeaders() {
  bool sOk = false;
  portENTER_CRITICAL(&statusMutex);
  sOk = sdMounted;
  portEXIT_CRITICAL(&statusMutex);
  if (!sOk) return;

  const char* hLog = "Session,UptimeMs,DevSeqID,NanoSeqID,AgeMs,NnoOK,Z07OK,CO_OK,VOC_OK,LPG_OK,DHT_OK,CO,VOC,LPG,TEMP,HUM,sCO,sVOC,sLPG,tCO,tVOC,tLPG,THRM,OVR,ALRM,FLT,DGRD,RST,EV_LOSS,DRP\n";
  const char* hEvt = "Session,UptimeMs,EventSeq,EventCode,Ovr\n";

  bool lOk = formatSDFile("/log.csv", hLog, hLog, false);
  bool eOk = formatSDFile("/events.csv", hEvt, hEvt, true);

  char expLog[256]; strncpy(expLog, hLog, sizeof(expLog) - 1); expLog[sizeof(expLog) - 1] = '\0'; trimRight(expLog);
  char expEvt[256]; strncpy(expEvt, hEvt, sizeof(expEvt) - 1); expEvt[sizeof(expEvt) - 1] = '\0'; trimRight(expEvt);

  for (int i = 1; i <= 6; i++) {
    char lp[32]; snprintf(lp, sizeof(lp), "/log_%d.csv", i);
    if (SD_MMC.exists(lp)) {
      File f = SD_MMC.open(lp, FILE_READ);
      if (f) {
        size_t fsz = f.size();
        char buf[256];
        HeaderReadResult hRes = readFirstLineExact(f, fsz, buf, sizeof(buf));
        f.close();
        if (hRes == HR_EMPTY) {
          SD_MMC.remove(lp);
        } else if (hRes == HR_MISMATCH_OR_LONG || (hRes == HR_LINE_OK && strcmp(buf, expLog) != 0)) {
          char pref[24]; snprintf(pref, sizeof(pref), "/log_arc%d", i);
          renameToUniqueBackup(lp, pref);
        }
      }
    }

    char ep[32]; snprintf(ep, sizeof(ep), "/events_%d.csv", i);
    if (SD_MMC.exists(ep)) {
      File f = SD_MMC.open(ep, FILE_READ);
      if (f) {
        size_t fsz = f.size();
        char buf[256];
        HeaderReadResult hRes = readFirstLineExact(f, fsz, buf, sizeof(buf));
        f.close();
        if (hRes == HR_EMPTY) {
          SD_MMC.remove(ep);
        } else if (hRes == HR_MISMATCH_OR_LONG || (hRes == HR_LINE_OK && strcmp(buf, expEvt) != 0)) {
          char pref[24]; snprintf(pref, sizeof(pref), "/evt_arc%d", i);
          renameToUniqueBackup(ep, pref);
        }
      }
    }
  }

  portENTER_CRITICAL(&statusMutex);
  sdLogHealthy = lOk;
  sdEventHealthy = eOk;
  portEXIT_CRITICAL(&statusMutex);
}

enum ParseFileStatus { PF_OPEN_ERR = 0, PF_MALFORMED = 1, PF_OK = 2 };

static ParseFileStatus readSmallTextFile(const char* path, char* outBuf, size_t maxLen) {
  File f = SD_MMC.open(path, FILE_READ);
  if (!f) return PF_OPEN_ERR;
  size_t sz = f.size();
  if (sz == 0) { f.close(); return PF_MALFORMED; }
  if (sz >= maxLen) {
    size_t r = f.read((uint8_t*)outBuf, maxLen - 1);
    f.close();
    if (r == 0) return PF_OPEN_ERR;
    return PF_MALFORMED;
  }
  size_t r = f.read((uint8_t*)outBuf, sz);
  f.close();
  if (r != sz) return PF_OPEN_ERR;
  if (memchr(outBuf, '\0', r) != nullptr) return PF_MALFORMED;
  outBuf[r] = '\0';
  trimRight(outBuf);
  return PF_OK;
}

static ParseFileStatus parseDateFileStatus(const char* path, long &outDay) {
  char buf[32];
  ParseFileStatus rSt = readSmallTextFile(path, buf, sizeof(buf));
  if (rSt != PF_OK) return rSt;

  bool isNumeric = (strlen(buf) > 0);
  for (size_t i = 0; i < strlen(buf); i++) {
    if (!isDigit(buf[i])) { isNumeric = false; break; }
  }
  if (!isNumeric) return PF_MALFORMED;
  long val = atol(buf);
  if (val > 19000 && val < 40000) { outDay = val; return PF_OK; }
  return PF_MALFORMED;
}

static ParseFileStatus parseIdFileStatus(const char* path, uint32_t &outId) {
  char buf[32];
  ParseFileStatus rSt = readSmallTextFile(path, buf, sizeof(buf));
  if (rSt != PF_OK) return rSt;

  char *endPtr = nullptr;
  unsigned long parsed = strtoul(buf, &endPtr, 10);
  if (strlen(buf) > 0 && endPtr != buf && *endPtr == '\0' && parsed != 0) {
    outId = (uint32_t)parsed;
    return PF_OK;
  }
  return PF_MALFORMED;
}

static ParseFileStatus parseRotMsFileStatus(const char* path, uint32_t &outMs) {
  char buf[32];
  ParseFileStatus rSt = readSmallTextFile(path, buf, sizeof(buf));
  if (rSt != PF_OK) return rSt;

  char *endPtr = nullptr;
  unsigned long parsed = strtoul(buf, &endPtr, 10);
  if (strlen(buf) > 0 && endPtr != buf && *endPtr == '\0' && parsed <= 86400000UL) {
    outMs = (uint32_t)parsed;
    return PF_OK;
  }
  return PF_MALFORMED;
}

static ParseFileStatus parseRotJournalStatus(const char* path, uint8_t &outSt, int &outStep,
                                             uint8_t &outFile, int &outGap, long &outDay) {
  char buf[48];
  ParseFileStatus rSt = readSmallTextFile(path, buf, sizeof(buf));
  if (rSt != PF_OK) return rSt;

  unsigned int st = 0, file = 0;
  int step = 0, gap = 0;
  long day = -1;
  char trail = 0;
  if (sscanf(buf, "%u,%d,%u,%d,%ld%c", &st, &step, &file, &gap, &day, &trail) == 5 &&
      st >= 1 && st <= 3 && step >= 0 && step <= 6 && file <= 1 &&
      gap >= 1 && gap <= 100 && (day == -1 || (day > 19000 && day < 40000))) {
    outSt = (uint8_t)st;
    outStep = step;
    outFile = (uint8_t)file;
    outGap = gap;
    outDay = day;
    return PF_OK;
  }
  return PF_MALFORMED;
}

bool readSavedDate() {
  long val = -1;

  if (SD_MMC.exists("/sys_date.txt")) {
    ParseFileStatus st = parseDateFileStatus("/sys_date.txt", val);
    if (st == PF_OPEN_ERR) return false;
    if (st == PF_OK) {
      lastSavedEpochDay = val;
      removeSdIfExists("/sys_date.bak");
      return true;
    }
    if (SD_MMC.exists("/sys_date.tmp")) {
      ParseFileStatus tSt = parseDateFileStatus("/sys_date.tmp", val);
      if (tSt == PF_OPEN_ERR) return false;
      if (tSt == PF_OK && SD_MMC.remove("/sys_date.txt") && SD_MMC.rename("/sys_date.tmp", "/sys_date.txt")) {
        lastSavedEpochDay = val;
        return true;
      }
    }
    if (SD_MMC.exists("/sys_date.bak")) {
      ParseFileStatus bSt = parseDateFileStatus("/sys_date.bak", val);
      if (bSt == PF_OPEN_ERR) return false;
      if (bSt == PF_OK && SD_MMC.remove("/sys_date.txt") && SD_MMC.rename("/sys_date.bak", "/sys_date.txt")) {
        lastSavedEpochDay = val;
        return true;
      }
    }
    SD_MMC.remove("/sys_date.txt");
    lastSavedEpochDay = -1;
    return true;
  }

  if (SD_MMC.exists("/sys_date.tmp")) {
    ParseFileStatus st = parseDateFileStatus("/sys_date.tmp", val);
    if (st == PF_OPEN_ERR) return false;
    if (st == PF_OK && SD_MMC.rename("/sys_date.tmp", "/sys_date.txt")) {
      lastSavedEpochDay = val;
      return true;
    }
  }
  if (SD_MMC.exists("/sys_date.bak")) {
    ParseFileStatus st = parseDateFileStatus("/sys_date.bak", val);
    if (st == PF_OPEN_ERR) return false;
    if (st == PF_OK && SD_MMC.rename("/sys_date.bak", "/sys_date.txt")) {
      lastSavedEpochDay = val;
      return true;
    }
  }

  lastSavedEpochDay = -1;
  return true;
}

bool saveDate(long epochDay) {
  if (!removeSdIfExists("/sys_date.tmp")) return false;
  File f = SD_MMC.open("/sys_date.tmp", FILE_WRITE);
  if (!f) return false;

  char buf[32];
  snprintf(buf, sizeof(buf), "%ld\n", epochDay);
  size_t expected = strlen(buf);
  size_t w = f.print(buf);
  f.flush();
  f.close();

  long chkVal = -1;
  if (w == expected && parseDateFileStatus("/sys_date.tmp", chkVal) == PF_OK && chkVal == epochDay) {
    if (SD_MMC.exists("/sys_date.txt")) {
      removeSdIfExists("/sys_date.bak");
      if (!SD_MMC.rename("/sys_date.txt", "/sys_date.bak")) return false;
    }
    if (SD_MMC.rename("/sys_date.tmp", "/sys_date.txt")) {
      removeSdIfExists("/sys_date.bak");
      lastSavedEpochDay = epochDay;
      return true;
    } else {
      SD_MMC.rename("/sys_date.bak", "/sys_date.txt");
    }
  }
  return false;
}

bool readSavedRotMs(uint32_t &outMs) {
  uint32_t val = 0;

  if (SD_MMC.exists("/sys_rot_ms.txt")) {
    ParseFileStatus st = parseRotMsFileStatus("/sys_rot_ms.txt", val);
    if (st == PF_OPEN_ERR) return false;
    if (st == PF_OK) {
      outMs = val;
      removeSdIfExists("/sys_rot_ms.bak");
      return true;
    }
    if (SD_MMC.exists("/sys_rot_ms.tmp")) {
      ParseFileStatus tSt = parseRotMsFileStatus("/sys_rot_ms.tmp", val);
      if (tSt == PF_OPEN_ERR) return false;
      if (tSt == PF_OK && SD_MMC.remove("/sys_rot_ms.txt") && SD_MMC.rename("/sys_rot_ms.tmp", "/sys_rot_ms.txt")) {
        outMs = val;
        return true;
      }
    }
    if (SD_MMC.exists("/sys_rot_ms.bak")) {
      ParseFileStatus bSt = parseRotMsFileStatus("/sys_rot_ms.bak", val);
      if (bSt == PF_OPEN_ERR) return false;
      if (bSt == PF_OK && SD_MMC.remove("/sys_rot_ms.txt") && SD_MMC.rename("/sys_rot_ms.bak", "/sys_rot_ms.txt")) {
        outMs = val;
        return true;
      }
    }
    SD_MMC.remove("/sys_rot_ms.txt");
    outMs = 0;
    return true;
  }

  if (SD_MMC.exists("/sys_rot_ms.tmp")) {
    ParseFileStatus st = parseRotMsFileStatus("/sys_rot_ms.tmp", val);
    if (st == PF_OPEN_ERR) return false;
    if (st == PF_OK && SD_MMC.rename("/sys_rot_ms.tmp", "/sys_rot_ms.txt")) {
      outMs = val;
      return true;
    }
  }
  if (SD_MMC.exists("/sys_rot_ms.bak")) {
    ParseFileStatus st = parseRotMsFileStatus("/sys_rot_ms.bak", val);
    if (st == PF_OPEN_ERR) return false;
    if (st == PF_OK && SD_MMC.rename("/sys_rot_ms.bak", "/sys_rot_ms.txt")) {
      outMs = val;
      return true;
    }
  }

  outMs = 0;
  return true;
}

bool saveRotMs(uint32_t rotMs) {
  if (rotMs > 86400000UL) rotMs = 86400000UL;
  if (!removeSdIfExists("/sys_rot_ms.tmp")) return false;
  File f = SD_MMC.open("/sys_rot_ms.tmp", FILE_WRITE);
  if (!f) return false;

  char buf[32];
  snprintf(buf, sizeof(buf), "%lu\n", (unsigned long)rotMs);
  size_t expected = strlen(buf);
  size_t w = f.print(buf);
  f.flush();
  f.close();

  uint32_t chkVal = 0;
  if (w == expected && parseRotMsFileStatus("/sys_rot_ms.tmp", chkVal) == PF_OK && chkVal == rotMs) {
    if (SD_MMC.exists("/sys_rot_ms.txt")) {
      removeSdIfExists("/sys_rot_ms.bak");
      if (!SD_MMC.rename("/sys_rot_ms.txt", "/sys_rot_ms.bak")) return false;
    }
    if (SD_MMC.rename("/sys_rot_ms.tmp", "/sys_rot_ms.txt")) {
      removeSdIfExists("/sys_rot_ms.bak");
      return true;
    } else {
      SD_MMC.rename("/sys_rot_ms.bak", "/sys_rot_ms.txt");
    }
  }
  return false;
}

bool readSavedRotJournal() {
  uint8_t st = 0, file = 0;
  int step = 6, gap = 0;
  long day = -1;

  auto resetIdleJournal = [&]() {
    portENTER_CRITICAL(&statusMutex);
    sdRotState = 0;
    portEXIT_CRITICAL(&statusMutex);
    rotStep = 6;
    rotFile = 0;
    pendingGap = 0;
    pendingTargetEpochDay = -1;
  };

  if (SD_MMC.exists("/sys_rot.txt")) {
    ParseFileStatus r = parseRotJournalStatus("/sys_rot.txt", st, step, file, gap, day);
    if (r == PF_OPEN_ERR) return false;
    if (r == PF_OK) {
      portENTER_CRITICAL(&statusMutex); sdRotState = st; portEXIT_CRITICAL(&statusMutex);
      rotStep = step; rotFile = file; pendingGap = gap; pendingTargetEpochDay = day;
      removeSdIfExists("/sys_rot.bak");
      return true;
    }
    if (SD_MMC.exists("/sys_rot.tmp")) {
      ParseFileStatus tr = parseRotJournalStatus("/sys_rot.tmp", st, step, file, gap, day);
      if (tr == PF_OPEN_ERR) return false;
      if (tr == PF_OK && SD_MMC.remove("/sys_rot.txt") && SD_MMC.rename("/sys_rot.tmp", "/sys_rot.txt")) {
        portENTER_CRITICAL(&statusMutex); sdRotState = st; portEXIT_CRITICAL(&statusMutex);
        rotStep = step; rotFile = file; pendingGap = gap; pendingTargetEpochDay = day;
        return true;
      }
    }
    if (SD_MMC.exists("/sys_rot.bak")) {
      ParseFileStatus br = parseRotJournalStatus("/sys_rot.bak", st, step, file, gap, day);
      if (br == PF_OPEN_ERR) return false;
      if (br == PF_OK && SD_MMC.remove("/sys_rot.txt") && SD_MMC.rename("/sys_rot.bak", "/sys_rot.txt")) {
        portENTER_CRITICAL(&statusMutex); sdRotState = st; portEXIT_CRITICAL(&statusMutex);
        rotStep = step; rotFile = file; pendingGap = gap; pendingTargetEpochDay = day;
        return true;
      }
    }
    SD_MMC.remove("/sys_rot.txt");
    resetIdleJournal();
    return true;
  }

  if (SD_MMC.exists("/sys_rot.tmp")) {
    ParseFileStatus tr = parseRotJournalStatus("/sys_rot.tmp", st, step, file, gap, day);
    if (tr == PF_OPEN_ERR) return false;
    if (tr == PF_OK && SD_MMC.rename("/sys_rot.tmp", "/sys_rot.txt")) {
      portENTER_CRITICAL(&statusMutex); sdRotState = st; portEXIT_CRITICAL(&statusMutex);
      rotStep = step; rotFile = file; pendingGap = gap; pendingTargetEpochDay = day;
      return true;
    }
  }
  if (SD_MMC.exists("/sys_rot.bak")) {
    ParseFileStatus br = parseRotJournalStatus("/sys_rot.bak", st, step, file, gap, day);
    if (br == PF_OPEN_ERR) return false;
    if (br == PF_OK && SD_MMC.rename("/sys_rot.bak", "/sys_rot.txt")) {
      portENTER_CRITICAL(&statusMutex); sdRotState = st; portEXIT_CRITICAL(&statusMutex);
      rotStep = step; rotFile = file; pendingGap = gap; pendingTargetEpochDay = day;
      return true;
    }
  }

  resetIdleJournal();
  return true;
}

bool saveRotJournal(uint8_t st, int step, uint8_t file, int gap, long day) {
  if (!removeSdIfExists("/sys_rot.tmp")) return false;
  File f = SD_MMC.open("/sys_rot.tmp", FILE_WRITE);
  if (!f) return false;

  char buf[48];
  snprintf(buf, sizeof(buf), "%u,%d,%u,%d,%ld\n", (unsigned)st, step, (unsigned)file, gap, day);
  size_t expected = strlen(buf);
  size_t w = f.print(buf);
  f.flush();
  f.close();

  uint8_t cSt = 0, cFile = 0;
  int cStep = 0, cGap = 0;
  long cDay = -1;
  if (w == expected &&
      parseRotJournalStatus("/sys_rot.tmp", cSt, cStep, cFile, cGap, cDay) == PF_OK &&
      cSt == st && cStep == step && cFile == file && cGap == gap && cDay == day) {
    if (SD_MMC.exists("/sys_rot.txt")) {
      removeSdIfExists("/sys_rot.bak");
      if (!SD_MMC.rename("/sys_rot.txt", "/sys_rot.bak")) return false;
    }
    if (SD_MMC.rename("/sys_rot.tmp", "/sys_rot.txt")) {
      removeSdIfExists("/sys_rot.bak");
      return true;
    } else {
      SD_MMC.rename("/sys_rot.bak", "/sys_rot.txt");
    }
  }
  return false;
}

bool clearRotJournal() {
  return (removeSdIfExists("/sys_rot.txt") &&
          removeSdIfExists("/sys_rot.tmp") &&
          removeSdIfExists("/sys_rot.bak"));
}

static bool writeNewCardIdAtomic(uint32_t newID) {
  if (!removeSdIfExists("/sys_id.tmp")) return false;
  File fw = SD_MMC.open("/sys_id.tmp", FILE_WRITE);
  if (!fw) return false;

  char buf[32];
  snprintf(buf, sizeof(buf), "%lu\n", (unsigned long)newID);
  size_t expected = strlen(buf);
  size_t w = fw.print(buf);
  fw.flush();
  fw.close();

  uint32_t chkId = 0;
  if (w != expected || parseIdFileStatus("/sys_id.tmp", chkId) != PF_OK || chkId != newID) {
    return false;
  }

  if (SD_MMC.exists("/sys_id.txt")) {
    removeSdIfExists("/sys_id.bak");
    if (!SD_MMC.rename("/sys_id.txt", "/sys_id.bak")) return false;
  }
  if (SD_MMC.rename("/sys_id.tmp", "/sys_id.txt")) {
    removeSdIfExists("/sys_id.bak");
    return true;
  } else {
    SD_MMC.rename("/sys_id.bak", "/sys_id.txt");
    return false;
  }
}

static bool appendEventRowToSd(uint32_t sess, uint32_t upMs, uint32_t seq, uint16_t code, bool isOvr) {
  File evFile = SD_MMC.open("/events.csv", FILE_APPEND);
  if (!evFile) return false;
  char evLine[64];
  int n = snprintf(evLine, sizeof(evLine), "%lu,%lu,%lu,%u,%d\n",
                   (unsigned long)sess, (unsigned long)upMs,
                   (unsigned long)seq, code, isOvr ? 1 : 0);
  if (n <= 0 || n >= (int)sizeof(evLine)) {
    evFile.close();
    return false;
  }
  size_t expected = strlen(evLine);
  size_t written = evFile.print(evLine);
  evFile.flush();
  evFile.close();
  return (written == expected);
}

static void flushPendingSdEvents(unsigned long now) {
  if (!queueTxMutex) return;
  if (sdPendFlashRetryBackoff && (now - lastSdPendFlashRetryMs < 2000UL)) return;

  SdPendingEvent localBatch[SD_PEND_CAP];
  uint8_t localCount = 0;

  portENTER_CRITICAL(&statusMutex);
  if (sdPendCount == 0 || !sdMounted || !sdEventHealthy || sdRotState != 0 || !sdHeadersAndWmReady) {
    portEXIT_CRITICAL(&statusMutex);
    return;
  }
  localCount = (sdPendCount <= SD_PEND_CAP) ? sdPendCount : SD_PEND_CAP;
  for (uint8_t i = 0; i < localCount; i++) localBatch[i] = sdPendQueue[i];
  portEXIT_CRITICAL(&statusMutex);

  uint8_t drained = 0;
  for (uint8_t i = 0; i < localCount; i++) {
    const SdPendingEvent &e = localBatch[i];
    bool isUrg = (getEventPriority(e.eventCode) == 2);
    bool alreadyOnSd = isUrg
      ? isSessionSeqCovered(sdUrgentWatermarks, RECENT_SD_WM_SLOTS, e.sessionID, e.eventSequence)
      : isSessionSeqCovered(sdNormalWatermarks, RECENT_SD_WM_SLOTS, e.sessionID, e.eventSequence);
    if (!alreadyOnSd) {
      if (!appendEventRowToSd(e.sessionID, e.uptimeMs, e.eventSequence, e.eventCode, e.isOverridden)) {
        portENTER_CRITICAL(&statusMutex); sdEventHealthy = false; portEXIT_CRITICAL(&statusMutex);
        break;
      }
      if (isUrg) {
        recordSessionSeq(sdUrgentWatermarks, RECENT_SD_WM_SLOTS, sdUrgentWmTick, e.sessionID, e.eventSequence);
        haveWrittenUrgent = true;
        lastWrittenUrgentSessionID = e.sessionID;
        lastWrittenUrgentSeq = e.eventSequence;
      } else {
        recordSessionSeq(sdNormalWatermarks, RECENT_SD_WM_SLOTS, sdNormalWmTick, e.sessionID, e.eventSequence);
        haveWrittenNormal = true;
        lastWrittenNormalSessionID = e.sessionID;
        lastWrittenNormalSeq = e.eventSequence;
      }
    }
    drained++;
  }

  if (drained > 0 && xSemaphoreTake(queueTxMutex, pdMS_TO_TICKS(5000)) == pdTRUE) {
    SdPendingEvent compacted[SD_PEND_CAP];
    uint8_t newCount = 0;

    portENTER_CRITICAL(&statusMutex);
    populateFlashStoreLocked(flashWorkStore);
    uint8_t oldCount = sdPendCount;
    for (uint8_t i = 0; i < oldCount; i++) {
      bool wasDrained = false;
      for (uint8_t d = 0; d < drained; d++) {
        if (sdPendQueue[i].sessionID == localBatch[d].sessionID &&
            sdPendQueue[i].eventSequence == localBatch[d].eventSequence) {
          wasDrained = true;
          break;
        }
      }
      if (!wasDrained && newCount < SD_PEND_CAP) {
        compacted[newCount++] = sdPendQueue[i];
      }
    }
    portEXIT_CRITICAL(&statusMutex);

    flashWorkStore.sdPendCount = newCount;
    memset(flashWorkStore.sdPend, 0, sizeof(flashWorkStore.sdPend));
    for (uint8_t k = 0; k < newCount; k++) {
      flashWorkStore.sdPend[k].sessionID     = compacted[k].sessionID;
      flashWorkStore.sdPend[k].eventSequence = compacted[k].eventSequence;
      flashWorkStore.sdPend[k].uptimeMs      = compacted[k].uptimeMs;
      flashWorkStore.sdPend[k].eventCode     = compacted[k].eventCode;
      flashWorkStore.sdPend[k].isOverridden  = compacted[k].isOverridden ? 1 : 0;
    }

    lastSdPendFlashRetryMs = now;
    bool flashOk = writeFlashAlertRaw(flashWorkStore, alertStoreGen + 1);
    bool allowRamCompact = (!flashOk && (!littleFsReady || flashWriteFailStreak >= 3));
    portENTER_CRITICAL(&statusMutex);
    camFlashHealthy = flashOk;
    if (flashOk || allowRamCompact) {
      sdPendCount = newCount;
      for (uint8_t k = 0; k < newCount; k++) sdPendQueue[k] = compacted[k];
      sdPendFlashRetryBackoff = !flashOk;
      if (!flashOk) flashNeedsRecoverySync = true;
    } else {
      sdPendFlashRetryBackoff = true;
      flashNeedsRecoverySync = true;
    }
    portEXIT_CRITICAL(&statusMutex);
    xSemaphoreGive(queueTxMutex);
  }
}

static void processSdMailboxItem(SdMailboxItem &mb, bool isUrgentLane) {
  EventPacket evPkt;
  bool alertOk = false;
  bool snapSdMounted = false, snapSdEventOk = false, snapWmReady = false;
  uint8_t snapRotState = 0;
  bool laneHasSdPend = false;

  portENTER_CRITICAL(&statusMutex);
  if (!mb.pending) {
    portEXIT_CRITICAL(&statusMutex);
    return;
  }
  evPkt = mb.pkt;
  alertOk = mb.alertOk;
  snapSdMounted = sdMounted;
  snapSdEventOk = sdEventHealthy;
  snapRotState = sdRotState;
  snapWmReady = sdHeadersAndWmReady;
  for (uint8_t i = 0; i < sdPendCount && i < SD_PEND_CAP; i++) {
    bool itemUrg = (getEventPriority(sdPendQueue[i].eventCode) == 2);
    if (itemUrg == isUrgentLane) {
      laneHasSdPend = true;
      break;
    }
  }
  portEXIT_CRITICAL(&statusMutex);

  bool sdProcessed = false;
  bool isSdDuplicate = false;
  if (snapWmReady) {
    isSdDuplicate = isUrgentLane
      ? ((haveWrittenUrgent && evPkt.sessionID == lastWrittenUrgentSessionID && evPkt.eventSequence <= lastWrittenUrgentSeq) ||
         isSessionSeqCovered(sdUrgentWatermarks, RECENT_SD_WM_SLOTS, evPkt.sessionID, evPkt.eventSequence))
      : ((haveWrittenNormal && evPkt.sessionID == lastWrittenNormalSessionID && evPkt.eventSequence <= lastWrittenNormalSeq) ||
         isSessionSeqCovered(sdNormalWatermarks, RECENT_SD_WM_SLOTS, evPkt.sessionID, evPkt.eventSequence));
  }

  if (isSdDuplicate) {
    sdProcessed = true;
  } else if (!laneHasSdPend && snapSdMounted && snapSdEventOk && snapRotState == 0 && snapWmReady) {
    if (appendEventRowToSd(evPkt.sessionID, evPkt.uptimeMs, evPkt.eventSequence, evPkt.eventCode, evPkt.isOverridden)) {
      sdProcessed = true;
      if (isUrgentLane) {
        haveWrittenUrgent = true;
        lastWrittenUrgentSessionID = evPkt.sessionID;
        lastWrittenUrgentSeq = evPkt.eventSequence;
        recordSessionSeq(sdUrgentWatermarks, RECENT_SD_WM_SLOTS, sdUrgentWmTick,
                         evPkt.sessionID, evPkt.eventSequence);
      } else {
        haveWrittenNormal = true;
        lastWrittenNormalSessionID = evPkt.sessionID;
        lastWrittenNormalSeq = evPkt.eventSequence;
        recordSessionSeq(sdNormalWatermarks, RECENT_SD_WM_SLOTS, sdNormalWmTick,
                         evPkt.sessionID, evPkt.eventSequence);
      }
      portENTER_CRITICAL(&statusMutex); sdEventHealthy = true; portEXIT_CRITICAL(&statusMutex);
    } else {
      portENTER_CRITICAL(&statusMutex); sdEventHealthy = false; portEXIT_CRITICAL(&statusMutex);
      snapSdEventOk = false;
      sdProcessed = false;
    }
  }

  if (!sdProcessed) {
    sdProcessed = stageEventToSdPend(evPkt);
  }

  bool sdUnavailable = (!snapSdMounted || !snapSdEventOk);
  bool sdBypassForAlert   = (isCriticalEvent(evPkt.eventCode) && sdUnavailable);
  bool allowAckWhenSdDown = (!isCriticalEvent(evPkt.eventCode) && !isDurableCalibEvent(evPkt.eventCode) && sdUnavailable);

  portENTER_CRITICAL(&statusMutex);
  if (mb.alertOk) alertOk = true;
  if (alertOk && (sdProcessed || sdBypassForAlert || allowAckWhenSdDown)) {
    if (isUrgentLane) {
      if (evPkt.sessionID != lastAckedUrgentSessionID || evPkt.eventSequence > lastAckedUrgentSeq) {
        lastAckedUrgentSessionID = evPkt.sessionID;
        lastAckedUrgentSeq = evPkt.eventSequence;
      }
    } else {
      if (evPkt.sessionID != lastAckedEventSessionID || evPkt.eventSequence > lastAckedEventSeq) {
        lastAckedEventSessionID = evPkt.sessionID;
        lastAckedEventSeq = evPkt.eventSequence;
      }
    }
  }
  mb.pending = false;
  portEXIT_CRITICAL(&statusMutex);
}

void sdTask(void * pvParameters) {
  esp_task_wdt_add(NULL);

  mountSD();
  wasMounted = false;
  portENTER_CRITICAL(&statusMutex);
  sdHeadersAndWmReady = false;
  portEXIT_CRITICAL(&statusMutex);

  unsigned long lastLog = 0, lastSdRetry = 0;
  unsigned long lastOfflineTickMs = millis();
  uint32_t lastPersistedRotMs = 0;
  unsigned long lastRotAttempt = 0;
  bool haveRotAttempt = false;
  unsigned long rotRetryDelayMs = 15UL;
  unsigned long lastRotJournalTryMs = 0;
  unsigned long lastOfflineClrTryMs = 0;
  uint8_t sdCfgReadErrs = 0;
  uint8_t rotInitFailCount = 0;
  uint8_t rotMsFailCount = 0;

  for (;;) {
    esp_task_wdt_reset();
    unsigned long now = millis();
    uint64_t now64 = monotonicMs64();

    bool sOk, lOk, eOk;
    portENTER_CRITICAL(&statusMutex);
    sOk = sdMounted; lOk = sdLogHealthy; eOk = sdEventHealthy;
    portEXIT_CRITICAL(&statusMutex);

    if (sOk && !wasMounted) {
      sdCfgReadErrs = 0;
      rotInitFailCount = 0;
      rotMsFailCount = 0;
      lastRotJournalTryMs = 0;
      lastOfflineClrTryMs = 0;
      haveRotAttempt = false;
      portENTER_CRITICAL(&statusMutex);
      sdHeadersAndWmReady = false;
      portEXIT_CRITICAL(&statusMutex);
      uint32_t readID = 0;
      bool validReadID = false;
      bool ioErr = false;
      bool idMatch = false;

      if (SD_MMC.exists("/sys_id.txt")) {
        ParseFileStatus st = parseIdFileStatus("/sys_id.txt", readID);
        if (st == PF_OPEN_ERR) {
          ioErr = true;
        } else if (st == PF_OK) {
          validReadID = true;
        } else {
          if (SD_MMC.exists("/sys_id.tmp")) {
            ParseFileStatus tSt = parseIdFileStatus("/sys_id.tmp", readID);
            if (tSt == PF_OPEN_ERR) ioErr = true;
            else if (tSt == PF_OK && SD_MMC.remove("/sys_id.txt") && SD_MMC.rename("/sys_id.tmp", "/sys_id.txt")) {
              validReadID = true;
            }
          }
          if (!validReadID && !ioErr && SD_MMC.exists("/sys_id.bak")) {
            ParseFileStatus bSt = parseIdFileStatus("/sys_id.bak", readID);
            if (bSt == PF_OPEN_ERR) ioErr = true;
            else if (bSt == PF_OK && SD_MMC.remove("/sys_id.txt") && SD_MMC.rename("/sys_id.bak", "/sys_id.txt")) {
              validReadID = true;
            }
          }
        }
      } else {
        if (SD_MMC.exists("/sys_id.tmp")) {
          ParseFileStatus tSt = parseIdFileStatus("/sys_id.tmp", readID);
          if (tSt == PF_OPEN_ERR) ioErr = true;
          else if (tSt == PF_OK && SD_MMC.rename("/sys_id.tmp", "/sys_id.txt")) validReadID = true;
        }
        if (!validReadID && !ioErr && SD_MMC.exists("/sys_id.bak")) {
          ParseFileStatus bSt = parseIdFileStatus("/sys_id.bak", readID);
          if (bSt == PF_OPEN_ERR) ioErr = true;
          else if (bSt == PF_OK && SD_MMC.rename("/sys_id.bak", "/sys_id.txt")) validReadID = true;
        }
      }

      if (ioErr) {
        portENTER_CRITICAL(&statusMutex);
        sdMounted = false; sdLogHealthy = false; sdEventHealthy = false;
        portEXIT_CRITICAL(&statusMutex);
        sOk = false; lOk = false; eOk = false;
      } else {
        if (currentCardID == 0 && validReadID) {
          currentCardID = readID;
          idMatch = true;
        } else if (validReadID && readID == currentCardID) {
          idMatch = true;
        }

        if (!idMatch) {
          uint32_t newID = esp_random() ^ bootHardwareEntropy ^ (uint32_t)esp_timer_get_time();
          if (newID == 0) newID = 1;
          if (!writeNewCardIdAtomic(newID)) {
            portENTER_CRITICAL(&statusMutex);
            sdMounted = false; sdLogHealthy = false; sdEventHealthy = false;
            portEXIT_CRITICAL(&statusMutex);
            sOk = false; lOk = false; eOk = false;
          } else {
            currentCardID = newID;
            hasReadSavedDate = false;
            hasReadSavedRotMs = false;
            hasReadSavedRotJournal = false;
            offlineRotElapsedMs = 0;
            lastPersistedRotMs = 0;
            haveWrittenNormal = false;
            haveWrittenUrgent = false;
            memset(sdUrgentWatermarks, 0, sizeof(sdUrgentWatermarks));
            sdUrgentWmTick = 0;
            memset(sdNormalWatermarks, 0, sizeof(sdNormalWatermarks));
            sdNormalWmTick = 0;
            timeSynced = false;
            currentEpochDay = -1;
            portENTER_CRITICAL(&statusMutex);
            sdRotState = 0;
            portEXIT_CRITICAL(&statusMutex);
            rotFailCount = 0;
            rotInitFailCount = 0;
            rotMsFailCount = 0;
            lastRotJournalTryMs = 0;
            lastOfflineClrTryMs = 0;
          }
        }
      }
      lastOfflineTickMs = millis();
    }
    wasMounted = sOk;

    if (sOk && !hasReadSavedDate) {
      if (readSavedDate()) {
        hasReadSavedDate = true;
        sdCfgReadErrs = 0;
      } else if (++sdCfgReadErrs >= 3) {
        sdCfgReadErrs = 0;
        portENTER_CRITICAL(&statusMutex);
        sdMounted = false; sdLogHealthy = false; sdEventHealthy = false;
        portEXIT_CRITICAL(&statusMutex);
        sOk = false; lOk = false; eOk = false;
      }
    }

    if (sOk && !hasReadSavedRotMs) {
      uint32_t diskRotMs = 0;
      if (readSavedRotMs(diskRotMs)) {
        hasReadSavedRotMs = true;
        sdCfgReadErrs = 0;
        if (diskRotMs > offlineRotElapsedMs) offlineRotElapsedMs = diskRotMs;
        lastPersistedRotMs = diskRotMs;
      } else if (++sdCfgReadErrs >= 3) {
        sdCfgReadErrs = 0;
        portENTER_CRITICAL(&statusMutex);
        sdMounted = false; sdLogHealthy = false; sdEventHealthy = false;
        portEXIT_CRITICAL(&statusMutex);
        sOk = false; lOk = false; eOk = false;
      }
    }

    if (sOk && !hasReadSavedRotJournal) {
      if (readSavedRotJournal()) {
        hasReadSavedRotJournal = true;
        sdCfgReadErrs = 0;
      } else if (++sdCfgReadErrs >= 3) {
        sdCfgReadErrs = 0;
        portENTER_CRITICAL(&statusMutex);
        sdMounted = false; sdLogHealthy = false; sdEventHealthy = false;
        portEXIT_CRITICAL(&statusMutex);
        sOk = false; lOk = false; eOk = false;
      }
    }

    if (sOk && lOk && eOk && hasReadSavedDate && hasReadSavedRotMs && hasReadSavedRotJournal &&
        sdRotState == 0 && !sdHeadersAndWmReady) {
      ensureSDHeaders();
      portENTER_CRITICAL(&statusMutex);
      sOk = sdMounted; lOk = sdLogHealthy; eOk = sdEventHealthy;
      portEXIT_CRITICAL(&statusMutex);
      if (sOk && lOk && eOk) {
        if (rebuildSdWatermarksFromCard()) {
          portENTER_CRITICAL(&statusMutex);
          sdHeadersAndWmReady = true;
          portEXIT_CRITICAL(&statusMutex);
          flushPendingSdEvents(now);
        } else {
          portENTER_CRITICAL(&statusMutex);
          sdEventHealthy = false;
          portEXIT_CRITICAL(&statusMutex);
          eOk = false;
        }
      }
    }

    if (sOk && hasReadSavedDate && hasReadSavedRotMs && hasReadSavedRotJournal &&
        sdHeadersAndWmReady && sdRotState == 0) {
      time_t t_now;
      time(&t_now);
      if (t_now > 1700000000L) {
        if ((offlineRotElapsedMs != 0 || lastPersistedRotMs != 0) &&
            (lastOfflineClrTryMs == 0 || (now - lastOfflineClrTryMs >= 2000UL))) {
          lastOfflineClrTryMs = now;
          if (saveRotMs(0)) {
            offlineRotElapsedMs = 0;
            lastPersistedRotMs = 0;
            rotMsFailCount = 0;
          } else if (++rotMsFailCount >= 5) {
            rotMsFailCount = 0;
            portENTER_CRITICAL(&statusMutex);
            sdMounted = false; sdLogHealthy = false; sdEventHealthy = false;
            portEXIT_CRITICAL(&statusMutex);
            sOk = false; lOk = false; eOk = false;
          }
        }
        lastOfflineTickMs = now;

        long today = (long)((t_now + 19800L) / 86400L);
        if (sOk && today > 19000 && today < 40000) {
          if (!timeSynced) {
            if (lastSavedEpochDay != -1 && today > lastSavedEpochDay) {
              if (lastRotJournalTryMs == 0 || (now - lastRotJournalTryMs >= 1000UL)) {
                lastRotJournalTryMs = now;
                long diff = today - lastSavedEpochDay;
                int gap = (diff >= 7L) ? 7 : (int)diff;
                if (saveRotJournal(1, 6, 0, gap, today)) {
                  portENTER_CRITICAL(&statusMutex);
                  sdRotState = 1;
                  sdHeadersAndWmReady = false;
                  portEXIT_CRITICAL(&statusMutex);
                  pendingTargetEpochDay = today; pendingGap = gap; rotStep = 6; rotFile = 0; rotFailCount = 0;
                  rotInitFailCount = 0;
                  haveRotAttempt = false;
                  rotRetryDelayMs = 15UL;
                  timeSynced = true;
                } else if (++rotInitFailCount >= 5) {
                  rotInitFailCount = 0;
                  portENTER_CRITICAL(&statusMutex);
                  sdMounted = false; sdLogHealthy = false; sdEventHealthy = false;
                  portEXIT_CRITICAL(&statusMutex);
                  sOk = false; lOk = false; eOk = false;
                }
              }
            } else if (lastSavedEpochDay != -1 && today <= lastSavedEpochDay) {
              currentEpochDay = lastSavedEpochDay;
              rotInitFailCount = 0;
              timeSynced = true;
            } else {
              if (lastRotJournalTryMs == 0 || (now - lastRotJournalTryMs >= 1000UL)) {
                lastRotJournalTryMs = now;
                if (saveRotJournal(3, 0, 0, 1, today)) {
                  portENTER_CRITICAL(&statusMutex);
                  sdRotState = 3;
                  sdHeadersAndWmReady = false;
                  portEXIT_CRITICAL(&statusMutex);
                  pendingTargetEpochDay = today; pendingGap = 1; rotStep = 0; rotFile = 0; rotFailCount = 0;
                  rotInitFailCount = 0;
                  haveRotAttempt = false;
                  rotRetryDelayMs = 15UL;
                  timeSynced = true;
                } else if (++rotInitFailCount >= 5) {
                  rotInitFailCount = 0;
                  portENTER_CRITICAL(&statusMutex);
                  sdMounted = false; sdLogHealthy = false; sdEventHealthy = false;
                  portEXIT_CRITICAL(&statusMutex);
                  sOk = false; lOk = false; eOk = false;
                }
              }
            }
          } else if (currentEpochDay != -1 && today > currentEpochDay) {
            if (lastRotJournalTryMs == 0 || (now - lastRotJournalTryMs >= 1000UL)) {
              lastRotJournalTryMs = now;
              long diff = today - currentEpochDay;
              int gap = (diff >= 7L) ? 7 : (int)diff;
              if (saveRotJournal(1, 6, 0, gap, today)) {
                portENTER_CRITICAL(&statusMutex);
                sdRotState = 1;
                sdHeadersAndWmReady = false;
                portEXIT_CRITICAL(&statusMutex);
                pendingTargetEpochDay = today; pendingGap = gap; rotStep = 6; rotFile = 0; rotFailCount = 0;
                rotInitFailCount = 0;
                haveRotAttempt = false;
                rotRetryDelayMs = 15UL;
              } else if (++rotInitFailCount >= 5) {
                rotInitFailCount = 0;
                portENTER_CRITICAL(&statusMutex);
                sdMounted = false; sdLogHealthy = false; sdEventHealthy = false;
                portEXIT_CRITICAL(&statusMutex);
                sOk = false; lOk = false; eOk = false;
              }
            }
          }
        }
      } else if (now - lastOfflineTickMs >= 1000UL) {
        uint32_t deltaMs = now - lastOfflineTickMs;
        lastOfflineTickMs = now;
        if (offlineRotElapsedMs <= 86400000UL - deltaMs) {
          offlineRotElapsedMs += deltaMs;
        } else {
          offlineRotElapsedMs = 86400000UL;
        }
        if (offlineRotElapsedMs >= 86400000UL) {
          if (lastRotJournalTryMs == 0 || (now - lastRotJournalTryMs >= 1000UL)) {
            lastRotJournalTryMs = now;
            long targetDay = (lastSavedEpochDay != -1) ? lastSavedEpochDay + 1 : -1;
            bool msOk = (lastPersistedRotMs == 86400000UL) ? true : saveRotMs(86400000UL);
            if (msOk) {
              lastPersistedRotMs = 86400000UL;
              rotMsFailCount = 0;
            }
            if (msOk && saveRotJournal(1, 6, 0, 1, targetDay)) {
              portENTER_CRITICAL(&statusMutex);
              sdRotState = 1;
              sdHeadersAndWmReady = false;
              portEXIT_CRITICAL(&statusMutex);
              pendingGap = 1; rotStep = 6; rotFile = 0; rotFailCount = 0;
              rotInitFailCount = 0;
              haveRotAttempt = false;
              rotRetryDelayMs = 15UL;
              pendingTargetEpochDay = targetDay;
            } else if (++rotInitFailCount >= 5) {
              rotInitFailCount = 0;
              portENTER_CRITICAL(&statusMutex);
              sdMounted = false; sdLogHealthy = false; sdEventHealthy = false;
              portEXIT_CRITICAL(&statusMutex);
              sOk = false; lOk = false; eOk = false;
            }
          }
        } else if (offlineRotElapsedMs - lastPersistedRotMs >= 300000UL) {
          if (saveRotMs(offlineRotElapsedMs)) {
            lastPersistedRotMs = offlineRotElapsedMs;
            rotMsFailCount = 0;
          } else if (++rotMsFailCount >= 5) {
            rotMsFailCount = 0;
            portENTER_CRITICAL(&statusMutex);
            sdMounted = false; sdLogHealthy = false; sdEventHealthy = false;
            portEXIT_CRITICAL(&statusMutex);
            sOk = false; lOk = false; eOk = false;
          }
        }
      }
    } else {
      lastOfflineTickMs = now;
    }

    if (sOk && hasReadSavedRotJournal && sdRotState != 0 && (!haveRotAttempt || (now - lastRotAttempt >= rotRetryDelayMs))) {
      lastRotAttempt = now;
      haveRotAttempt = true;
      bool rotProgressed = false;

      if (sdRotState == 1) {
        if (pendingGap >= 7) {
          bool cleanOk = true;
          for (int i = 1; i <= 6; i++) {
            char l[32], e[32];
            snprintf(l, sizeof(l), "/log_%d.csv", i);
            snprintf(e, sizeof(e), "/events_%d.csv", i);
            if (!removeSdIfExists(l)) cleanOk = false;
            if (!removeSdIfExists(e)) cleanOk = false;
          }
          if (!removeSdIfExists("/log.csv")) cleanOk = false;
          if (!removeSdIfExists("/events.csv")) cleanOk = false;
          if (cleanOk && saveRotJournal(3, 0, 0, pendingGap, pendingTargetEpochDay)) {
            portENTER_CRITICAL(&statusMutex); sdRotState = 3; portEXIT_CRITICAL(&statusMutex);
            rotStep = 0; rotFile = 0; rotProgressed = true;
          }
        } else if (rotStep >= pendingGap) {
          char oldF[32], newF[32];
          if (rotFile == 0) {
            if (rotStep - pendingGap == 0) strcpy(oldF, "/log.csv");
            else snprintf(oldF, sizeof(oldF), "/log_%d.csv", rotStep - pendingGap);
            snprintf(newF, sizeof(newF), "/log_%d.csv", rotStep);
          } else {
            if (rotStep - pendingGap == 0) strcpy(oldF, "/events.csv");
            else snprintf(oldF, sizeof(oldF), "/events_%d.csv", rotStep - pendingGap);
            snprintf(newF, sizeof(newF), "/events_%d.csv", rotStep);
          }

          bool stepSuccess = false;
          bool srcExists = SD_MMC.exists(oldF);
          bool dstExists = SD_MMC.exists(newF);

          if (srcExists && !dstExists) {
            stepSuccess = SD_MMC.rename(oldF, newF);
          } else if (!srcExists && dstExists) {
            stepSuccess = true;
          } else if (srcExists && dstExists) {
            if (SD_MMC.remove(newF)) stepSuccess = SD_MMC.rename(oldF, newF);
          } else {
            stepSuccess = true;
          }

          if (stepSuccess) {
            uint8_t nextSt = 1;
            int nextStep = rotStep;
            uint8_t nextFile = rotFile;
            if (nextFile == 0) {
              nextFile = 1;
            } else {
              nextFile = 0;
              nextStep--;
              if (nextStep < pendingGap) nextSt = 2;
            }
            if (saveRotJournal(nextSt, nextStep, nextFile, pendingGap, pendingTargetEpochDay)) {
              portENTER_CRITICAL(&statusMutex); sdRotState = nextSt; portEXIT_CRITICAL(&statusMutex);
              rotStep = nextStep; rotFile = nextFile;
              rotProgressed = true;
            }
          }
        } else {
          if (saveRotJournal(2, rotStep, 0, pendingGap, pendingTargetEpochDay)) {
            portENTER_CRITICAL(&statusMutex); sdRotState = 2; portEXIT_CRITICAL(&statusMutex);
            rotFile = 0; rotProgressed = true;
          }
        }
      } else if (sdRotState == 2) {
        bool cleanOk = true;
        for (int i = 1; i < pendingGap; i++) {
          char l[32], e[32];
          snprintf(l, sizeof(l), "/log_%d.csv", i);
          snprintf(e, sizeof(e), "/events_%d.csv", i);
          if (!removeSdIfExists(l)) cleanOk = false;
          if (!removeSdIfExists(e)) cleanOk = false;
        }
        if (!removeSdIfExists("/log.csv")) cleanOk = false;
        if (!removeSdIfExists("/events.csv")) cleanOk = false;
        if (cleanOk && saveRotJournal(3, 0, 0, pendingGap, pendingTargetEpochDay)) {
          portENTER_CRITICAL(&statusMutex); sdRotState = 3; portEXIT_CRITICAL(&statusMutex);
          rotStep = 0; rotFile = 0; rotProgressed = true;
        }
      } else if (sdRotState == 3) {
        ensureSDHeaders();
        portENTER_CRITICAL(&statusMutex);
        sOk = sdMounted; lOk = sdLogHealthy; eOk = sdEventHealthy;
        portEXIT_CRITICAL(&statusMutex);
        if (sOk && lOk && eOk) {
          if (pendingTargetEpochDay != -1) {
            bool dateOk = (currentEpochDay == pendingTargetEpochDay);
            if (!dateOk && saveDate(pendingTargetEpochDay)) {
              currentEpochDay = pendingTargetEpochDay;
              dateOk = true;
            }
            if (dateOk && saveRotMs(0) && clearRotJournal()) {
              offlineRotElapsedMs = 0;
              lastPersistedRotMs = 0;
              rotInitFailCount = 0;
              rotMsFailCount = 0;
              haveRotAttempt = false;
              if (rebuildSdWatermarksFromCard()) {
                portENTER_CRITICAL(&statusMutex);
                sdRotState = 0;
                sdHeadersAndWmReady = true;
                portEXIT_CRITICAL(&statusMutex);
                flushPendingSdEvents(now);
              } else {
                portENTER_CRITICAL(&statusMutex);
                sdRotState = 0;
                sdEventHealthy = false;
                portEXIT_CRITICAL(&statusMutex);
              }
              rotProgressed = true;
            }
          } else {
            if (saveRotMs(0) && clearRotJournal()) {
              offlineRotElapsedMs = 0;
              lastPersistedRotMs = 0;
              rotInitFailCount = 0;
              rotMsFailCount = 0;
              haveRotAttempt = false;
              if (rebuildSdWatermarksFromCard()) {
                portENTER_CRITICAL(&statusMutex);
                sdRotState = 0;
                sdHeadersAndWmReady = true;
                portEXIT_CRITICAL(&statusMutex);
                flushPendingSdEvents(now);
              } else {
                portENTER_CRITICAL(&statusMutex);
                sdRotState = 0;
                sdEventHealthy = false;
                portEXIT_CRITICAL(&statusMutex);
              }
              rotProgressed = true;
            }
          }
        }
      }

      if (rotProgressed) {
        rotFailCount = 0;
        rotRetryDelayMs = 15UL;
      } else {
        rotRetryDelayMs = 500UL;
        rotFailCount++;
        if (rotFailCount >= 5) {
          portENTER_CRITICAL(&statusMutex);
          sdMounted = false; sdLogHealthy = false; sdEventHealthy = false;
          portEXIT_CRITICAL(&statusMutex);
          sOk = false; lOk = false; eOk = false;
          rotFailCount = 0;
        }
      }
    }

    if (!sOk || (sdRotState == 0 && (!lOk || !eOk))) {
      if (now - lastSdRetry > 10000UL) {
        wasMounted = false;
        portENTER_CRITICAL(&statusMutex);
        sdHeadersAndWmReady = false;
        portEXIT_CRITICAL(&statusMutex);
        hasReadSavedDate = false;
        hasReadSavedRotMs = false;
        hasReadSavedRotJournal = false;
        timeSynced = false;
        currentEpochDay = -1;
        lastRotJournalTryMs = 0;
        lastOfflineClrTryMs = 0;
        rotInitFailCount = 0;
        rotMsFailCount = 0;
        haveRotAttempt = false;
        SD_MMC.end();
        keepFlashLedOff();
        mountSD();
        portENTER_CRITICAL(&statusMutex);
        sOk = sdMounted; lOk = sdLogHealthy; eOk = sdEventHealthy;
        portEXIT_CRITICAL(&statusMutex);
        lastSdRetry = now;
      }
    }

    if (sOk && eOk && sdRotState == 0 && sdHeadersAndWmReady) {
      flushPendingSdEvents(now);
    }

    // Drain UART->SD event mailboxes in order (after flushPendingSdEvents)
    processSdMailboxItem(sdUrgMailbox, true);
    processSdMailboxItem(sdNormMailbox, false);

    uint64_t snapDevRx64 = 0;
    bool snapLinkLive = false;
    bool snapHaveSess = false;
    portENTER_CRITICAL(&statusMutex);
    snapDevRx64 = lastDevRx64;
    snapLinkLive = devLinkLive && (now64 >= snapDevRx64) && ((now64 - snapDevRx64) <= 3000ULL);
    snapHaveSess = haveDevSession;
    sOk = sdMounted; lOk = sdLogHealthy;
    portEXIT_CRITICAL(&statusMutex);

    if (sOk && lOk && sdRotState == 0 && sdHeadersAndWmReady &&
        (now - lastLog >= 1000UL) && snapLinkLive && snapHaveSess) {
      SystemPacket logPkt;
      portENTER_CRITICAL(&dataMutex); logPkt = liveData; portEXIT_CRITICAL(&dataMutex);

      if (logPkt.magic == PACKET_MAGIC) {
        File file = SD_MMC.open("/log.csv", FILE_APPEND);
        if (file) {
          uint32_t sdRxLag = (now64 >= snapDevRx64) ? (uint32_t)(now64 - snapDevRx64) : 0UL;
          uint32_t sdAgeMs = (logPkt.sampleAgeMs <= 0xFFFFFFFFUL - sdRxLag)
                               ? (logPkt.sampleAgeMs + sdRxLag)
                               : 0xFFFFFFFFUL;
          char logLine[256];
          int n = snprintf(logLine, sizeof(logLine),
            "%lu,%lu,%lu,%lu,%lu,%d,%d,%d,%d,%d,%d,%.1f,%.1f,%.1f,%.1f,%.1f,%u,%u,%u,%u,%u,%u,%d,%d,%d,%d,%d,%u,%d,%lu\n",
            (unsigned long)logPkt.devSessionID, (unsigned long)logPkt.uptimeMs,
            (unsigned long)logPkt.devSequenceID, (unsigned long)logPkt.nanoSequenceID,
            (unsigned long)sdAgeMs,
            logPkt.nano_online ? 1 : 0, logPkt.ze07_online ? 1 : 0,
            logPkt.co_valid ? 1 : 0, logPkt.voc_valid ? 1 : 0, logPkt.lpg_valid ? 1 : 0,
            (logPkt.temp_valid && logPkt.hum_valid) ? 1 : 0,
            safeJsonFloat(logPkt.co), safeJsonFloat(logPkt.voc), safeJsonFloat(logPkt.lpg),
            safeJsonFloat(logPkt.temp), safeJsonFloat(logPkt.hum),
            logPkt.stateCO, logPkt.stateVOC, logPkt.stateLPG, logPkt.trendCO, logPkt.trendVOC, logPkt.trendLPG,
            logPkt.highTempLatched ? 1 : 0, logPkt.isOverridden ? 1 : 0,
            logPkt.systemAlarm ? 1 : 0, logPkt.systemFault ? 1 : 0, logPkt.systemDegraded ? 1 : 0,
            logPkt.resetReason, logPkt.eventLossLatched ? 1 : 0, (unsigned long)logPkt.droppedEvents);

          if (n > 0 && n < (int)sizeof(logLine)) {
            size_t expected = strlen(logLine);
            size_t written = file.print(logLine);
            file.flush();
            file.close();
            portENTER_CRITICAL(&statusMutex); sdLogHealthy = (written == expected); portEXIT_CRITICAL(&statusMutex);
          } else {
            file.close();
            portENTER_CRITICAL(&statusMutex); sdLogHealthy = false; portEXIT_CRITICAL(&statusMutex);
          }
        } else {
          portENTER_CRITICAL(&statusMutex); sdLogHealthy = false; portEXIT_CRITICAL(&statusMutex);
        }
      }
      lastLog = now;
    }

    vTaskDelay(10 / portTICK_PERIOD_MS);
  }
}

void setup() {
  esp_log_level_set("*", ESP_LOG_NONE);
  Serial.setDebugOutput(false);
  Serial.setRxBufferSize(4096);
  Serial.begin(115200);
  gpio_set_pull_mode(GPIO_NUM_3, GPIO_PULLUP_ONLY);
  devTransfer.begin(Serial, false);

  keepFlashLedOff();

  strncpy(supabasePlainUrl, supabase_url, sizeof(supabasePlainUrl) - 1);
  supabasePlainUrl[sizeof(supabasePlainUrl) - 1] = '\0';
  char *qMark = strchr(supabasePlainUrl, '?');
  if (qMark) *qMark = '\0';

  strncpy(supabaseAlertPlainUrl, supabase_alert_url, sizeof(supabaseAlertPlainUrl) - 1);
  supabaseAlertPlainUrl[sizeof(supabaseAlertPlainUrl) - 1] = '\0';
  char *qaMark = strchr(supabaseAlertPlainUrl, '?');
  if (qaMark) *qaMark = '\0';

  const char* schemeEnd = strstr(supabase_url, "://");
  if (schemeEnd) {
    const char* hostStart = schemeEnd + 3;
    const char* hostEnd = hostStart;
    while (*hostEnd && *hostEnd != '/' && *hostEnd != ':' && *hostEnd != '?') hostEnd++;
    size_t hostLen = (size_t)(hostEnd - hostStart);
    if (hostLen > 0 && hostLen + 9 < sizeof(supabaseHttpHostUrl)) {
      memcpy(supabaseHttpHostUrl, "http://", 7);
      memcpy(supabaseHttpHostUrl + 7, hostStart, hostLen);
      supabaseHttpHostUrl[7 + hostLen] = '/';
      supabaseHttpHostUrl[8 + hostLen] = '\0';
    }
  }

  bootloader_random_enable();
  delay(2);
  bootHardwareEntropy = esp_random() ^ (esp_random() << 11) ^ (uint32_t)esp_timer_get_time();
  bootloader_random_disable();

  queueTxMutex = xSemaphoreCreateMutex();
  tlsMutex     = xSemaphoreCreateMutex();
  littleFsReady = initCamLittleFsSafe();

  uint8_t camResetCause = rtc_get_reset_reason(0);
  bool wasColdRtcInit = false;
  if (camResetCause == 1 || camRtcMagic != CAM_RTC_MAGIC ||
      alertHead >= ALERT_QUEUE_SIZE || alertTail >= ALERT_QUEUE_SIZE ||
      sdPendCount > SD_PEND_CAP || syncJobCount > SYNC_JOB_CAP || sdRotState > 3 ||
      rotStep < 0 || rotStep > 6 || rotFile > 1 || pendingGap < 0 || pendingGap > 100 ||
      (sdRotState != 0 && (pendingGap < 1 || pendingGap > 100)) ||
      offlineRotElapsedMs > 172800000UL) {
    wasColdRtcInit = true;
    camRtcMagic = CAM_RTC_MAGIC;
    lastAckedSyncSessionID = 0; lastAckedSyncReqId = 0; legacyPendingSyncCount = 0;
    syncJobCount = 0;
    memset(syncJobQueue, 0, sizeof(syncJobQueue));
    alertHead = 0; alertTail = 0;
    memset(alertQueue, 0, sizeof(alertQueue));
    sdPendCount = 0;
    memset(sdPendQueue, 0, sizeof(sdPendQueue));
    haveQueuedNormal = false; lastQueuedNormalSessionID = 0; lastQueuedNormalSeq = 0;
    haveQueuedUrgent = false; lastQueuedUrgentSessionID = 0; lastQueuedUrgentSeq = 0;
    haveWrittenNormal = false; lastWrittenNormalSessionID = 0; lastWrittenNormalSeq = 0;
    haveWrittenUrgent = false; lastWrittenUrgentSessionID = 0; lastWrittenUrgentSeq = 0;
    memset(recentUrgentWatermarks, 0, sizeof(recentUrgentWatermarks));
    recentUrgentWmTick = 0;
    memset(recentNormalWatermarks, 0, sizeof(recentNormalWatermarks));
    recentNormalWmTick = 0;
    memset(recentSyncWatermarks, 0, sizeof(recentSyncWatermarks));
    recentSyncWmTick = 0;
    memset(sdUrgentWatermarks, 0, sizeof(sdUrgentWatermarks));
    sdUrgentWmTick = 0;
    memset(sdNormalWatermarks, 0, sizeof(sdNormalWatermarks));
    sdNormalWmTick = 0;
    sdRotState = 0; rotStep = 6; rotFile = 0; pendingGap = 0; pendingTargetEpochDay = -1;
    currentCardID = 0; offlineRotElapsedMs = 0;
  }

  loadAlertsFromFlash(wasColdRtcInit);

  esp_task_wdt_init(45, true);
  xTaskCreatePinnedToCore(urgentNetTask, "UrgentNet", 16384, NULL, 2, NULL, 0);
  xTaskCreatePinnedToCore(networkTask,   "Net",       16384, NULL, 1, NULL, 0);
  xTaskCreatePinnedToCore(uartTask,      "Uart",       5120, NULL, 2, NULL, 1);
  xTaskCreatePinnedToCore(sdTask,        "Sd",         8192, NULL, 1, NULL, 1);
}

void loop() {
  vTaskDelete(NULL);
}