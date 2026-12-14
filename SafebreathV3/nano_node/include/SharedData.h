#ifndef SHARED_DATA_H
#define SHARED_DATA_H
#include <stdint.h>

const uint16_t PACKET_MAGIC = 0x5AFE;
const uint8_t PROTOCOL_VERSION = 0x40;
const uint16_t FIRMWARE_VERSION = 320; // f3.0rev4.0

const uint8_t PKT_ID_NANO         = 1;
const uint8_t PKT_ID_SYSTEM       = 2;
const uint8_t PKT_ID_STATUS       = 3;
const uint8_t PKT_ID_EVENT        = 4;
const uint8_t PKT_ID_COMMAND      = 5;
const uint8_t PKT_ID_URGENT_EVENT = 6;
const uint8_t PKT_ID_SYNC         = 7;
const uint8_t PKT_ID_NANO_FRESH   = 8;

enum GasState { SAFE = 0, WARNING = 1, DANGER = 2, INVALID = 3 };

enum TrendState {
  TREND_STABLE = 0,
  TREND_RISING = 1,
  TREND_FALLING = 2,
  TREND_INVALID = 3
};

enum DashPage {
  DP_OVERVIEW = 0,
  DP_DANG_SUM,
  DP_DANG_CO,
  DP_DANG_VOC,
  DP_DANG_LPG,
  DP_DANG_TH,
  DP_WARN_CO,
  DP_WARN_VOC,
  DP_WARN_LPG,
  DP_FAULT,
  DP_CO,
  DP_VOC,
  DP_LPG,
  DP_TH,
  DP_SYS,
  DP_TREND_CO,
  DP_TREND_VOC,
  DP_TREND_LPG,
  DP_EVENT_CLOUD,
  DP_SENSOR_STAT,
  DP_ABOUT
};

enum EventCode {
  EV_SYS_BOOT = 100,     EV_SYS_READY = 101,
  EV_NANO_OFFLINE = 200, EV_NANO_ONLINE = 201,
  EV_ZE07_OFFLINE = 202, EV_ZE07_ONLINE = 203,
  EV_DHT_OFFLINE = 204,  EV_DHT_ONLINE = 205,
  EV_CAM_OFFLINE = 206,  EV_CAM_ONLINE = 207,
  EV_WIFI_OFFLINE = 208, EV_WIFI_ONLINE = 209,
  EV_SD_OFFLINE = 210,   EV_SD_ONLINE = 211,
  EV_CLOUD_OFFLINE= 212, EV_CLOUD_ONLINE = 213,
  EV_CO_INVALID = 220,   EV_CO_VALID = 221,
  EV_VOC_INVALID = 222,  EV_VOC_VALID = 223,
  EV_LPG_INVALID = 224,  EV_LPG_VALID = 225,
  EV_DHT_INVALID = 226,  EV_DHT_VALID = 227,
  EV_CO_WARNING = 300,   EV_CO_DANGER = 301,   EV_CO_SAFE = 302,
  EV_VOC_WARNING = 303,  EV_VOC_DANGER = 304,  EV_VOC_SAFE = 305,
  EV_LPG_WARNING = 306,  EV_LPG_DANGER = 307,  EV_LPG_SAFE = 308,
  EV_THERMAL_ALARM = 400, EV_THERMAL_SAFE = 401,
  EV_OVERRIDE_ON = 500,  EV_OVERRIDE_OFF = 501,
  EV_USER_FAULT_REPORT = 600, EV_SYS_HEALTH_REPORT = 601,
  EV_CALIB_START = 602,  EV_CALIB_CANCEL = 603, EV_CALIB_DONE = 604, EV_CALIB_FAIL = 605
};

enum CommandCode {
  CMD_NONE = 0,
  CMD_CALIB_START = 1,
  CMD_CALIB_CANCEL = 2,
  CMD_REQ_DATA = 3,
  CMD_CALIB_ACK = 4
};

inline bool isCriticalEvent(uint16_t code) {
  return (code == EV_CO_WARNING || code == EV_CO_DANGER ||
          code == EV_VOC_WARNING || code == EV_VOC_DANGER ||
          code == EV_LPG_WARNING || code == EV_LPG_DANGER ||
          code == EV_THERMAL_ALARM || code == EV_USER_FAULT_REPORT || code == EV_SYS_HEALTH_REPORT ||
          code == EV_NANO_OFFLINE || code == EV_ZE07_OFFLINE || code == EV_DHT_OFFLINE ||
          code == EV_CAM_OFFLINE || code == EV_SD_OFFLINE ||
          code == EV_WIFI_OFFLINE || code == EV_CLOUD_OFFLINE ||
          code == EV_CO_INVALID || code == EV_VOC_INVALID || code == EV_LPG_INVALID || code == EV_DHT_INVALID);
}

inline bool isDurableCalibEvent(uint16_t code) {
  return (code == EV_CALIB_START || code == EV_CALIB_CANCEL ||
          code == EV_CALIB_DONE  || code == EV_CALIB_FAIL);
}

inline uint8_t getEventPriority(uint16_t code) {
  if (!isCriticalEvent(code)) return 0;
  if (code == EV_CO_DANGER || code == EV_VOC_DANGER || code == EV_LPG_DANGER ||
      code == EV_THERMAL_ALARM || code == EV_USER_FAULT_REPORT || code == EV_SYS_HEALTH_REPORT) {
    return 2;
  }
  return 1;
}

#pragma pack(push, 1)

struct NanoPacket {
  uint16_t magic;
  uint8_t version;
  uint32_t sessionID;
  uint32_t sequenceID;
  float voc, lpg, temp, hum;
  bool mq135_valid, mq6_valid, dht_valid;
};

struct SystemPacket {
  uint16_t magic;
  uint8_t version;
  uint16_t fwVersion;
  uint32_t devSessionID;
  uint32_t nanoSessionID;
  uint32_t uptimeMs;
  uint32_t devSequenceID;
  uint32_t nanoSequenceID;
  float co, voc, lpg, temp, hum;
  uint8_t stateCO, stateVOC, stateLPG;
  uint8_t trendCO, trendVOC, trendLPG;
  bool highTempLatched, isOverridden, systemAlarm, systemFault, systemDegraded;
  bool alert_flag, co_valid, voc_valid, lpg_valid, temp_valid, hum_valid;
  bool nano_online, ze07_online, cam_online;
  uint8_t resetReason;
  bool eventLossLatched;
  uint32_t droppedEvents;
  uint32_t syncRequestId;
  uint32_t sampleAgeMs; // Age since latest Nano/ZE07 packet reached dev_master (ms)
  uint8_t queuedEvents;
  uint8_t sysCalibState;
};

struct StatusPacket {
  uint16_t magic;
  uint8_t version;
  bool wifiConnected, sdMounted, sdLogHealthy, sdEventHealthy;
  bool cloudOnline, cloudAlertOnline, cloudEverSucceeded;
  bool camFlashHealthy;
  uint8_t camAlertCount;
  uint32_t msSinceLastCloudSuccess;
  uint32_t ackEventSessionID;
  uint32_t ackEventSeq;
  uint32_t ackUrgentSessionID;
  uint32_t ackUrgentSeq;
  uint32_t ackSyncSessionID;
  uint32_t ackSyncReqId;
};

struct EventPacket {
  uint16_t magic;
  uint8_t version;
  uint32_t sessionID;
  uint32_t uptimeMs;
  uint32_t eventSequence;
  uint16_t eventCode;
  float snapCO, snapVOC, snapLPG;
  bool isOverridden;
};

struct CommandPacket {
  uint16_t magic;
  uint8_t version;
  uint8_t cmdCode;
  uint32_t param;
};

#pragma pack(pop)

static_assert(sizeof(NanoPacket) == 30, "NanoPacket size mismatch");
static_assert(sizeof(SystemPacket) == 81, "SystemPacket size mismatch");
static_assert(sizeof(StatusPacket) == 40, "StatusPacket size mismatch");
static_assert(sizeof(EventPacket) == 30, "EventPacket size mismatch");
static_assert(sizeof(CommandPacket) == 8, "CommandPacket size mismatch");

#endif