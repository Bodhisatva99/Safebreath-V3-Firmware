#include <Arduino.h>
#include <SerialTransfer.h>
#include <DHT.h>
#include <EEPROM.h>
#include <math.h>
#include <stddef.h>
#include <string.h>
#include <avr/wdt.h>
#include "SharedData.h"

#define PIN_MQ135 A0
#define PIN_MQ6   A1
#define PIN_DHT   2

// Physical load resistors (kOhm)
const float MQ135_RL_KOHM = 22.0f;
const float MQ6_RL_KOHM   = 22.0f;

// Measured clean-air baseline ADC counts at RL = 22 kOhm and recorded ambient T/RH.
// Changing any baseline/RL/ambient/curve constant automatically supersedes older EEPROM records.
const float MQ135_BASELINE_ADC = 245.732f;
const float MQ6_BASELINE_ADC   = 197.440f;
const float BASELINE_TEMP_C    = 24.78f;
const float BASELINE_HUMIDITY  = 83.63f;

const float MAX_PPM_CLAMP = 50000.0f;

// Winsen MQ-135 datasheet T/RH compensation anchored to standard test conditions (20 C, 55% RH).
// Continuous at 20.0 C across 0-100% RH; yield at (20 C, 55% RH) = 1.000000.
float compensateMq135Rs(float rs, float t, float h) {
  if (t < -15.0f) t = -15.0f;
  if (t >  60.0f) t =  60.0f;
  if (h <   0.0f) h =   0.0f;
  if (h > 100.0f) h = 100.0f;
  float dt = t - 20.0f;
  float dh = h - 55.0f;
  float factor = (dt < 0.0f)
    ? (1.0f - 0.01318f * dt + 0.00035f * dt * dt - 0.001923077f * dh)
    : (1.0f - 0.003333333f * dt - 0.001923077f * dh);
  if (factor < 0.45f) factor = 0.45f;
  if (factor > 1.85f) factor = 1.85f;
  return rs / factor;
}

// Winsen MQ-6 datasheet T/RH compensation anchored to standard test conditions (20 C, 55% RH).
// Continuous at 20.0 C across 0-100% RH; yield at (20 C, 55% RH) = 1.000000.
float compensateMq6Rs(float rs, float t, float h) {
  if (t < -15.0f) t = -15.0f;
  if (t >  60.0f) t =  60.0f;
  if (h <   0.0f) h =   0.0f;
  if (h > 100.0f) h = 100.0f;
  float dt = t - 20.0f;
  float dh = h - 55.0f;
  float factor = (dt < 0.0f)
    ? (1.0f - 0.0045f * dt + 0.00010f * dt * dt - 0.001923077f * dh)
    : (1.0f - 0.0040f * dt - 0.001923077f * dh);
  if (factor < 0.50f) factor = 0.50f;
  if (factor > 1.50f) factor = 1.50f;
  return rs / factor;
}

const float MQ135_R0_KOHM = compensateMq135Rs(
    MQ135_RL_KOHM * (1023.0f - MQ135_BASELINE_ADC) / MQ135_BASELINE_ADC,
    BASELINE_TEMP_C, BASELINE_HUMIDITY) / 3.6f;
const float MQ6_R0_KOHM   = compensateMq6Rs(
    MQ6_RL_KOHM * (1023.0f - MQ6_BASELINE_ADC) / MQ6_BASELINE_ADC,
    BASELINE_TEMP_C, BASELINE_HUMIDITY) / 10.0f;

float sessionR0Mq135Kohm = MQ135_R0_KOHM;
float sessionR0Mq6Kohm   = MQ6_R0_KOHM;

bool isCalibrating = false;
bool calibSamplingActive = false;
uint32_t calibStartMs = 0;
uint32_t calibEffectiveStartMs = 0;
uint32_t lastCalibSampleMs = 0;
float calibSum135 = 0, calibSum6 = 0;
float calibEma135 = 0, calibEma6 = 0;
bool calibEmaInit = false;
float calibMax135 = 0, calibMin135 = 99999.0f, calibMax6 = 0, calibMin6 = 99999.0f;
uint32_t calibSamples = 0;
float backupR0Mq135Kohm = MQ135_R0_KOHM;
float backupR0Mq6Kohm   = MQ6_R0_KOHM;
uint32_t activeCalibTransaction = 0;

bool calibOutcomePending = false;
bool calibSendImmediate  = false;
uint8_t calibRapidRetries = 0;
uint32_t lastCalibEventResendMs = 0;
uint32_t lastCalibOutcomeTx = 0;
uint16_t lastCalibOutcomeCode = 0;

bool eepromSyncNeeded = false;
bool eepromNotifyMasterAfterSave = false;
uint8_t eepromDesiredPendingActive = 0;
uint32_t lastEepromRetryMs = 0;

// Two-slot transactional EEPROM for runtime GUI calibration persistence + ACK recovery.
// Tracks compiled baseline/RL/ambient/R0 signature so firmware edits cleanly supersede old EEPROM.
#define NANO_CALIB_MAGIC 0x5AFE0309UL
struct NanoCalibStore {
  uint32_t magic;
  uint32_t seq;
  float r0_135;
  float r0_6;
  float base135;
  float base6;
  float rl135;
  float rl6;
  float baseTemp;
  float baseHum;
  float defR0_135;
  float defR0_6;
  uint32_t pendingTx;
  uint16_t pendingCode;
  uint8_t pendingActive;
  uint32_t checksum;
};
static const int EEPROM_SLOT_A = 0;
static const int EEPROM_SLOT_B = (int)sizeof(NanoCalibStore);
uint32_t eepromSeq = 0;

static uint32_t computeCalibChecksum(const NanoCalibStore &s) {
  const uint8_t *p = (const uint8_t*)&s;
  uint32_t h = 2166136261UL;
  for (size_t i = 0; i < offsetof(NanoCalibStore, checksum); i++) {
    h ^= p[i];
    h *= 16777619UL;
  }
  return h;
}

static bool isValidCalibRecord(const NanoCalibStore &s) {
  return (s.magic == NANO_CALIB_MAGIC &&
          s.checksum == computeCalibChecksum(s) &&
          isfinite(s.r0_135) && s.r0_135 >= 0.05f && s.r0_135 <= 2000.0f &&
          isfinite(s.r0_6)   && s.r0_6   >= 0.05f && s.r0_6   <= 2000.0f);
}

static bool matchesCompiledDefaults(const NanoCalibStore &s) {
  return (fabsf(s.base135   - MQ135_BASELINE_ADC) < 0.005f &&
          fabsf(s.base6     - MQ6_BASELINE_ADC)   < 0.005f &&
          fabsf(s.rl135     - MQ135_RL_KOHM)      < 0.01f  &&
          fabsf(s.rl6       - MQ6_RL_KOHM)        < 0.01f  &&
          fabsf(s.baseTemp  - BASELINE_TEMP_C)    < 0.01f  &&
          fabsf(s.baseHum   - BASELINE_HUMIDITY)  < 0.01f  &&
          fabsf(s.defR0_135 - MQ135_R0_KOHM)      < 0.005f &&
          fabsf(s.defR0_6   - MQ6_R0_KOHM)        < 0.005f);
}

static bool saveCalibToEeprom(float r135, float r6, uint32_t pTx, uint16_t pCode, uint8_t pActive) {
  NanoCalibStore wr, rb;
  EEPROM.get(EEPROM_SLOT_A, wr);
  EEPROM.get(EEPROM_SLOT_B, rb);
  bool okA = isValidCalibRecord(wr);
  bool okB = isValidCalibRecord(rb);
  uint32_t seqA = wr.seq;
  uint32_t seqB = rb.seq;

  int targetAddr = EEPROM_SLOT_A;
  if (okA && okB) targetAddr = (seqA <= seqB) ? EEPROM_SLOT_A : EEPROM_SLOT_B;
  else if (okA && !okB) targetAddr = EEPROM_SLOT_B;

  uint32_t nextSeq = eepromSeq + 1;
  wr.magic = NANO_CALIB_MAGIC;
  wr.seq = nextSeq;
  wr.r0_135 = r135;
  wr.r0_6 = r6;
  wr.base135 = MQ135_BASELINE_ADC;
  wr.base6   = MQ6_BASELINE_ADC;
  wr.rl135   = MQ135_RL_KOHM;
  wr.rl6     = MQ6_RL_KOHM;
  wr.baseTemp  = BASELINE_TEMP_C;
  wr.baseHum   = BASELINE_HUMIDITY;
  wr.defR0_135 = MQ135_R0_KOHM;
  wr.defR0_6   = MQ6_R0_KOHM;
  wr.pendingTx = pTx;
  wr.pendingCode = pCode;
  wr.pendingActive = pActive;
  wr.checksum = computeCalibChecksum(wr);

  for (uint8_t attempt = 0; attempt < 3; attempt++) {
    wdt_reset();
    EEPROM.put(targetAddr, wr);
    EEPROM.get(targetAddr, rb);
    if (memcmp(&wr, &rb, sizeof(NanoCalibStore)) == 0) {
      eepromSeq = nextSeq;
      return true;
    }
  }
  return false;
}

static void loadCalibFromEeprom() {
  NanoCalibStore a, b;
  EEPROM.get(EEPROM_SLOT_A, a);
  EEPROM.get(EEPROM_SLOT_B, b);
  bool okA = isValidCalibRecord(a);
  bool okB = isValidCalibRecord(b);

  NanoCalibStore *chosen = nullptr;
  if (okA && okB) chosen = (b.seq > a.seq) ? &b : &a;
  else if (okA)   chosen = &a;
  else if (okB)   chosen = &b;

  if (chosen) {
    eepromSeq = chosen->seq;
    if (matchesCompiledDefaults(*chosen)) {
      sessionR0Mq135Kohm = chosen->r0_135;
      sessionR0Mq6Kohm   = chosen->r0_6;
      if (chosen->pendingActive == 1 && chosen->pendingTx != 0 &&
          (chosen->pendingCode == EV_CALIB_DONE ||
           chosen->pendingCode == EV_CALIB_FAIL ||
           chosen->pendingCode == EV_CALIB_CANCEL)) {
        lastCalibOutcomeTx     = chosen->pendingTx;
        lastCalibOutcomeCode   = chosen->pendingCode;
        calibOutcomePending    = true;
        calibSendImmediate     = true;
        calibRapidRetries      = 4;
        lastCalibEventResendMs = millis();
      }
    }
  }
}

DHT dht(PIN_DHT, DHT22);
SerialTransfer myTransfer;
NanoPacket outData;

uint32_t packetCounter = 0;
uint32_t currentSessionID = 0;

float lastValidTempC = BASELINE_TEMP_C, lastValidHumRH = BASELINE_HUMIDITY;
uint8_t dhtFailCount = 0, dhtSuccessCount = 0;
bool dhtIsHealthy = false;
bool dhtFirstReadDone = false;
uint32_t lastTxMs = 0, lastDhtReadMs = 0;
bool forceTxNow = false;
bool freshReqTxPending = false;

float readMqAdc(uint8_t pin) {
  analogRead(pin);          // Select ADC MUX channel
  delayMicroseconds(250);   // Settle S/H cap against ~18 kOhm source impedance
  analogRead(pin);          // Discard first settled conversion
  uint32_t sum = 0;
  for (uint8_t i = 0; i < 32; i++) {
    sum += analogRead(pin);
    delayMicroseconds(520); // ~20.2ms total window rejects 50/60Hz mains/heater ripple
  }
  return (float)sum / 32.0f;
}

float adcToRsKohm(float adc, float rl) {
  if (adc <= 0.0f) return 0.0f;
  return rl * (1023.0f - adc) / adc;
}

float mq135Ppm(float rs, float r0Kohm) {
  if (r0Kohm <= 0.0f || !isfinite(rs) || rs <= 0.0f) return MAX_PPM_CLAMP;
  float r = rs / r0Kohm;
  if (r <= 0.0f) return MAX_PPM_CLAMP;
  float ppm = 116.6020682f * pow(r, -2.769034857f); // Relative air-quality / CO2-equivalent curve
  if (!isfinite(ppm) || ppm > MAX_PPM_CLAMP) return MAX_PPM_CLAMP;
  return (ppm < 0.0f) ? 0.0f : ppm;
}

float mq6Ppm(float rs, float r0Kohm) {
  if (r0Kohm <= 0.0f || !isfinite(rs) || rs <= 0.0f) return MAX_PPM_CLAMP;
  float r = rs / r0Kohm;
  if (r <= 0.0f) return MAX_PPM_CLAMP;
  float ppm = 1009.2f * pow(r, -2.35f); // MQ-6 datasheet LPG regression (extrapolated below 200-300 ppm)
  if (!isfinite(ppm) || ppm > MAX_PPM_CLAMP) return MAX_PPM_CLAMP;
  return (ppm < 0.0f) ? 0.0f : ppm;
}

void dispatchCalibEvent(uint16_t reason, uint32_t txId) {
  EventPacket ev;
  memset(&ev, 0, sizeof(EventPacket));
  ev.magic = PACKET_MAGIC;
  ev.version = PROTOCOL_VERSION;
  ev.sessionID = currentSessionID;
  ev.uptimeMs = millis();
  ev.eventSequence = txId;
  ev.eventCode = reason;
  uint16_t sendLen = myTransfer.txObj(ev);
  myTransfer.sendData(sendLen, PKT_ID_EVENT);
}

void queueTerminalCalibEvent(uint16_t reason, uint32_t txId) {
  lastCalibOutcomeTx = txId;
  lastCalibOutcomeCode = reason;
  calibOutcomePending = true;
  calibSendImmediate = false;
  calibRapidRetries = 4;
  dispatchCalibEvent(reason, txId);
  lastCalibEventResendMs = millis();
}

void abortCalibration(uint16_t reason) {
  uint32_t txId = activeCalibTransaction;
  isCalibrating = false;
  calibSamplingActive = false;
  activeCalibTransaction = 0;
  sessionR0Mq135Kohm = backupR0Mq135Kohm;
  sessionR0Mq6Kohm   = backupR0Mq6Kohm;
  lastCalibOutcomeTx = txId;
  lastCalibOutcomeCode = reason;

  if (saveCalibToEeprom(sessionR0Mq135Kohm, sessionR0Mq6Kohm,
                        lastCalibOutcomeTx, lastCalibOutcomeCode, 1)) {
    eepromSyncNeeded = false;
    eepromNotifyMasterAfterSave = false;
    queueTerminalCalibEvent(reason, txId);
  } else {
    calibOutcomePending = false;
    calibSendImmediate = false;
    eepromSyncNeeded = true;
    eepromDesiredPendingActive = 1;
    eepromNotifyMasterAfterSave = true;
    lastEepromRetryMs = millis();
  }
}

void setup() {
  MCUSR = 0;
  wdt_disable();
  Serial.begin(115200);
  myTransfer.begin(Serial, false);
  pinMode(PIN_MQ135, INPUT);
  pinMode(PIN_MQ6, INPUT);
  dht.begin();
  loadCalibFromEeprom();
  uint32_t seedMix = (uint32_t)analogRead(A2) ^
                     ((uint32_t)analogRead(A3) << 8) ^
                     ((uint32_t)analogRead(A4) << 16) ^
                     ((uint32_t)analogRead(A5) << 24) ^
                     ((uint32_t)analogRead(A0) << 5) ^
                     ((uint32_t)analogRead(A1) << 13) ^
                     micros() ^ (eepromSeq * 2654435761UL);
  randomSeed(seedMix);
  currentSessionID = (uint32_t)random(100000, 99999999);
  memset(&outData, 0, sizeof(NanoPacket));
  outData.magic = PACKET_MAGIC;
  outData.version = PROTOCOL_VERSION;
  outData.sessionID = currentSessionID;
  dhtFirstReadDone = false;
  lastDhtReadMs = millis(); // First read at +1.1s (DHT22 power-up settle), second at +3.2s
  lastTxMs = millis();
  forceTxNow = true;
  wdt_enable(WDTO_4S);
}

void loop() {
  wdt_reset();
  uint32_t nowMs = millis();

  if (eepromSyncNeeded) {
    uint32_t retryInterval = (eepromDesiredPendingActive == 1) ? 250UL : 1000UL;
    if (nowMs - lastEepromRetryMs >= retryInterval) {
      lastEepromRetryMs = nowMs;
      if (saveCalibToEeprom(sessionR0Mq135Kohm, sessionR0Mq6Kohm,
                            lastCalibOutcomeTx, lastCalibOutcomeCode, eepromDesiredPendingActive)) {
        eepromSyncNeeded = false;
        if (eepromNotifyMasterAfterSave) {
          eepromNotifyMasterAfterSave = false;
          queueTerminalCalibEvent(lastCalibOutcomeCode, lastCalibOutcomeTx);
        }
      }
    }
  }

  uint16_t rxLen;
  uint8_t rxGuard = 8;
  while (rxGuard-- && (rxLen = myTransfer.available()) > 0) {
    uint8_t id = myTransfer.currentPacketID();
    if (id == PKT_ID_COMMAND && rxLen == sizeof(CommandPacket)) {
      CommandPacket cmd;
      myTransfer.rxObj(cmd);
      if (cmd.magic == PACKET_MAGIC && cmd.version == PROTOCOL_VERSION) {
        if (cmd.cmdCode == CMD_CALIB_START && cmd.param != 0) {
          if (isCalibrating && cmd.param == activeCalibTransaction) {
            dispatchCalibEvent(EV_CALIB_START, activeCalibTransaction);
          } else if (!isCalibrating && cmd.param == lastCalibOutcomeTx) {
            if (calibOutcomePending) {
              dispatchCalibEvent(lastCalibOutcomeCode, lastCalibOutcomeTx);
            }
          } else {
            if (isCalibrating) {
              // Resync after dev_master cold reboot or lost cancel: restore R0 before starting new tx
              isCalibrating = false;
              calibSamplingActive = false;
              sessionR0Mq135Kohm = backupR0Mq135Kohm;
              sessionR0Mq6Kohm   = backupR0Mq6Kohm;
              activeCalibTransaction = 0;
            }
            if (calibOutcomePending || (eepromSyncNeeded && eepromDesiredPendingActive == 1)) {
              calibOutcomePending = false;
              calibSendImmediate = false;
              calibRapidRetries = 0;
              eepromNotifyMasterAfterSave = false;
              lastCalibOutcomeTx = 0;
              lastCalibOutcomeCode = 0;
              if (saveCalibToEeprom(sessionR0Mq135Kohm, sessionR0Mq6Kohm, 0, 0, 0)) {
                eepromSyncNeeded = false;
              } else {
                eepromSyncNeeded = true;
                eepromDesiredPendingActive = 0;
                lastEepromRetryMs = nowMs;
              }
            }
            backupR0Mq135Kohm = sessionR0Mq135Kohm;
            backupR0Mq6Kohm   = sessionR0Mq6Kohm;
            isCalibrating = true;
            calibSamplingActive = false;
            calibStartMs = nowMs;
            calibEffectiveStartMs = 0;
            lastCalibSampleMs = nowMs - 1000UL;
            calibSum135 = 0;
            calibSum6 = 0;
            calibEmaInit = false;
            calibSamples = 0;
            calibMax135 = 0;
            calibMin135 = 99999.0f;
            calibMax6 = 0;
            calibMin6 = 99999.0f;
            activeCalibTransaction = cmd.param;
            dispatchCalibEvent(EV_CALIB_START, activeCalibTransaction);
          }
        } else if (cmd.cmdCode == CMD_CALIB_CANCEL && cmd.param != 0) {
          if (isCalibrating && cmd.param == activeCalibTransaction) {
            abortCalibration(EV_CALIB_CANCEL);
          } else if (!isCalibrating && calibOutcomePending && cmd.param == lastCalibOutcomeTx) {
            dispatchCalibEvent(lastCalibOutcomeCode, lastCalibOutcomeTx);
          }
        } else if (cmd.cmdCode == CMD_CALIB_ACK && cmd.param != 0) {
          if ((calibOutcomePending || eepromNotifyMasterAfterSave) && cmd.param == lastCalibOutcomeTx) {
            calibOutcomePending = false;
            calibSendImmediate = false;
            calibRapidRetries = 0;
            eepromNotifyMasterAfterSave = false;
            if (saveCalibToEeprom(sessionR0Mq135Kohm, sessionR0Mq6Kohm,
                                  lastCalibOutcomeTx, lastCalibOutcomeCode, 0)) {
              eepromSyncNeeded = false;
            } else {
              eepromSyncNeeded = true;
              eepromDesiredPendingActive = 0;
              lastEepromRetryMs = nowMs;
            }
          }
        } else if (cmd.cmdCode == CMD_REQ_DATA) {
          forceTxNow = true;
          freshReqTxPending = true;
        }
      }
    }
  }

  if (isCalibrating && calibSamplingActive && (nowMs - calibEffectiveStartMs >= 600000UL)) {
    isCalibrating = false;
    calibSamplingActive = false;
    bool var135Ok = calibMax135 <= (calibMin135 * 1.10f);
    bool var6Ok = calibMax6 <= (calibMin6 * 1.10f);
    if (calibSamples > 300 && var135Ok && var6Ok) {
      float newR0_135 = (calibSum135 / (float)calibSamples) / 3.6f;
      float newR0_6   = (calibSum6   / (float)calibSamples) / 10.0f;
      if (isfinite(newR0_135) && newR0_135 >= 0.05f && newR0_135 <= 2000.0f &&
          isfinite(newR0_6)   && newR0_6   >= 0.05f && newR0_6   <= 2000.0f &&
          saveCalibToEeprom(newR0_135, newR0_6, activeCalibTransaction, EV_CALIB_DONE, 1)) {
        uint32_t doneTx = activeCalibTransaction;
        activeCalibTransaction = 0;
        eepromSyncNeeded = false;
        eepromNotifyMasterAfterSave = false;
        sessionR0Mq135Kohm = newR0_135;
        sessionR0Mq6Kohm   = newR0_6;
        queueTerminalCalibEvent(EV_CALIB_DONE, doneTx);
      } else {
        abortCalibration(EV_CALIB_FAIL);
      }
    } else {
      abortCalibration(EV_CALIB_FAIL);
    }
  }

  if ((!dhtFirstReadDone && (nowMs - lastDhtReadMs >= 1100UL)) ||
      (dhtFirstReadDone && (nowMs - lastDhtReadMs >= 2100UL))) {
    dhtFirstReadDone = true;
    float t = dht.readTemperature();
    float h = dht.readHumidity();
    if (isnan(t) || isnan(h) || t < -40.0f || t > 80.0f || h < 0.0f || h > 100.0f) {
      dhtSuccessCount = 0;
      if (dhtFailCount < 3) dhtFailCount++;
      if (dhtFailCount >= 3) dhtIsHealthy = false;
    } else {
      dhtFailCount = 0;
      if (dhtSuccessCount < 2) dhtSuccessCount++;
      if (dhtSuccessCount >= 2) {
        lastValidTempC = t;
        lastValidHumRH = h;
        dhtIsHealthy = true;
      }
    }
    lastDhtReadMs = nowMs;
  }

  if (forceTxNow || (nowMs - lastTxMs >= 1000UL)) {
    forceTxNow = false;
    lastTxMs = nowMs;

    float adc135 = readMqAdc(PIN_MQ135);
    float adc6 = readMqAdc(PIN_MQ6);
    float rs135 = 0, rs6 = 0, ppm135 = 0.0f, ppm6 = 0.0f;
    bool e135 = (adc135 >= 5.0f && adc135 <= 1018.0f);
    bool e6 = (adc6 >= 5.0f && adc6 <= 1018.0f);

    // Apply temp/humidity compensation strictly when valid DHT22 readings are available;
    // otherwise use raw uncompensated sensor resistance directly.
    if (e135) {
      float rawRs135 = adcToRsKohm(adc135, MQ135_RL_KOHM);
      rs135 = dhtIsHealthy ? compensateMq135Rs(rawRs135, lastValidTempC, lastValidHumRH) : rawRs135;
      ppm135 = mq135Ppm(rs135, sessionR0Mq135Kohm);
    }
    if (e6) {
      float rawRs6 = adcToRsKohm(adc6, MQ6_RL_KOHM);
      rs6 = dhtIsHealthy ? compensateMq6Rs(rawRs6, lastValidTempC, lastValidHumRH) : rawRs6;
      ppm6 = mq6Ppm(rs6, sessionR0Mq6Kohm);
    }

    outData.mq135_valid = (e135 && isfinite(ppm135) && ppm135 >= 0.0f);
    outData.mq6_valid   = (e6 && isfinite(ppm6) && ppm6 >= 0.0f);

    if (isCalibrating) {
      if (!dhtIsHealthy) {
        if (calibSamplingActive || (nowMs - calibStartMs > 10000UL)) {
          abortCalibration(EV_CALIB_FAIL);
        }
      } else {
        if (!calibSamplingActive) {
          calibSamplingActive = true;
          calibEffectiveStartMs = nowMs;
          lastCalibSampleMs = nowMs - 1000UL;
        }
        bool clean135 = outData.mq135_valid &&
                        (rs135 >= sessionR0Mq135Kohm * 1.36f) &&
                        (rs135 >= MQ135_R0_KOHM * 1.36f);
        bool clean6   = outData.mq6_valid &&
                        (rs6 >= sessionR0Mq6Kohm * 3.60f) &&
                        (rs6 >= MQ6_R0_KOHM * 3.60f);
        if (!clean135 || !clean6) {
          abortCalibration(EV_CALIB_FAIL);
        } else if (nowMs - lastCalibSampleMs >= 1000UL) {
          lastCalibSampleMs = nowMs;
          calibSum135 += rs135;
          calibSum6 += rs6;
          calibSamples++;
          if (!calibEmaInit) {
            calibEma135 = rs135;
            calibEma6 = rs6;
            calibEmaInit = true;
          } else {
            calibEma135 = calibEma135 * 0.9f + rs135 * 0.1f;
            calibEma6   = calibEma6   * 0.9f + rs6   * 0.1f;
          }
          if (calibSamples >= 15) {
            if (calibEma135 > calibMax135) calibMax135 = calibEma135;
            if (calibEma135 < calibMin135) calibMin135 = calibEma135;
            if (calibEma6 > calibMax6)     calibMax6   = calibEma6;
            if (calibEma6 < calibMin6)     calibMin6   = calibEma6;
          }
        }
      }
    }

    outData.sequenceID = ++packetCounter;
    outData.voc = outData.mq135_valid ? ppm135 : -1.0f;
    outData.lpg = outData.mq6_valid ? ppm6 : -1.0f;
    outData.temp = lastValidTempC;
    outData.hum = lastValidHumRH;
    outData.dht_valid = dhtIsHealthy;

    uint8_t pktId = freshReqTxPending ? PKT_ID_NANO_FRESH : PKT_ID_NANO;
    freshReqTxPending = false;
    uint16_t sendLen = myTransfer.txObj(outData);
    myTransfer.sendData(sendLen, pktId);
  }

  if (calibOutcomePending) {
    uint32_t intervalMs = (calibRapidRetries > 0) ? 200UL : 1000UL;
    if (calibSendImmediate || (nowMs - lastCalibEventResendMs >= intervalMs)) {
      calibSendImmediate = false;
      dispatchCalibEvent(lastCalibOutcomeCode, lastCalibOutcomeTx);
      lastCalibEventResendMs = nowMs;
      if (calibRapidRetries > 0) calibRapidRetries--;
    }
  }
}