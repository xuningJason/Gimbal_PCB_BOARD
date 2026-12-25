#include <Arduino.h>
#include <Wire.h>
#include <Preferences.h>

// 这个版本只借鉴 3DScanner_Gal_t_p.ino 里的温压读取逻辑，
// WitMotion 数据全部置零，不读取。
// CSM330A 假设已配置为：byte42=0x04（自定义带校验）、byte43=0x00（双向）、UART=460800、CAN=1M。

// ===================== Pin mapping =====================
static const int CFG_PIN = 3;      // CFG -> GPIO3
static const int RST_PIN = 4; 
static const int CSM_RX_PIN = 5;   // ESP32 RX <- CSM330A TX
static const int CSM_TX_PIN = 6;   // ESP32 TX -> CSM330A RX
static const uint32_t CSM_BAUD = 460800;

static const int I2C_SCL_PIN = 2;
static const int I2C_SDA_PIN = 1;

static const int PIN_DIR_1   = 7;
static const int PIN_STEP_1  = 15;
static const int PIN_EN_1    = 16;
static const int PIN_DIR_3   = 18;
static const int PIN_STEP_3  = 8;
static const int PIN_EN_3    = 19;
static const int PIN_SLEEP_1 = 17;
static const int PIN_SLEEP_3 = 20;

// ===================== CAN application IDs =====================
// Master -> Slave commands
static const uint16_t CAN_ID_SPEED_CMD      = 0x301;
static const uint16_t CAN_ID_SPEED_POS_CMD  = 0x302;
static const uint16_t CAN_ID_READ_CMD       = 0x303; // 仅触发一次传感器刷新；不再由从控主动回帧
static const uint16_t CAN_ID_STOP_CMD       = 0x304;
static const uint16_t CAN_ID_BACKZERO_CMD   = 0x305;

// Slave -> Master telemetry (periodic push, not request/reply)
static const uint16_t CAN_ID_POS_REPLY      = 0x306; // 100ms: pos1(4B BE)+pos3(4B BE)
// 0x307 原 IMU_REPLY 已弃用（始终为零），保留 ID 不复用
static const uint16_t CAN_ID_SENSOR_REPLY   = 0x308; // 500ms: P(3)+T(2)+valid(1)+00 00
static const uint16_t CAN_ID_CMD_ACK        = 0x309; // 每条命令后应答: cmd_id(2 BE)+motor(1)+status(1)+00 00 00 00
static const uint16_t CAN_ID_HEARTBEAT      = 0x30A; // 200ms: seq(1)+axis_flags(1)+sensor_valid(1)+reserved(5)

// CMD_ACK status codes
static const uint8_t ACK_OK           = 0x00;
static const uint8_t ACK_BAD_PARAM    = 0x01;
static const uint8_t ACK_THROTTLED    = 0x02;
static const uint8_t ACK_OUT_OF_RANGE = 0x03;

// HEARTBEAT axis_flags bits
static const uint8_t HB_AXIS1_ACTIVE  = 0x01;
static const uint8_t HB_AXIS1_AT_MAX  = 0x02;
static const uint8_t HB_AXIS3_ACTIVE  = 0x04;
static const uint8_t HB_AXIS3_AT_MAX  = 0x08;
static const uint8_t HB_AXIS1_HOMED   = 0x10;
static const uint8_t HB_AXIS3_HOMED   = 0x20;

// Telemetry push periods (ms)
static const uint32_t TELEM_POS_PERIOD_MS       = 100;
static const uint32_t TELEM_SENSOR_PERIOD_MS    = 500;
static const uint32_t TELEM_HEARTBEAT_PERIOD_MS = 200;

HardwareSerial DebugSerial(0);
HardwareSerial CSM(1);
Preferences prefs;

static const bool DEBUG_CAN_RX = true;
static const uint32_t SENSOR_MEASURE_INTERVAL_MS = 100;
static const uint32_t SENSOR_WAIT_TIMEOUT_MS = 300;
static const uint32_t SENSOR_STATUS_POLL_INTERVAL_MS = 5;
// 主控侧 dedup 窗口 800ms，这里只做防抖用，不做重度节流。
static const uint32_t SPEED_POS_THROTTLE_MS = 200;
static const uint32_t BACKZERO_THROTTLE_MS = 500;

// ===================== CSM330A custom+CRC link =====================
class CSM330A_Link {
public:
  static const uint8_t HEAD = 0x40;
  static const uint8_t TAIL = 0x1A;
  static const uint8_t TYPE_STD_DATA = 0x00;

  // pollStd 返回值语义：
  //   POLL_OK       - 拿到一帧，out_* 填好
  //   POLL_EMPTY    - 缓冲区里暂时没有可供解析的完整帧（退出拉取循环）
  //   POLL_DROPPED  - 刚丢掉一段坏数据（CRC/类型/TAIL 错），应继续尝试下一帧
  enum PollResult : uint8_t {
    POLL_OK = 0,
    POLL_EMPTY = 1,
    POLL_DROPPED = 2,
  };

  explicit CSM330A_Link(HardwareSerial& s) : ser(s) {}

  static uint8_t crc8(const uint8_t* data, size_t n) {
    uint8_t crc = 0xFF;
    for (size_t i = 0; i < n; i++) {
      crc ^= data[i];
      for (int k = 0; k < 8; k++) {
        if (crc & 0x80) crc = (uint8_t)((crc << 1) ^ 0x31);
        else crc <<= 1;
      }
    }
    return crc;
  }

  void sendStd(uint16_t stdid, const uint8_t* data, uint8_t dlc) {
    if (dlc > 8) dlc = 8;
    uint8_t payload[1 + 2 + 8];
    uint8_t plen = 0;
    payload[plen++] = TYPE_STD_DATA;
    payload[plen++] = (uint8_t)((stdid >> 8) & 0xFF);
    payload[plen++] = (uint8_t)(stdid & 0xFF);
    for (uint8_t i = 0; i < dlc; i++) payload[plen++] = data ? data[i] : 0;
    uint8_t crc = crc8(payload, plen);

    ser.write(HEAD);
    ser.write(plen);
    ser.write(payload, plen);
    ser.write(crc);
    ser.write(TAIL);
  }

  PollResult pollStd(uint16_t& outId, uint8_t outData[8], uint8_t& outDlc) {
    feed();
    int start = findByte(rx, rxLen, HEAD);
    if (start < 0) {
      rxLen = 0;
      return POLL_EMPTY;
    }
    if (start > 0) {
      drop(start);
      return POLL_DROPPED;
    }
    if (rxLen < 2) return POLL_EMPTY;

    uint8_t len = rx[1];
    size_t need = 2 + len + 2;
    if (rxLen < need) return POLL_EMPTY;
    if (rx[need - 1] != TAIL) {
      drop(1);
      return POLL_DROPPED;
    }

    uint8_t* payload = &rx[2];
    uint8_t crcRecv = rx[2 + len];
    if (crc8(payload, len) != crcRecv) {
      drop(need);
      return POLL_DROPPED;
    }

    if (len < 3 || payload[0] != TYPE_STD_DATA) {
      drop(need);
      return POLL_DROPPED;
    }

    outId = ((uint16_t)payload[1] << 8) | payload[2];
    outDlc = (uint8_t)(len - 3);
    if (outDlc > 8) outDlc = 8;
    for (uint8_t i = 0; i < outDlc; i++) outData[i] = payload[3 + i];
    drop(need);
    return POLL_OK;
  }

private:
  HardwareSerial& ser;
  uint8_t rx[512];
  size_t rxLen = 0;

  static int findByte(const uint8_t* b, size_t n, uint8_t v) {
    for (size_t i = 0; i < n; i++) if (b[i] == v) return (int)i;
    return -1;
  }

  void drop(size_t n) {
    if (n >= rxLen) { rxLen = 0; return; }
    memmove(rx, rx + n, rxLen - n);
    rxLen -= n;
  }

  void feed() {
    while (ser.available()) {
      uint8_t b = (uint8_t)ser.read();
      if (rxLen < sizeof(rx)) rx[rxLen++] = b;
      else {
        memmove(rx, rx + 256, rxLen - 256);
        rxLen -= 256;
        rx[rxLen++] = b;
      }
    }
  }
};

CSM330A_Link Link(CSM);

// ===================== Sensor cache (borrowed only from 3DScanner) =====================
static const uint8_t WF_ADDR = 0x6C;
static const uint8_t REG_STATUS = 0x02;
static const uint8_t REG_CMD    = 0x30;
static const uint8_t CMD_ONE_SHOT = 0x0A;
static const uint8_t REG_DATA0  = 0x06;   // P(3)+T(2)

static uint8_t g_p_msb = 0, g_p_csb = 0, g_p_lsb = 0;
static uint8_t g_t_msb = 0, g_t_lsb = 0;
static bool g_sensor_valid = false;
static uint32_t g_nextMeasureAt = 0;
enum WFState : uint8_t { WF_IDLE=0, WF_WAIT };
static WFState g_wfState = WF_IDLE;
static uint32_t g_wfWaitStart = 0;
static uint32_t g_nextStatusPollAt = 0;

static bool writeReg8(uint8_t reg, uint8_t val) {
  Wire.beginTransmission(WF_ADDR);
  Wire.write(reg);
  Wire.write(val);
  return (Wire.endTransmission(true) == 0);
}

static bool readReg8(uint8_t reg, uint8_t &val) {
  Wire.beginTransmission(WF_ADDR);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom((int)WF_ADDR, 1, (int)true) != 1) return false;
  val = Wire.read();
  return true;
}

static bool readBytes(uint8_t startReg, uint8_t *buf, size_t len) {
  Wire.beginTransmission(WF_ADDR);
  Wire.write(startReg);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom((int)WF_ADDR, (int)len, (int)true) != (int)len) return false;
  for (size_t i = 0; i < len; i++) buf[i] = Wire.read();
  return true;
}

static bool wfStartOneShot() {
  return writeReg8(REG_CMD, CMD_ONE_SHOT);
}

// 前向声明，tickSensorCache 要看 axis.active 判断是否跳过 I2C。
struct StepperAxis;
static bool anyAxisActive();

static void tickSensorCache() {
  uint32_t now = millis();

  // 任何一个步进轴正在发步进时，绝对不碰 I2C：每一次 100kHz I2C 阻塞
  // ~500-700us，对 400us 半周期的步进信号会造成明显抖动/丢步。
  if (anyAxisActive()) {
    // 不推进 g_nextMeasureAt，运动停止后立即重测。
    return;
  }

  if (g_wfState == WF_IDLE) {
    if ((int32_t)(now - g_nextMeasureAt) < 0) return;
    if (wfStartOneShot()) {
      g_wfState = WF_WAIT;
      g_wfWaitStart = now;
      g_nextStatusPollAt = now;
    } else {
      g_nextMeasureAt = now + SENSOR_MEASURE_INTERVAL_MS;
    }
    return;
  }

  if (now - g_wfWaitStart > SENSOR_WAIT_TIMEOUT_MS) {
    g_wfState = WF_IDLE;
    g_nextMeasureAt = now + SENSOR_MEASURE_INTERVAL_MS;
    return;
  }

  if ((int32_t)(now - g_nextStatusPollAt) < 0) return;
  g_nextStatusPollAt = now + SENSOR_STATUS_POLL_INTERVAL_MS;

  uint8_t st = 0;
  if (!readReg8(REG_STATUS, st)) return;
  if (st & 0x01) {
    uint8_t buf[5];
    if (readBytes(REG_DATA0, buf, 5)) {
      g_p_msb = buf[0]; g_p_csb = buf[1]; g_p_lsb = buf[2];
      g_t_msb = buf[3]; g_t_lsb = buf[4];
      g_sensor_valid = true;
    }
    g_wfState = WF_IDLE;
    g_nextMeasureAt = now + SENSOR_MEASURE_INTERVAL_MS;
  }
}

// ===================== Position persistence =====================
// 软件脉冲计数，不是真实编码器；仅固定脉冲回零允许临时越过0。
static int32_t positionArray[4] = {0,0,0,0};
static bool g_positionsDirty = false;
static uint32_t g_lastPositionSaveMs = 0;
static const uint32_t POSITION_SAVE_INTERVAL_MS = 500;  // 至少间隔 500ms 才允许下一次落盘

static void markPositionsDirty() {
  g_positionsDirty = true;
}

static void loadPositions() {
  prefs.begin("slavepos", true);
  positionArray[0] = prefs.getInt("p0", 0);
  positionArray[1] = prefs.getInt("p1", 0);
  positionArray[2] = prefs.getInt("p2", 0);
  positionArray[3] = prefs.getInt("p3", 0);
  prefs.end();
  g_positionsDirty = false;
}

static void savePositions() {
  if (!g_positionsDirty) return;
  prefs.begin("slavepos", false);
  prefs.putInt("p0", positionArray[0]);
  prefs.putInt("p1", positionArray[1]);
  prefs.putInt("p2", positionArray[2]);
  prefs.putInt("p3", positionArray[3]);
  prefs.end();
  g_positionsDirty = false;
  g_lastPositionSaveMs = millis();
}

// 满足节流条件 + 无轴运动时才真正写 NVS。定义在 stepper 声明之后。
static void tickPositionPersistence();

// ===================== Stepper control =====================
struct StepperAxis;
struct AxisCommandLimiter;
static StepperAxis* getAxisByMotorId0Based(int motorId);
static AxisCommandLimiter* getLimiterByMotorId0Based(int motorId);
static void enableAxis(StepperAxis& a);
static void disableAxis(StepperAxis& a);
static void finishMove(StepperAxis& a, bool resetToZero);
static void stopAllAxes();
static uint32_t linearTransformHalfPeriodUs(float speed);
static bool softLimitBlocks(const StepperAxis& a, uint8_t dir);
static void completeActivePulse(StepperAxis& a);
static bool startMove(StepperAxis& a, uint8_t dir, uint32_t steps, float speed, bool backZero);
static void tickAxis(StepperAxis& a);
static void tickAxes();
struct StepperAxis {
  int axisNum;
  int dirPin;
  int stepPin;
  int enPin;
  int sleepPin;
  int32_t maxPos;
  bool active;
  bool backZero;
  bool homed;
  bool lastMoveWasBackZero;
  uint8_t dir;
  uint32_t totalSteps;
  uint32_t doneSteps;
  uint32_t halfPeriodUs;
  uint32_t lastToggleUs;
  bool stepLevel;
  uint32_t lastCommandMs;
  uint8_t lastAckStatus;

  StepperAxis()
    : axisNum(0), dirPin(-1), stepPin(-1), enPin(-1), sleepPin(-1), maxPos(0),
      active(false), backZero(false), homed(false), lastMoveWasBackZero(false),
      dir(0), totalSteps(0), doneSteps(0),
      halfPeriodUs(2000), lastToggleUs(0), stepLevel(false),
      lastCommandMs(0), lastAckStatus(ACK_OK) {}

  StepperAxis(int axisNum_, int dirPin_, int stepPin_, int enPin_, int sleepPin_, int32_t maxPos_)
    : axisNum(axisNum_), dirPin(dirPin_), stepPin(stepPin_), enPin(enPin_), sleepPin(sleepPin_), maxPos(maxPos_),
      active(false), backZero(false), homed(false), lastMoveWasBackZero(false),
      dir(0), totalSteps(0), doneSteps(0),
      halfPeriodUs(2000), lastToggleUs(0), stepLevel(false),
      lastCommandMs(0), lastAckStatus(ACK_OK) {}
};

struct AxisCommandLimiter {
  uint32_t lastSpeedPosMs = 0;
  uint32_t lastBackZeroMs = 0;
};

static StepperAxis axis1(0, PIN_DIR_1, PIN_STEP_1, PIN_EN_1, PIN_SLEEP_1, 15600);
static StepperAxis axis3(2, PIN_DIR_3, PIN_STEP_3, PIN_EN_3, PIN_SLEEP_3, 12000);
static AxisCommandLimiter axis1Limiter;
static AxisCommandLimiter axis3Limiter;

static bool anyAxisActive() {
  return axis1.active || axis3.active;
}

// 两个"homed"位：简化处理——只要当前位置恰好为 0 就认为刚回零过。
// 真正的复位语义在 back-zero 命令成功后由 finishMove(reset=true) 达成。
static uint8_t buildAxisFlags() {
  uint8_t f = 0;
  if (axis1.active) f |= HB_AXIS1_ACTIVE;
  if (axis3.active) f |= HB_AXIS3_ACTIVE;
  if (positionArray[axis1.axisNum] >= axis1.maxPos) f |= HB_AXIS1_AT_MAX;
  if (positionArray[axis3.axisNum] >= axis3.maxPos) f |= HB_AXIS3_AT_MAX;
  if (axis1.homed || positionArray[axis1.axisNum] == 0) f |= HB_AXIS1_HOMED;
  if (axis3.homed || positionArray[axis3.axisNum] == 0) f |= HB_AXIS3_HOMED;
  return f;
}

static void tickPositionPersistence() {
  if (!g_positionsDirty) return;
  if (anyAxisActive()) return;  // 等运动停止
  uint32_t now = millis();
  if (g_lastPositionSaveMs != 0 &&
      (uint32_t)(now - g_lastPositionSaveMs) < POSITION_SAVE_INTERVAL_MS) {
    return;
  }
  savePositions();
}

static StepperAxis* getAxisByMotorId0Based(int motorId) {
  if (motorId == 0) return &axis1;
  if (motorId == 2) return &axis3;
  return nullptr;
}

static AxisCommandLimiter* getLimiterByMotorId0Based(int motorId) {
  if (motorId == 0) return &axis1Limiter;
  if (motorId == 2) return &axis3Limiter;
  return nullptr;
}

static void enableAxis(StepperAxis& a) {
  bool was_sleeping = (digitalRead(a.sleepPin) == LOW);
  digitalWrite(a.enPin, LOW);
  digitalWrite(a.sleepPin, HIGH);
  // DRV8825/A4988 从 SLEEP 唤醒需要 ~1ms 电荷泵稳定时间，这期间 STEP 被忽略。
  // 付一次性延迟，避免首个运动命令丢 2-3 步。
  if (was_sleeping) delayMicroseconds(1500);
}

static void disableAxis(StepperAxis& a) {
  digitalWrite(a.stepPin, LOW);
  digitalWrite(a.enPin, HIGH);
  digitalWrite(a.sleepPin, LOW);
  a.stepLevel = false;
  a.active = false;
}

static void finishMove(StepperAxis& a, bool resetToZero) {
  if (resetToZero && positionArray[a.axisNum] != 0) {
    positionArray[a.axisNum] = 0;
    markPositionsDirty();
  }
  if (resetToZero) {
    a.homed = true;
  } else if (positionArray[a.axisNum] != 0) {
    a.homed = false;
  }
  a.lastMoveWasBackZero = resetToZero;
  // 不立即 save，交给 tickPositionPersistence 节流（POSITION_SAVE_INTERVAL_MS）。
  // 停止命令路径 handleStopCmd 会强制保存一次，保证掉电恢复。
  disableAxis(a);
}

static void stopAllAxes() {
  disableAxis(axis1);
  disableAxis(axis3);
}

static uint32_t linearTransformHalfPeriodUs(float speed) {
  if (speed < 1.0f) speed = 1.0f;
  if (speed > 10.0f) speed = 10.0f;
  float transform = 1600.0f - (speed - 1.0f) * (1200.0f / 9.0f);
  if (transform < 100.0f) transform = 100.0f;
  return (uint32_t)lroundf(transform);
}

// A replacement command must not discard an already-issued rising edge.
// Only command replacement may wait (at most one high half-period, 400..1600us).
// Normal tickAxis operation remains non-blocking.
static void completeActivePulse(StepperAxis& a) {
  if (!a.active || !a.stepLevel) return;
  uint32_t elapsed = (uint32_t)(micros() - a.lastToggleUs);
  if (elapsed < a.halfPeriodUs) delayMicroseconds(a.halfPeriodUs - elapsed);
  tickAxis(a); // Complete falling edge, update count, possibly finish old move.
}

// Direction is the internal STEP direction, after host direction mapping.
// Out-of-range restored positions may move inward, never farther outward.
static bool softLimitBlocks(const StepperAxis& a, uint8_t dir) {
  int32_t pos = positionArray[a.axisNum];
  return dir == 1 ? pos >= a.maxPos : pos <= 0;
}

static bool startMove(StepperAxis& a, uint8_t dir, uint32_t steps, float speed, bool backZero) {
  // steps==0: no-op。原实现会调用 finishMove 从而打断正在运动的轴；改成安静返回。
  if (steps == 0) {
    return true;
  }
  // Reject before enabling or touching STEP/DIR. Leave an existing move alone.
  if (!backZero && softLimitBlocks(a, dir)) return false;
  completeActivePulse(a);
  if (!backZero && softLimitBlocks(a, dir)) return false;

  // 如果轴已经在运动，先把 STEP 拉低并等 DRV8825 的 setup time，避免方向反转
  // 瞬间产生错步。active 状态下不需要重复 wake。
  if (a.active) {
    digitalWrite(a.stepPin, LOW);
    a.stepLevel = false;
    delayMicroseconds(5);
  } else {
    enableAxis(a);
  }

  a.dir = dir;
  a.totalSteps = steps;
  a.doneSteps = 0;
  a.halfPeriodUs = linearTransformHalfPeriodUs(speed);
  a.stepLevel = false;
  a.active = true;
  a.backZero = backZero;
  a.lastMoveWasBackZero = backZero;
  a.lastCommandMs = millis();
  a.lastAckStatus = ACK_OK;
  if (!backZero && positionArray[a.axisNum] != 0) {
    a.homed = false;
  }
  digitalWrite(a.dirPin, dir ? HIGH : LOW);
  digitalWrite(a.stepPin, LOW);
  // 延迟置到 lastToggleUs 之后：确保 DIR 已稳定且 setup time 通过后才发第一个上升沿。
  delayMicroseconds(2);
  a.lastToggleUs = micros();
  return true;
}

static void tickAxis(StepperAxis& a) {
  if (!a.active) return;
  uint32_t now = micros();
  if ((uint32_t)(now - a.lastToggleUs) < a.halfPeriodUs) return;
  a.lastToggleUs = now;

  // Check BEFORE the next rising edge, never after sending an extra pulse.
  // If STEP is already high, finish its full width and account for it below.
  if (!a.stepLevel && !a.backZero && softLimitBlocks(a, a.dir)) {
    finishMove(a, false);
    return;
  }
  a.stepLevel = !a.stepLevel;
  digitalWrite(a.stepPin, a.stepLevel ? HIGH : LOW);

  if (!a.stepLevel) {
    if (a.doneSteps >= a.totalSteps) {
      finishMove(a, a.backZero);
      return;
    }

    if (a.dir == 1) {
      positionArray[a.axisNum] += 1;
    } else {
      positionArray[a.axisNum] -= 1;
    }
    markPositionsDirty();

    a.doneSteps++;
    if (a.doneSteps >= a.totalSteps) {
      finishMove(a, a.backZero);
    } else if (!a.backZero && softLimitBlocks(a, a.dir)) {
      finishMove(a, false); // Last legal pulse is complete; no more rising edges.
    }
  }
}

static void tickAxes() {
  tickAxis(axis1);
  tickAxis(axis3);
}

// ===================== Utils =====================
static void put_i32_be(uint8_t out[4], int32_t v) {
  out[0] = (uint8_t)((v >> 24) & 0xFF);
  out[1] = (uint8_t)((v >> 16) & 0xFF);
  out[2] = (uint8_t)((v >> 8) & 0xFF);
  out[3] = (uint8_t)(v & 0xFF);
}

static uint32_t be_u32(const uint8_t* p) {
  return ((uint32_t)p[0] << 24) | ((uint32_t)p[1] << 16) | ((uint32_t)p[2] << 8) | p[3];
}


static void printHexBytes(const uint8_t* data, uint8_t dlc) {
  for (uint8_t i = 0; i < dlc; i++) {
    if (data[i] < 16) DebugSerial.print('0');
    DebugSerial.print(data[i], HEX);
    if (i + 1 < dlc) DebugSerial.print(' ');
  }
}

static void logRxCommand(uint16_t id, const uint8_t* data, uint8_t dlc) {
  if (!DEBUG_CAN_RX || id != CAN_ID_SPEED_CMD) return;

  DebugSerial.print("[RX CMD] ID=0x");
  DebugSerial.print(id, HEX);
  DebugSerial.print(" NAME=SPEED");
  DebugSerial.print(" DLC=");
  DebugSerial.print(dlc);
  DebugSerial.print(" DATA=");
  printHexBytes(data, dlc);
  DebugSerial.println();
}

// ===================== Telemetry push =====================
static void sendPosReply() {
  uint8_t payload[8];
  put_i32_be(&payload[0], positionArray[0]);
  put_i32_be(&payload[4], positionArray[2]);
  Link.sendStd(CAN_ID_POS_REPLY, payload, 8);
}

static void sendSensorReply() {
  uint8_t payload[8] = {
    g_p_msb, g_p_csb, g_p_lsb,
    g_t_msb, g_t_lsb,
    g_sensor_valid ? 0x01 : 0x00,
    0x00, 0x00
  };
  Link.sendStd(CAN_ID_SENSOR_REPLY, payload, 8);
}

static void sendHeartbeat() {
  static uint8_t seq = 0;
  uint8_t payload[8] = {0};
  payload[0] = seq++;
  payload[1] = buildAxisFlags();
  payload[2] = g_sensor_valid ? 0x01 : 0x00;
  Link.sendStd(CAN_ID_HEARTBEAT, payload, 8);
}

static void sendCmdAck(uint16_t cmd_id, uint8_t motor, uint8_t status) {
  uint8_t payload[8] = {0};
  payload[0] = (uint8_t)((cmd_id >> 8) & 0xFF);
  payload[1] = (uint8_t)(cmd_id & 0xFF);
  payload[2] = motor;
  payload[3] = status;
  Link.sendStd(CAN_ID_CMD_ACK, payload, 8);
}

static void tickTelemetryPush() {
  uint32_t now = millis();
  static uint32_t nextPos = 0;
  static uint32_t nextSensor = 0;
  static uint32_t nextHb = 0;

  if ((int32_t)(now - nextPos) >= 0) {
    sendPosReply();
    nextPos = now + TELEM_POS_PERIOD_MS;
  }
  if ((int32_t)(now - nextSensor) >= 0) {
    sendSensorReply();
    nextSensor = now + TELEM_SENSOR_PERIOD_MS;
  }
  if ((int32_t)(now - nextHb) >= 0) {
    sendHeartbeat();
    nextHb = now + TELEM_HEARTBEAT_PERIOD_MS;
  }
}

// ===================== Command handling =====================

static uint8_t handleSpeedCmd(const uint8_t* data, uint8_t dlc) {
  if (dlc < 4) return ACK_BAD_PARAM;
  int motorId0 = (int)data[0] - 1;    // 与旧 python 保持一致：1->axis0, 3->axis2
  StepperAxis* a = getAxisByMotorId0Based(motorId0);
  if (!a) return ACK_BAD_PARAM;

  if (data[1] > 1) return ACK_BAD_PARAM;
  uint8_t dir = (motorId0 == 1) ? data[1] : !data[1];
  uint16_t speedRaw = ((uint16_t)data[2] << 8) | data[3];
  float speed = speedRaw / 100.0f;
  // Continuous jog, bounded at 0/maxPos before every new STEP pulse.
  uint8_t status = startMove(*a, dir, 200000, speed, false) ? ACK_OK : ACK_OUT_OF_RANGE;
  a->lastAckStatus = status;
  return status;
}

static uint8_t handleStopCmd() {
  stopAllAxes();
  axis1.lastAckStatus = ACK_OK;
  axis3.lastAckStatus = ACK_OK;
  savePositions();  // stop 时立即强制落盘，防掉电
  return ACK_OK;
}

static uint8_t handleBackZeroCmd(const uint8_t* data, uint8_t dlc) {
  if (dlc < 1) return ACK_BAD_PARAM;
  uint32_t now = millis();

  int motorId0 = (int)data[0] - 1;
  StepperAxis* a = getAxisByMotorId0Based(motorId0);
  AxisCommandLimiter* limiter = getLimiterByMotorId0Based(motorId0);
  if (!a) return ACK_BAD_PARAM;
  if (!limiter) return ACK_BAD_PARAM;
  if (now - limiter->lastBackZeroMs <= BACKZERO_THROTTLE_MS) {
    a->lastAckStatus = ACK_THROTTLED;
    return ACK_THROTTLED;
  }
  limiter->lastBackZeroMs = now;

  uint32_t steps = (motorId0 == 2) ? 12100 : 15700;
  startMove(*a, 0, steps, 10.0f, true);
  a->lastAckStatus = ACK_OK;
  return ACK_OK;
}

// 单次 speed_pos 命令允许的最大步数。两轴 maxPos 分别为 15600/12000，
// 这里留足余量，防止符号错算/协议错位导致的"40 亿步"事故。
static const int32_t SPEED_POS_MAX_STEPS = 20000;

static uint8_t handleSpeedPosCmd(const uint8_t* data, uint8_t dlc) {
  if (dlc < 7) return ACK_BAD_PARAM;
  uint32_t now = millis();

  int motorId0 = (int)data[0] - 1;
  StepperAxis* a = getAxisByMotorId0Based(motorId0);
  AxisCommandLimiter* limiter = getLimiterByMotorId0Based(motorId0);
  if (!a) return ACK_BAD_PARAM;
  if (!limiter) return ACK_BAD_PARAM;
  if (now - limiter->lastSpeedPosMs <= SPEED_POS_THROTTLE_MS) {
    a->lastAckStatus = ACK_THROTTLED;
    return ACK_THROTTLED;
  }
  limiter->lastSpeedPosMs = now;

  // Ordinary position commands cannot bypass soft limits; only BACKZERO can.
  int32_t target = (int32_t)be_u32(&data[1]);
  if (target < 0 || target > a->maxPos) {
    a->lastAckStatus = ACK_OUT_OF_RANGE;
    return ACK_OUT_OF_RANGE;
  }
  uint16_t speedRaw = ((uint16_t)data[5] << 8) | data[6];
  float speed = speedRaw / 100.0f;

  completeActivePulse(*a); // Recalculate distance after any in-flight step.
  int32_t cur = positionArray[motorId0];
  uint8_t dir = (target >= cur) ? 1 : 0;
  int64_t diff = (int64_t)target - cur;
  if (diff < 0) diff = -diff;

  uint8_t status = ACK_OK;
  if (diff > SPEED_POS_MAX_STEPS) {
    diff = SPEED_POS_MAX_STEPS;
    status = ACK_OUT_OF_RANGE;
  }

  if (!startMove(*a, dir, (uint32_t)diff, speed, false)) status = ACK_OUT_OF_RANGE;
  a->lastAckStatus = status;
  return status;
}

// READ 命令新语义：只触发一次传感器刷新（如果 IDLE）。不再主动回帧，
// 位置/传感器/心跳都由 tickTelemetryPush 周期推送。
static uint8_t handleReadCmd() {
  if (g_wfState == WF_IDLE) {
    g_nextMeasureAt = millis();  // 让下一次 tickSensorCache 立刻发 one-shot
  }
  return ACK_OK;
}

static void pollCanCommands() {
  for (int i = 0; i < 32; i++) {
    uint16_t id;
    uint8_t data[8] = {0};
    uint8_t dlc = 0;
    CSM330A_Link::PollResult r = Link.pollStd(id, data, dlc);
    if (r == CSM330A_Link::POLL_EMPTY) break;
    if (r != CSM330A_Link::POLL_OK) continue;  // POLL_DROPPED

    logRxCommand(id, data, dlc);

    uint8_t status = ACK_OK;
    uint8_t motor = (dlc >= 1) ? data[0] : 0;
    bool handled = true;
    switch (id) {
      case CAN_ID_SPEED_CMD:     status = handleSpeedCmd(data, dlc); break;
      case CAN_ID_SPEED_POS_CMD: status = handleSpeedPosCmd(data, dlc); break;
      case CAN_ID_READ_CMD:      status = handleReadCmd(); motor = 0; break;
      case CAN_ID_STOP_CMD:      status = handleStopCmd(); motor = 0; break;
      case CAN_ID_BACKZERO_CMD:  status = handleBackZeroCmd(data, dlc); break;
      default: handled = false; break;
    }
    if (handled) sendCmdAck(id, motor, status);
  }
}

void setup() {
  DebugSerial.begin(115200);
  delay(200);

  pinMode(CFG_PIN, OUTPUT);
  pinMode(RST_PIN, OUTPUT);
  // 强制进入运行模式
  digitalWrite(CFG_PIN, HIGH);     // CFG=1
  digitalWrite(RST_PIN, LOW);
  delayMicroseconds(200);
  digitalWrite(RST_PIN, HIGH);
  delay(250);

  pinMode(PIN_DIR_1, OUTPUT);
  pinMode(PIN_STEP_1, OUTPUT);
  pinMode(PIN_EN_1, OUTPUT);
  pinMode(PIN_SLEEP_1, OUTPUT);
  pinMode(PIN_DIR_3, OUTPUT);
  pinMode(PIN_STEP_3, OUTPUT);
  pinMode(PIN_EN_3, OUTPUT);
  pinMode(PIN_SLEEP_3, OUTPUT);

  // digitalWrite(PIN_EN_1, LOW);
  // digitalWrite(PIN_SLEEP_1, HIGH);
  // digitalWrite(PIN_EN_3, LOW);
  // digitalWrite(PIN_SLEEP_3, HIGH);

  digitalWrite(PIN_STEP_1, LOW);
  digitalWrite(PIN_STEP_3, LOW);
  stopAllAxes();

  Wire.begin((int)I2C_SDA_PIN, (int)I2C_SCL_PIN, (uint32_t)100000);
  CSM.begin(CSM_BAUD, SERIAL_8N1, CSM_RX_PIN, CSM_TX_PIN);

  loadPositions();
  axis1.homed = (positionArray[axis1.axisNum] == 0);
  axis3.homed = (positionArray[axis3.axisNum] == 0);

}

void loop() {
  tickAxes();
  pollCanCommands();
  tickAxes();
  tickSensorCache();
  tickAxes();
  tickPositionPersistence();
  tickTelemetryPush();
  yield();
}
