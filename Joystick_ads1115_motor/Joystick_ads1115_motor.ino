#include <Arduino.h>
#include <Wire.h>
#include <string.h>

HardwareSerial DebugSerial(0);
HardwareSerial MasterSerial(1);
HardwareSerial PcSerial(2);

// ESP32-S3 pins
static const int I2C_SDA = 5;
static const int I2C_SCL = 4;
static const int RS485_RX = 2;
static const int RS485_TX = 1;
// Assumption: the TTL-to-Ethernet module is wired to UART2.
// Adjust these two pins if your actual board uses different GPIOs.
static const int PC_UART_RX = 15;
static const int PC_UART_TX = 16;
static const int Z_PIN = 42;

static const uint32_t MASTER_BAUD = 115200;
static const uint32_t PC_BAUD = 115200;

// ADS1115
static const uint8_t ADS1115_ADDR = 0x48;
static const uint8_t ADS1115_REG_POINTER_CONVERT = 0x00;
static const uint8_t ADS1115_REG_POINTER_CONFIG  = 0x01;
static const uint16_t ADS1115_REG_CONFIG_OS_SINGLE    = 0x8000;
static const uint16_t ADS1115_REG_CONFIG_MUX_SINGLE_0 = 0x4000;
static const uint16_t ADS1115_REG_CONFIG_MUX_SINGLE_1 = 0x5000;
static const uint16_t ADS1115_REG_CONFIG_MUX_SINGLE_2 = 0x6000;
static const uint16_t ADS1115_REG_CONFIG_MUX_SINGLE_3 = 0x7000;
static const uint16_t ADS1115_REG_CONFIG_PGA_6_144V   = 0x0000;
static const uint16_t ADS1115_REG_CONFIG_MODE_SINGLE  = 0x0100;
static const uint16_t ADS1115_REG_CONFIG_DR_860SPS    = 0x00E0;
static const uint16_t ADS1115_REG_CONFIG_CQUE_NONE    = 0x0003;

static const uint32_t ADS_CONVERSION_WAIT_US = 2000;
static const uint16_t DEFAULT_SPEED_RAW = 1000;
static const uint32_t MASTER_REPLY_TIMEOUT_MS = 260;
static const uint32_t MASTER_READ_TIMEOUT_MS = 320;
static const uint8_t PROXY_QUEUE_SIZE = 12;
static const uint8_t PROXY_MAX_ATTEMPTS = 3;
static const uint32_t PROXY_RETRY_MS = 90;
static const uint32_t PC_PRIORITY_HOLD_MS = 1200;
static const uint32_t CACHE_READ_PERIOD_MS = 100;
static const uint32_t CACHE_READ_TIMEOUT_MS = 180;
static const uint32_t CACHE_REPLY_TTL_MS = 300;
static const uint32_t CACHE_READ_RECOVERY_DELAY_MS = 160;
static const uint32_t Z_ISR_GUARD_MS = 3;
static const uint32_t Z_DEBOUNCE_MS = 25;

volatile bool zInterruptPending = false;
volatile uint32_t zLastIsrMs = 0;
volatile uint32_t zDebounceReadyMs = 0;
bool isControlAxis = false;

static int32_t joystickMilliVolts[4] = {2200, 2155, 2200, 2155};
static uint8_t adsCurrentChannel = 0;
static bool adsConversionPending = false;
static uint8_t adsValidMask = 0;
static uint32_t adsConversionStartedUs = 0;
static float ads_lsb_mV = 0.1875f;

static int last_axis_num = 0;
static int last_axis_num2 = 0;
static int last_direction = 0;
static int last_direction2 = 0;
static int last_speed = 0;
static int last_speed2 = 0;
static bool last_moved1 = false;
static bool last_moved2 = false;

struct SerialFrameBuffer {
  uint8_t data[256];
  size_t len = 0;
};

static SerialFrameBuffer masterRx;
static SerialFrameBuffer pcRx;

enum ProxyCommandType : uint8_t {
  PROXY_CMD_NONE = 0,
  PROXY_CMD_READ,
  PROXY_CMD_SPEED,
  PROXY_CMD_STOP,
  PROXY_CMD_BACK_ZERO,
  PROXY_CMD_SET_ZERO,
  PROXY_CMD_SPEED_POSITION,
  PROXY_CMD_GIM_DIAGNOSTIC,
  PROXY_CMD_GIM_CLEAR,
  PROXY_CMD_HO_JOG,
};

enum ControlOwnership : uint8_t {
  OWNER_LOCAL = 0,
  OWNER_PC,
};

struct ControlArbiter {
  ControlOwnership owner = OWNER_LOCAL;
  uint32_t last_pc_cmd_ms = 0;
  uint32_t pc_hold_ms = PC_PRIORITY_HOLD_MS;
};

struct ProxyCommand {
  ProxyCommandType type = PROXY_CMD_NONE;
  uint8_t tx[12] = {0};
  uint8_t tx_len = 12;
  bool from_pc = false;
  bool expects_reply = true;
  uint8_t motor_id = 0;
  uint8_t max_attempts = PROXY_MAX_ATTEMPTS;
  uint32_t timeout_ms = MASTER_REPLY_TIMEOUT_MS;
  uint32_t received_ms = 0; // JOG packets must not sit in a backlog and start later.
};

struct ProxyTransaction {
  bool active = false;
  ProxyCommand cmd = {};
  uint8_t attempts = 0;
  uint32_t next_send_ms = 0;
  uint32_t deadline_ms = 0;
};

static ControlArbiter controlArbiter;
static ProxyCommand proxyQueue[PROXY_QUEUE_SIZE];
static uint8_t proxyHead = 0;
static uint8_t proxyTail = 0;
static uint8_t proxyCount = 0;
static ProxyTransaction activeTxn;
static bool hasDeferredPcRead = false;
static uint8_t deferredPcRead[12] = {0};
static bool pcReadDeferredForLocalTransition = false;
static const size_t MASTER_RAW_SNAPSHOT_MAX = 96;
static uint8_t masterRawSnapshot[MASTER_RAW_SNAPSHOT_MAX] = {0};
static size_t masterRawSnapshotLen = 0;
static uint8_t masterCachedReply[34] = {0};
static bool masterCachedReplyValid = false;
static uint32_t masterCachedReplyMs = 0;
static bool cacheReadInFlight = false;
static uint32_t cacheReadDeadlineMs = 0;
static uint32_t nextCacheReadMs = 0;

static void debugPrintHexFrame(const char* tag, const uint8_t* data, size_t len) {
  DebugSerial.print(tag);
  for (size_t i = 0; i < len; ++i) {
    if (data[i] < 0x10) DebugSerial.print('0');
    DebugSerial.print(data[i], HEX);
    if (i + 1 < len) DebugSerial.print(' ');
  }
  DebugSerial.println();
}

static void recordMasterRawByte(uint8_t b) {
  if (masterRawSnapshotLen < MASTER_RAW_SNAPSHOT_MAX) {
    masterRawSnapshot[masterRawSnapshotLen++] = b;
    return;
  }
  memmove(masterRawSnapshot, masterRawSnapshot + 1, MASTER_RAW_SNAPSHOT_MAX - 1);
  masterRawSnapshot[MASTER_RAW_SNAPSHOT_MAX - 1] = b;
}

static void clearMasterRawSnapshot() {
  masterRawSnapshotLen = 0;
}

static void invalidateMasterCachedReply() {
  masterCachedReplyValid = false;
  masterCachedReplyMs = 0;
}

static void storeMasterCachedReply(const uint8_t reply[34]) {
  memcpy(masterCachedReply, reply, 34);
  masterCachedReplyValid = true;
  masterCachedReplyMs = millis();
}

static bool hasFreshMasterCachedReply() {
  if (!masterCachedReplyValid) return false;
  return (uint32_t)(millis() - masterCachedReplyMs) <= CACHE_REPLY_TTL_MS;
}

static void scheduleCacheReadNow() {
  nextCacheReadMs = millis();
}

static void scheduleCacheReadAfterQuietWindow() {
  nextCacheReadMs = millis() + CACHE_READ_RECOVERY_DELAY_MS;
}

static void abortBackgroundReadRefresh() {
  cacheReadInFlight = false;
  cacheReadDeadlineMs = 0;
  scheduleCacheReadNow();
}

static uint16_t crc16_modbus(const uint8_t* data, size_t len) {
  uint16_t crc = 0xFFFF;
  for (size_t i = 0; i < len; i++) {
    crc ^= data[i];
    for (int b = 0; b < 8; b++) {
      if (crc & 0x0001) {
        crc >>= 1;
        crc ^= 0xA001;
      } else {
        crc >>= 1;
      }
    }
  }
  return crc;
}

static bool check_crc_ok_12(const uint8_t pkt[12]) {
  uint16_t crc = crc16_modbus(pkt, 10);
  return (uint8_t)(crc & 0xFF) == pkt[10] &&
         (uint8_t)((crc >> 8) & 0xFF) == pkt[11];
}

static void append_crc16(uint8_t frame[12]) {
  uint16_t crc = crc16_modbus(frame, 10);
  frame[10] = (uint8_t)(crc & 0xFF);
  frame[11] = (uint8_t)((crc >> 8) & 0xFF);
}

static bool is_read_mode(const uint8_t p[12]) {
  const uint8_t head[6] = {0x01, 0x03, 0x00, 0x01, 0x00, 0x04};
  return memcmp(p, head, sizeof(head)) == 0;
}

static bool is_speed_mode(const uint8_t p[12]) {
  const uint8_t head[3] = {0x01, 0x06, 0x01};
  return memcmp(p, head, sizeof(head)) == 0;
}

static bool is_stop_mode(const uint8_t p[12]) {
  const uint8_t head[3] = {0x01, 0x06, 0x04};
  return memcmp(p, head, sizeof(head)) == 0;
}

static bool is_speed_position_mode(const uint8_t p[12]) {
  const uint8_t head[3] = {0x01, 0x06, 0x02};
  return memcmp(p, head, sizeof(head)) == 0;
}

static bool is_back_zero(const uint8_t p[12]) {
  const uint8_t head[3] = {0x01, 0x06, 0x03};
  return memcmp(p, head, sizeof(head)) == 0;
}

static bool is_set_zero(const uint8_t p[12]) {
  const uint8_t head[3] = {0x01, 0x06, 0x06};
  return memcmp(p, head, sizeof(head)) == 0;
}

static ProxyCommandType decodeProxyTypeFromPacket(const uint8_t pkt[12]) {
  if (pkt[0] == 0x01 && pkt[1] == 0x06 && pkt[2] == 0x08) return PROXY_CMD_HO_JOG;
  const uint8_t diagnosticHead[10] = {0x01,0x03,0x00,0x02,0x00,0x04,0,0,0,0};
  if (memcmp(pkt, diagnosticHead, sizeof(diagnosticHead)) == 0) return PROXY_CMD_GIM_DIAGNOSTIC;
  if (pkt[0] == 0x01 && pkt[1] == 0x06 && pkt[2] == 0x07) return PROXY_CMD_GIM_CLEAR;
  if (is_read_mode(pkt)) return PROXY_CMD_READ;
  if (is_speed_mode(pkt)) return PROXY_CMD_SPEED;
  if (is_stop_mode(pkt)) return PROXY_CMD_STOP;
  if (is_back_zero(pkt)) return PROXY_CMD_BACK_ZERO;
  if (is_set_zero(pkt)) return PROXY_CMD_SET_ZERO;
  if (is_speed_position_mode(pkt)) return PROXY_CMD_SPEED_POSITION;
  return PROXY_CMD_NONE;
}

static bool checkMasterReadReply34(const uint8_t reply[34]) {
  if (reply[0] != 0x01 || reply[1] != 0x03 || reply[2] != 0x04) return false;
  uint16_t crc = crc16_modbus(reply, 32);
  return (uint8_t)(crc & 0xFF) == reply[32] &&
         (uint8_t)((crc >> 8) & 0xFF) == reply[33];
}

static bool checkMasterWriteReply34(const uint8_t reply[34], uint8_t cmdCode, bool expectsStatusByte) {
  if (reply[0] != 0x01 || reply[1] != 0x08 || reply[2] != 0x01 || reply[3] != cmdCode) {
    return false;
  }
  if (expectsStatusByte && reply[4] != 0x01) return false;
  size_t zeroStart = expectsStatusByte ? 5 : 4;
  for (size_t i = zeroStart; i < 34; i++) {
    if (reply[i] != 0x00) return false;
  }
  return true;
}

static ProxyCommandType classifyMasterReply34(const uint8_t reply[34]) {
  uint16_t crc = crc16_modbus(reply, 32);
  bool crcOk = reply[32] == (uint8_t)crc && reply[33] == (uint8_t)(crc >> 8);
  if (reply[0] == 0x01 && reply[1] == 0x03 && reply[2] == 0x05 && crcOk)
    return PROXY_CMD_GIM_DIAGNOSTIC;
  if (reply[0] == 0x01 && reply[1] == 0x08 && reply[2] == 0x02 && crcOk) {
    switch (reply[3]) {
      case 0x01: return PROXY_CMD_SPEED;
      case 0x02: return PROXY_CMD_SPEED_POSITION;
      case 0x03: return PROXY_CMD_BACK_ZERO;
      case 0x06: return PROXY_CMD_SET_ZERO;
      case 0x07: return PROXY_CMD_GIM_CLEAR;
      case 0x08: return PROXY_CMD_HO_JOG;
      default: return PROXY_CMD_NONE;
    }
  }
  if (checkMasterWriteReply34(reply, 0x07, true)) return PROXY_CMD_GIM_CLEAR;
  if (checkMasterWriteReply34(reply, 0x08, true)) return PROXY_CMD_HO_JOG;
  if (checkMasterReadReply34(reply)) return PROXY_CMD_READ;
  if (checkMasterWriteReply34(reply, 0x01, true))  return PROXY_CMD_SPEED;
  if (checkMasterWriteReply34(reply, 0x02, true))  return PROXY_CMD_SPEED_POSITION;
  if (checkMasterWriteReply34(reply, 0x03, true))  return PROXY_CMD_BACK_ZERO;
  if (checkMasterWriteReply34(reply, 0x04, false)) return PROXY_CMD_STOP;
  if (checkMasterWriteReply34(reply, 0x06, false)) return PROXY_CMD_SET_ZERO;
  return PROXY_CMD_NONE;
}

static bool masterReplyMatches(const ProxyCommand& cmd, const uint8_t reply[34]) {
  if (reply[1] == 0x08 && reply[2] == 0x02 && reply[4] != cmd.motor_id) return false;
  return classifyMasterReply34(reply) == cmd.type;
}

static void clearMotionState(int& lastAxis, int& lastDirection, int& lastSpeed, bool& lastMoved) {
  lastAxis = 0;
  lastDirection = 0;
  lastSpeed = 0;
  lastMoved = false;
}

static uint16_t adsMuxForChannel(uint8_t ch) {
  switch (ch & 0x03) {
    case 0: return ADS1115_REG_CONFIG_MUX_SINGLE_0;
    case 1: return ADS1115_REG_CONFIG_MUX_SINGLE_1;
    case 2: return ADS1115_REG_CONFIG_MUX_SINGLE_2;
    default: return ADS1115_REG_CONFIG_MUX_SINGLE_3;
  }
}

static void adsWriteConfig(uint8_t ch) {
  uint16_t config = ADS1115_REG_CONFIG_OS_SINGLE |
                    adsMuxForChannel(ch) |
                    ADS1115_REG_CONFIG_PGA_6_144V |
                    ADS1115_REG_CONFIG_MODE_SINGLE |
                    ADS1115_REG_CONFIG_DR_860SPS |
                    ADS1115_REG_CONFIG_CQUE_NONE;

  Wire.beginTransmission(ADS1115_ADDR);
  Wire.write(ADS1115_REG_POINTER_CONFIG);
  Wire.write((uint8_t)(config >> 8));
  Wire.write((uint8_t)(config & 0xFF));
  Wire.endTransmission();
}

static int16_t adsReadRaw() {
  Wire.beginTransmission(ADS1115_ADDR);
  Wire.write(ADS1115_REG_POINTER_CONVERT);
  Wire.endTransmission();

  Wire.requestFrom((int)ADS1115_ADDR, 2);
  if (Wire.available() < 2) return 0;
  uint16_t hi = Wire.read();
  uint16_t lo = Wire.read();
  return (int16_t)((hi << 8) | lo);
}

static void adsStartConversion(uint8_t ch) {
  adsWriteConfig(ch);
  adsCurrentChannel = ch;
  adsConversionStartedUs = micros();
  adsConversionPending = true;
}

static void serviceAdsSampler() {
  if (!adsConversionPending) {
    adsStartConversion(adsCurrentChannel);
    return;
  }

  uint32_t elapsedUs = (uint32_t)(micros() - adsConversionStartedUs);
  if (elapsedUs < ADS_CONVERSION_WAIT_US) return;

  int16_t raw = adsReadRaw();
  float mv = (float)raw * ads_lsb_mV;
  joystickMilliVolts[adsCurrentChannel] = (int32_t)mv;
  adsValidMask |= (uint8_t)(1U << adsCurrentChannel);

  uint8_t nextChannel = (uint8_t)((adsCurrentChannel + 1) & 0x03);
  adsStartConversion(nextChannel);
}

static void pullSerialBytes(HardwareSerial& serial, SerialFrameBuffer& fb) {
  while (serial.available() > 0) {
    int b = serial.read();
    if (b < 0) break;
    if (fb.len >= sizeof(fb.data)) {
      fb.len = 0;
    }
    fb.data[fb.len++] = (uint8_t)b;
    if (&serial == &MasterSerial) {
      recordMasterRawByte((uint8_t)b);
    }
  }
}

static bool tryExtractPcPacket12(SerialFrameBuffer& fb, uint8_t out[12]) {
  size_t readIndex = 0;
  while (fb.len - readIndex >= 12) {
    if (check_crc_ok_12(&fb.data[readIndex])) {
      memcpy(out, &fb.data[readIndex], 12);
      readIndex += 12;
      size_t remain = fb.len - readIndex;
      memmove(fb.data, fb.data + readIndex, remain);
      fb.len = remain;
      return true;
    }
    readIndex += 1;
  }
  if (readIndex > 0) {
    size_t remain = fb.len - readIndex;
    memmove(fb.data, fb.data + readIndex, remain);
    fb.len = remain;
  }
  return false;
}

static bool tryExtractMasterReply34(SerialFrameBuffer& fb, uint8_t out[34]) {
  size_t readIndex = 0;
  while (fb.len - readIndex >= 34) {
    ProxyCommandType type = classifyMasterReply34(&fb.data[readIndex]);
    if (type != PROXY_CMD_NONE) {
      memcpy(out, &fb.data[readIndex], 34);
      readIndex += 34;
      size_t remain = fb.len - readIndex;
      memmove(fb.data, fb.data + readIndex, remain);
      fb.len = remain;
      return true;
    }
    readIndex += 1;
  }
  if (readIndex > 0) {
    size_t remain = fb.len - readIndex;
    memmove(fb.data, fb.data + readIndex, remain);
    fb.len = remain;
  }
  return false;
}

static bool queueIsFull() {
  return proxyCount >= PROXY_QUEUE_SIZE;
}

static bool enqueueProxyCommand(const ProxyCommand& cmd) {
  if (queueIsFull()) return false;
  proxyQueue[proxyTail] = cmd;
  proxyTail = (uint8_t)((proxyTail + 1) % PROXY_QUEUE_SIZE);
  proxyCount++;
  return true;
}

static bool dequeueProxyCommand(ProxyCommand& out) {
  if (proxyCount == 0) return false;
  out = proxyQueue[proxyHead];
  proxyHead = (uint8_t)((proxyHead + 1) % PROXY_QUEUE_SIZE);
  proxyCount--;
  return true;
}

static bool hasQueuedLocalCommands() {
  for (uint8_t i = 0; i < proxyCount; i++) {
    uint8_t idx = (uint8_t)((proxyHead + i) % PROXY_QUEUE_SIZE);
    if (!proxyQueue[idx].from_pc) {
      return true;
    }
  }
  return false;
}

static void dropQueuedLocalCommands() {
  if (proxyCount == 0) return;
  ProxyCommand kept[PROXY_QUEUE_SIZE];
  uint8_t keptCount = 0;
  for (uint8_t i = 0; i < proxyCount; i++) {
    uint8_t idx = (uint8_t)((proxyHead + i) % PROXY_QUEUE_SIZE);
    if (proxyQueue[idx].from_pc) {
      kept[keptCount++] = proxyQueue[idx];
    }
  }
  for (uint8_t i = 0; i < keptCount; i++) {
    proxyQueue[i] = kept[i];
  }
  proxyHead = 0;
  proxyTail = keptCount % PROXY_QUEUE_SIZE;
  proxyCount = keptCount;
}

static bool isHoJogRun(const ProxyCommand& cmd) {
  return cmd.type == PROXY_CMD_HO_JOG &&
         (cmd.tx[6] || cmd.tx[7] || cmd.tx[8] || cmd.tx[9]);
}

static void dropQueuedHoJogRuns() {
  ProxyCommand kept[PROXY_QUEUE_SIZE];
  uint8_t count = 0;
  for (uint8_t i = 0; i < proxyCount; ++i) {
    const ProxyCommand& cmd = proxyQueue[(proxyHead + i) % PROXY_QUEUE_SIZE];
    if (!isHoJogRun(cmd)) kept[count++] = cmd;
  }
  for (uint8_t i = 0; i < count; ++i) proxyQueue[i] = kept[i];
  proxyHead = 0; proxyTail = count % PROXY_QUEUE_SIZE; proxyCount = count;
  if (activeTxn.active && isHoJogRun(activeTxn.cmd)) activeTxn = ProxyTransaction{};
}

static void buildReadPacket(uint8_t out[12]) {
  memset(out, 0, 12);
  out[0] = 0x01;
  out[1] = 0x03;
  out[2] = 0x00;
  out[3] = 0x01;
  out[4] = 0x00;
  out[5] = 0x04;
  append_crc16(out);
}

static void buildSpeedPacket(uint8_t out[12], uint8_t motorId, uint8_t dir, uint16_t speedRaw) {
  memset(out, 0, 12);
  out[0] = 0x01;
  out[1] = 0x06;
  out[2] = 0x01;
  out[3] = motorId;
  out[4] = dir;
  out[5] = (uint8_t)(speedRaw >> 8);
  out[6] = (uint8_t)(speedRaw & 0xFF);
  append_crc16(out);
}

static void buildStopPacket(uint8_t out[12]) {
  memset(out, 0, 12);
  out[0] = 0x01;
  out[1] = 0x06;
  out[2] = 0x04;
  append_crc16(out);
}

static void buildBackZeroPacket(uint8_t out[12], uint8_t motorId) {
  memset(out, 0, 12);
  out[0] = 0x01;
  out[1] = 0x06;
  out[2] = 0x03;
  out[3] = motorId;
  append_crc16(out);
}

static void buildSetZeroPacket(uint8_t out[12], uint8_t motorId) {
  memset(out, 0, 12);
  out[0] = 0x01;
  out[1] = 0x06;
  out[2] = 0x06;
  out[3] = motorId;
  append_crc16(out);
}

static void buildSpeedPositionPacket(uint8_t out[12], uint8_t motorId, int32_t pos, uint16_t speedRaw) {
  memset(out, 0, 12);
  out[0] = 0x01;
  out[1] = 0x06;
  out[2] = 0x02;
  out[3] = motorId;
  out[4] = (uint8_t)(speedRaw >> 8);
  out[5] = (uint8_t)(speedRaw & 0xFF);
  out[6] = (uint8_t)((uint32_t)pos >> 24);
  out[7] = (uint8_t)((uint32_t)pos >> 16);
  out[8] = (uint8_t)((uint32_t)pos >> 8);
  out[9] = (uint8_t)((uint32_t)pos & 0xFF);
  append_crc16(out);
}

static ProxyCommand makeLocalSpeedCommand(uint8_t motorId, uint8_t dir, uint16_t speedRaw) {
  ProxyCommand cmd;
  cmd.type = PROXY_CMD_SPEED;
  cmd.from_pc = false;
  cmd.motor_id = motorId;
  cmd.timeout_ms = MASTER_REPLY_TIMEOUT_MS;
  buildSpeedPacket(cmd.tx, motorId, dir, speedRaw);
  return cmd;
}

static ProxyCommand makeLocalStopCommand() {
  ProxyCommand cmd;
  cmd.type = PROXY_CMD_STOP;
  cmd.from_pc = false;
  cmd.timeout_ms = MASTER_REPLY_TIMEOUT_MS;
  buildStopPacket(cmd.tx);
  return cmd;
}

static void notePcActivity() {
  controlArbiter.owner = OWNER_PC;
  controlArbiter.last_pc_cmd_ms = millis();
}

static void updateControlOwner() {
  if (controlArbiter.owner == OWNER_PC) {
    uint32_t now = millis();
    if ((uint32_t)(now - controlArbiter.last_pc_cmd_ms) >= controlArbiter.pc_hold_ms &&
        proxyCount == 0 &&
        (!activeTxn.active || !activeTxn.cmd.from_pc)) {
      controlArbiter.owner = OWNER_LOCAL;
    }
  }
}

static bool localControlAllowed() {
  return controlArbiter.owner == OWNER_LOCAL && !activeTxn.active;
}

static bool axis24HasManualIntent() {
  int32_t motor2_voltage = joystickMilliVolts[0];
  int32_t motor4_voltage = joystickMilliVolts[1];
  int32_t xAbs = labs(motor2_voltage - 2200);
  int32_t yAbs = labs(motor4_voltage - 2155);
  return xAbs >= 1000 || yAbs >= 1000;
}

static bool axis13HasManualIntent() {
  int32_t motor1_voltage = joystickMilliVolts[2];
  int32_t motor3_voltage = joystickMilliVolts[3];
  int32_t xAbs = labs(motor1_voltage - 2200);
  int32_t yAbs = labs(motor3_voltage - 2155);
  return xAbs >= 1000 || yAbs >= 1000;
}

static bool manualReadForwardBlocked() {
  return false;
}

static void sendGatewayErrorToPc(uint8_t code) {
  uint8_t frame[34] = {0};
  frame[0] = 0x01;
  frame[1] = 0x08;
  frame[2] = 0x01;
  frame[3] = 0x7F;
  frame[4] = code;
  PcSerial.write(frame, sizeof(frame));
}

static void deferActivePcReadForLocalControl() {
  if (!activeTxn.active) return;
  if (!activeTxn.cmd.from_pc) return;
  if (activeTxn.cmd.type != PROXY_CMD_READ) return;
  memcpy(deferredPcRead, activeTxn.cmd.tx, 12);
  hasDeferredPcRead = true;
  activeTxn = ProxyTransaction{};
}

static void requestLocalStop() {
  dropQueuedLocalCommands();
  abortBackgroundReadRefresh();
  if (!localControlAllowed()) return;
  if (enqueueProxyCommand(makeLocalStopCommand())) {
    invalidateMasterCachedReply();
  }
}

static void requestLocalSpeed(uint8_t motorId, uint8_t dir, uint16_t speedRaw) {
  abortBackgroundReadRefresh();
  if (!localControlAllowed()) return;
  if (enqueueProxyCommand(makeLocalSpeedCommand(motorId, dir, speedRaw))) {
    invalidateMasterCachedReply();
  }
}

static void startNextTransaction() {
  if (activeTxn.active) return;
  ProxyCommand cmd;
  while (true) {
    if (!dequeueProxyCommand(cmd)) return;
    if (!isHoJogRun(cmd) || (uint32_t)(millis() - cmd.received_ms) <= 400) break;
    if (cmd.from_pc) sendGatewayErrorToPc(0x01);
  }
  activeTxn.active = true;
  activeTxn.cmd = cmd;
  activeTxn.attempts = 0;
  activeTxn.next_send_ms = 0;
  activeTxn.deadline_ms = 0;
}

static void completeTransactionOk(const uint8_t reply[34]) {
  clearMasterRawSnapshot();
  if (activeTxn.cmd.from_pc) {
    PcSerial.write(reply, 34);
  }
  scheduleCacheReadAfterQuietWindow();
  activeTxn = ProxyTransaction{};
}

static void completeTransactionTimeout() {
  if (masterRawSnapshotLen == 0) {
    DebugSerial.println("[MASTER TIMEOUT] raw rx <none>");
  } else {
    DebugSerial.printf("[MASTER TIMEOUT] raw rx bytes=%u\n", (unsigned)masterRawSnapshotLen);
    debugPrintHexFrame("[MASTER TIMEOUT] raw rx ", masterRawSnapshot, masterRawSnapshotLen);
  }
  clearMasterRawSnapshot();
  if (activeTxn.cmd.from_pc) {
    sendGatewayErrorToPc(0x01);
  }
  scheduleCacheReadAfterQuietWindow();
  activeTxn = ProxyTransaction{};
}

static void tickMasterCacheRefresh() {
  uint32_t now = millis();

  if (cacheReadInFlight) {
    if ((int32_t)(now - cacheReadDeadlineMs) >= 0) {
      cacheReadInFlight = false;
      cacheReadDeadlineMs = 0;
      nextCacheReadMs = now + CACHE_READ_PERIOD_MS;
      clearMasterRawSnapshot();
      if (!hasFreshMasterCachedReply()) {
        invalidateMasterCachedReply();
      }
    }
    return;
  }

  if (activeTxn.active || proxyCount != 0) return;
  if ((int32_t)(now - nextCacheReadMs) < 0) return;

  uint8_t pkt[12];
  buildReadPacket(pkt);
  clearMasterRawSnapshot();
  MasterSerial.write(pkt, sizeof(pkt));
  cacheReadInFlight = true;
  cacheReadDeadlineMs = now + CACHE_READ_TIMEOUT_MS;
  nextCacheReadMs = now + CACHE_READ_PERIOD_MS;
}

static void processProxyTransaction() {
  startNextTransaction();
  if (!activeTxn.active) return;

  uint32_t now = millis();
  if (activeTxn.deadline_ms != 0 &&
      (int32_t)(now - activeTxn.deadline_ms) >= 0) {
    completeTransactionTimeout();
    return;
  }
  if ((int32_t)(now - activeTxn.next_send_ms) < 0) return;

  if (activeTxn.attempts >= activeTxn.cmd.max_attempts) {
    return;
  }

  const char* commandName = "UNKNOWN";
  switch (activeTxn.cmd.type) {
    case PROXY_CMD_READ:           commandName = "READ"; break;
    case PROXY_CMD_SPEED:          commandName = "SPEED"; break;
    case PROXY_CMD_STOP:           commandName = "STOP"; break;
    case PROXY_CMD_BACK_ZERO:      commandName = "BACK_ZERO"; break;
    case PROXY_CMD_SET_ZERO:       commandName = "SET_ZERO"; break;
    case PROXY_CMD_SPEED_POSITION: commandName = "SPEED_POSITION"; break;
    case PROXY_CMD_GIM_DIAGNOSTIC: commandName = "GIM_DIAGNOSTIC"; break;
    case PROXY_CMD_GIM_CLEAR:      commandName = "GIM_CLEAR"; break;
    case PROXY_CMD_HO_JOG:         commandName = "HO_JOG"; break;
    default: break;
  }
  DebugSerial.printf("[TO MASTER] source=%s type=%s attempt=%u/%u DATA=",
                     activeTxn.cmd.from_pc ? "PC" : "JOYSTICK",
                     commandName,
                     (unsigned)(activeTxn.attempts + 1),
                     (unsigned)activeTxn.cmd.max_attempts);
  debugPrintHexFrame("", activeTxn.cmd.tx, activeTxn.cmd.tx_len);
  MasterSerial.write(activeTxn.cmd.tx, activeTxn.cmd.tx_len);
  if (activeTxn.deadline_ms == 0) {
    clearMasterRawSnapshot();
    activeTxn.deadline_ms = now + activeTxn.cmd.timeout_ms;
  }
  activeTxn.attempts++;
  activeTxn.next_send_ms = now + PROXY_RETRY_MS;
}

static void pollMasterReplies() {
  pullSerialBytes(MasterSerial, masterRx);
  uint8_t reply[34];
  while (tryExtractMasterReply34(masterRx, reply)) {
    ProxyCommandType replyType = classifyMasterReply34(reply);
    if (replyType == PROXY_CMD_READ) {
      storeMasterCachedReply(reply);
      if (cacheReadInFlight) {
        cacheReadInFlight = false;
        cacheReadDeadlineMs = 0;
      }
      if (!activeTxn.active) {
        continue;
      }
    }
    if (!activeTxn.active) continue;
    if (!masterReplyMatches(activeTxn.cmd, reply)) {
      continue;
    }
    completeTransactionOk(reply);
  }

  if (activeTxn.active && activeTxn.deadline_ms != 0) {
    uint32_t now = millis();
    if ((int32_t)(now - activeTxn.deadline_ms) >= 0) {
      completeTransactionTimeout();
    }
  }
}

static void handlePcPacket(const uint8_t pkt[12]) {
  ProxyCommandType type = decodeProxyTypeFromPacket(pkt);
  if (type == PROXY_CMD_NONE) {
    sendGatewayErrorToPc(0x02);
    return;
  }

  if (type == PROXY_CMD_READ) {
    if (hasFreshMasterCachedReply()) {
      PcSerial.write(masterCachedReply, sizeof(masterCachedReply));
    } else {
      invalidateMasterCachedReply();
      sendGatewayErrorToPc(0x04);
    }
    return;
  }

  // Diagnostic polling must not take ownership away from the joystick.
  if (type != PROXY_CMD_GIM_DIAGNOSTIC) {
    notePcActivity();
    dropQueuedLocalCommands();
  }
  abortBackgroundReadRefresh();

  if (type == PROXY_CMD_HO_JOG || type == PROXY_CMD_STOP ||
      (pkt[3] == 4 && (type == PROXY_CMD_SPEED || type == PROXY_CMD_SPEED_POSITION ||
                       type == PROXY_CMD_BACK_ZERO || type == PROXY_CMD_SET_ZERO))) {
    dropQueuedHoJogRuns();
  }

  ProxyCommand cmd;
  cmd.type = type;
  cmd.from_pc = true;
  cmd.expects_reply = true;
  cmd.timeout_ms = (type == PROXY_CMD_READ) ? MASTER_READ_TIMEOUT_MS : MASTER_REPLY_TIMEOUT_MS;
  cmd.motor_id = pkt[3];
  memcpy(cmd.tx, pkt, 12);
  cmd.received_ms = millis();
  if (isHoJogRun(cmd)) {
    // Only the user's new packets renew the lease; gateway retries must not.
    cmd.max_attempts = 1;
    cmd.timeout_ms = 180;
  }

  if (!enqueueProxyCommand(cmd)) {
    sendGatewayErrorToPc(0x03);
    return;
  }

  if (type != PROXY_CMD_GIM_DIAGNOSTIC) invalidateMasterCachedReply();
}

static void pollPcCommands() {
  pullSerialBytes(PcSerial, pcRx);
  uint8_t pkt[12];
  while (tryExtractPcPacket12(pcRx, pkt)) {
    handlePcPacket(pkt);
  }
}

static void IRAM_ATTR onZChangeISR() {
  uint32_t now = millis();
  if (now - zLastIsrMs < Z_ISR_GUARD_MS) return;
  zLastIsrMs = now;
  zDebounceReadyMs = now + Z_DEBOUNCE_MS;
  zInterruptPending = true;
}

static void handleZInterrupt() {
  if (!zInterruptPending) return;
  uint32_t now = millis();
  uint32_t debounceReadyMs = zDebounceReadyMs;
  if ((int32_t)(now - debounceReadyMs) < 0) return;
  zInterruptPending = false;
  bool newControlAxis = (digitalRead(Z_PIN) != LOW);
  if (newControlAxis == isControlAxis) return;
  isControlAxis = newControlAxis;
  DebugSerial.printf("[Z] control %s\n", isControlAxis ? "enabled" : "disabled");
}

static void handleLocalAxis24() {
  int32_t motor2_voltage = joystickMilliVolts[0];
  int32_t motor4_voltage = joystickMilliVolts[1];
  int32_t xAbs = labs(motor2_voltage - 2200);
  int32_t yAbs = labs(motor4_voltage - 2155);

  if (xAbs >= 1000 || yAbs >= 1000) {
    int axis_num = 2;
    int32_t nowValue = motor2_voltage;
    int direction = 0;
    int speed = 0;

    if (yAbs > xAbs) {
      axis_num = 4;
      nowValue = motor4_voltage;
    }

    if (axis_num != last_axis_num && last_speed != 0) {
      requestLocalStop();
      clearMotionState(last_axis_num, last_direction, last_speed, last_moved1);
    }
    last_axis_num = axis_num;

    if (nowValue > 3500) direction = 1;
    else if (nowValue < 1400) direction = -1;

    if (nowValue <= 3500 && nowValue >= 1400) speed = 0;
    else speed = 10;

    if (direction == 0) {
      if (last_speed != 0) {
        requestLocalStop();
        clearMotionState(last_axis_num, last_direction, last_speed, last_moved1);
      }
    } else if (direction != last_direction) {
      uint8_t trueDir = (direction == -1) ? 0 : 1;
      last_speed = speed;
      last_direction = direction;
      requestLocalSpeed((uint8_t)axis_num, trueDir, DEFAULT_SPEED_RAW);
      last_moved1 = true;
    }
  } else if (last_moved1) {
    requestLocalStop();
    clearMotionState(last_axis_num, last_direction, last_speed, last_moved1);
  }
}

static void handleLocalAxis13() {
  int32_t motor1_voltage = joystickMilliVolts[2];
  int32_t motor3_voltage = joystickMilliVolts[3];
  int32_t xAbs = labs(motor1_voltage - 2200);
  int32_t yAbs = labs(motor3_voltage - 2155);

  if (xAbs >= 1000 || yAbs >= 1000) {
    int axis_num = 3;
    int32_t nowValue = motor1_voltage;
    int direction = 0;
    int speed = 0;

    if (yAbs > xAbs) {
      axis_num = 1;
      nowValue = motor3_voltage;
    }

    if (axis_num != last_axis_num2 && last_speed2 != 0) {
      requestLocalStop();
      clearMotionState(last_axis_num2, last_direction2, last_speed2, last_moved2);
    }
    last_axis_num2 = axis_num;

    if (nowValue > 3200) direction = -1;
    else if (nowValue < 1400) direction = 1;
    // if (axis_num == 3) {
    //   direction = -direction;
    // }
    if (nowValue <= 3200 && nowValue >= 1400) speed = 0;
    else speed = 10;

    if (direction == 0) {
      if (last_speed2 != 0) {
        requestLocalStop();
        clearMotionState(last_axis_num2, last_direction2, last_speed2, last_moved2);
      }
    } else if (direction != last_direction2) {
      uint8_t trueDir = (direction == -1) ? 0 : 1;
      last_speed2 = speed;
      last_direction2 = direction;
      requestLocalSpeed((uint8_t)axis_num, trueDir, DEFAULT_SPEED_RAW);
      last_moved2 = true;
    }
  } else if (last_moved2) {
    requestLocalStop();
    clearMotionState(last_axis_num2, last_direction2, last_speed2, last_moved2);
  }
}

void setup() {
  DebugSerial.begin(115200);
  Wire.begin(I2C_SDA, I2C_SCL);
  MasterSerial.begin(MASTER_BAUD, SERIAL_8N1, RS485_RX, RS485_TX);
  PcSerial.begin(PC_BAUD, SERIAL_8N1, PC_UART_RX, PC_UART_TX);

  pinMode(Z_PIN, INPUT_PULLDOWN);
  isControlAxis = (digitalRead(Z_PIN) != LOW);
  attachInterrupt(digitalPinToInterrupt(Z_PIN), onZChangeISR, CHANGE);

  adsStartConversion(0);
  DebugSerial.println("Joystick gateway start");
}

void loop() {
  handleZInterrupt();
  serviceAdsSampler();

  pollPcCommands();
  pollMasterReplies();
  updateControlOwner();

  if (isControlAxis && (adsValidMask & 0x0F) == 0x0F && localControlAllowed()) {
    handleLocalAxis24();
    handleLocalAxis13();
  }

  processProxyTransaction();
  tickMasterCacheRefresh();
  delay(1);
}
