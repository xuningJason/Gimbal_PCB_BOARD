#include <Arduino.h>
#include <math.h>
#include <string.h>
#include <Preferences.h>

// =========================
// 引脚与串口配置
// =========================
static const int CFG_PIN = 3;      // CFG -> GPIO7
static const int RST_PIN = 4;      // TODO: 改成你实际连接 RST 的 GPIO
// 上位机/485-TTL 口（对应 python uart1: tx=8 rx=7, 115200）
static const int HOST_TX_PIN = 2;
static const int HOST_RX_PIN = 1;
static const uint32_t HOST_BAUD = 115200;

// CSM330A UART: CSM TX->GPIO5, CSM RX->GPIO6
static const int CSM_RX_PIN = 5;   // ESP32 RX  <- CSM TX
static const int CSM_TX_PIN = 6;   // ESP32 TX  -> CSM RX
static const uint32_t CSM_BAUD = 460800; // 当前配置的 CSM UART 波特率

// 限位开关输入
static const int MOTOR3_LEFT_LIMIT_PIN  = 10;
static const int MOTOR3_RIGHT_LIMIT_PIN = 11;

// =========================
// 串口对象
// =========================
HardwareSerial DebugSerial(0);  // USB serial monitor
HardwareSerial Host(2);         // Host/RS485-TTL port
HardwareSerial CSM(1);          // CSM330A 串口
// CRC16(Modbus)：用于上位机 12 字节命令和 34 字节位置回包
// =========================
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
  // Modbus CRC 低字节在前，放在最后 2 个字节
  return (uint8_t)(crc & 0xFF) == pkt[10] && (uint8_t)((crc >> 8) & 0xFF) == pkt[11];
}

// CSM330A 自定义带校验链路层（HEAD=0x40, TAIL=0x1A）
static bool time_reached(uint32_t now, uint32_t due_ms) {
  return (int32_t)(now - due_ms) >= 0;
}

static void schedule_gim_speed_mode(float target_vel_rev_s);
static void schedule_gim_position_mode(float target_pos_rev, float vel_limit_rev_s = 0.5f);
static void schedule_gim_hold(float target_pos_rev, float vel_limit_rev_s = 0.5f);
static void hold_gim_current_position(float vel_limit_rev_s = 0.5f);
static void clear_gim_action();
static void process_gim_action_queue();
static bool has_pending_gim_action();

static void schedule_ho_position_deg(float deg, float max_rpm, float cur_limit_a, int kp = 150, int kd = 30, uint32_t initial_delay_ms = 0);
static void schedule_ho_feedback_seed(uint32_t initial_delay_ms = 0);
static void process_ho_action_queue();
static bool has_pending_ho_action();

class CSM330A_Link {
public:
  static const uint8_t HEAD = 0x40;
  static const uint8_t TAIL = 0x1A;
  static const uint8_t TYPE_STD_DATA = 0x00;

  // 尝试从串口缓冲区解析一帧 CSM330A 标准数据帧。
  // poll_frame 返回值说明：
  //   POLL_OK      - 成功解析出一帧，结果写入 out_*
  //   POLL_EMPTY   - 当前缓冲区数据不够，等后续字节再尝试
  enum PollResult : uint8_t {
    POLL_OK = 0,
    POLL_EMPTY = 1,
    POLL_DROPPED = 2,
  };

  explicit CSM330A_Link(HardwareSerial& s) : ser(s) {}

  static uint8_t crc8(const uint8_t* data, size_t n) {
    // CRC-8: poly=0x31, init=0xFF, refin=false, refout=false, xorout=0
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

  void send_std(uint16_t stdid, const uint8_t* data, uint8_t dlc) {
    if (dlc > 8) dlc = 8;

    uint8_t payload[1 + 2 + 8];
    size_t  plen = 0;
    payload[plen++] = TYPE_STD_DATA;
    payload[plen++] = (uint8_t)((stdid >> 8) & 0xFF);
    payload[plen++] = (uint8_t)(stdid & 0xFF);
    for (uint8_t i = 0; i < dlc; i++) payload[plen++] = data ? data[i] : 0;

    uint8_t len = (uint8_t)plen;
    uint8_t c = crc8(payload, len);

    // // ===== CAN 标准帧调试输出 =====
    // DebugSerial.print("[CAN STD TX] ID=0x");
    // DebugSerial.print(stdid, HEX);
    // DebugSerial.print(" DLC=");
    // DebugSerial.print(dlc);
    // DebugSerial.print(" DATA=");
    // for (uint8_t i = 0; i < dlc; i++) {
    //   uint8_t b = data ? data[i] : 0;
    //   if (b < 16) DebugSerial.print('0');
    //   DebugSerial.print(b, HEX);
    //   DebugSerial.print(' ');
    // }
    // DebugSerial.println();

    // // ===== CSM UART 原始发包调试输出 =====
    // auto pb = [&](uint8_t b) {
    //   if (b < 16) DebugSerial.print('0');
    //   DebugSerial.print(b, HEX);
    //   DebugSerial.print(' ');
    // };

    // DebugSerial.print("[CSM RAW TX] ");
    // pb(HEAD); pb(len);
    // for (uint8_t i = 0; i < len; i++) pb(payload[i]);
    // pb(c); pb(TAIL);
    // DebugSerial.println();

    // ===== 实际发送链路层帧 =====
    ser.write(HEAD);
    ser.write(len);
    ser.write(payload, len);
    ser.write(c);
    ser.write(TAIL);
  }

  // 从接收缓冲区中解析一帧，返回 PollResult 表示当前状态。
  PollResult poll_frame(uint16_t& out_id, uint8_t out_data[8], uint8_t& out_dlc) {
    feed();

    // 查找帧头；若完全找不到，说明缓冲区里全是垃圾数据。
    int start = findByte(rx, rx_len, HEAD);
    if (start < 0) {
      rx_len = 0;
      return POLL_EMPTY;
    }
    if (start > 0) {
      drop(start);
      return POLL_DROPPED;
    }
    if (rx_len < 2) return POLL_EMPTY;

    uint8_t len = rx[1];
    size_t need = 2 + (size_t)len + 2; // HEAD/LEN + payload + CRC + TAIL
    if (rx_len < need) return POLL_EMPTY;
    // 校验帧尾是否合法。
    // Validate the tail marker before accepting the frame.
    if (rx[need - 1] != TAIL) {
      drop(1);
      return POLL_DROPPED;
    }

    uint8_t* payload = &rx[2];
    uint8_t crc_recv = rx[2 + len];
    if (crc8(payload, len) != crc_recv) {
      drop(need);
      return POLL_DROPPED;
    }

    if (len < 3) {
      drop(need);
      return POLL_DROPPED;
    }

    uint8_t type = payload[0];
    if (type != TYPE_STD_DATA) {
      drop(need);
      return POLL_DROPPED;
    }

    out_id = (uint16_t)((payload[1] << 8) | payload[2]);
    out_dlc = (uint8_t)(len - 3);
    if (out_dlc > 8) out_dlc = 8;
    for (uint8_t i = 0; i < out_dlc; i++) out_data[i] = payload[3 + i];

    drop(need);
    return POLL_OK;
  }

private:
  HardwareSerial& ser;

  uint8_t rx[4096];
  size_t  rx_len = 0;

  static int findByte(const uint8_t* b, size_t n, uint8_t v) {
    for (size_t i = 0; i < n; i++) if (b[i] == v) return (int)i;
    return -1;
  }

  void drop(size_t n) {
    if (n >= rx_len) { rx_len = 0; return; }
    memmove(rx, rx + n, rx_len - n);
    rx_len -= n;
  }

  void feed() {
    while (ser.available()) {
      uint8_t b = (uint8_t)ser.read();
      if (rx_len < sizeof(rx)) {
        rx[rx_len++] = b;
      } else {
        // 防止缓冲区爆掉：保留后一半较新的数据。
        // Keep the newest half of the RX buffer if it overflows.
        memmove(rx, rx + 2048, rx_len - 2048);
        rx_len -= 2048;
        rx[rx_len++] = b;
      }
    }
  }
};

CSM330A_Link Link(CSM);

Preferences prefs;
static float gim_zero_offset_deg = 0.0f;   // GIM 逻辑角度 = 原始角度 - 零点偏移
static float ho_zero_offset_deg = 0.0f;
static bool ho_offset_storage_valid = true;
static const float HO_RAW_MIN_DEG = -360.0f;
static const float HO_RAW_MAX_DEG = 32767.0f * 360.0f / 32768.0f;
static const float HO_TRAVEL_DEG = 354.0f;

static bool ho_raw_target_valid(float deg) {
  return isfinite(deg) && deg >= HO_RAW_MIN_DEG && deg <= HO_RAW_MAX_DEG;
}

static bool ho_full_travel_available() {
  return ho_offset_storage_valid && ho_raw_target_valid(ho_zero_offset_deg) &&
         ho_raw_target_valid(ho_zero_offset_deg + HO_TRAVEL_DEG);
}

static float normalize_deg_180(float deg) {
  while (deg >= 180.0f) deg -= 360.0f;
  while (deg <  -180.0f) deg += 360.0f;
  return deg;
}

static float normalize_deg_360(float deg) {
  while (deg >= 360.0f) deg -= 360.0f;
  while (deg < 0.0f)    deg += 360.0f;
  return deg;
}

static void load_zero_offsets() {
  prefs.begin("motor_cal", false);
  gim_zero_offset_deg = prefs.getFloat("gim_off", 0.0f);
  ho_zero_offset_deg = prefs.getFloat("ho_off", 0.0f);
  ho_offset_storage_valid = ho_raw_target_valid(ho_zero_offset_deg);
  if (!ho_offset_storage_valid) ho_zero_offset_deg = 0.0f;
}

static void save_gim_zero_offset(float offset_deg) {
  gim_zero_offset_deg = offset_deg;
  prefs.putFloat("gim_off", gim_zero_offset_deg);
}

// =========================
// 字节打包/解包工具
// =========================
static void put_u32_le(uint8_t out[4], uint32_t v) {
  out[0] = (uint8_t)(v & 0xFF);
  out[1] = (uint8_t)((v >> 8) & 0xFF);
  out[2] = (uint8_t)((v >> 16) & 0xFF);
  out[3] = (uint8_t)((v >> 24) & 0xFF);
}

static void put_f32_le(uint8_t out[4], float f) {
  uint32_t u;
  memcpy(&u, &f, 4);
  put_u32_le(out, u);
}

static float get_f32_le(const uint8_t in[4]) {
  uint32_t u = (uint32_t)in[0] | ((uint32_t)in[1] << 8) | ((uint32_t)in[2] << 16) | ((uint32_t)in[3] << 24);
  float f;
  memcpy(&f, &u, 4);
  return f;
}

// 与 Python 侧保持一致：角度 * 1e6 后转 int32，再按 big-endian 写入 4 字节
static void put_i32_be(uint8_t out[4], int32_t v) {
  out[0] = (uint8_t)((v >> 24) & 0xFF);
  out[1] = (uint8_t)((v >> 16) & 0xFF);
  out[2] = (uint8_t)((v >> 8) & 0xFF);
  out[3] = (uint8_t)(v & 0xFF);
}

static float GIM_GEAR_RATIO = 8.0f;

// =========================
// Motor #1: GIM6010（通过 CSM330A 转发 CAN Simple 指令）
// =========================
struct GIM6010 {
  uint8_t node_id = 2; // ODrive 轴节点号
  float raw_pos_rev = 0.0f;
  float last_pos_rev = 0.0f;
  float last_vel_rev_s = 0.0f;
  uint32_t active_errors = 0;
  uint8_t error_flags = 0; // SteadyWin rev2.2 >=0.5.13 heartbeat layout; verify on 0.6.0.
  uint8_t axis_state = 0;
  uint32_t last_error_status_ms = 0;
  uint16_t bus_voltage_cV = 0; // Host: 0.01 V, unsigned big-endian.
  bool bus_voltage_valid = false;
  uint32_t last_bus_voltage_ms = 0;

  static const uint8_t CMD_HEARTBEAT           = 0x01;
  static const uint8_t CMD_GET_ERROR           = 0x03;
  static const uint8_t CMD_SET_AXIS_STATE      = 0x07;
  static const uint8_t CMD_SET_CONTROLLER_MODE = 0x0B;
  static const uint8_t CMD_SET_INPUT_POS       = 0x0C;
  static const uint8_t CMD_SET_INPUT_VEL       = 0x0D;
  static const uint8_t CMD_GET_ENCODER_EST     = 0x09;
  static const uint8_t CMD_SET_LIMIT           = 0x0F;
  static const uint8_t CMD_CLEAR_ERRORS        = 0x18;
  static const uint8_t CMD_GET_BUS_VOLTAGE_CURRENT = 0x17;

  static const uint32_t AXIS_STATE_IDLE = 1;
  static const uint32_t AXIS_STATE_CLOSED_LOOP = 8;

  uint16_t can_id(uint8_t cmd) const {
    return (uint16_t)(((node_id & 0x3F) << 5) | (cmd & 0x1F));
  }

  void set_axis_state(uint32_t state) {
    uint8_t payload[8] = {0};
    put_u32_le(&payload[0], state);
    Link.send_std(can_id(CMD_SET_AXIS_STATE), payload, 8);
  }

  void request_error(uint8_t type) {
    Link.send_std(can_id(CMD_GET_ERROR), &type, 1);
  }

  void clear_errors() {
    Link.send_std(can_id(CMD_CLEAR_ERRORS), nullptr, 0);
  }

  bool has_error() const {
    return active_errors != 0;
  }

  void set_velocity_mode() {
    uint8_t payload[8];
    put_u32_le(&payload[0], 2);
    put_u32_le(&payload[4], 2);
    Link.send_std(can_id(CMD_SET_CONTROLLER_MODE), payload, 8);
  }

  void set_position_mode() {
    uint8_t payload[8];
    put_u32_le(&payload[0], 3);
    put_u32_le(&payload[4], 3);
    Link.send_std(can_id(CMD_SET_CONTROLLER_MODE), payload, 8);
  }

  void set_input_vel(float vel, float torque_ff = 0.0f) {
    uint8_t payload[8];
    put_f32_le(&payload[0], vel);
    put_f32_le(&payload[4], torque_ff);
    Link.send_std(can_id(CMD_SET_INPUT_VEL), payload, 8);
  }

  void set_input_pos(float pos_rev, float vel_ff = 0.0f) {
    uint8_t payload[8];
    put_f32_le(&payload[0], pos_rev);
    put_f32_le(&payload[4], vel_ff);
    Link.send_std(can_id(CMD_SET_INPUT_POS), payload, 8);
  }

  void set_vel_limit(float vel) {
    uint8_t payload[8];
    put_f32_le(&payload[0], vel);
    put_f32_le(&payload[4], 4.0f);
    Link.send_std(can_id(CMD_SET_LIMIT), payload, 8);
  }

  void run_speed_mode(float target_vel_rev_s) {
    schedule_gim_speed_mode(target_vel_rev_s);
  }

  void run_position_mode(float target_pos_rev) {
    schedule_gim_position_mode(target_pos_rev, 0.5f);
  }
  // 停止走直接 disarm 路径，不依赖当前控制模式。
  // Stop uses the direct disarm path and does not depend on the current control mode.
  void stop() {
    set_axis_state(AXIS_STATE_IDLE);
  }

  void request_encoder_estimates() {
    Link.send_std(can_id(CMD_GET_ENCODER_EST), nullptr, 0);
  }

  void request_bus_voltage() {
    Link.send_std(can_id(CMD_GET_BUS_VOLTAGE_CURRENT), nullptr, 0);
  }

  bool bus_voltage_fresh() const {
    // Voltage validity is independent of heartbeat, fault and recovery status.
    return bus_voltage_valid && (uint32_t)(millis() - last_bus_voltage_ms) <= 1000;
  }

  bool handle_frame(uint16_t std_id, const uint8_t* data, uint8_t dlc) {
    if (std_id == can_id(CMD_GET_BUS_VOLTAGE_CURRENT)) {
      // rev2.2: voltage float32 LE at byte0, current float32 LE at byte4.
      // Reject malformed/unrepresentable samples instead of publishing stale data as fresh.
      if (dlc != 8) { bus_voltage_valid = false; return false; }
      float voltage = get_f32_le(data);
      if (!isfinite(voltage) || voltage < 0.0f || voltage > 655.35f) {
        bus_voltage_valid = false;
        return false;
      }
      bus_voltage_cV = (uint16_t)(voltage * 100.0f + 0.5f);
      last_bus_voltage_ms = millis();
      bus_voltage_valid = true;
      return true;
    }
    if (std_id == can_id(CMD_HEARTBEAT) && dlc == 8) {
      active_errors = (uint32_t)data[0] |
                      ((uint32_t)data[1] << 8) |
                      ((uint32_t)data[2] << 16) |
                      ((uint32_t)data[3] << 24);
      axis_state = data[4];
      error_flags = data[5];
      last_error_status_ms = millis();
      return true;
    }

    if (std_id == can_id(CMD_GET_ENCODER_EST) && dlc >= 8) {
      raw_pos_rev = get_f32_le(&data[0]);
      last_vel_rev_s = get_f32_le(&data[4]);
      return true;
    }
    return false;
  }

  float get_raw_deg() const {
    return (raw_pos_rev * 360.0f) / GIM_GEAR_RATIO;
  }

  float get_pos_rad() const {
    return last_pos_rev * 2.0f * (float)M_PI;
  }
};

GIM6010 gim;

struct GimFaultState {
  uint32_t active_errors = 0;
  uint8_t flags = 0;
  uint8_t axis_state = 0;
  bool heartbeat_seen = false;
  uint8_t healthy_heartbeat_count = 0;
  uint8_t closed_loop_heartbeat_count = 0;
  uint32_t last_heartbeat_ms = 0;
};

// Full errors stay internal. Publish only complete scans, not partial mixed snapshots.
struct GimErrorScan {
  uint64_t errors[4] = {}; // Preserve all received bits, including 8-byte firmware/bridge replies.
  uint64_t work[4] = {};
  bool valid = false;
  bool protocol_issue = false;
  uint32_t snapshot_ms = 0;
  uint32_t next_ms = 0;
  uint32_t sent_ms = 0;
  uint8_t pending = 0xFF;
  uint8_t index = 0;
};
static GimErrorScan gim_errors;
static const uint8_t GIM_ERROR_TYPES[4] = {0,1,3,4};
static bool gim_details_fresh() {
  return gim_errors.valid && !gim_errors.protocol_issue &&
         (uint32_t)(millis() - gim_errors.snapshot_ms) <= 2500;
}

static GimFaultState gim_fault;
static const uint32_t GIM_HEARTBEAT_FRESH_MS = 1000;
struct GimRecoveryState {
  uint8_t status = 0; // 0 idle,1 busy,2 restored,3 fault,4 not closed-loop,5 timeout,6 cancelled
  uint8_t phase = 0;
  uint32_t due_ms = 0;
  uint32_t deadline_ms = 0;
};
static GimRecoveryState gim_recovery;
static bool gim_recovery_busy() { return gim_recovery.status == 1; }
static bool gim_heartbeat_fresh() {
  return gim_fault.heartbeat_seen &&
         (uint32_t)(millis() - gim_fault.last_heartbeat_ms) <= GIM_HEARTBEAT_FRESH_MS;
}


struct SlaveAckState {
  uint16_t last_cmd = 0;
  uint8_t last_motor = 0;
  uint8_t last_status = 0;
  uint32_t last_rx_ms = 0;
};

static SlaveAckState slave_ack_state;

// =========================
// Motor #2: HO7213（步进/伺服一体电机串口协议）
// =========================
struct HO7213 {
  uint16_t motor_id = 1;       // 电机地址
  uint16_t feedback_id = 0x64; // 反馈帧 ID

  float pmax_turns = 1.0f;
  float vmax_rpm = 58.639f;
  float imax_a = 4.0f;

  float raw_pos_deg = 0.0f;
  float last_pos_deg = 0.0f;
  float last_vel_rpm = 0.0f;
  float last_cur_a = 0.0f;
  bool position_saturated = false;

  uint8_t last_normal_payload[8] = {0x80,0x00,0x00,0x00,0x00,0x00,0x00,0x00};
  bool has_last_payload = false;

  static const uint8_t CMD_START = 0xFC;
  static const uint8_t CMD_STOP  = 0xFD;
  static const uint8_t CMD_TORQUE_MODE = 0xF9;
  static const uint8_t CMD_SPEED_MODE  = 0xFA;
  static const uint8_t CMD_POS_MODE    = 0xFB;

  static int clampi(int x, int lo, int hi) {
    if (x < lo) return lo;
    if (x > hi) return hi;
    return x;
  }

  uint16_t pos_deg_to_u16(float deg) const {
    int code = (int)((deg / (pmax_turns * 360.0f)) * 32768.0f + 32768.0f);
    return (uint16_t)clampi(code, 0, 0xFFFF);
  }

  uint16_t u12_from_ratio(float ratio) const {
    int code = (int)(ratio * 2048.0f + 2048.0f);
    return (uint16_t)clampi(code, 0, 0x0FFF);
  }

  uint16_t vel_rpm_to_u12(float rpm) const {
    return u12_from_ratio(rpm / vmax_rpm);
  }

  uint16_t cur_a_to_u12(float a) const {
    return u12_from_ratio(a / imax_a);
  }

  static void pack_cmd(uint8_t out[8], uint16_t pos16, uint16_t vel12, uint16_t kp12, uint16_t kd12, uint16_t cur12) {
    pos16 &= 0xFFFF;
    vel12 &= 0x0FFF;
    kp12  &= 0x0FFF;
    kd12  &= 0x0FFF;
    cur12 &= 0x0FFF;

    out[0] = (uint8_t)((pos16 >> 8) & 0xFF);
    out[1] = (uint8_t)(pos16 & 0xFF);
    out[2] = (uint8_t)((vel12 >> 4) & 0xFF);
    out[3] = (uint8_t)(((vel12 & 0x0F) << 4) | ((kp12 >> 8) & 0x0F));
    out[4] = (uint8_t)(kp12 & 0xFF);
    out[5] = (uint8_t)((kd12 >> 4) & 0xFF);
    out[6] = (uint8_t)(((kd12 & 0x0F) << 4) | ((cur12 >> 8) & 0x0F));
    out[7] = (uint8_t)(cur12 & 0xFF);
  }

  void stop() {
    uint8_t data[8] = {0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,0xFF, CMD_STOP};
    Link.send_std(motor_id, data, 8);
  }

  void start() {
    uint8_t data[8] = {0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,0xFF, CMD_START};
    Link.send_std(motor_id, data, 8);
  }

  void switch_mode(uint8_t cmd) {
    uint8_t data[8] = {0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,0xFF, cmd};
    Link.send_std(motor_id, data, 8);
  }

  void send_normal_cmd(float pos_deg, float vel_rpm, int kp, int kd, float cur_limit_a) {
    uint16_t pos = pos_deg_to_u16(pos_deg);
    uint16_t vel = vel_rpm_to_u12(vel_rpm);
    uint16_t cur = cur_a_to_u12(cur_limit_a);
    uint8_t payload[8];
    pack_cmd(payload, pos, vel, (uint16_t)kp, (uint16_t)kd, cur);
    memcpy(last_normal_payload, payload, 8);
    has_last_payload = true;
    Link.send_std(motor_id, payload, 8);
  }

  void poll_feedback() {
    if (!has_last_payload) {
      init_feedback_seed();
      return;
    }
    if (has_last_payload) {
      Link.send_std(motor_id, last_normal_payload, 8);
    }
  }

  // Use the same speed magnitude encoding as position mode, mirrored exactly
  // around zero so forward/reverse have identical quantized speeds.
  void send_jog_velocity(float signed_speed, float cur_limit_a) {
    uint16_t magnitude = vel_rpm_to_u12(fabsf(signed_speed)) - 0x800;
    uint16_t velocity = signed_speed < 0 ? 0x800 - magnitude : 0x800 + magnitude;
    pack_cmd(last_normal_payload, 0x8000, velocity, 0, 0, cur_a_to_u12(cur_limit_a));
    has_last_payload = true;
    Link.send_std(motor_id, last_normal_payload, 8);
  }

  void init_feedback_seed() {
    // Feedback request must not create a stale position/current target.
    send_normal_cmd(0.0f, 0.0f, 0, 0, 0.0f);
    //schedule_ho_feedback_seed();
  }

  void run_position_deg(float deg, float max_rpm, float cur_limit_a, int kp=150, int kd=30) {
    DebugSerial.printf("position -> HO: %.3f deg\n", deg);
    schedule_ho_position_deg(deg, max_rpm, cur_limit_a, kp, kd);
  }

  // void run_position_deg(float deg, float max_rpm, float cur_limit_a, int kp=150, int kd=30) {
  //   send_normal_cmd(deg, max_rpm, kp, kd, cur_limit_a);
  //   delay(5);
  //   start();
  // }

  bool handle_frame(uint16_t std_id, const uint8_t* data, uint8_t dlc) {
    if (std_id != feedback_id || dlc < 6) return false;

    uint16_t pos_u16 = ((uint16_t)data[1] << 8) | data[2];
    position_saturated = pos_u16 == 0 || pos_u16 == 0xFFFF;
    uint16_t vel_u12 = ((uint16_t)data[3] << 4) | ((data[4] & 0xF0) >> 4);
    uint16_t cur_u12 = ((uint16_t)(data[4] & 0x0F) << 8) | data[5];

    raw_pos_deg = (( (int)pos_u16 - 0x8000) / 32768.0f) * 360.0f * pmax_turns;
    last_vel_rpm = (( (int)vel_u12 - 0x0800) / 2048.0f) * vmax_rpm;
    last_cur_a   = (( (int)cur_u12 - 0x0800) / 2048.0f) * imax_a;
    return true;
  }

  float get_pos_rad() const {
    return last_pos_deg * (float)M_PI / 180.0f;
  }
};

HO7213 hollow;

enum GimActionKind : uint8_t {
  GIM_ACTION_NONE = 0,
  GIM_ACTION_SPEED,
  GIM_ACTION_POSITION,
  GIM_ACTION_HOLD,
};

struct GimActionState {
  GimActionKind kind = GIM_ACTION_NONE;
  uint8_t step = 0;
  uint32_t due_ms = 0;
  uint32_t wait_deadline_ms = 0;
  float target = 0.0f;
  float aux = 0.0f;
};

static const uint32_t GIM_STEP_DELAY_MS = 20;
static const uint32_t GIM_CLOSED_LOOP_WAIT_MS = 350;

enum HoActionKind : uint8_t {
  HO_ACTION_NONE = 0,
  HO_ACTION_POSITION,
  HO_ACTION_VELOCITY_JOG,
  HO_ACTION_FEEDBACK_SEED,
};

struct HoActionState {
  HoActionKind kind = HO_ACTION_NONE;
  uint8_t step = 0;
  uint32_t due_ms = 0;
  float pos_deg = 0.0f;
  float vel_rpm = 0.0f;
  float cur_limit_a = 0.0f;
  int kp = 0;
  int kd = 0;
};

static GimActionState gim_action;
static HoActionState ho_action;

static bool has_pending_gim_action() {
  return gim_action.kind != GIM_ACTION_NONE;
}

static bool has_pending_ho_action() {
  return ho_action.kind != HO_ACTION_NONE;
}

static void clear_gim_action() {
  gim_action = GimActionState{};
}

static void clear_ho_action() {
  ho_action = HoActionState{};
}

static void schedule_gim_speed_mode(float target_vel_rev_s) {
  gim_action.kind = GIM_ACTION_SPEED;
  gim_action.step = 0;
  gim_action.due_ms = millis();
  gim_action.target = target_vel_rev_s;
  gim_action.aux = 0.0f;
}

static void schedule_gim_position_mode(float target_pos_rev, float vel_limit_rev_s) {
  gim_action.kind = GIM_ACTION_POSITION;
  gim_action.step = 0;
  gim_action.due_ms = millis();
  gim_action.target = target_pos_rev;
  gim_action.aux = vel_limit_rev_s;
}

static void schedule_gim_hold(float target_pos_rev, float vel_limit_rev_s) {
  gim_action.kind = GIM_ACTION_HOLD;
  gim_action.step = 0;
  gim_action.due_ms = millis();
  gim_action.target = target_pos_rev;
  gim_action.aux = vel_limit_rev_s;
}

static void hold_gim_current_position(float vel_limit_rev_s) {
  schedule_gim_hold(gim.raw_pos_rev, vel_limit_rev_s);
}

static bool gim_has_fault() {
  // Axis_Error or any category flag is enough; bit7 only means trajectory done.
  return gim_fault.active_errors != 0 || (gim_fault.flags & 0x0F) != 0 ||
         gim_errors.errors[0] || gim_errors.errors[1] || gim_errors.errors[2] || gim_errors.errors[3];
}

static void note_gim_heartbeat() {
  bool changed_fault = (gim.active_errors || (gim.error_flags & 0x0F)) &&
      (gim.active_errors != gim_fault.active_errors || (gim.error_flags & 0x0F) != (gim_fault.flags & 0x0F));
  if (changed_fault && gim_errors.pending == 0xFF && gim_errors.index == 0)
    gim_errors.next_ms = millis();
  if (!gim_heartbeat_fresh()) {
    gim_fault.healthy_heartbeat_count = 0;
    gim_fault.closed_loop_heartbeat_count = 0;
  }
  gim_fault.heartbeat_seen = true;
  gim_fault.last_heartbeat_ms = millis();
  gim_fault.active_errors = gim.active_errors;
  gim_fault.flags = gim.error_flags;
  gim_fault.axis_state = gim.axis_state;
  if (!gim_has_fault()) {
    if (gim_fault.healthy_heartbeat_count < 255) ++gim_fault.healthy_heartbeat_count;
  } else {
    gim_fault.healthy_heartbeat_count = 0;
  }
  if (gim_fault.axis_state == GIM6010::AXIS_STATE_CLOSED_LOOP && !gim_has_fault()) {
    if (gim_fault.closed_loop_heartbeat_count < 255) ++gim_fault.closed_loop_heartbeat_count;
  } else {
    gim_fault.closed_loop_heartbeat_count = 0;
  }
}

static void restart_gim_error_scan(uint32_t delay_ms) {
  gim_errors.valid = false;
  gim_errors.pending = 0xFF;
  gim_errors.index = 0;
  memset(gim_errors.work, 0, sizeof(gim_errors.work));
  gim_errors.next_ms = millis() + delay_ms;
}

static void note_gim_error_reply(const uint8_t* data, uint8_t dlc) {
  uint8_t i = gim_errors.pending;
  if (i > 3) return;
  // Motor errors require all 64 bits. Other categories may use 4 or 8 bytes.
  // Do not discard the upper bytes: nonzero unknown bits must still block recovery.
  const bool length_valid = (dlc == 8 || (i != 0 && dlc == 4));
  const uint32_t elapsed_ms = (uint32_t)(millis() - gim_errors.sent_ms);
  if (!length_valid || elapsed_ms > 250) {
    // Record the pending query before resetting it.
    DebugSerial.printf("[GIM DIAG] invalid error response: id=0x%03X type=%u dlc=%u expected=%s elapsed_ms=%lu length_bad=%u late=%u data=",
                       (unsigned)gim.can_id(GIM6010::CMD_GET_ERROR),
                       (unsigned)GIM_ERROR_TYPES[i], (unsigned)dlc,
                       i == 0 ? "8" : "4|8", (unsigned long)elapsed_ms,
                       (unsigned)!length_valid, (unsigned)(elapsed_ms > 250));
    for (uint8_t n = 0; n < dlc && n < 8; ++n) {
      DebugSerial.printf("%02X ", (unsigned)data[n]);
    }
    DebugSerial.println();
    gim_errors.protocol_issue = true;
    restart_gim_error_scan(500);
    return;
  }
  uint64_t value = 0;
  for (uint8_t n = 0; n < dlc; ++n) value |= (uint64_t)data[n] << (8 * n);
  gim_errors.work[i] = value;
  gim_errors.pending = 0xFF;
  gim_errors.index = i + 1;
  gim_errors.next_ms = millis() + 20;
  if (gim_errors.index == 4) {
    memcpy(gim_errors.errors, gim_errors.work, sizeof(gim_errors.errors));
    gim_errors.valid = true;
    gim_errors.protocol_issue = false;
    gim_errors.snapshot_ms = millis();
    gim_errors.index = 0;
    gim_errors.next_ms = millis() + ((gim_has_fault() || gim_recovery_busy()) ? 500 : 2000);
  }
}

static void tick_gim_error_scan() {
  if (gim_recovery_busy() && gim_recovery.phase == 1) return;
  if (gim_errors.pending != 0xFF) {
    if ((uint32_t)(millis() - gim_errors.sent_ms) > 250) {
      gim_errors.protocol_issue = true;
      restart_gim_error_scan(500); // Drain late replies; never advance type after a timeout.
      DebugSerial.println("[GIM DIAG] error query timeout");
    }
    return;
  }
  if (!gim_heartbeat_fresh() || !time_reached(millis(), gim_errors.next_ms)) return;
  gim_errors.pending = gim_errors.index;
  gim_errors.sent_ms = millis();
  gim.request_error(GIM_ERROR_TYPES[gim_errors.pending]);
}

// Stable priority: voltage, current, temperature, encoder, controller, other faults.
// Codes are a host-facing enum, not the driver's bit masks.
static uint8_t gim_primary_error_type() {
  if (!gim_heartbeat_fresh()) return 0xFF;
  if (gim_details_fresh()) {
    uint64_t motor = gim_errors.errors[0];
    uint64_t system = gim_errors.errors[3];
    uint64_t controller = gim_errors.errors[2];
    if (system & 0x04) return 1; // overvoltage
    if (system & 0x02) return 2; // undervoltage
    if ((system & 0x10) || (motor & (0x400 | 0x1000 | 0x400000))) return 3;
    if (system & 0x08) return 4; // regeneration current
    if (motor & 0x20000) return 5;
    if (motor & 0x40000) return 6;
    if (gim_errors.errors[1]) return 7;
    if (controller & 0x01) return 8; // overspeed
    if (controller) return 9;
    if (gim_fault.active_errors & 0x4000) return 12; // estop
    if (gim_fault.active_errors & 0x3000) return 13; // limit
    if (motor) return 10; // Includes unknown/high 64-bit motor errors.
    if (system) return 11;
  }
  // Heartbeat category fallback if details are pending/unavailable.
  if ((gim_fault.flags & 2) || (gim_fault.active_errors & 0x100)) return 7;
  if ((gim_fault.flags & 4) || (gim_fault.active_errors & 0x200)) return 9;
  if (gim_fault.active_errors & 0x4000) return 12;
  if (gim_fault.active_errors & 0x3000) return 13;
  if ((gim_fault.flags & 1) || (gim_fault.active_errors & 0x40)) return 10;
  if (gim_fault.flags & 8) return 11;
  if (gim_fault.active_errors) return 14;
  if (!gim_details_fresh() || gim_has_fault()) return 0xFE;
  return 0;
}

static void finish_gim_recovery(uint8_t status) {
  if (status != 2) { clear_gim_action(); gim.stop(); }
  gim_recovery.status = status;
  gim_recovery.phase = 0;
  DebugSerial.printf("[GIM CLEAR] result=%u\n", status);
}

static void start_gim_recovery() {
  if (gim_recovery_busy()) return; // Retries must not restart the clear sequence.
  clear_gim_action();
  gim.stop();
  gim_recovery.status = 1;
  gim_recovery.phase = 1;
  gim_recovery.due_ms = millis() + 40;
  gim_recovery.deadline_ms = millis() + 4000;
  restart_gim_error_scan(500);
  DebugSerial.println("[GIM CLEAR] accepted");
}

static void tick_gim_recovery() {
  if (!gim_recovery_busy()) return;
  uint32_t now = millis();
  if (time_reached(now, gim_recovery.deadline_ms)) {
    finish_gim_recovery(!gim_heartbeat_fresh() || !gim_details_fresh() ? 5 : (gim_has_fault() ? 3 : 4));
    return;
  }
  if (gim_recovery.phase == 1 && time_reached(now, gim_recovery.due_ms)) {
    gim.clear_errors(); // One command clears ALL categories, not only the displayed type.
    restart_gim_error_scan(300);
    gim_fault.closed_loop_heartbeat_count = 0;
    gim_fault.heartbeat_seen = false; // Need a NEW heartbeat after Clear_Errors.
    gim_fault.healthy_heartbeat_count = 0;
    gim_recovery.due_ms = now + 300;
    gim_recovery.phase = 2;
    return;
  }
  if (gim_recovery.phase == 2 && time_reached(now, gim_recovery.due_ms) && gim_heartbeat_fresh() && gim_details_fresh()) {
    if (gim_has_fault()) { finish_gim_recovery(3); return; }
    if (gim_fault.healthy_heartbeat_count < 2) return;
    // Preload zero velocity while idle; then reuse the existing startup sequence.
    gim.set_input_vel(0.0f);
    schedule_gim_speed_mode(0.0f);
    gim_recovery.phase = 3;
    return;
  }
  if (gim_recovery.phase == 3 && !has_pending_gim_action()) {
    gim_fault.closed_loop_heartbeat_count = 0;
    gim_fault.heartbeat_seen = false; // Verify all errors again after enabling.
    restart_gim_error_scan(300);
    gim_recovery.phase = 4;
    return;
  }
  if (gim_recovery.phase == 4 && gim_heartbeat_fresh() && gim_details_fresh()) {
    if (gim_has_fault()) { finish_gim_recovery(3); return; }
    if (gim_fault.axis_state == GIM6010::AXIS_STATE_CLOSED_LOOP && gim_fault.closed_loop_heartbeat_count >= 2)
      finish_gim_recovery(2);
  }
}

static void process_gim_action_queue() {
  if (!has_pending_gim_action()) return;

  uint32_t now = millis();
  if (gim_has_fault()) { clear_gim_action(); gim.stop(); return; }
  if (!time_reached(now, gim_action.due_ms)) return;

  switch (gim_action.kind) {
    case GIM_ACTION_SPEED:
      if (gim_action.step == 0) {
        gim_action.step = 1;
        gim_action.due_ms = now;
        return;
      }
      if (gim_action.step == 1) {
        gim.set_velocity_mode();
        gim_action.step = 2;
        gim_action.due_ms = now + GIM_STEP_DELAY_MS;
        return;
      }
      if (gim_action.step == 2) {
        gim.set_axis_state(GIM6010::AXIS_STATE_CLOSED_LOOP);
        gim_action.step = 3;
        gim_action.due_ms = now + GIM_STEP_DELAY_MS;
        return;
      }
      if (gim_action.step == 3) {
        gim.set_input_vel(gim_action.target, 0.0f);
        clear_gim_action();
        return;
      }
      clear_gim_action();
      return;

    case GIM_ACTION_POSITION:
      if (gim_action.step == 0) {
        gim_action.step = 1;
        gim_action.due_ms = now;
        return;
      }
      if (gim_action.step == 1) {
        gim.set_position_mode();
        gim_action.step = 2;
        gim_action.due_ms = now + GIM_STEP_DELAY_MS;
        return;
      }
      if (gim_action.step == 2) {
        gim.set_vel_limit(gim_action.aux);
        gim_action.step = 3;
        gim_action.due_ms = now + GIM_STEP_DELAY_MS;
        return;
      }
      if (gim_action.step == 3) {
        gim.set_axis_state(GIM6010::AXIS_STATE_CLOSED_LOOP);
        gim_action.step = 4;
        gim_action.due_ms = now + GIM_STEP_DELAY_MS;
        return;
      }
      if (gim_action.step == 4) {
        gim.set_input_pos(gim_action.target, 0.0f);
        clear_gim_action();
        return;
      }
      clear_gim_action();
      return;

    case GIM_ACTION_HOLD:
      // First preload the measured position. This prevents the motor from
      // chasing a stale position target while changing from velocity mode.
      if (gim_action.step == 0) {
        gim.set_input_pos(gim_action.target, 0.0f);
        gim_action.step = 1;
        gim_action.due_ms = now + GIM_STEP_DELAY_MS;
        return;
      }
      if (gim_action.step == 1) {
        gim.set_position_mode();
        gim_action.step = 2;
        gim_action.due_ms = now + GIM_STEP_DELAY_MS;
        return;
      }
      if (gim_action.step == 2) {
        gim.set_vel_limit(gim_action.aux);
        gim_action.step = 3;
        gim_action.due_ms = now + GIM_STEP_DELAY_MS;
        return;
      }
      if (gim_action.step == 3) {
        gim.set_axis_state(GIM6010::AXIS_STATE_CLOSED_LOOP);
        clear_gim_action();
        return;
      }
      clear_gim_action();
      return;

    case GIM_ACTION_NONE:
    default:
      return;
  }
}

static void schedule_ho_position_deg(float deg, float max_rpm, float cur_limit_a, int kp, int kd, uint32_t initial_delay_ms) {
  ho_action.kind = HO_ACTION_POSITION;
  ho_action.step = 0;
  ho_action.due_ms = millis() + initial_delay_ms;
  ho_action.pos_deg = deg;
  ho_action.vel_rpm = max_rpm;
  ho_action.cur_limit_a = cur_limit_a;
  ho_action.kp = kp;
  ho_action.kd = kd;
}

static void schedule_ho_feedback_seed(uint32_t initial_delay_ms) {
  ho_action.kind = HO_ACTION_FEEDBACK_SEED;
  ho_action.step = 0;
  ho_action.due_ms = millis() + initial_delay_ms;
  ho_action.cur_limit_a = 2.0f;
  ho_action.kp = 27;
  ho_action.kd = 0;
}

static void process_ho_action_queue() {
  if (!has_pending_ho_action()) return;

  uint32_t now = millis();
  if (!time_reached(now, ho_action.due_ms)) return;

  switch (ho_action.kind) {
    case HO_ACTION_POSITION:
    case HO_ACTION_VELOCITY_JOG:
      if (ho_action.step == 0) {
        hollow.switch_mode(ho_action.kind == HO_ACTION_VELOCITY_JOG ? HO7213::CMD_SPEED_MODE : HO7213::CMD_POS_MODE);
        ho_action.step = 1;
        ho_action.due_ms = now + 5;
        return;
      }
      if (ho_action.step == 1) {
        if (ho_action.kind == HO_ACTION_VELOCITY_JOG)
          hollow.send_jog_velocity(ho_action.vel_rpm, ho_action.cur_limit_a);
        else
          hollow.send_normal_cmd(ho_action.pos_deg, ho_action.vel_rpm, ho_action.kp, ho_action.kd, ho_action.cur_limit_a);
        ho_action.step = 2;
        ho_action.due_ms = now + 5;
        return;
      }
      hollow.start();
      clear_ho_action();
      return;

    case HO_ACTION_FEEDBACK_SEED:
      if (ho_action.step == 0) {
        hollow.stop();
        ho_action.step = 1;
        ho_action.due_ms = now + 5;
        return;
      }
      hollow.send_normal_cmd(0.0f, 0.0f, ho_action.kp, ho_action.kd, ho_action.cur_limit_a);
      clear_ho_action();
      return;

    case HO_ACTION_NONE:
    default:
      return;
  }
}

// master <-> slave 之间约定的转发 CAN ID
static const uint16_t CAN_ID_SPEED_CMD      = 0x301;
static const uint16_t CAN_ID_SPEED_POS_CMD  = 0x302;
static const uint16_t CAN_ID_READ_CMD       = 0x303; // 触发 slave 提前刷新一轮缓存
static const uint16_t CAN_ID_STOP_CMD       = 0x304;
static const uint16_t CAN_ID_BACKZERO_CMD   = 0x305;
static const uint16_t CAN_ID_POS_REPLY      = 0x306; // 位置推流，约 100ms 一次
static const uint16_t CAN_ID_SENSOR_REPLY   = 0x308; // 温压推流，约 500ms 一次
static const uint16_t CAN_ID_CMD_ACK        = 0x309; // slave 命令应答
static const uint16_t CAN_ID_HEARTBEAT      = 0x30A; // slave 心跳，约 200ms 一次

// slave CMD_ACK 的状态码
static const uint8_t ACK_OK           = 0x00;
static const uint8_t ACK_BAD_PARAM    = 0x01;
static const uint8_t ACK_THROTTLED    = 0x02;
static const uint8_t ACK_OUT_OF_RANGE = 0x03;

// =========================
// 运行时缓存与在线状态
// =========================
static uint32_t last_gim_rx_ms = 0;
static uint32_t last_ho_rx_ms = 0;
static uint32_t last_slave_rx_ms = 0;
static const uint32_t LINK_ONLINE_TIMEOUT_MS = 5000;
static bool gim_pos_valid = false;
static bool ho_pos_valid = false;
static uint8_t last_slave_heartbeat_flags = 0;
static bool last_slave_sensor_valid = false;

// slave 推流上来的温压与位置字节缓存，onCanFrame 解析后会写入这里
static uint8_t pre_data[3]  = {0,0,0};
static uint8_t temp_data[2] = {0,0};
static uint8_t posiBytes1[4] = {0,0,0,0};
static uint8_t posiBytes3[4] = {0,0,0,0};

// IMU 角速度 XYZ，当前仅回传 Y/Z
static uint8_t angularXBytes[2] = {0,0};
static uint8_t angularYBytes[2] = {0,0};
static uint8_t angularZBytes[2] = {0,0};

// 控制/限位使用连续相对角度；上位机显示继续使用 [-180, 180) 归一化角度。
static float GIM_Control_Deg = 0.0f;
static float GIM_Display_Deg = 0.0f;
static const float GIM_NEG_LIMIT_DEG = -90.0f;
static const float GIM_POS_LIMIT_DEG = 90.0f;

static void update_gim_deg() {
  float raw_deg = gim.get_raw_deg();
  GIM_Control_Deg = raw_deg - gim_zero_offset_deg;
  GIM_Display_Deg = normalize_deg_180(GIM_Control_Deg);
  gim.last_pos_rev = GIM_Control_Deg * GIM_GEAR_RATIO / 360.0f;
}

static void update_ho_deg() {
  hollow.last_pos_deg = hollow.raw_pos_deg - ho_zero_offset_deg;
}

static void update_limit_status_bytes(uint8_t out[2], float pos_deg, float neg_limit_deg, float pos_limit_deg) {
  out[0] = (pos_deg < neg_limit_deg) ? 0x01 : 0x00;
  out[1] = (pos_deg > pos_limit_deg) ? 0x01 : 0x00;
}

static bool has_gim_position() {
  return gim_pos_valid;
}

// 把显示坐标中的目标映射到当前连续角度所在的同一圈，避免跨 ±180 度走长路径。
static float gim_target_on_current_display_branch(float target_display_deg) {
  float branch = roundf((GIM_Control_Deg - GIM_Display_Deg) / 360.0f);
  return target_display_deg + branch * 360.0f;
}

// 正/反方向的语义以用户看到的显示角度为准。
// 已经越过显示边界时，阻止继续向外的命令，只允许向区间内部恢复。
static bool gim_direction_allowed(uint8_t motor_dir) {
  if (!has_gim_position()) return false;
  if (motor_dir == 0) return GIM_Display_Deg > GIM_NEG_LIMIT_DEG;
  if (motor_dir == 1) return GIM_Display_Deg < GIM_POS_LIMIT_DEG;
  return false;
}

static bool has_ho_position() {
  return ho_pos_valid;
}

static bool gim_is_running_without_motion() {
  return gim_fault.axis_state == GIM6010::AXIS_STATE_CLOSED_LOOP &&
         gim_fault.active_errors == 0 &&
         gim_fault.closed_loop_heartbeat_count > 0;
}

static bool is_link_online(uint32_t last_rx_ms) {
  return last_rx_ms != 0 && (uint32_t)(millis() - last_rx_ms) <= LINK_ONLINE_TIMEOUT_MS;
}

static void tick_startup_position_bootstrap() {
  static bool bootstrap_done = false;
  static uint32_t next_gim_bootstrap_ms = 0;
  static uint32_t next_ho_bootstrap_ms = 0;
  uint32_t now = millis();

  if (bootstrap_done) return;

  if (!gim_recovery_busy() && gim_recovery.status == 0 && !gim_has_fault() &&
      !has_gim_position() && (int32_t)(now - next_gim_bootstrap_ms) >= 0) {
    if (!has_pending_gim_action() && !gim_is_running_without_motion()) {
      // Bring GIM into closed-loop velocity mode with zero command so it can
      // report encoder estimates without being given a position target.
      schedule_gim_speed_mode(0.0f);
    }
    gim.request_encoder_estimates();
    next_gim_bootstrap_ms = now + 120;
  }

  if (!has_ho_position() &&
      !has_pending_ho_action() &&
      (int32_t)(now - next_ho_bootstrap_ms) >= 0) {
    hollow.init_feedback_seed();
    next_ho_bootstrap_ms = now + 120;
  }

  if (has_gim_position() && has_ho_position()) {
    bootstrap_done = true;
    DebugSerial.println("[BOOT] GIM velocity-zero hold active; GIM/HO initial positions captured.");
  }
}

static const float HO_POSITION_MODE_REVER_RPM = 0.3f;
static const float HO_POSITION_MODE_RPM = 0.3f;
static const float HO_TARGET_REVERSE_DEG = 0.0f;
static const float HO_TARGET_FORWARD_DEG = 354.0f;
// 所有目标0度的路径进入容差后停止，不保持位置。
static const float HO_HOME_TARGET_DEG = 0.0f;
static const float HO_HOME_STOP_TOLERANCE_DEG = 1.0f;
static bool ho_block_zero_active = false;
static bool ho_forward_stop_active = false;
static const float HO_FORWARD_STOP_TOLERANCE_DEG = 1.0f;
static const float HO_BLOCK_ZERO_CUR_LIMIT_A = 2.0f;
static const float HO_MANUAL_JOG_CUR_LIMIT_A = 2.0f;

static bool ho_velocity_jog_active = false;
static float ho_velocity_jog_speed = 0.0f;
static uint32_t ho_velocity_jog_last_cmd_ms = 0;
static const uint32_t HO_JOG_LEASE_MS = 1000;

static void stop_ho_velocity_jog() {
  ho_velocity_jog_active = false;
  ho_velocity_jog_speed = 0.0f;
  ho_block_zero_active = false;
  ho_forward_stop_active = false;
  clear_ho_action();
  hollow.stop();
  // Clear cached drive demand: telemetry must never replay a stale velocity.
  hollow.send_normal_cmd(0.0f, 0.0f, 0, 0, 0.0f);
}

static void tick_ho_velocity_jog() {
  if (!ho_velocity_jog_active) return;
  if ((uint32_t)(millis() - ho_velocity_jog_last_cmd_ms) >= HO_JOG_LEASE_MS ||
      !ho_pos_valid || (uint32_t)(millis() - last_ho_rx_ms) > 500) {
    stop_ho_velocity_jog();
    DebugSerial.println("[HO JOG] stopped: command lease or feedback expired");
  }
}

static void start_ho_velocity_jog(int32_t direction, uint16_t speed_raw) {
  if (direction == 0) { stop_ho_velocity_jog(); return; }
  float speed = speed_raw / 100.0f;
  // Preserve the existing HO manual-position speed policy and encoding.
  if (speed <= 0.1f || speed > 0.3f) speed = 0.3f;
  if (direction < 0) speed = -speed;
  if (ho_velocity_jog_active && speed == ho_velocity_jog_speed) {
    ho_velocity_jog_last_cmd_ms = millis();
    return; // Keepalive must not STOP/switch mode/START every 200 ms.
  }
  stop_ho_velocity_jog();
  ho_velocity_jog_active = true;
  ho_velocity_jog_speed = speed;
  ho_velocity_jog_last_cmd_ms = millis();
  ho_action.kind = HO_ACTION_VELOCITY_JOG;
  ho_action.due_ms = millis();
  ho_action.vel_rpm = speed;
  ho_action.cur_limit_a = HO_MANUAL_JOG_CUR_LIMIT_A;
  DebugSerial.printf("[HO JOG] velocity=%f (legacy speed units), current limit=2A\n", speed);
}

static void cancel_ho_block_zero() {
  if (ho_velocity_jog_active) stop_ho_velocity_jog();
  ho_block_zero_active = false;
  ho_forward_stop_active = false;
  clear_ho_action(); // 避免取消后残留的 START 再次启动电机。
  hollow.stop();
}


static void cancel_ho_manual_jog(bool stop_motor = true) {
  if (stop_motor) {
    hollow.stop();
  }
}

// Only a commanded upper endpoint arms this stop; reverse/intermediate targets
// remain free to move inward. >= also catches feedback that skips the stop band.
static bool check_ho_forward_arrival() {
  if (!ho_forward_stop_active || !ho_pos_valid ||
      (uint32_t)(millis() - last_ho_rx_ms) > 500 || hollow.position_saturated ||
      !(hollow.last_pos_deg >= HO_TARGET_FORWARD_DEG - HO_FORWARD_STOP_TOLERANCE_DEG)) return false;

  ho_forward_stop_active = false; // Latch completion until a new command.
  ho_block_zero_active = false;
  clear_ho_action(); // Cancel even a queued START before it can energize again.
  hollow.send_normal_cmd(hollow.raw_pos_deg, 0.0f, 0, 0, 0.0f);
  hollow.stop(); // Cached polling payload now also has no drive current/gains.
  DebugSerial.printf("[HO] forward endpoint reached: %.3f deg, stopped (no position hold)\n",
                     hollow.last_pos_deg);
  return true;
}

static void start_ho_manual_jog(bool dir = false, float speed_rpm = HO_POSITION_MODE_RPM) {
  cancel_ho_block_zero();
  cancel_ho_manual_jog(false);
  hollow.stop();
  float target_deg = dir ? HO_TARGET_FORWARD_DEG : HO_TARGET_REVERSE_DEG;
  float target_rpm = speed_rpm;
  ho_forward_stop_active = dir;
  if (check_ho_forward_arrival()) return;
  hollow.run_position_deg(ho_zero_offset_deg + target_deg, target_rpm, HO_MANUAL_JOG_CUR_LIMIT_A, 20, 5);
  ho_block_zero_active = !dir;
  DebugSerial.printf("[HO] manual jog target: %s -> %.1f deg @ %.1f rpm\n",
                     dir ? "forward" : "reverse",
                     target_deg,
                     target_rpm);
}

static void start_ho_block_zero() {
  cancel_ho_block_zero();
  cancel_ho_manual_jog(false);
  hollow.stop();
  ho_block_zero_active = true;
  hollow.run_position_deg(ho_zero_offset_deg + HO_HOME_TARGET_DEG, HO_POSITION_MODE_REVER_RPM, HO_BLOCK_ZERO_CUR_LIMIT_A, 20, 5);
  DebugSerial.printf("[HO] block-zero target: %.1f deg @ %.1f rpm\n",
                     HO_HOME_TARGET_DEG,
                     HO_POSITION_MODE_REVER_RPM);
}

// 仅处理新收到的 HO 反馈；启动队列结束后才允许判断到位。
static void check_ho_block_zero_arrival() {
  if (!ho_block_zero_active || has_pending_ho_action()) return;
  if (hollow.position_saturated || !(fabsf(hollow.last_pos_deg - HO_HOME_TARGET_DEG) <= HO_HOME_STOP_TOLERANCE_DEG)) return;

  ho_block_zero_active = false; // 完成锁存，后续角度波动不重新追零。
  clear_ho_action();
  // 轮询会重发缓存帧，先清除速度、增益和电流，再发送 STOP。
  hollow.send_normal_cmd(hollow.raw_pos_deg, 0.0f, 0, 0, 0.0f);
  hollow.stop();
  DebugSerial.printf("[HO] home reached: %.3f deg, stopped (no position hold)\n",
                     hollow.raw_pos_deg);
}

static void send_slave_speed_cmd(uint8_t motorNum1Based, uint8_t dir, uint16_t speedRaw) {
  uint8_t payload[4] = {motorNum1Based, dir, (uint8_t)(speedRaw >> 8), (uint8_t)(speedRaw & 0xFF)};
  DebugSerial.printf("[TO SLAVE] SPEED motor=%u dir=%u speedRaw=%u payload=",
                     (unsigned)motorNum1Based,
                     (unsigned)dir,
                     (unsigned)speedRaw);

  for (int i = 0; i < 4; ++i) {
    if (payload[i] < 0x10) DebugSerial.print('0');
    DebugSerial.print(payload[i], HEX);
    if (i < 3) DebugSerial.print(' ');
  }
  DebugSerial.println();
  Link.send_std(CAN_ID_SPEED_CMD, payload, 4);
}

static void send_slave_speed_pos_cmd(uint8_t motorNum1Based, uint32_t posRaw, uint16_t speedRaw) {
  uint8_t payload[7] = {
    motorNum1Based,
    (uint8_t)(posRaw >> 24), (uint8_t)(posRaw >> 16), (uint8_t)(posRaw >> 8), (uint8_t)(posRaw & 0xFF),
    (uint8_t)(speedRaw >> 8), (uint8_t)(speedRaw & 0xFF)
  };
  Link.send_std(CAN_ID_SPEED_POS_CMD, payload, 7);
}

static void send_slave_backzero_cmd(uint8_t motorNum1Based) {
  uint8_t payload[1] = {motorNum1Based};
  Link.send_std(CAN_ID_BACKZERO_CMD, payload, 1);
}

static void send_slave_stop_cmd() {
  Link.send_std(CAN_ID_STOP_CMD, nullptr, 0);
}

static void send_slave_read_cmd() {
  Link.send_std(CAN_ID_READ_CMD, nullptr, 0);
}

static void note_slave_ack(uint16_t cmd, uint8_t motor, uint8_t status) {
  slave_ack_state.last_cmd = cmd;
  slave_ack_state.last_motor = motor;
  slave_ack_state.last_status = status;
  slave_ack_state.last_rx_ms = millis();
}

// =========================
// 上位机 12 字节命令识别
// =========================
static bool is_read_mode(const uint8_t p[12]) {
  const uint8_t head[6] = {0x01,0x03,0x00,0x01,0x00,0x04};
  return memcmp(p, head, 6) == 0;
}
static bool is_speed_mode(const uint8_t p[12]) {
  const uint8_t head[3] = {0x01,0x06,0x01};
  return memcmp(p, head, 3) == 0;
}

static bool is_ho_jog_mode(const uint8_t p[12]) {
  return p[0] == 0x01 && p[1] == 0x06 && p[2] == 0x08;
}

static int32_t ho_jog_direction(const uint8_t p[12]) {
  return (int32_t)(((uint32_t)p[6] << 24) | ((uint32_t)p[7] << 16) |
                   ((uint32_t)p[8] << 8) | p[9]);
}
static bool is_stop_mode(const uint8_t p[12]) {
  // 只要前三个字节是 01 06 04，就按 STOP 处理。
  // Accept any packet starting with 01 06 04 as STOP.
  const uint8_t head[3] = {0x01,0x06,0x04};
  return memcmp(p, head, 3) == 0;
}
static bool is_speed_position_mode(const uint8_t p[12]) {
  const uint8_t head[3] = {0x01,0x06,0x02};
  return memcmp(p, head, 3) == 0;
}
static bool is_back_zero(const uint8_t p[12]) {
  const uint8_t head[3] = {0x01,0x06,0x03};
  return memcmp(p, head, 3) == 0;
}
static bool is_set_zero(const uint8_t p[12]) {
  const uint8_t head[3] = {0x01,0x06,0x06};
  return memcmp(p, head, 3) == 0;
}

static bool is_gim_diagnostic_read(const uint8_t p[12]) {
  const uint8_t head[10] = {0x01,0x03,0x00,0x02,0x00,0x04,0,0,0,0};
  return memcmp(p, head, sizeof(head)) == 0;
}

static bool is_gim_clear(const uint8_t p[12]) {
  return p[0] == 0x01 && p[1] == 0x06 && p[2] == 0x07;
}

static void send_gim_diagnostic_response() {
  uint8_t frame[34] = {0x01,0x03,0x05};
  // Keep previous status fields; publish ONE selected error type in byte6.
  frame[3] = !gim_heartbeat_fresh() ? 0xFF : (gim_has_fault() ? 1 : (gim_details_fresh() ? 0 : 0xFF));
  frame[4] = gim_recovery.status;
  frame[5] = gim_heartbeat_fresh() ? 1 : 0;
  frame[6] = gim_primary_error_type();
  frame[7] = gim_heartbeat_fresh() && gim_details_fresh() ? 1 : 0;
  // Always include voltage, including fault/recovery/unknown diagnostic states.
  bool voltage_valid = gim.bus_voltage_fresh();
  uint16_t voltage_cV = voltage_valid ? gim.bus_voltage_cV : 0;
  frame[8] = (uint8_t)(voltage_cV >> 8);
  frame[9] = (uint8_t)(voltage_cV & 0xFF);
  frame[10] = voltage_valid ? 1 : 0;
  // HO current comes from the existing normal feedback, independent of GIM.
  // Keep the signed measured value, including values above the 2 A command limit.
  bool current_valid = ho_pos_valid && (uint32_t)(millis() - last_ho_rx_ms) <= 500 &&
      isfinite(hollow.last_cur_a) && hollow.last_cur_a >= -32.768f && hollow.last_cur_a <= 32.767f;
  int16_t current_mA = current_valid ? (int16_t)lroundf(hollow.last_cur_a * 1000.0f) : 0;
  uint16_t current_bits = (uint16_t)current_mA;
  frame[11] = (uint8_t)(current_bits >> 8);
  frame[12] = (uint8_t)current_bits;
  frame[13] = current_valid ? 1 : 0;
  // 14..31 reserved, zero. No raw error masks on the host link.
  uint16_t crc = crc16_modbus(frame, 32);
  frame[32] = (uint8_t)crc; frame[33] = (uint8_t)(crc >> 8);
  Host.write(frame, sizeof(frame));
}

// Admission checks only; no new continuous angle protection in loop().
static uint8_t validate_new_motor_command(const uint8_t pkt[12]) {
  if (is_ho_jog_mode(pkt)) {
    int32_t direction = ho_jog_direction(pkt);
    if (pkt[3] != 4 || direction < -1 || direction > 1) return 8;
    if (direction == 0) return 0; // HO-only stop works even without feedback.
    if (!ho_pos_valid || (uint32_t)(millis() - last_ho_rx_ms) > 500) return 1;
    return 0; // Deliberately ignore calibration, position range and saturation.
  }
  bool movement = is_speed_mode(pkt) || is_speed_position_mode(pkt) || is_back_zero(pkt);
  if (is_gim_clear(pkt)) {
    if (pkt[3] != 2) return 8;
    for (uint8_t i = 4; i < 10; ++i) if (pkt[i] != 0) return 8;
    return 0;
  }
  if (!movement && !is_set_zero(pkt)) return 0;
  if (pkt[3] == 2) {
    if (gim_recovery_busy()) return 7;
    if (movement && (gim_has_fault() || gim_recovery.status >= 3)) return 6;
    if (!gim_pos_valid) return 1;
    return 0;
  }
  if (pkt[3] != 4) return 0;
  if (!ho_pos_valid || (uint32_t)(millis() - last_ho_rx_ms) > 500) return 1;
  if (hollow.position_saturated) return 4;
  if (is_set_zero(pkt)) return 0; // Allow replacing invalid stored calibration.
  if (!ho_offset_storage_valid) return 5;
  float logical = 0.0f;
  if (is_speed_mode(pkt)) {
    if (pkt[4] > 1) return 8;
    logical = pkt[4] ? HO_TRAVEL_DEG : 0.0f;
  } else if (is_speed_position_mode(pkt)) {
    uint32_t bits = ((uint32_t)pkt[6] << 24) | ((uint32_t)pkt[7] << 16) | ((uint32_t)pkt[8] << 8) | pkt[9];
    logical = (float)(int32_t)bits;
  }
  if (logical < 0.0f || logical > HO_TRAVEL_DEG) return 2;
  if (!ho_raw_target_valid(ho_zero_offset_deg + logical)) {
    DebugSerial.printf("[HO RANGE] rejected logical=%.3f offset=%.3f raw=%.3f allowed=[%.3f,%.3f]\n",
      logical, ho_zero_offset_deg, ho_zero_offset_deg + logical, HO_RAW_MIN_DEG, HO_RAW_MAX_DEG);
    return 3;
  }
  return 0;
}

// =========================
// 组装 34 字节位置回包（与 Python 侧 requestFrame 格式一致）
// =========================
static void send_position_response() {
  // feedBytes1: 01 03 04
  uint8_t payload[32]; // 32 字节有效载荷，之后再附加 2 字节 CRC
  size_t idx = 0;
  payload[idx++] = 0x01;
  payload[idx++] = 0x03;
  payload[idx++] = 0x04;
  // posiBytes1：来自 slave 的位置数据
  // posiBytes1 comes from the slave position telemetry.
  memcpy(&payload[idx], posiBytes1, 4); idx += 4;

  // posiBytes2（GIM）：角度 * 1e6，int32 big-endian
  int32_t gim_deg_u = (int32_t)(GIM_Display_Deg * 1000000.0f);
  uint8_t posiBytes2[4];
  put_i32_be(posiBytes2, gim_deg_u);
  memcpy(&payload[idx], posiBytes2, 4); idx += 4;
  // posiBytes3：来自 slave 的位置数据
  // posiBytes3 comes from the slave position telemetry.
  memcpy(&payload[idx], posiBytes3, 4); idx += 4;
  // posiBytes4（HO）：角度 * 1e6，int32 big-endian
  // posiBytes4 (HO): angle * 1e6, int32 big-endian.
  int32_t ho_deg_u = (int32_t)(hollow.last_pos_deg * 1000000.0f);
  uint8_t posiBytes4[4];
  put_i32_be(posiBytes4, ho_deg_u);
  memcpy(&payload[idx], posiBytes4, 4); idx += 4;

  // temp_data(2), pre_data(3)
  memcpy(&payload[idx], temp_data, 2); idx += 2;
  memcpy(&payload[idx], pre_data, 3); idx += 3;

  // 在线状态字节：0x00 离线，0x01 在线
  payload[idx++] = 0x01;
  payload[idx++] = is_link_online(last_gim_rx_ms) ? 0x01 : 0x00;
  payload[idx++] = is_link_online(last_ho_rx_ms) ? 0x01 : 0x00;
  payload[idx++] = is_link_online(last_slave_rx_ms) ? 0x01 : 0x00;

  update_limit_status_bytes(angularYBytes, GIM_Display_Deg, -89.5f, 89.5f);
  update_limit_status_bytes(angularZBytes, hollow.last_pos_deg, 1.5f, 353.5f);
  memcpy(&payload[idx], angularYBytes, 2); idx += 2;
  memcpy(&payload[idx], angularZBytes, 2); idx += 2;

  // idx 此时应为 32
  uint16_t crc = crc16_modbus(payload, idx);
  uint8_t frame[34];
  memcpy(frame, payload, idx);
  frame[idx + 0] = (uint8_t)(crc & 0xFF);
  frame[idx + 1] = (uint8_t)((crc >> 8) & 0xFF);

  Host.write(frame, sizeof(frame));
}

// =========================
// 处理 CSM330A 转发上来的 CAN 帧，并更新 GIM/HO/slave 缓存
// =========================
static void onCanFrame(uint16_t std_id, const uint8_t* data, uint8_t dlc) {
  uint32_t now = millis();
  bool got_gim_frame = gim.handle_frame(std_id, data, dlc);
  bool got_ho_frame = hollow.handle_frame(std_id, data, dlc);
  if (got_gim_frame) {
    last_gim_rx_ms = now;
    if (std_id == gim.can_id(GIM6010::CMD_GET_ENCODER_EST)) {
      bool first_gim_position = !gim_pos_valid;
      gim_pos_valid = true;
      update_gim_deg();
      if (first_gim_position) {
        DebugSerial.printf("[BOOT] GIM first position: raw=%.3f deg offset=%.3f deg control=%.3f deg display=%.3f deg\n",
                           gim.get_raw_deg(),
                           gim_zero_offset_deg,
                           GIM_Control_Deg,
                           GIM_Display_Deg);
      }
    }
    if (std_id == gim.can_id(GIM6010::CMD_HEARTBEAT)) {
      note_gim_heartbeat();
    }
  }
  if (std_id == gim.can_id(GIM6010::CMD_GET_ERROR)) note_gim_error_reply(data, dlc);
  if (got_ho_frame) {
    bool first_ho_position = !ho_pos_valid;
    last_ho_rx_ms = now;
    ho_pos_valid = true;
    update_ho_deg();
    if (first_ho_position) DebugSerial.printf("[BOOT] HO raw=%.3f offset=%.3f logical=%.3f full_travel=%u saturated=%u\n",
      hollow.raw_pos_deg, ho_zero_offset_deg, hollow.last_pos_deg, ho_full_travel_available(), hollow.position_saturated);
    check_ho_forward_arrival();
    check_ho_block_zero_arrival();
  }

  if (std_id == CAN_ID_POS_REPLY && dlc >= 8) {
    last_slave_rx_ms = now;
    memcpy(posiBytes1, &data[0], 4);
    memcpy(posiBytes3, &data[4], 4);
    return;
  }

  if (std_id == CAN_ID_SENSOR_REPLY && dlc >= 6) {
    last_slave_rx_ms = now;
    pre_data[0] = data[0];
    pre_data[1] = data[1];
    pre_data[2] = data[2];
    temp_data[0] = data[3];
    temp_data[1] = data[4];
    last_slave_sensor_valid = (data[5] != 0);
    return;
  }

  if (std_id == CAN_ID_HEARTBEAT && dlc >= 3) {
    last_slave_rx_ms = now;
    last_slave_heartbeat_flags = data[1];
    last_slave_sensor_valid = (data[2] != 0);
    return;
  }

  if (std_id == CAN_ID_CMD_ACK && dlc >= 4) {
    last_slave_rx_ms = now;
    uint16_t cmd = ((uint16_t)data[0] << 8) | data[1];
    uint8_t motor = data[2];
    uint8_t status = data[3];
    note_slave_ack(cmd, motor, status);
    if (status != ACK_OK) {
      DebugSerial.printf("[SLAVE ACK] cmd=0x%03X motor=%u status=%u\n",
                         (unsigned)cmd, (unsigned)motor, (unsigned)status);
    }
    return;
  }
}

static void dumpHex12(const uint8_t* p) {
  for (int i = 0; i < 12; i++) {
    if (p[i] < 16) DebugSerial.print('0');
    DebugSerial.print(p[i], HEX);
    DebugSerial.print(i == 11 ? '\n' : ' ');
  }
}



// =========================
// 上位机串口接收与 12 字节命令分帧
// =========================
static uint8_t RxBuffer[256];
static size_t  RxLength = 0;

static const uint32_t HOST_REPLY_DEDUP_WINDOW_MS = 600;
struct HostReplyDedupCache {
  bool valid = false;
  uint8_t pkt[12] = {0};
  uint8_t reply[34] = {0};
  uint32_t reply_ms = 0;
};
static HostReplyDedupCache host_reply_dedup;

static bool build_write_ack_response(const uint8_t pkt[12], uint8_t out[34]) {
  memset(out, 0, 34);
  out[0] = 0x01;
  out[1] = 0x08;
  out[2] = 0x01;

  if (is_ho_jog_mode(pkt)) {
    out[3] = 0x08; out[4] = 0x01;
    return true;
  }

  if (is_gim_clear(pkt)) {
    out[3] = 0x07; out[4] = 0x01; // Accepted only; poll diagnostic status for completion.
    return true;
  }

  if (is_speed_mode(pkt)) {
    out[3] = 0x01;
    out[4] = 0x01;
    return true;
  }
  if (is_speed_position_mode(pkt)) {
    out[3] = 0x02;
    out[4] = 0x01;
    return true;
  }
  if (is_back_zero(pkt)) {
    out[3] = 0x03;
    out[4] = 0x01;
    return true;
  }
  if (is_stop_mode(pkt)) {
    out[3] = 0x04;
    return true;
  }
  if (is_set_zero(pkt)) {
    out[3] = 0x06;
    return true;
  }
  return false;
}

static bool try_reply_dedup_hit(const uint8_t pkt[12]) {
  // Every JOG renewal must check freshness and reach the lease handler.
  if (is_ho_jog_mode(pkt)) return false;
  if (is_read_mode(pkt) || is_gim_diagnostic_read(pkt)) return false;
  if (!host_reply_dedup.valid) return false;
  if (memcmp(host_reply_dedup.pkt, pkt, sizeof(host_reply_dedup.pkt)) != 0) return false;
  if ((uint32_t)(millis() - host_reply_dedup.reply_ms) >= HOST_REPLY_DEDUP_WINDOW_MS) return false;
  Host.write(host_reply_dedup.reply, sizeof(host_reply_dedup.reply));
  return true;
}

static void send_and_cache_write_ack(const uint8_t pkt[12]) {
  uint8_t reply[34];
  if (!build_write_ack_response(pkt, reply)) return;
  Host.write(reply, sizeof(reply));
  memcpy(host_reply_dedup.pkt, pkt, sizeof(host_reply_dedup.pkt));
  memcpy(host_reply_dedup.reply, reply, sizeof(host_reply_dedup.reply));
  host_reply_dedup.reply_ms = millis();
  host_reply_dedup.valid = true;
}
static void send_and_cache_command_error(const uint8_t pkt[12], uint8_t reason) {
  uint8_t reply[34] = {0x01,0x08,0x02};
  reply[3] = pkt[2]; reply[4] = pkt[3]; reply[5] = reason;
  uint16_t crc = crc16_modbus(reply, 32);
  reply[32] = (uint8_t)crc; reply[33] = (uint8_t)(crc >> 8);
  Host.write(reply, sizeof(reply));
  memcpy(host_reply_dedup.pkt, pkt, 12);
  memcpy(host_reply_dedup.reply, reply, 34);
  host_reply_dedup.reply_ms = millis(); host_reply_dedup.valid = true;
  DebugSerial.printf("[CMD REJECT] cmd=%u motor=%u reason=%u\n", pkt[2], pkt[3], reason);
}

static void processHostBytes() {
  tick_ho_velocity_jog();
  while (Host.available()) {
    uint8_t b = (uint8_t)Host.read();
    if (RxLength < sizeof(RxBuffer)) RxBuffer[RxLength++] = b;
    else RxLength = 0;
  }

  size_t read_index = 0;
  while (RxLength - read_index >= 12) {
    uint8_t pkt[12];
    memcpy(pkt, RxBuffer + read_index, 12);

    if (!check_crc_ok_12(pkt)) {
      read_index += 1;
      continue;
    }

    // Cancel before validation/dedup: a rejected position command must not
    // leave the preceding emergency velocity running.
    if (ho_velocity_jog_active && (is_stop_mode(pkt) ||
        (pkt[3] == 4 && (is_speed_mode(pkt) || is_speed_position_mode(pkt) ||
                         is_back_zero(pkt) || is_set_zero(pkt))))) {
      stop_ho_velocity_jog();
      host_reply_dedup.valid = false;
    }
    // READ keeps returning cached data; duplicate write commands replay the last 34-byte reply.
    if (try_reply_dedup_hit(pkt)) {
      read_index += 12;
      continue;
    }

    uint8_t reject_reason = validate_new_motor_command(pkt);
    if (reject_reason != 0) {
      send_and_cache_command_error(pkt, reject_reason);
      read_index += 12;
      continue;
    }

    if (is_ho_jog_mode(pkt)) {
      start_ho_velocity_jog(ho_jog_direction(pkt), ((uint16_t)pkt[4] << 8) | pkt[5]);
      send_and_cache_write_ack(pkt);
    }
    else if (is_gim_diagnostic_read(pkt)) {
      send_gim_diagnostic_response();
    }
    else if (is_gim_clear(pkt)) {
      start_gim_recovery();
      send_and_cache_write_ack(pkt);
    }
    else if (is_read_mode(pkt)) {
      // READ returns cached values immediately and only triggers a follow-up refresh on the slave side.
      send_slave_read_cmd();
      send_position_response();
    }
    else if (is_speed_mode(pkt)) {
      DebugSerial.println("=== HOST CMD: SPEED MODE (CRC OK) ===");
      DebugSerial.print("RAW12: ");
      dumpHex12(pkt);
      int motorId = (int)pkt[3] - 1;
      uint8_t motorDir = pkt[4];
      float speedNum = ((uint16_t)pkt[5] << 8) | pkt[6];
      speedNum = speedNum / 100.0f;
      if (speedNum <= 0.1f) speedNum = HO_POSITION_MODE_RPM;
      if (speedNum > 0.3f) speedNum = 0.3f;

      send_and_cache_write_ack(pkt);

      if (motorId == 1) {
        if (!gim_direction_allowed(motorDir)) {
          clear_gim_action();
          if (has_gim_position() && !gim_has_fault()) {
            hold_gim_current_position(0.5f);
          } else {
            gim.stop();
          }
          DebugSerial.printf("[GIM LIMIT] blocked dir=%u control=%.3f display=%.3f valid=%u\n",
                             (unsigned)motorDir,
                             GIM_Control_Deg,
                             GIM_Display_Deg,
                             has_gim_position() ? 1U : 0U);
          read_index += 12;
          continue;
        }
        float target_logic_deg = (motorDir == 0) ? -90.0f : 90.0f;
        float target_control_deg = gim_target_on_current_display_branch(target_logic_deg);
        float target_raw_deg = target_control_deg + gim_zero_offset_deg;
        float target_rev = (target_raw_deg * GIM_GEAR_RATIO) / 360.0f;
        gim.run_position_mode(target_rev);
      } else if (motorId == 3) {
        cancel_ho_block_zero();
        cancel_ho_manual_jog(false);
        if (motorDir == 0) start_ho_manual_jog(false, speedNum);
        else               start_ho_manual_jog(true, speedNum);
      } else {
        send_slave_speed_cmd(pkt[3], motorDir, (((uint16_t)pkt[5] << 8) | pkt[6]));
      }
    }
    else if (is_stop_mode(pkt)) {
      DebugSerial.println("=== HOST CMD: STOP MODE (CRC OK) ===");
      DebugSerial.print("RAW12: ");
      dumpHex12(pkt);
      send_and_cache_write_ack(pkt);

      clear_gim_action();
      gim_fault.closed_loop_heartbeat_count = 0;
      bool cancelled_recovery = gim_recovery_busy();
      if (cancelled_recovery) finish_gim_recovery(6);
      if (cancelled_recovery || gim_recovery.status >= 3 || gim_has_fault()) {
        gim.stop();
      } else if (has_gim_position()) {
        hold_gim_current_position(0.5f);
      } else {
        DebugSerial.println("[STOP] GIM position not ready yet, skip hold and stop instead.");
        gim.stop();
      }
      cancel_ho_block_zero();
      cancel_ho_manual_jog(false);
      clear_ho_action();
      hollow.stop();
      send_slave_stop_cmd();
    }
    else if (is_back_zero(pkt)) {
      send_and_cache_write_ack(pkt);

      int motorId = (int)pkt[3] - 1;
      if (motorId == 1) {
        float target_logic_deg = 0.0f;
        float target_control_deg = gim_target_on_current_display_branch(target_logic_deg);
        float target_raw_deg = target_control_deg + gim_zero_offset_deg;
        float target_rev = (target_raw_deg * GIM_GEAR_RATIO) / 360.0f;
        gim.run_position_mode(target_rev);
      } else if (motorId == 3) {
        cancel_ho_manual_jog();
        start_ho_block_zero();
      } else {
        send_slave_backzero_cmd(pkt[3]);
      }
    }
    else if (is_set_zero(pkt)) {
      int motorId = (int)pkt[3] - 1;
      if (motorId == 1) {
        save_gim_zero_offset(gim.get_raw_deg());
        update_gim_deg();
        DebugSerial.printf("[CAL] GIM zero saved, offset=%.3f deg\n", gim_zero_offset_deg);
      } else if (motorId == 3) {
        cancel_ho_block_zero();
        cancel_ho_manual_jog(false);
        hollow.stop();
        // Clear cached motion payload as poll_feedback() replays it every 100ms.
        hollow.send_normal_cmd(hollow.raw_pos_deg, 0.0f, 0, 0, 0.0f);
        if (prefs.putFloat("ho_off", hollow.raw_pos_deg) != sizeof(float)) {
          ho_offset_storage_valid = false;
          send_and_cache_command_error(pkt, 5);
          read_index += 12;
          continue;
        }
        ho_zero_offset_deg = hollow.raw_pos_deg;
        ho_offset_storage_valid = true;
        update_ho_deg();
        DebugSerial.printf("[CAL] HO software zero saved: offset=%.3f raw354=%.3f full_travel=%u (encoder unchanged)\n",
          ho_zero_offset_deg, ho_zero_offset_deg + HO_TRAVEL_DEG, ho_full_travel_available());
      }
      send_and_cache_write_ack(pkt);
    }
    else if (is_speed_position_mode(pkt)) {
      send_and_cache_write_ack(pkt);

      int motorId = (int)pkt[3] - 1;
      float speedNum = ((uint16_t)pkt[4] << 8) | pkt[5];
      speedNum = speedNum / 100.0f;
      //if (speedNum == 0.0f) speedNum = HO_POSITION_MODE_RPM;
      if (speedNum <= 0.1f) speedNum = HO_POSITION_MODE_RPM;
      if (speedNum > 0.3f) speedNum = 0.3f;

      uint32_t pos_raw = ((uint32_t)pkt[6] << 24) | ((uint32_t)pkt[7] << 16) | ((uint32_t)pkt[8] << 8) | pkt[9];
      int32_t pos_raw_int = (int32_t)pos_raw;
      DebugSerial.printf("[SPD_POS] pos_raw_int=%ld deg\n", (long)pos_raw_int);
      if (motorId == 1) {
        float target_logic_deg = (float)pos_raw_int;
        DebugSerial.printf("[SPD_POS] GIM target_logic_deg=%.3f\n", target_logic_deg);
        float target_control_deg = gim_target_on_current_display_branch(target_logic_deg);
        float target_raw_deg = target_control_deg + gim_zero_offset_deg;
        float target_rev = (target_raw_deg * GIM_GEAR_RATIO) / 360.0f;
        DebugSerial.printf("[SPD_POS] GIM target_rev=%.3f\n", target_rev);
        gim.run_position_mode(target_rev);
      } else if (motorId == 3) {
        cancel_ho_block_zero();
        cancel_ho_manual_jog(false);
        float target_logic_deg = (float)pos_raw_int;
        float target_raw_deg = ho_zero_offset_deg + target_logic_deg;
        ho_forward_stop_active = target_logic_deg == HO_TARGET_FORWARD_DEG;
        if (!check_ho_forward_arrival()) {
          hollow.run_position_deg(target_raw_deg, speedNum, 2.0f, 20, 5);
          ho_block_zero_active = target_logic_deg == 0.0f;
        }
      } else {
        uint16_t speedRaw = (((uint16_t)pkt[4] << 8) | pkt[5]);
        send_slave_speed_pos_cmd(pkt[3], pos_raw, speedRaw);
      }
    }

    read_index += 12;
  }

  if (read_index > 0) {
    size_t remain = RxLength - read_index;
    memmove(RxBuffer, RxBuffer + read_index, remain);
    RxLength = remain;
  }
}

// =========================
// 周期轮询
// GIM: 每 50ms 拉一次 encoder_estimates
// HO:  每 100ms 拉一次 feedback
// slave 自身还会周期推流，master 这里只负责主动补充轮询
// =========================
static void tickMotorTelemetry() {
  uint32_t now = millis();
  static uint32_t nextGim = 0;
  static uint32_t nextHo = 0;
  static uint32_t nextVoltage = 0;
  // Independent non-blocking poll; never gate this on a healthy/closed-loop motor.
  if ((int32_t)(now - nextVoltage) >= 0) {
    gim.request_bus_voltage();
    nextVoltage = now + 200;
  }
  if ((int32_t)(now - nextGim) >= 0) {
    gim.request_encoder_estimates();
    nextGim = now + 50;
  }
  if ((int32_t)(now - nextHo) >= 0) {
    hollow.poll_feedback();
    nextHo = now + 100;
  }
}

// =========================
// Arduino 标准入口
// =========================
void setup() {
  DebugSerial.begin(115200);
  delay(200);

  pinMode(CFG_PIN, OUTPUT);
  pinMode(RST_PIN, OUTPUT);

  // 强制进入正常运行模式。
  digitalWrite(CFG_PIN, HIGH);     // CFG=1
  digitalWrite(RST_PIN, LOW);
  delayMicroseconds(200);
  digitalWrite(RST_PIN, HIGH);
  delay(250);

  pinMode(MOTOR3_LEFT_LIMIT_PIN, INPUT);
  pinMode(MOTOR3_RIGHT_LIMIT_PIN, INPUT);

  Host.begin(HOST_BAUD, SERIAL_8N1, HOST_RX_PIN, HOST_TX_PIN);
  CSM.begin(CSM_BAUD, SERIAL_8N1, CSM_RX_PIN, CSM_TX_PIN);

  load_zero_offsets();
  DebugSerial.printf("[CAL] Loaded offsets -> GIM: %.3f deg\n", gim_zero_offset_deg);
  DebugSerial.printf("[CAL] Loaded HO offset=%.3f full_travel=%u storage_valid=%u\n",
    ho_zero_offset_deg, ho_full_travel_available(), ho_offset_storage_valid);
  DebugSerial.println("[GIM STATUS] single priority error type; clear ALL; verify typed replies on FW0.6.0");
  DebugSerial.println("Main controller (Python->Arduino) started.");
}

void loop() {
  processHostBytes();
  tick_ho_velocity_jog();
  process_gim_action_queue();
  process_ho_action_queue();
  tick_startup_position_bootstrap();
  tickMotorTelemetry();

  for (int i = 0; i < 32; i++) {
    uint16_t id;
    uint8_t data[8] = {0};
    uint8_t dlc = 0;
    CSM330A_Link::PollResult r = Link.poll_frame(id, data, dlc);
    if (r == CSM330A_Link::POLL_EMPTY) break;
    if (r == CSM330A_Link::POLL_OK) {
      onCanFrame(id, data, dlc);
    }
    // POLL_DROPPED: keep scanning for the next frame.
    // POLL_DROPPED：继续尝试解析下一帧。

  }
  tick_gim_error_scan();
  tick_gim_recovery();
  delay(2);
}
