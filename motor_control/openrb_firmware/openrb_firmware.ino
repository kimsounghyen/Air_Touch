/*
 * OpenRB-150 바퀴 구동 펌웨어 (젯슨/PC ↔ USB 시리얼 ↔ OpenRB ↔ XL430 x2)
 *
 * 역할: "판단"은 하지 않는다. 명령을 받아 모터에 전달하고, 모터 상태를 주기적으로 보고만 한다.
 *
 * [PC → OpenRB] 한 줄 = 한 명령, 끝은 '\n'
 *   V,<seq>,<rpmL>,<rpmR>   각 모터의 목표 속도(rpm, 모터 기준 방향). seq는 0~65535 일련번호
 *   S                       즉시 정지
 *
 * [OpenRB → PC] 20ms(50Hz)마다 한 줄
 *   D,<ms>,<seq>,<posL>,<posR>,<velL>,<velR>,<loadL>,<loadR>,<voltL>,<voltR>
 *     ms   : OpenRB 부팅 후 시간(ms)
 *     seq  : 마지막으로 모터에 적용한 명령의 seq (왕복 지연 측정용)
 *     pos  : 누적 엔코더 값 (4096 = 1바퀴, 속도 모드에서는 여러 바퀴 누적)
 *     vel  : 현재 속도 raw (1 = 0.229 rpm)
 *     load : 현재 부하 raw (1 = 0.1 %, -1000 ~ 1000). XL430은 전류 센서가 없어 부하 추정값을 준다
 *     volt : 입력 전압 x10 (74 = 7.4V), 1초마다 갱신
 *   I,<msg>   정보 메시지
 *   E,<msg>   에러 메시지
 *
 * 안전장치: WATCHDOG_MS 동안 명령이 없으면 스스로 정지한다 (PC 프로그램이 죽어도 차가 폭주하지 않게).
 */
#include <Dynamixel2Arduino.h>

#define DXL_SERIAL Serial1
#define PC_SERIAL  Serial
const int DXL_DIR_PIN = -1;              // OpenRB-150은 방향 핀 불필요

const uint32_t DXL_BAUD   = 57600;       // 나중에 1000000으로 올리면 더 빠름 (모터 쪽도 같이 바꿔야 함)
const uint32_t PC_BAUD    = 115200;      // OpenRB는 USB 네이티브라 실제 속도와는 무관
const uint32_t REPORT_MS  = 20;          // 상태 보고 주기 (50Hz)
const uint32_t WATCHDOG_MS = 300;        // 명령 끊김 감지 시간
const float    RPM_PER_RAW = 0.229;
const int32_t  VEL_LIMIT_RAW = 265;      // XL430 기본 Velocity Limit (약 60rpm)

const uint8_t DXL_ID_CNT = 2;
const uint8_t DXL_ID_LIST[DXL_ID_CNT] = {1, 2};   // [0]=왼쪽, [1]=오른쪽

// ---------- Sync Read: 주소 126부터 10바이트를 한 번에 읽는다 ----------
// 126 Present Load(2) | 128 Present Velocity(4) | 132 Present Position(4)
// (전압은 자주 볼 필요가 없어서 1초에 한 번 따로 읽는다: 버스 시간을 아끼기 위해)
const uint16_t SR_START_ADDR = 126;
const uint16_t SR_ADDR_LEN   = 10;
typedef struct sr_data {
  int16_t present_load;
  int32_t present_velocity;
  int32_t present_position;
} __attribute__((packed)) sr_data_t;

// ---------- Sync Write: 주소 104 Goal Velocity(4) ----------
const uint16_t SW_START_ADDR = 104;
const uint16_t SW_ADDR_LEN   = 4;
typedef struct sw_data {
  int32_t goal_velocity;
} __attribute__((packed)) sw_data_t;

const uint16_t user_pkt_buf_cap = 128;
uint8_t user_pkt_buf[user_pkt_buf_cap];

sr_data_t sr_data[DXL_ID_CNT];
DYNAMIXEL::InfoSyncReadInst_t sr_infos;
DYNAMIXEL::XELInfoSyncRead_t  info_xels_sr[DXL_ID_CNT];

sw_data_t sw_data[DXL_ID_CNT];
DYNAMIXEL::InfoSyncWriteInst_t sw_infos;
DYNAMIXEL::XELInfoSyncWrite_t  info_xels_sw[DXL_ID_CNT];

Dynamixel2Arduino dxl(DXL_SERIAL, DXL_DIR_PIN);
using namespace ControlTableItem;

// ---------- 상태 ----------
char     rxBuf[64];
uint8_t  rxLen = 0;
uint16_t appliedSeq = 0;
uint32_t lastCmdMs = 0;
uint32_t lastReportMs = 0;
uint32_t lastVoltMs = 0;
uint16_t voltX10[DXL_ID_CNT] = {0, 0};
const uint32_t VOLT_MS = 1000;
bool     moving = false;

int32_t rpmToRaw(float rpm) {
  int32_t raw = (int32_t)lroundf(rpm / RPM_PER_RAW);
  if (raw >  VEL_LIMIT_RAW) raw =  VEL_LIMIT_RAW;
  if (raw < -VEL_LIMIT_RAW) raw = -VEL_LIMIT_RAW;
  return raw;
}

void writeVelocity(int32_t rawL, int32_t rawR) {
  sw_data[0].goal_velocity = rawL;
  sw_data[1].goal_velocity = rawR;
  sw_infos.is_info_changed = true;
  if (!dxl.syncWrite(&sw_infos)) {
    PC_SERIAL.println("E,syncWrite");
  }
  moving = (rawL != 0 || rawR != 0);
}

// "V,12,30.0,-30.0" 같은 한 줄을 처리
void handleLine(char* line) {
  if (line[0] == 'S') {
    writeVelocity(0, 0);
    lastCmdMs = millis();
    return;
  }
  if (line[0] == 'V' && line[1] == ',') {
    char* p = line + 2;
    char* end;
    long  seq  = strtol(p, &end, 10);  if (*end != ',') return;  p = end + 1;
    float rpmL = strtof(p, &end);      if (*end != ',') return;  p = end + 1;
    float rpmR = strtof(p, &end);
    writeVelocity(rpmToRaw(rpmL), rpmToRaw(rpmR));
    appliedSeq = (uint16_t)seq;
    lastCmdMs = millis();
    return;
  }
  PC_SERIAL.print("E,unknown:");
  PC_SERIAL.println(line);
}

// 들어온 바이트를 기다리지 않고 있는 만큼만 읽는다 (loop를 막지 않음)
void pollSerial() {
  while (PC_SERIAL.available()) {
    char c = PC_SERIAL.read();
    if (c == '\r') continue;
    if (c == '\n') {
      rxBuf[rxLen] = '\0';
      if (rxLen > 0) handleLine(rxBuf);
      rxLen = 0;
    } else if (rxLen < sizeof(rxBuf) - 1) {
      rxBuf[rxLen++] = c;
    } else {
      rxLen = 0;  // 너무 긴 줄은 버림
    }
  }
}

void report() {
  uint8_t recv = dxl.syncRead(&sr_infos);
  if (recv != DXL_ID_CNT) {
    PC_SERIAL.print("E,syncRead ");
    PC_SERIAL.print(recv);
    PC_SERIAL.print("/");
    PC_SERIAL.println(DXL_ID_CNT);
    return;
  }
  // 한 번에 버퍼에 만들어 한 번에 보낸다
  char out[128];
  snprintf(out, sizeof(out), "D,%lu,%u,%ld,%ld,%ld,%ld,%d,%d,%u,%u",
           (unsigned long)millis(), appliedSeq,
           (long)sr_data[0].present_position, (long)sr_data[1].present_position,
           (long)sr_data[0].present_velocity, (long)sr_data[1].present_velocity,
           sr_data[0].present_load, sr_data[1].present_load,
           voltX10[0], voltX10[1]);
  PC_SERIAL.println(out);
}

void setupSync() {
  sr_infos.packet.p_buf = user_pkt_buf;
  sr_infos.packet.buf_capacity = user_pkt_buf_cap;
  sr_infos.packet.is_completed = false;
  sr_infos.addr = SR_START_ADDR;
  sr_infos.addr_length = SR_ADDR_LEN;
  sr_infos.p_xels = info_xels_sr;
  sr_infos.xel_count = 0;
  for (uint8_t i = 0; i < DXL_ID_CNT; i++) {
    info_xels_sr[i].id = DXL_ID_LIST[i];
    info_xels_sr[i].p_recv_buf = (uint8_t*)&sr_data[i];
    sr_infos.xel_count++;
  }
  sr_infos.is_info_changed = true;

  sw_infos.packet.p_buf = nullptr;
  sw_infos.packet.is_completed = false;
  sw_infos.addr = SW_START_ADDR;
  sw_infos.addr_length = SW_ADDR_LEN;
  sw_infos.p_xels = info_xels_sw;
  sw_infos.xel_count = 0;
  for (uint8_t i = 0; i < DXL_ID_CNT; i++) {
    sw_data[i].goal_velocity = 0;
    info_xels_sw[i].id = DXL_ID_LIST[i];
    info_xels_sw[i].p_data = (uint8_t*)&sw_data[i].goal_velocity;
    sw_infos.xel_count++;
  }
  sw_infos.is_info_changed = true;
}

void setup() {
  PC_SERIAL.begin(PC_BAUD);
  dxl.begin(DXL_BAUD);
  dxl.setPortProtocolVersion(2.0);

  // 모든 모터가 응답할 때까지 1초마다 재시도 (전원이 늦게 들어와도 동작)
  for (uint8_t i = 0; i < DXL_ID_CNT; i++) {
    while (!dxl.ping(DXL_ID_LIST[i])) {
      PC_SERIAL.print("E,ping ");
      PC_SERIAL.println(DXL_ID_LIST[i]);
      delay(1000);
    }
    dxl.torqueOff(DXL_ID_LIST[i]);
    dxl.setOperatingMode(DXL_ID_LIST[i], OP_VELOCITY);
    dxl.torqueOn(DXL_ID_LIST[i]);
  }
  setupSync();
  writeVelocity(0, 0);
  PC_SERIAL.println("I,READY");
}

void loop() {
  uint32_t now = millis();

  // 1) 명령 수신 (있으면 즉시 모터에 반영)
  pollSerial();

  // 2) 안전장치: 명령이 끊기면 정지
  if (moving && now - lastCmdMs > WATCHDOG_MS) {
    writeVelocity(0, 0);
    PC_SERIAL.println("I,watchdog stop");
  }

  // 3) 전압은 1초에 한 번만 (모터가 멈춰 있을 때 위주로 쓰는 정보)
  if (now - lastVoltMs >= VOLT_MS) {
    lastVoltMs = now;
    for (uint8_t i = 0; i < DXL_ID_CNT; i++)
      voltX10[i] = (uint16_t)dxl.readControlTableItem(PRESENT_INPUT_VOLTAGE, DXL_ID_LIST[i]);
  }

  // 4) 주기적 상태 보고
  if (now - lastReportMs >= REPORT_MS) {
    lastReportMs = now;
    report();
  }
}
