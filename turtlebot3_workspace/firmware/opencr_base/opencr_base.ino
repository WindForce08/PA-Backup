// opencr_base: TurtleBot3 Waffle Pi 베이스용으로 직접 작성한 OpenCR 펌웨어입니다.
//
// PC의 bringup/base_driver_node와 USB 시리얼로 통신하며, 메시지 하나를 ASCII 한 줄로 주고받습니다.
//
// PC -> OpenCR 명령 형식입니다.
//   V <왼쪽_rad_s> <오른쪽_rad_s>   바퀴 회전 속도 명령(바퀴 축, rad/s)입니다.
//   T <0|1>                        토크를 끄거나(0) 켭니다(1).
//   Z                              현재 바퀴 위치를 0으로 설정합니다.
//   ?                              모터 연결 및 토크 상태를 요청합니다.
//   K <1|2>                        알림음: 1 = bringup 연결 ("삐빅" 올라가는 두 음), 2 = bringup 종료 (내려가는 두 음).
//                                  응답은 없습니다 (2026-12-23 추가).
//
// OpenCR -> PC 응답 형식입니다.
//   S <ms> <lpos> <rpos> <lvel> <rvel> <qw> <qx> <qy> <qz> <gx> <gy> <gz> <ax> <ay> <az>
//       바퀴 위치[rad], 바퀴 속도[rad/s], IMU 방향 쿼터니언, 자이로[rad/s], 가속도[m/s^2]를 STATE_HZ 주기로 보냅니다.
//   B <volts> <none|ok|low|critical>
//       배터리 전압(약 3초 평균, V)과 단계를 1초마다 보냅니다 (2026-12-23 추가).
//   I <text>                       상태 정보 메시지입니다.
//   E <text>                       오류 메시지입니다.
//
// 안전 기능: CMD_TIMEOUT_MS 동안 V 명령이 들어오지 않으면 바퀴를 정지시킵니다.
//
// 배터리 감시 (2026-12-23 추가)
//   공식 TurtleBot3 펌웨어에는 저전압 경고음이 있었지만, 이 펌웨어로 바꾸면서 없어졌습니다.
//   그래서 배터리가 바닥나도 아무 신호가 없었습니다. 직접 다시 만들었습니다.
//   - 0.1초마다 전압을 재고 약 3초에 걸쳐 평균합니다 (모터가 순간적으로 전류를 많이 써서 생기는 짧은 전압 강하는 무시).
//   - 단계: none (5 V 미만 = 배터리 없이 USB 전원만), ok, low (BATT_LOW_V 미만), critical (BATT_CRITICAL_V 미만).
//     단계에서 벗어날 때는 BATT_HYST_V 만큼 더 올라가야 해서, 경계에서 오락가락하지 않습니다.
//   - 경고음은 시끄럽지 않게 짧은 "삑" 소리만 냅니다. low 는 1분마다 한 번, critical 은 10초마다 두 번.
//     단계에 처음 들어갈 때 바로 한 번 울리고, none 과 ok 에서는 울리지 않습니다.
//
// RC-100 리모컨 (2026-12-22 추가)
//   수신 모듈(BT-210 또는 ZIG-110)을 OpenCR의 UART 커넥터에 꽂으면 Serial2(57600 bps)로 패킷이 들어옵니다.
//   패킷은 6바이트입니다: 0xFF 0x55 <하위 바이트> <하위 반전> <상위 바이트> <상위 반전>
//   두 바이트를 합친 16비트 값의 각 비트가 버튼 하나입니다 (U=1 D=2 L=4 R=8, 1~6번 = 16~512).
//
//   조작: 누르고 있는 동안만 움직입니다 (손을 떼면 바로 정지).
//     U / D        전진 / 후진 (지금 속도 단계의 직진 속도)
//     L / R        왼쪽 / 오른쪽 제자리 회전 (지금 속도 단계의 회전 속도)
//     U+L 처럼 같이 누르면 곡선 주행, U+D 처럼 반대끼리는 서로 지워져 0 입니다.
//     1 / 2 / 3    속도 단계 (RC_GEARS): 1 = SLAM 용 느림, 2 = 중간, 3 = 최대. 손을 떼도 유지됩니다.
//                  켤 때는 1단계입니다. 숫자 4~6 은 쓰지 않습니다.
//
//   2026-12-22 처음에는 "누를 때마다 한 단계씩, 손을 떼도 유지" 방식이었는데, 리모컨 전원을 끄는 순간
//   올바른 형식의 버튼 패킷 약 80개가 한꺼번에 들어와(마지막이 R) 로봇이 계속 제자리 회전했습니다.
//   그래서 패킷이 RC_HOLD_TIMEOUT_MS 동안 끊기거나 버튼을 떼면 멈추는 방식으로 바꿨습니다.
//   이 방식은 리모컨이 버튼을 누르고 있는 동안 패킷을 반복해서 보낸다는 전제가 필요합니다.
//   리모컨 전원이나 블루투스 연결이 끊겨도 RC_HOLD_TIMEOUT_MS 안에 멈춥니다.
//
//   우선순위: 리모컨 목표 속도가 0이 아니면 리모컨이 바퀴를 움직이고 PC의 V 명령은 무시합니다.
//            손을 떼면 다시 PC 명령을 따릅니다. PC가 T 명령을 보내도 리모컨 속도는 0이 됩니다.
//   리모컨으로 움직여도 S 줄에는 실제 바퀴 값이 나가므로 PC 쪽 /odom 은 그대로 맞습니다.

#include <Dynamixel2Arduino.h>
#include <IMU.h>

// ---------------------------------------------------------------------------
// 설정값입니다. 실제 로봇의 모터와 배선에 맞는지 확인해야 합니다.
// ---------------------------------------------------------------------------
#define DXL_SERIAL Serial3
const int DXL_DIR_PIN = 84;            // OpenCR의 다이나믹셀 통신 방향 제어 핀입니다.
const uint32_t DXL_BAUD = 1000000;     // 바퀴 모터 버스 통신 속도입니다.
const float DXL_PROTOCOL = 2.0;        // 다이나믹셀 프로토콜 버전입니다.

const uint8_t LEFT_ID = 1;
const uint8_t RIGHT_ID = 2;
// 좌우 모터의 장착 방향이 반대라서 부호가 서로 다릅니다 (실제 값은 아래 12-22 주석 참고).
// 바퀴 방향이 맞지 않으면 해당 부호를 반대로 바꾸세요.
// 2026-12-22: PC 전진 명령(V 2 -2)과 리모컨 U 모두 후진해서 두 부호를 함께 뒤집었습니다 (+1/-1 -> -1/+1).
//             이 부호는 PC 명령, 리모컨, 바퀴 상태 보고(S 줄)가 모두 거치므로 여기 한 곳만 고치면 됩니다.
//             base_driver.yaml 의 left/right_wheel_reversed 는 그대로 둡니다.
const int LEFT_SIGN = -1;
const int RIGHT_SIGN = +1;

// XL430-W250 모터의 단위 변환 및 제한값입니다.
const float VEL_UNIT_RPM = 0.229f;             // 원시 속도 1단위는 0.229 rpm입니다.
const float TICKS_PER_REV = 4096.0f;           // 모터 한 바퀴 회전당 엔코더 틱 수입니다.
const int32_t VEL_LIMIT_RAW = 265;             // 모터 속도 제한으로, 약 61 rpm에 해당합니다.

const uint32_t PC_BAUD = 115200;               // USB CDC에서는 무시되지만 설정을 명확히 하려고 둔 값입니다.
const uint32_t STATE_HZ = 50;                  // 상태를 PC로 보내는 주파수(초당 횟수)입니다.
const uint32_t CMD_TIMEOUT_MS = 500;           // 속도 명령이 끊겼을 때 정지하기까지 기다리는 시간입니다.

// RC-100 리모컨 설정입니다.
#define RC_SERIAL Serial2                      // OpenCR UART 커넥터(BT-210 / ZIG-110 수신 모듈)입니다.
const uint32_t RC_BAUD = 57600;                // RC-100 수신 모듈의 통신 속도입니다.
// 속도 단계입니다 (2026-12-22 추가, 숫자 버튼 1~3). U/D 는 linear(m/s), L/R 은 angular(rad/s) 로 움직입니다.
// 최대는 VEL_LIMIT_RAW(바퀴 약 6.35 rad/s = 0.21 m/s) 로 정해집니다. 이보다 크게 주면 바퀴마다 잘려서
// 곡선 주행 비율이 틀어지므로, 3단계는 이 한계에 맞췄습니다 (회전 0.21 / 0.144 m = 1.46 rad/s).
// 1단계는 Cartographer SLAM 이 따라갈 수 있는 느린 속도입니다.
struct RcGear
{
  float linear;   // m/s
  float angular;  // rad/s
};
const RcGear RC_GEARS[3] = {
  {0.08f, 0.40f},  // 1단계: SLAM 용 (제자리 한 바퀴 약 16초)
  {0.15f, 0.90f},  // 2단계: 중간
  {0.21f, 1.45f},  // 3단계: 최대 (모터 속도 한계)
};
const int RC_GEAR_DEFAULT = 0;                 // 켤 때 1단계 (배열 번호 0) 입니다.
const uint32_t RC_HOLD_TIMEOUT_MS = 300;       // 이 시간 동안 패킷이 없으면 손을 뗀 것으로 보고 멈춥니다.
// 리모컨은 PC를 거치지 않으므로 바퀴 계산을 펌웨어에서 직접 합니다.
// 아래 값은 src/bringup/config/base_driver.yaml 과 같게 유지해야 합니다.
const float WHEEL_RADIUS = 0.033f;             // 바퀴 반지름(m)입니다.
const float WHEEL_SEPARATION = 0.288f;         // 좌우 바퀴 간격(m)입니다.
// base_driver.yaml 의 left/right_wheel_reversed 에 해당하는 부호입니다 (false = +1, true = -1).
// PC는 V 명령을 보낼 때 이 부호를 곱하므로, 리모컨 명령에도 같은 부호를 곱해야 같은 방향으로 움직입니다.
const int RC_LEFT_DIR = +1;
const int RC_RIGHT_DIR = -1;

// RC-100 버튼 비트입니다.
const uint16_t RC_BTN_U = 1 << 0;
const uint16_t RC_BTN_D = 1 << 1;
const uint16_t RC_BTN_L = 1 << 2;
const uint16_t RC_BTN_R = 1 << 3;
const uint16_t RC_BTN_NUM = 0x3F << 4;         // 숫자 버튼 1~6 (16, 32, 64, 128, 256, 512)입니다.
const uint16_t RC_BTN_1 = 1 << 4;              // 속도 1단계
const uint16_t RC_BTN_2 = 1 << 5;              // 속도 2단계
const uint16_t RC_BTN_3 = 1 << 6;              // 속도 3단계

// 수신 진단 (2026-12-22, BT-410 연결은 되는데 패킷이 안 보여서 추가)
// 1로 두면 Serial2(BT 1번 포트)와 Serial4(BT 2번 포트)에 들어온 바이트 수와 처음 몇 바이트를
// 1초마다 "I rc raw ..." 로 알려 줍니다. 바이트가 하나도 없으면 아무것도 출력하지 않습니다.
// 원인을 찾은 뒤에는 0으로 바꿔 끕니다.
// 원인은 BT-410 을 CAN 커넥터에 꽂은 것이었습니다 (LED 는 켜지지만 데이터 0바이트). UART 커넥터로 옮겨 해결, 끔.
#define RC_DEBUG 1   // 12-22 누르고 있는 동안 패킷이 반복되는지 확인하려고 다시 켬

// 배터리 감시 설정입니다 (2026-12-23 추가). 배터리는 3셀 리튬 폴리머(11.1 V, 완충 12.6 V)입니다.
// 3셀이므로 셀당 3.5 V = 10.5 V, 3.3 V = 9.9 V 입니다.
const float BATT_LOW_V = 10.5f;                // 이 밑이면 low: 곧 충전해야 합니다.
const float BATT_CRITICAL_V = 9.9f;            // 이 밑이면 critical: 바로 멈추고 충전해야 합니다 (더 쓰면 배터리가 상합니다).
const float BATT_HYST_V = 0.3f;                // 단계에서 벗어나려면 기준보다 이만큼 더 높아야 합니다.
const float BATT_ABSENT_V = 5.0f;              // 이 밑이면 배터리가 없는 것(USB 전원만)으로 봅니다.
// 측정값 보정: 테스터로 잰 전압과 B 줄의 값이 다르면 그 차이(테스터 - B 줄)를 넣습니다.
const float BATT_CAL_OFFSET_V = 0.0f;
const uint32_t BATT_SAMPLE_MS = 100;           // 전압을 재는 간격입니다.
const float BATT_AVG_S = 3.0f;                 // 평균 시간(초)입니다. 길수록 순간 강하에 덜 반응합니다.
const uint32_t BATT_REPORT_MS = 1000;          // B 줄을 보내는 간격입니다.

// 부저 소리 설정입니다. 소리 크기는 바꿀 수 없어서 짧게 울리는 것으로 덜 시끄럽게 합니다.
// 소리는 음 몇 개의 묶음(Note 배열)이고, play_sound() 로 시작하면 loop() 에서 차례로 울립니다.
struct Note
{
  unsigned int hz;   // 음 높이(Hz)입니다.
  uint32_t ms;       // 음 길이(ms)입니다.
  uint32_t gap_ms;   // 다음 음까지 쉬는 시간(ms)입니다.
};
const bool BATT_BEEP = true;                   // false 로 두면 배터리 경고음 없이 B 줄만 보냅니다.
const unsigned int BEEP_HZ = 1000;             // 배터리 경고음 높이(Hz)입니다. 낮을수록 덜 날카롭습니다.
const uint32_t BEEP_MS = 60;                   // "삑" 한 번의 길이입니다.
const uint32_t BEEP_GAP_MS = 150;              // 두 번 울릴 때 사이 간격입니다.
const uint32_t BEEP_LOW_EVERY_MS = 60000;      // low 일 때 1분마다 한 번 울립니다.
const uint32_t BEEP_CRITICAL_EVERY_MS = 10000; // critical 일 때 10초마다 두 번 울립니다.
const Note SOUND_BATT_LOW[] = {{BEEP_HZ, BEEP_MS, 0}};
const Note SOUND_BATT_CRITICAL[] = {{BEEP_HZ, BEEP_MS, BEEP_GAP_MS}, {BEEP_HZ, BEEP_MS, 0}};
// bringup 알림음입니다 (K 명령). 도(C6) 와 솔(G6) 두 음을 짧게 이어서 냅니다.
const Note SOUND_CONNECT[] = {{1047, 50, 20}, {1568, 70, 0}};     // 연결: "삐빅" 올라가는 음
const Note SOUND_DISCONNECT[] = {{1568, 50, 20}, {1047, 70, 0}};  // 종료: 내려가는 음

// ---------------------------------------------------------------------------
const float RAD_S_PER_RAW = VEL_UNIT_RPM * 2.0f * PI / 60.0f;  // 원시 속도 1단위를 rad/s로 바꾸는 계수입니다.
const float RAD_PER_TICK = 2.0f * PI / TICKS_PER_REV;          // 엔코더 틱 1개를 라디안으로 바꾸는 계수입니다.
const float DEG2RAD = PI / 180.0f;                              // 각도를 도에서 라디안으로 바꾸는 계수입니다.
const float G = 9.80665f;                                       // 표준 중력 가속도(m/s^2)입니다.
// IMU 라이브러리는 가속도계를 ±2g(16384 LSB/g)로 설정하지만,
// ax/ay/az 데이터에는 8g 기준 스케일을 사용하므로 원시 ADC 값을 여기서 변환합니다.
const float ACC_LSB_PER_G = 16384.0f;                           // 중력가속도 1g에 해당하는 원시 센서 단위 수입니다.

Dynamixel2Arduino dxl(DXL_SERIAL, DXL_DIR_PIN);  // 다이나믹셀 모터 통신 객체입니다.
cIMU imu;                                        // OpenCR 내장 IMU 객체입니다.

using namespace ControlTableItem;  // 다이나믹셀 제어 테이블 항목 이름을 직접 사용합니다.

bool motors_ok = false;          // 양쪽 바퀴 모터가 모두 확인되었는지 나타냅니다.
bool torque_on = false;          // 모터 토크가 켜져 있는지 나타냅니다.
float cmd_left = 0.0f;           // 왼쪽 바퀴 목표 속도(rad/s)입니다.
float cmd_right = 0.0f;          // 오른쪽 바퀴 목표 속도(rad/s)입니다.
uint32_t last_cmd_ms = 0;        // 마지막 속도 명령을 받은 시각(ms)입니다.
uint32_t last_state_ms = 0;      // 마지막 상태 전송 시각(ms)입니다.
uint32_t last_probe_ms = 0;      // 마지막 모터 연결 확인 시각(ms)입니다.
int32_t zero_left = 0;           // 왼쪽 바퀴 위치의 기준 엔코더 값입니다.
int32_t zero_right = 0;          // 오른쪽 바퀴 위치의 기준 엔코더 값입니다.

char line_buf[64];               // PC에서 받은 한 줄 명령을 저장하는 버퍼입니다.
uint8_t line_len = 0;            // 버퍼에 현재 저장된 문자 수입니다.

uint8_t rc_packet[6];            // 받는 중인 RC-100 패킷입니다.
uint8_t rc_index = 0;            // rc_packet 에 채운 바이트 수입니다.
uint32_t rc_last_byte_ms = 0;    // 마지막으로 RC-100 바이트를 받은 시각(ms)입니다.
uint32_t rc_last_packet_ms = 0;  // 마지막으로 올바른 RC-100 패킷을 받은 시각(ms)입니다.
uint16_t rc_buttons = 0;         // 마지막 패킷의 버튼 상태입니다 (바뀔 때만 I 메시지를 보내려고 기억합니다).
float rc_linear = 0.0f;          // 리모컨 목표 직진 속도(m/s)입니다.
float rc_angular = 0.0f;         // 리모컨 목표 회전 속도(rad/s)입니다.
int rc_gear = RC_GEAR_DEFAULT;   // 지금 속도 단계 (0 = 1단계, 1 = 2단계, 2 = 3단계) 입니다.
bool rc_driving = false;         // 리모컨이 바퀴를 움직이는 중인지 나타냅니다 (상태가 바뀔 때 I 메시지를 보냅니다).

enum BattLevel { BATT_NONE, BATT_OK, BATT_LOW, BATT_CRITICAL };
const char * const BATT_NAMES[] = {"none", "ok", "low", "critical"};
float batt_volts = 0.0f;         // 평균한 배터리 전압(V)입니다. none 일 때는 마지막으로 잰 값입니다.
bool batt_have_avg = false;      // 평균을 시작했는지 나타냅니다 (배터리를 새로 연결하면 처음부터 다시 평균합니다).
BattLevel batt_level = BATT_NONE;
uint32_t batt_last_sample_ms = 0;
uint32_t batt_last_report_ms = 0;
uint32_t beep_last_alarm_ms = 0; // 마지막으로 배터리 경고음을 시작한 시각입니다.

const uint8_t SOUND_MAX_NOTES = 4;
Note sound_notes[SOUND_MAX_NOTES];  // 지금 울리는 소리의 음들입니다.
uint8_t sound_len = 0;              // 음 개수입니다.
uint8_t sound_pos = 0;              // 다음에 울릴 음의 번호입니다 (sound_len 이면 끝).
uint32_t sound_next_ms = 0;         // 다음 음을 울릴 시각입니다.

// ---------------------------------------------------------------------------
// 모터 설정과 속도 제어 함수입니다.
// ---------------------------------------------------------------------------
bool setup_motor(uint8_t id, bool verbose)
{
  // 지정한 ID의 모터가 응답하는지 확인합니다.
  if (!dxl.ping(id)) {
    if (verbose) {
      Serial.print("E ping failed id=");
      Serial.println(id);
    }
    return false;
  }
  dxl.torqueOff(id);                       // 운전 모드를 바꾸기 전에 토크를 끕니다.
  dxl.setOperatingMode(id, OP_VELOCITY);   // 모터를 속도 제어 모드로 설정합니다.
  return true;
}

// 양쪽 바퀴 모터를 확인하고 속도 제어 모드로 설정합니다.
// 모터가 없으면 loop()에서 다시 확인합니다(예: USB 연결 후 배터리를 켠 경우).
void find_motors(bool verbose)
{
  const bool left = setup_motor(LEFT_ID, verbose);    // 왼쪽 모터를 확인하고 설정합니다.
  const bool right = setup_motor(RIGHT_ID, verbose);  // 오른쪽 모터를 확인하고 설정합니다.
  motors_ok = left && right;                           // 두 모터가 모두 응답해야 정상으로 판단합니다.
  torque_on = false;                                   // 재확인 후에는 토크가 꺼진 상태로 표시합니다.
  if (motors_ok) {
    zero_left = read_ticks(LEFT_ID);    // 현재 왼쪽 엔코더 값을 위치 기준점으로 저장합니다.
    zero_right = read_ticks(RIGHT_ID);  // 현재 오른쪽 엔코더 값을 위치 기준점으로 저장합니다.
  }
}

void set_torque(bool on)
{
  // 모터가 확인되지 않았으면 토크 명령을 보내지 않습니다.
  if (!motors_ok) {
    return;
  }
  if (on) {
    dxl.torqueOn(LEFT_ID);    // 왼쪽 모터 토크를 켭니다.
    dxl.torqueOn(RIGHT_ID);   // 오른쪽 모터 토크를 켭니다.
  } else {
    dxl.torqueOff(LEFT_ID);   // 왼쪽 모터 토크를 끕니다.
    dxl.torqueOff(RIGHT_ID);  // 오른쪽 모터 토크를 끕니다.
  }
  torque_on = on;  // 실제로 요청한 토크 상태를 내부 변수에 기록합니다.
}

int32_t rad_s_to_raw(float rad_s)
{
  // rad/s 목표 속도를 모터 원시 단위로 변환하고 허용 범위로 제한합니다.
  int32_t raw = (int32_t)lroundf(rad_s / RAD_S_PER_RAW);
  return constrain(raw, -VEL_LIMIT_RAW, VEL_LIMIT_RAW);
}

void write_wheels(float left, float right)
{
  // 모터가 준비되고 토크가 켜져 있을 때만 목표 속도를 전송합니다.
  if (!motors_ok || !torque_on) {
    return;
  }
  dxl.setGoalVelocity(LEFT_ID, LEFT_SIGN * rad_s_to_raw(left), UNIT_RAW);    // 왼쪽 바퀴 목표 속도를 씁니다.
  dxl.setGoalVelocity(RIGHT_ID, RIGHT_SIGN * rad_s_to_raw(right), UNIT_RAW); // 오른쪽 바퀴 목표 속도를 씁니다.
}

int32_t read_ticks(uint8_t id)
{
  // 지정한 모터의 현재 엔코더 위치를 원시 틱 단위로 읽습니다.
  return (int32_t)dxl.getPresentPosition(id, UNIT_RAW);
}

// ---------------------------------------------------------------------------
// PC에서 받은 명령을 출력하거나 해석하는 함수입니다.
// ---------------------------------------------------------------------------
void print_status()
{
  // 모터 연결 상태와 토크 상태를 정보 메시지로 보냅니다.
  Serial.print("I status motors=");
  Serial.print(motors_ok ? "ok" : "missing");
  Serial.print(" torque=");
  Serial.print(torque_on ? "on" : "off");
  Serial.print(" rc=");                         // 리모컨이 지금 바퀴를 움직이는지 함께 알려 줍니다.
  Serial.print(rc_driving ? "driving" : "idle");
  Serial.print(" gear=");                       // 리모컨 속도 단계 (1~3) 입니다.
  Serial.print(rc_gear + 1);
  Serial.print(" battery=");                    // 배터리 전압과 단계입니다 (예: battery=11.62V/ok).
  Serial.print(batt_volts, 2);
  Serial.print("V/");
  Serial.println(BATT_NAMES[batt_level]);
}

void handle_line(char * line)
{
  // 명령의 첫 글자를 기준으로 각 명령을 처리합니다.
  switch (line[0]) {
    case 'V': {
      // V 명령에서 왼쪽과 오른쪽 목표 속도를 읽습니다.
      char * p = line + 1;
      char * end1 = nullptr;
      char * end2 = nullptr;
      const float l = strtof(p, &end1);
      const float r = strtof(end1, &end2);
      if (end1 != p && end2 != end1) {
        cmd_left = l;
        cmd_right = r;
        last_cmd_ms = millis();
        if (!torque_on) {  // 첫 속도 명령이 들어오면 토크를 자동으로 켭니다.
          set_torque(true);
        }
      } else {
        Serial.println("E bad V");
      }
      break;
    }
    case 'T': {
      // T 명령의 숫자를 읽어 토크를 켜거나 끕니다.
      char * end = nullptr;
      const long on = strtol(line + 1, &end, 10);
      if (end != line + 1) {
        cmd_left = cmd_right = 0.0f;
        rc_linear = rc_angular = 0.0f;  // PC가 토크를 바꾸면 리모컨 속도도 0으로 돌려 놓습니다 (PC에서 멈출 수 있게).
        write_wheels(0.0f, 0.0f);
        set_torque(on != 0);
        Serial.println(on ? "I torque on" : "I torque off");
      }
      break;
    }
    case 'Z':
      // 현재 바퀴 위치를 새 기준점으로 설정합니다.
      if (motors_ok) {
        zero_left = read_ticks(LEFT_ID);
        zero_right = read_ticks(RIGHT_ID);
      }
      Serial.println("I zeroed");
      break;
    case '?':
      // 요청한 상태를 출력합니다.
      print_status();
      break;
    case 'K': {
      // bringup 알림음입니다 (K 1 = 연결, K 2 = 종료).
      const long n = strtol(line + 1, nullptr, 10);
      if (n == 1) {
        play_sound(SOUND_CONNECT, 2, millis());
      } else if (n == 2) {
        play_sound(SOUND_DISCONNECT, 2, millis());
      } else {
        Serial.println("E bad K");
      }
      break;
    }
    default:
      // 정의되지 않은 명령에는 오류를 응답합니다.
      Serial.println("E unknown command");
      break;
  }
}

void read_pc()
{
  // 시리얼 입력을 읽어 줄바꿈 단위로 완성된 명령을 처리합니다.
  while (Serial.available()) {
    char c = (char)Serial.read();
    if (c == '\n' || c == '\r') {
      if (line_len > 0) {
        line_buf[line_len] = '\0';
        handle_line(line_buf);
        line_len = 0;
      }
    } else if (line_len < sizeof(line_buf) - 1) {
      // 버퍼에 공간이 남아 있으면 받은 문자를 이어 붙입니다.
      line_buf[line_len++] = c;
    } else {
      line_len = 0;  // 명령이 버퍼보다 길면 해당 줄을 버립니다.
    }
  }
}

// ---------------------------------------------------------------------------
// RC-100 리모컨 함수입니다.
// ---------------------------------------------------------------------------

// 지금 눌려 있는 버튼으로 리모컨 목표 속도를 정합니다 (누르고 있는 동안만 움직임).
// 패킷이 올 때마다 다시 계산하므로, 손을 떼면(버튼 0 패킷) 바로 0이 됩니다.
void handle_rc_buttons(uint16_t buttons, uint32_t now)
{
  if (buttons != rc_buttons) {
    // 수신 확인용: 버튼 상태가 바뀔 때마다 16비트 값을 알려 줍니다 (예: U=1, 1번=16, 뗌=0).
    Serial.print("I rc buttons=");
    Serial.println(buttons);
  }
  rc_buttons = buttons;
  rc_last_packet_ms = now;

  // 숫자 1~3 은 속도 단계를 바꿉니다. 여러 개를 같이 누르면 가장 느린 단계를 씁니다.
  // 누르고 있는 동안 같은 패킷이 반복되므로, 단계가 실제로 바뀔 때만 알려 줍니다.
  int gear = -1;
  if (buttons & RC_BTN_1) gear = 0;
  else if (buttons & RC_BTN_2) gear = 1;
  else if (buttons & RC_BTN_3) gear = 2;
  if (gear >= 0 && gear != rc_gear) {
    rc_gear = gear;
    Serial.print("I rc gear=");
    Serial.print(rc_gear + 1);
    Serial.print(" linear=");
    Serial.print(RC_GEARS[rc_gear].linear, 2);
    Serial.print(" angular=");
    Serial.println(RC_GEARS[rc_gear].angular, 2);
  }

  // 반대 방향 버튼을 같이 누르면 서로 지워집니다.
  const float lin_speed = RC_GEARS[rc_gear].linear;
  const float ang_speed = RC_GEARS[rc_gear].angular;
  float linear = 0.0f;
  float angular = 0.0f;
  if (buttons & RC_BTN_U) linear += lin_speed;    // 전진
  if (buttons & RC_BTN_D) linear -= lin_speed;    // 후진
  if (buttons & RC_BTN_L) angular += ang_speed;   // 왼쪽(반시계) 회전, ROS 의 +z 방향입니다.
  if (buttons & RC_BTN_R) angular -= ang_speed;   // 오른쪽(시계) 회전입니다.
  rc_linear = linear;
  rc_angular = angular;
}

#if RC_DEBUG
// 포트별(0 = Serial2, 1 = Serial4) 받은 바이트 수와 처음 8바이트를 모아 둡니다.
uint32_t rc_debug_count[2] = {0, 0};
uint8_t rc_debug_head[2][8];
uint32_t rc_debug_last_ms = 0;

void rc_debug_byte(int port, uint8_t b)
{
  if (rc_debug_count[port] < 8) {
    rc_debug_head[port][rc_debug_count[port]] = b;
  }
  rc_debug_count[port]++;
}

// Serial4 는 패킷 해석은 하지 않고 바이트만 셉니다 (모듈이 어느 포트에 붙었는지 보려는 것).
// 1초마다, 바이트가 들어온 포트가 있으면 "I rc raw s2=<개수> [첫 바이트들] s4=<개수> [...]" 를 보냅니다.
void rc_debug_poll(uint32_t now)
{
  while (Serial4.available()) {
    rc_debug_byte(1, (uint8_t)Serial4.read());
  }
  if (now - rc_debug_last_ms < 1000) {
    return;
  }
  rc_debug_last_ms = now;
  if (rc_debug_count[0] == 0 && rc_debug_count[1] == 0) {
    return;
  }
  Serial.print("I rc raw");
  for (int p = 0; p < 2; p++) {
    Serial.print(p == 0 ? " s2=" : " s4=");
    Serial.print(rc_debug_count[p]);
    const uint32_t n = min(rc_debug_count[p], (uint32_t)8);
    for (uint32_t i = 0; i < n; i++) {
      Serial.print(i == 0 ? " [" : " ");
      if (rc_debug_head[p][i] < 0x10) Serial.print('0');
      Serial.print(rc_debug_head[p][i], HEX);
    }
    if (n > 0) Serial.print(']');
    rc_debug_count[p] = 0;
  }
  Serial.println();
}
#endif

// Serial2 로 들어온 바이트를 모아 RC-100 패킷 하나가 완성되면 버튼을 처리합니다.
// 반전 바이트가 맞지 않거나 패킷 중간에 100 ms 넘게 끊기면 버리고 0xFF 부터 다시 찾습니다.
void read_rc(uint32_t now)
{
  // 안전장치: RC_HOLD_TIMEOUT_MS 동안 올바른 패킷이 없으면 손을 뗀 것으로 보고 멈춥니다.
  // 뗌 패킷을 놓쳤거나, 리모컨 전원·블루투스 연결이 끊긴 경우입니다.
  if (now - rc_last_packet_ms > RC_HOLD_TIMEOUT_MS && (rc_buttons != 0 || rc_linear != 0.0f || rc_angular != 0.0f)) {
    rc_buttons = 0;
    rc_linear = 0.0f;
    rc_angular = 0.0f;
    Serial.println("I rc timeout");
  }

  while (RC_SERIAL.available()) {
    const uint8_t b = (uint8_t)RC_SERIAL.read();
#if RC_DEBUG
    rc_debug_byte(0, b);  // 패킷 해석과 상관없이 받은 바이트를 기록합니다.
#endif
    if (rc_index > 0 && now - rc_last_byte_ms > 100) {
      rc_index = 0;  // 오래 끊긴 조각은 버립니다.
    }
    rc_last_byte_ms = now;

    // 앞 두 바이트는 머리(0xFF 0x55)여야 합니다. 아니면 처음부터 다시 찾습니다.
    if (rc_index == 0 && b != 0xFF) continue;
    if (rc_index == 1 && b != 0x55) {
      rc_index = (b == 0xFF) ? 1 : 0;  // 0xFF 가 연달아 오면 그 바이트를 새 머리로 봅니다.
      continue;
    }
    rc_packet[rc_index++] = b;

    if (rc_index == 6) {
      rc_index = 0;
      // 2·4번째 바이트는 각각 앞 바이트의 비트 반전이어야 올바른 패킷입니다.
      const bool ok = (uint8_t)~rc_packet[2] == rc_packet[3] &&
                      (uint8_t)~rc_packet[4] == rc_packet[5];
      if (ok) {
        handle_rc_buttons((uint16_t)rc_packet[2] | ((uint16_t)rc_packet[4] << 8), now);
      }
    }
  }
}

// 리모컨 목표 속도(m/s, rad/s)를 양쪽 바퀴 각속도(rad/s)로 바꿉니다.
// 계산식은 bringup/base_driver_node 의 on_cmd_vel 과 같고, 마지막에 바퀴 방향 부호를 곱합니다.
void rc_wheel_command(float & left, float & right)
{
  const float half = rc_angular * WHEEL_SEPARATION / 2.0f;
  left = RC_LEFT_DIR * (rc_linear - half) / WHEEL_RADIUS;
  right = RC_RIGHT_DIR * (rc_linear + half) / WHEEL_RADIUS;
}

// ---------------------------------------------------------------------------
// 부저 소리와 배터리 감시 함수입니다 (2026-12-23 추가).
// ---------------------------------------------------------------------------

// 소리 하나(음 n개)를 시작합니다. 울리는 중인 소리가 있으면 새 소리로 바뀝니다.
void play_sound(const Note * notes, uint8_t n, uint32_t now)
{
  sound_len = min(n, SOUND_MAX_NOTES);
  for (uint8_t i = 0; i < sound_len; i++) {
    sound_notes[i] = notes[i];
  }
  sound_pos = 0;
  sound_next_ms = now;
}

// 차례가 된 음을 울립니다. tone() 은 기다리지 않고 바로 돌아오므로 바퀴 제어를 막지 않습니다.
void update_sound(uint32_t now)
{
  if (sound_pos >= sound_len || (int32_t)(now - sound_next_ms) < 0) {
    return;
  }
  const Note & note = sound_notes[sound_pos++];
  tone(BDPIN_BUZZER, note.hz, note.ms);
  sound_next_ms = now + note.ms + note.gap_ms;
}

// 평균 전압으로 다음 단계를 정합니다.
// 내려갈 때는 기준 바로 밑에서 바뀌고, 다시 올라올 때는 기준 + BATT_HYST_V 를 넘어야 바뀝니다.
// (멈추면 전압이 조금 회복되므로, 경계에서 low/ok 가 오락가락하지 않게 합니다.)
BattLevel next_batt_level(BattLevel cur, float v)
{
  if (v < BATT_CRITICAL_V) return BATT_CRITICAL;
  if (cur == BATT_CRITICAL && v < BATT_CRITICAL_V + BATT_HYST_V) return BATT_CRITICAL;
  if (v < BATT_LOW_V) return BATT_LOW;
  if ((cur == BATT_LOW || cur == BATT_CRITICAL) && v < BATT_LOW_V + BATT_HYST_V) return BATT_LOW;
  return BATT_OK;
}

// 배터리 경고음을 시작합니다: low 는 "삑" 한 번, critical 은 두 번.
void start_alarm(uint32_t now)
{
  beep_last_alarm_ms = now;
  if (!BATT_BEEP) {
    return;
  }
  if (batt_level == BATT_CRITICAL) {
    play_sound(SOUND_BATT_CRITICAL, 2, now);
  } else {
    play_sound(SOUND_BATT_LOW, 1, now);
  }
}

// 전압을 재서 평균하고, 단계가 나빠지면 바로 한 번 울리고, 정해진 간격으로 다시 울리고, B 줄을 보냅니다.
void update_battery(uint32_t now)
{
  if (now - batt_last_sample_ms >= BATT_SAMPLE_MS) {
    batt_last_sample_ms = now;
    const float v = getPowerInVoltage() + BATT_CAL_OFFSET_V;  // OpenCR 보드 코어의 전원 입력 전압 함수입니다.
    BattLevel level;
    if (v < BATT_ABSENT_V) {
      // 배터리 없이 USB 전원만 있는 경우입니다. 다시 연결하면 평균을 처음부터 다시 합니다.
      batt_have_avg = false;
      batt_volts = v;
      level = BATT_NONE;
    } else {
      if (!batt_have_avg) {
        batt_volts = v;
        batt_have_avg = true;
      } else {
        // 지수 이동 평균: 매번 차이의 (간격 / 평균 시간) 만큼만 따라갑니다 (약 BATT_AVG_S 초 평균).
        batt_volts += (v - batt_volts) * (BATT_SAMPLE_MS / 1000.0f / BATT_AVG_S);
      }
      level = next_batt_level(batt_level, batt_volts);
    }
    if (level != batt_level) {
      const bool worse = level > batt_level && level >= BATT_LOW;  // none < ok < low < critical 순서입니다.
      batt_level = level;
      if (worse) {
        start_alarm(now);   // 새로 나빠진 단계에 들어가면 바로 알립니다.
      }
    }
  }

  if ((batt_level == BATT_LOW && now - beep_last_alarm_ms >= BEEP_LOW_EVERY_MS) ||
    (batt_level == BATT_CRITICAL && now - beep_last_alarm_ms >= BEEP_CRITICAL_EVERY_MS))
  {
    start_alarm(now);
  }

  if (now - batt_last_report_ms >= BATT_REPORT_MS) {
    batt_last_report_ms = now;
    Serial.print("B ");
    Serial.print(batt_volts, 2);
    Serial.print(' ');
    Serial.println(BATT_NAMES[batt_level]);
  }
}

// ---------------------------------------------------------------------------
// 바퀴와 IMU 상태를 PC에 보고하는 함수입니다.
// ---------------------------------------------------------------------------
void send_state(uint32_t now)
{
  // 모터가 없을 때 사용할 기본 상태값을 0으로 초기화합니다.
  float lpos = 0.0f, rpos = 0.0f, lvel = 0.0f, rvel = 0.0f;
  if (motors_ok) {
    // 엔코더 틱과 원시 속도를 로봇 기준 부호 및 물리 단위로 변환합니다.
    lpos = LEFT_SIGN * (read_ticks(LEFT_ID) - zero_left) * RAD_PER_TICK;
    rpos = RIGHT_SIGN * (read_ticks(RIGHT_ID) - zero_right) * RAD_PER_TICK;
    lvel = LEFT_SIGN * dxl.getPresentVelocity(LEFT_ID, UNIT_RAW) * RAD_S_PER_RAW;
    rvel = RIGHT_SIGN * dxl.getPresentVelocity(RIGHT_ID, UNIT_RAW) * RAD_S_PER_RAW;
  }

  // S 접두어와 함께 시각, 바퀴 상태, IMU 값을 공백으로 구분해 전송합니다.
  Serial.print("S ");
  Serial.print(now);
  Serial.print(' '); Serial.print(lpos, 5);
  Serial.print(' '); Serial.print(rpos, 5);
  Serial.print(' '); Serial.print(lvel, 4);
  Serial.print(' '); Serial.print(rvel, 4);
  // IMU 방향 쿼터니언의 네 성분을 전송합니다.
  for (int i = 0; i < 4; i++) {
    Serial.print(' '); Serial.print(imu.quat[i], 5);
  }
  Serial.print(' '); Serial.print(imu.gx * DEG2RAD, 4);
  Serial.print(' '); Serial.print(imu.gy * DEG2RAD, 4);
  Serial.print(' '); Serial.print(imu.gz * DEG2RAD, 4);
  // 세 축 가속도를 m/s^2 단위로 변환해 전송합니다.
  for (int i = 0; i < 3; i++) {
    Serial.print(' ');
    Serial.print(imu.accData[i] / ACC_LSB_PER_G * G, 3);
  }
  Serial.println();
}

// ---------------------------------------------------------------------------
void setup()
{
  Serial.begin(PC_BAUD);  // PC와 USB 시리얼 통신을 시작합니다.
  RC_SERIAL.begin(RC_BAUD);  // RC-100 수신 모듈과 통신을 시작합니다. 모듈이 없어도 문제없습니다.
#if RC_DEBUG
  Serial4.begin(RC_BAUD);    // 진단용: BT 2번 포트에 모듈이 붙었는지도 봅니다.
#endif

  pinMode(BDPIN_LED_USER_1, OUTPUT);   // 사용자 LED 핀을 출력으로 설정합니다.
  pinMode(BDPIN_DXL_PWR_EN, OUTPUT);   // 다이나믹셀 전원 제어 핀을 출력으로 설정합니다.
  digitalWrite(BDPIN_DXL_PWR_EN, HIGH);  // 다이나믹셀 버스 전원을 켭니다.
  delay(500);  // 전원이 안정될 때까지 잠시 기다립니다.

  dxl.begin(DXL_BAUD);  // 설정한 통신 속도로 다이나믹셀 버스를 시작합니다.
  dxl.setPortProtocolVersion(DXL_PROTOCOL);  // 다이나믹셀 프로토콜 버전을 지정합니다.
  find_motors(true);                         // 시작 시 양쪽 모터를 찾아 설정합니다.

  imu.begin();  // IMU를 초기화합니다. 이때 자이로 보정이 되므로 로봇을 움직이지 마세요.

  Serial.println(motors_ok ? "I opencr_base ready" : "E motors not found");
}

void loop()
{
  const uint32_t now = millis();  // 부팅 후 경과 시간을 ms 단위로 가져옵니다.

  read_pc();      // PC에서 새 명령을 읽고 처리합니다.
  read_rc(now);   // RC-100 리모컨 패킷을 읽고 버튼을 처리합니다.
#if RC_DEBUG
  rc_debug_poll(now);  // 진단용: 받은 바이트를 1초마다 알려 줍니다.
#endif
  imu.update();   // IMU 센서 값을 갱신합니다.
  update_battery(now);  // 배터리 전압을 재고, 낮으면 짧게 울리고, 1초마다 B 줄을 보냅니다.
  update_sound(now);    // 울리는 중인 소리(배터리 경고, bringup 알림음)의 다음 음을 냅니다.

  // 모터가 발견되지 않은 상태라면 1초마다 다시 연결을 확인합니다.
  if (!motors_ok && now - last_probe_ms >= 1000) {
    last_probe_ms = now;
    find_motors(false);
    if (motors_ok) {
      Serial.println("I motors found");
    }
  }

  // 제한 시간 안에 새 속도 명령이 없으면 목표 속도를 0으로 만듭니다.
  if (now - last_cmd_ms > CMD_TIMEOUT_MS) {
    cmd_left = cmd_right = 0.0f;
  }

  // 설정된 주기에 맞춰 바퀴 명령 적용, 상태 전송, LED 갱신을 수행합니다.
  if (now - last_state_ms >= 1000 / STATE_HZ) {
    last_state_ms = now;
    // 리모컨 목표 속도가 0이 아니면 리모컨이 우선이고, 아니면 PC의 V 명령을 따릅니다.
    // (PC 드라이버는 정지 중에도 V 0 0 을 계속 보내므로, 리모컨이 우선이어야 리모컨으로 움직일 수 있습니다.)
    const bool rc_now = rc_linear != 0.0f || rc_angular != 0.0f;
    if (rc_now != rc_driving) {
      rc_driving = rc_now;
      Serial.println(rc_now ? "I rc driving" : "I rc stopped");  // PC 로그에 리모컨 전환을 남깁니다.
    }
    if (rc_now) {
      float left, right;
      rc_wheel_command(left, right);
      if (motors_ok && !torque_on) {
        set_torque(true);  // PC 없이 리모컨만 써도 움직이도록 토크를 켭니다.
      }
      write_wheels(left, right);
    } else {
      write_wheels(cmd_left, cmd_right);  // 현재 목표 속도를 양쪽 모터에 적용합니다.
    }
    send_state(now);                    // 바퀴 및 IMU 상태를 PC로 보냅니다.
    digitalWrite(BDPIN_LED_USER_1, (now / 500) % 2);  // 0.5초 간격으로 LED를 깜빡여 동작 중임을 표시합니다.
  }
}
