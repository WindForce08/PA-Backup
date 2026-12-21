// opencr_base: hand-written OpenCR firmware for a TurtleBot3 Waffle Pi base.
//
// Talks to the PC (bringup/base_driver_node, hardware:=opencr) over USB serial
// with one ASCII line per message.
//
// PC -> OpenCR
//   V <left_rad_s> <right_rad_s>   wheel velocity command (wheel shaft, rad/s)
//   T <0|1>                        torque off / on
//   Z                              zero the wheel positions
//   ?                              status (motors found, torque)
//
// OpenCR -> PC
//   S <ms> <lpos> <rpos> <lvel> <rvel> <qw> <qx> <qy> <qz> <gx> <gy> <gz> <ax> <ay> <az>
//       wheel position [rad], wheel velocity [rad/s],
//       IMU orientation quaternion, gyro [rad/s], accel [m/s^2]       (STATE_HZ)
//   I <text>                       info
//   E <text>                       error
//
// Safety: wheels stop when no V command arrives for CMD_TIMEOUT_MS.

#include <Dynamixel2Arduino.h>
#include <IMU.h>

// ---------------------------------------------------------------------------
// Settings (check these against your robot)
// ---------------------------------------------------------------------------
#define DXL_SERIAL Serial3
const int DXL_DIR_PIN = 84;            // OpenCR DXL direction pin
const uint32_t DXL_BAUD = 1000000;     // wheel motors bus speed
const float DXL_PROTOCOL = 2.0;

const uint8_t LEFT_ID = 1;
const uint8_t RIGHT_ID = 2;
// Motors face opposite directions: + raw velocity on the right motor
// moves the robot backward. Flip a sign if a wheel turns the wrong way.
const int LEFT_SIGN = +1;
const int RIGHT_SIGN = -1;

// XL430-W250 units
const float VEL_UNIT_RPM = 0.229f;             // 1 raw velocity = 0.229 rpm
const float TICKS_PER_REV = 4096.0f;
const int32_t VEL_LIMIT_RAW = 265;             // motor velocity limit (~61 rpm)

const uint32_t PC_BAUD = 115200;               // ignored by USB CDC, kept for clarity
const uint32_t STATE_HZ = 50;
const uint32_t CMD_TIMEOUT_MS = 500;

// ---------------------------------------------------------------------------
const float RAD_S_PER_RAW = VEL_UNIT_RPM * 2.0f * PI / 60.0f;
const float RAD_PER_TICK = 2.0f * PI / TICKS_PER_REV;
const float DEG2RAD = PI / 180.0f;
const float G = 9.80665f;
// The IMU library configures the accelerometer for +-2 g (16384 LSB/g) but its
// ax/ay/az use an 8 g scale, so convert from the raw ADC values here.
const float ACC_LSB_PER_G = 16384.0f;

Dynamixel2Arduino dxl(DXL_SERIAL, DXL_DIR_PIN);
cIMU imu;

using namespace ControlTableItem;

bool motors_ok = false;
bool torque_on = false;
float cmd_left = 0.0f;    // rad/s
float cmd_right = 0.0f;
uint32_t last_cmd_ms = 0;
uint32_t last_state_ms = 0;
uint32_t last_probe_ms = 0;
int32_t zero_left = 0;
int32_t zero_right = 0;

char line_buf[64];
uint8_t line_len = 0;

// ---------------------------------------------------------------------------
// Motors
// ---------------------------------------------------------------------------
bool setup_motor(uint8_t id, bool verbose)
{
  if (!dxl.ping(id)) {
    if (verbose) {
      Serial.print("E ping failed id=");
      Serial.println(id);
    }
    return false;
  }
  dxl.torqueOff(id);
  dxl.setOperatingMode(id, OP_VELOCITY);
  return true;
}

// Ping both wheels and set velocity mode. Retried from loop() while missing
// (e.g. the battery was switched on after the USB cable).
void find_motors(bool verbose)
{
  const bool left = setup_motor(LEFT_ID, verbose);
  const bool right = setup_motor(RIGHT_ID, verbose);
  motors_ok = left && right;
  torque_on = false;
  if (motors_ok) {
    zero_left = read_ticks(LEFT_ID);
    zero_right = read_ticks(RIGHT_ID);
  }
}

void set_torque(bool on)
{
  if (!motors_ok) {
    return;
  }
  if (on) {
    dxl.torqueOn(LEFT_ID);
    dxl.torqueOn(RIGHT_ID);
  } else {
    dxl.torqueOff(LEFT_ID);
    dxl.torqueOff(RIGHT_ID);
  }
  torque_on = on;
}

int32_t rad_s_to_raw(float rad_s)
{
  int32_t raw = (int32_t)lroundf(rad_s / RAD_S_PER_RAW);
  return constrain(raw, -VEL_LIMIT_RAW, VEL_LIMIT_RAW);
}

void write_wheels(float left, float right)
{
  if (!motors_ok || !torque_on) {
    return;
  }
  dxl.setGoalVelocity(LEFT_ID, LEFT_SIGN * rad_s_to_raw(left), UNIT_RAW);
  dxl.setGoalVelocity(RIGHT_ID, RIGHT_SIGN * rad_s_to_raw(right), UNIT_RAW);
}

int32_t read_ticks(uint8_t id)
{
  return (int32_t)dxl.getPresentPosition(id, UNIT_RAW);
}

// ---------------------------------------------------------------------------
// PC commands
// ---------------------------------------------------------------------------
void print_status()
{
  Serial.print("I status motors=");
  Serial.print(motors_ok ? "ok" : "missing");
  Serial.print(" torque=");
  Serial.println(torque_on ? "on" : "off");
}

void handle_line(char * line)
{
  switch (line[0]) {
    case 'V': {
      char * p = line + 1;
      char * end1 = nullptr;
      char * end2 = nullptr;
      const float l = strtof(p, &end1);
      const float r = strtof(end1, &end2);
      if (end1 != p && end2 != end1) {
        cmd_left = l;
        cmd_right = r;
        last_cmd_ms = millis();
        if (!torque_on) {
          set_torque(true);
        }
      } else {
        Serial.println("E bad V");
      }
      break;
    }
    case 'T': {
      char * end = nullptr;
      const long on = strtol(line + 1, &end, 10);
      if (end != line + 1) {
        cmd_left = cmd_right = 0.0f;
        write_wheels(0.0f, 0.0f);
        set_torque(on != 0);
        Serial.println(on ? "I torque on" : "I torque off");
      }
      break;
    }
    case 'Z':
      if (motors_ok) {
        zero_left = read_ticks(LEFT_ID);
        zero_right = read_ticks(RIGHT_ID);
      }
      Serial.println("I zeroed");
      break;
    case '?':
      print_status();
      break;
    default:
      Serial.println("E unknown command");
      break;
  }
}

void read_pc()
{
  while (Serial.available()) {
    char c = (char)Serial.read();
    if (c == '\n' || c == '\r') {
      if (line_len > 0) {
        line_buf[line_len] = '\0';
        handle_line(line_buf);
        line_len = 0;
      }
    } else if (line_len < sizeof(line_buf) - 1) {
      line_buf[line_len++] = c;
    } else {
      line_len = 0;  // too long: drop
    }
  }
}

// ---------------------------------------------------------------------------
// State report
// ---------------------------------------------------------------------------
void send_state(uint32_t now)
{
  float lpos = 0.0f, rpos = 0.0f, lvel = 0.0f, rvel = 0.0f;
  if (motors_ok) {
    lpos = LEFT_SIGN * (read_ticks(LEFT_ID) - zero_left) * RAD_PER_TICK;
    rpos = RIGHT_SIGN * (read_ticks(RIGHT_ID) - zero_right) * RAD_PER_TICK;
    lvel = LEFT_SIGN * dxl.getPresentVelocity(LEFT_ID, UNIT_RAW) * RAD_S_PER_RAW;
    rvel = RIGHT_SIGN * dxl.getPresentVelocity(RIGHT_ID, UNIT_RAW) * RAD_S_PER_RAW;
  }

  Serial.print("S ");
  Serial.print(now);
  Serial.print(' '); Serial.print(lpos, 5);
  Serial.print(' '); Serial.print(rpos, 5);
  Serial.print(' '); Serial.print(lvel, 4);
  Serial.print(' '); Serial.print(rvel, 4);
  for (int i = 0; i < 4; i++) {
    Serial.print(' '); Serial.print(imu.quat[i], 5);
  }
  Serial.print(' '); Serial.print(imu.gx * DEG2RAD, 4);
  Serial.print(' '); Serial.print(imu.gy * DEG2RAD, 4);
  Serial.print(' '); Serial.print(imu.gz * DEG2RAD, 4);
  for (int i = 0; i < 3; i++) {
    Serial.print(' ');
    Serial.print(imu.accData[i] / ACC_LSB_PER_G * G, 3);
  }
  Serial.println();
}

// ---------------------------------------------------------------------------
void setup()
{
  Serial.begin(PC_BAUD);

  pinMode(BDPIN_LED_USER_1, OUTPUT);
  pinMode(BDPIN_DXL_PWR_EN, OUTPUT);
  digitalWrite(BDPIN_DXL_PWR_EN, HIGH);   // power the DYNAMIXEL bus
  delay(500);

  dxl.begin(DXL_BAUD);
  dxl.setPortProtocolVersion(DXL_PROTOCOL);
  find_motors(true);

  imu.begin();   // keep the robot still: gyro calibrates here

  Serial.println(motors_ok ? "I opencr_base ready" : "E motors not found");
}

void loop()
{
  const uint32_t now = millis();

  read_pc();
  imu.update();

  if (!motors_ok && now - last_probe_ms >= 1000) {
    last_probe_ms = now;
    find_motors(false);
    if (motors_ok) {
      Serial.println("I motors found");
    }
  }

  if (now - last_cmd_ms > CMD_TIMEOUT_MS) {
    cmd_left = cmd_right = 0.0f;
  }

  if (now - last_state_ms >= 1000 / STATE_HZ) {
    last_state_ms = now;
    write_wheels(cmd_left, cmd_right);
    send_state(now);
    digitalWrite(BDPIN_LED_USER_1, (now / 500) % 2);   // heartbeat
  }
}
