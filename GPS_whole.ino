#include <TinyGPSPlus.h>
#include <HardwareSerial.h>
#include <MAVLink.h>

// MAVLink system ID and component ID
#define SYS_ID 1
#define COMP_ID MAV_COMP_ID_AUTOPILOT1

// Define missing MAVLink constants
#ifndef MAV_PARAM_TYPE_INT8
#define MAV_PARAM_TYPE_INT8 1
#endif
#ifndef MAV_TYPE_QUADROTOR
#define MAV_TYPE_QUADROTOR 2
#endif
#ifndef MAV_AUTOPILOT_GENERIC
#define MAV_AUTOPILOT_GENERIC 0
#endif
#ifndef MAVLINK_MSG_ID_PARAM_REQUEST_LIST
#define MAVLINK_MSG_ID_PARAM_REQUEST_LIST 37
#endif
#ifndef MAVLINK_MSG_ID_SYSTEM_TIME
#define MAVLINK_MSG_ID_SYSTEM_TIME 2
#endif
#ifndef MAV_MODE_FLAG_MANUAL_INPUT_ENABLED
#define MAV_MODE_FLAG_MANUAL_INPUT_ENABLED 64
#endif
#ifndef MAV_STATE_STANDBY
#define MAV_STATE_STANDBY 4
#endif
#ifndef MAV_MODE_GUIDED
#define MAV_MODE_GUIDED 15
#endif
#ifndef MAV_CMD_NAV_RETURN_TO_LAUNCH
#define MAV_CMD_NAV_RETURN_TO_LAUNCH 20
#endif
#ifndef MAV_CMD_DO_SET_MODE
#define MAV_CMD_DO_SET_MODE 176
#endif
#ifndef MAV_FRAME_GLOBAL_RELATIVE_ALT_INT
#define MAV_FRAME_GLOBAL_RELATIVE_ALT_INT 10
#endif
#ifndef MAVLINK_MSG_ID_COMMAND_LONG
#define MAVLINK_MSG_ID_COMMAND_LONG 76
#endif

// GPS UART (UART2, GPIO 16=RX, 17=TX for u-blox)
HardwareSerial gpsSerial(2);
TinyGPSPlus gps;

// Buffer for minimal debug messages
String debugBuffer = "";

// Home position
double home_lat = 0.0;
double home_lon = 0.0;
double home_alt = 0.0;
bool home_set = false;

// Current position
double current_lat = 0.0;
double current_lon = 0.0;
double current_alt = 0.0;

// Target position for position hold
double target_lat = 0.0;
double target_lon = 0.0;
double target_alt = 0.0;
bool position_hold = false;
bool altitude_hold = false;
bool rth_active = false;

// Simple PID parameters
float pid_p = 1.0;
float pid_i = 0.1;
float pid_d = 0.05;

// Function to send MAVLink GPS_RAW_INT message
void send_gps_raw_int(double lat, double lon, double alt, uint8_t fix_type, uint8_t satellites) {
  mavlink_message_t msg;
  uint8_t buf[MAVLINK_MAX_PACKET_LEN];
  uint16_t len;

  mavlink_msg_gps_raw_int_pack(
    SYS_ID, COMP_ID, &msg,
    micros(), (uint8_t)fix_type, (int32_t)(lat * 1e7), (int32_t)(lon * 1e7), (int32_t)(alt * 1000),
    65535, 65535, 0, 0, satellites, (int32_t)(alt * 1000), 0, 0, 0, 0, 0
  );

  len = mavlink_msg_to_send_buffer(buf, &msg);
  Serial.write(buf, len);
  debugBuffer += "Sent GPS\n";
}

// Function to send MAVLink HEARTBEAT message
void send_heartbeat() {
  mavlink_message_t msg;
  uint8_t buf[MAVLINK_MAX_PACKET_LEN];
  uint16_t len;

  mavlink_msg_heartbeat_pack(
    SYS_ID, COMP_ID, &msg,
    MAV_TYPE_QUADROTOR, MAV_AUTOPILOT_GENERIC, MAV_MODE_FLAG_MANUAL_INPUT_ENABLED, 0, MAV_STATE_STANDBY
  );

  len = mavlink_msg_to_send_buffer(buf, &msg);
  Serial.write(buf, len);
  debugBuffer += "Sent HB\n";
}

// Function to send MAVLink SYSTEM_TIME message
void send_system_time() {
  mavlink_message_t msg;
  uint8_t buf[MAVLINK_MAX_PACKET_LEN];
  uint16_t len;

  mavlink_msg_system_time_pack(
    SYS_ID, COMP_ID, &msg,
    micros(), millis()
  );

  len = mavlink_msg_to_send_buffer(buf, &msg);
  Serial.write(buf, len);
  debugBuffer += "Sent TIME\n";
}

// Function to send a PARAM_VALUE response
void send_param_response() {
  mavlink_message_t msg;
  uint8_t buf[MAVLINK_MAX_PACKET_LEN];
  uint16_t len;

  mavlink_msg_param_value_pack(
    SYS_ID, COMP_ID, &msg,
    "", 0.0, MAV_PARAM_TYPE_INT8, 0, 0
  );

  len = mavlink_msg_to_send_buffer(buf, &msg);
  Serial.write(buf, len);
  debugBuffer += "Sent PARAM\n";
}

// Function to send MAVLink SET_MODE message
void send_set_mode(uint8_t base_mode, uint32_t custom_mode) {
  mavlink_message_t msg;
  uint8_t buf[MAVLINK_MAX_PACKET_LEN];
  uint16_t len;

  mavlink_msg_set_mode_pack(
    SYS_ID, COMP_ID, &msg,
    SYS_ID, base_mode, custom_mode
  );

  len = mavlink_msg_to_send_buffer(buf, &msg);
  Serial.write(buf, len);
  debugBuffer += "Sent MODE\n";
}

// Function to send MAVLink POSITION_TARGET_GLOBAL_INT message
void send_position_target(double lat, double lon, double alt) {
  mavlink_message_t msg;
  uint8_t buf[MAVLINK_MAX_PACKET_LEN];
  uint16_t len;

  mavlink_msg_set_position_target_global_int_pack(
    SYS_ID, COMP_ID, &msg,
    millis(), SYS_ID, COMP_ID, MAV_FRAME_GLOBAL_RELATIVE_ALT_INT, 0b0000111111111000,
    (int32_t)(lat * 1e7), (int32_t)(lon * 1e7), (float)alt, 0, 0, 0, 0, 0, 0, 0, 0
  );

  len = mavlink_msg_to_send_buffer(buf, &msg);
  Serial.write(buf, len);
  debugBuffer += "Sent POS\n";
}

// Placeholder for auto PID tuning
void auto_pid_tune() {
  pid_p += 0.05;
  pid_i += 0.01;
  pid_d += 0.005;
  debugBuffer += "PID: P=" + String(pid_p) + ", I=" + String(pid_i) + ", D=" + String(pid_d) + "\n";
}

// Function to activate RTH
void activate_rth() {
  send_set_mode(MAV_MODE_FLAG_SAFETY_ARMED, 0);
  send_position_target(home_lat, home_lon, home_alt);
  rth_active = true;
  debugBuffer += "RTH active\n";
}

// Function to activate position hold
void activate_position_hold() {
  target_lat = current_lat;
  target_lon = current_lon;
  position_hold = true;
  debugBuffer += "POS hold\n";
}

// Function to activate altitude hold
void activate_altitude_hold() {
  target_alt = current_alt;
  altitude_hold = true;
  debugBuffer += "ALT hold\n";
}

void setup() {
  // USB-C serial for MAVLink
  Serial.begin(57600);
  // GPS serial for u-blox
  gpsSerial.begin(9600, SERIAL_8N1, 16, 17);

  while (!Serial) {
    delay(10);
  }
  debugBuffer += "Started\n";
}

void loop() {
  // Read GPS data
  static unsigned long last_gps_check = 0;
  while (gpsSerial.available() > 0) {
    char c = gpsSerial.read();
    if (gps.encode(c)) {
      if (gps.location.isValid() && gps.altitude.isValid()) {
        current_lat = gps.location.lat();
        current_lon = gps.location.lng();
        current_alt = gps.altitude.meters();
        uint8_t fix_type = gps.satellites.isValid() && gps.satellites.value() >= 4 ? 3 : 2;
        uint8_t satellites = gps.satellites.isValid() ? gps.satellites.value() : 0;

        if (!home_set) {
          home_lat = current_lat;
          home_lon = current_lon;
          home_alt = current_alt;
          home_set = true;
          debugBuffer += "Home: Lat=" + String(home_lat, 6) + ", Lon=" + String(home_lon, 6) + "\n";
        }

        send_gps_raw_int(current_lat, current_lon, current_alt, fix_type, satellites);

        if (rth_active) {
          send_position_target(home_lat, home_lon, home_alt);
        } else if (position_hold) {
          send_position_target(target_lat, target_lon, current_alt);
        } else if (altitude_hold) {
          send_position_target(current_lat, current_lon, target_alt);
        }

        static unsigned long last_tune = 0;
        if (millis() - last_tune >= 10000) {
          auto_pid_tune();
          last_tune = millis();
        }
      }
    }
  }

  // Check for GPS timeout
  if (millis() - last_gps_check >= 1000) {
    if (gpsSerial.available() <= 0) {
      debugBuffer += "No GPS\n";
    }
    last_gps_check = millis();
  }

  // Handle incoming MAVLink messages
  while (Serial.available() > 0) {
    mavlink_message_t msg;
    mavlink_status_t status;

    if (mavlink_parse_char(MAVLINK_COMM_0, Serial.read(), &msg, &status)) {
      debugBuffer += "Rx ID: " + String(msg.msgid) + "\n";
      if (msg.msgid == MAVLINK_MSG_ID_PARAM_REQUEST_LIST) {
        send_param_response();
      }
      if (msg.msgid == MAVLINK_MSG_ID_COMMAND_LONG) {
        mavlink_command_long_t cmd;
        mavlink_msg_command_long_decode(&msg, &cmd);
        if (cmd.command == MAV_CMD_NAV_RETURN_TO_LAUNCH) {
          activate_rth();
        } else if (cmd.command == MAV_CMD_DO_SET_MODE && cmd.param1 == MAV_MODE_GUIDED) {
          activate_position_hold();
          activate_altitude_hold();
        }
      }
    }
  }

  // Send messages every 0.5 seconds
  static unsigned long last_heartbeat = 0;
  if (millis() - last_heartbeat >= 500) {
    send_heartbeat();
    send_system_time();
    send_param_response();
    if (debugBuffer.length() > 0) {
      Serial.print(debugBuffer);
      debugBuffer = "";
    }
    last_heartbeat = millis();
  }

  delay(50);
}