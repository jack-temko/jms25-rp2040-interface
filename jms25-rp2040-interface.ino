#include <Adafruit_MCP2515.h>

// Configurable Parameters
#define NODE_ADDRESS 0x06
#define CAN_BAUDRATE 500000

// AMK CAN IDs
#define AMK_ACTUAL_VALUES_1 0x180
#define AMK_ACTUAL_VALUES_2 0x280
#define AMK_SETPOINTS       0x180

// Global Variables
int16_t target_velocity = 0;
int16_t torque_limit_pos = 0;
int16_t torque_limit_neg = 0;

// Control word flags
bool ctrl_enable_inverter = false;
bool ctrl_enable_hv = false;
bool ctrl_enable_dry_run = false;
bool ctrl_enable_op = false;
bool ctrl_reset_error = false;

Adafruit_MCP2515 CAN(PIN_CAN_CS);

void setup() {
  Serial.begin(115200);
  while (!Serial);

  if (!CAN.begin(CAN_BAUDRATE)) {
    Serial.println("Starting CAN failed!");
    while (1);
  }
  Serial.println("CAN initialized");
}

void loop() {
  // Check for serial input
  if (Serial.available()) {
    String command = Serial.readStringUntil('\n');
    parse_serial_command(command);
  }

  // Check for CAN messages
  while (CAN.available()) {
    int packet_size = CAN.parsePacket();
    if (packet_size) {
      long id = CAN.packetId();
      if (id == AMK_ACTUAL_VALUES_1 + NODE_ADDRESS) {
        read_actual_values_1();
      } else if (id == AMK_ACTUAL_VALUES_2 + NODE_ADDRESS) {
        read_actual_values_2();
      }
    }
  }

  // Send setpoints
  send_setpoints();
  delay(10);
}

// =========================
// CAN Communication
// =========================
void read_actual_values_1() {
  int16_t act_velocity = (CAN.read() | (CAN.read() << 8));
  int16_t act_torque = (CAN.read() | (CAN.read() << 8));
  int16_t act_current = (CAN.read() | (CAN.read() << 8));
  int16_t act_voltage = (CAN.read() | (CAN.read() << 8));

  Serial.print("Velocity: "); Serial.print(act_velocity);
  Serial.print("  Torque: "); Serial.print(act_torque);
  Serial.print(" Current: "); Serial.print(act_current);
  Serial.print(" Voltage: "); Serial.println(act_voltage);
}

void read_actual_values_2() {
  int16_t motor_temp = (CAN.read() | (CAN.read() << 8));
  int16_t inverter_temp = (CAN.read() | (CAN.read() << 8));
  int16_t error_info = (CAN.read() | (CAN.read() << 8));
  int16_t reserved = (CAN.read() | (CAN.read() << 8));

  Serial.print("   Motor Temp: "); Serial.print(motor_temp);
  Serial.print("Inverter Temp: "); Serial.print(inverter_temp);
  Serial.print("   Error Info: "); Serial.println(error_info);
}

void send_setpoints() {
  uint16_t control_word = 0;
  if (ctrl_enable_inverter) control_word |= (1 << 0);
  if (ctrl_enable_hv)       control_word |= (1 << 1);
  if (ctrl_enable_dry_run)  control_word |= (1 << 2);
  if (ctrl_enable_op)       control_word |= (1 << 3);
  if (ctrl_reset_error)     control_word |= (1 << 7);

  CAN.beginPacket(AMK_SETPOINTS + NODE_ADDRESS);
  CAN.write(control_word & 0xFF);
  CAN.write((control_word >> 8) & 0xFF);
  CAN.write(target_velocity & 0xFF);
  CAN.write((target_velocity >> 8) & 0xFF);
  CAN.write(torque_limit_pos & 0xFF);
  CAN.write((torque_limit_pos >> 8) & 0xFF);
  CAN.write(torque_limit_neg & 0xFF);
  CAN.write((torque_limit_neg >> 8) & 0xFF);
  CAN.endPacket();
}

void parse_serial_command(String command) {
  command.trim();
  if (command.startsWith("velocity")) {
    target_velocity = command.substring(9).toInt();
    Serial.print("Set velocity to "); Serial.println(target_velocity);
  } else if (command.startsWith("torque_pos")) {
    torque_limit_pos = command.substring(11).toInt();
    Serial.print("Set torque_pos to "); Serial.println(torque_limit_pos);
  } else if (command.startsWith("torque_neg")) {
    torque_limit_neg = command.substring(11).toInt();
    Serial.print("Set torque_neg to "); Serial.println(torque_limit_neg);
  } else if (command.startsWith("enable_inverter")) {
    ctrl_enable_inverter = command.substring(15).toInt() == 1;
    Serial.print("Enable Inverter = "); Serial.println(ctrl_enable_inverter);
  } else if (command.startsWith("enable_hv")) {
    ctrl_enable_hv = command.substring(10).toInt() == 1;
    Serial.print("Enable HV = "); Serial.println(ctrl_enable_hv);
  } else if (command.startsWith("enable_dry_run")) {
    ctrl_enable_dry_run = command.substring(15).toInt() == 1;
    Serial.print("Enable Dry Run = "); Serial.println(ctrl_enable_dry_run);
  } else if (command.startsWith("enable_op")) {
    ctrl_enable_op = command.substring(10).toInt() == 1;
    Serial.print("Enable Operation = "); Serial.println(ctrl_enable_op);
  } else if (command.startsWith("reset_error")) {
    ctrl_reset_error = command.substring(11).toInt() == 1;
    Serial.print("Reset Error = "); Serial.println(ctrl_reset_error);
  } else {
    Serial.println("Unknown command");
  }
}
