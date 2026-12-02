#include <Arduino.h>
#include <AccelStepper.h>
#include <stdlib.h>
#include <string.h>

#include "command_protocol.hpp"
#include "pin_config.hpp"

// Serielles Protokoll zum ROS-2-Hardware-Plugin (eine Zeile pro Befehl, Abschluss mit '\n'):
//   PING                            -> PONG
//   STATUS                          -> STATE <x> <y> <z> <MOVING|IDLE>
//   STOP                            -> ACK STOP (alle Motoren bremsen ab)
//   MOVE <x> <y> <z> <speed> [id]   -> ACK MOVE <id>, nach Ankunft DONE MOVE <id>
// Positionen in Schritten, Geschwindigkeit in Schritten pro Sekunde.
//
// Nullpunkt: Es gibt keine Endschalter. Die Position beim Start gilt als 0. Der UNO startet neu,
// sobald ROS den seriellen Port oeffnet; der Roboter muss deshalb vor dem Start von ROS in seiner
// Nullposition stehen.
namespace
{
using namespace mini_farmbot_pins;

AccelStepper x1_motor(AccelStepper::DRIVER, X1_STEP, X1_DIRECTION);
AccelStepper x2_motor(AccelStepper::DRIVER, X2_STEP, X2_DIRECTION);
AccelStepper y_motor(AccelStepper::DRIVER, Y_STEP, Y_DIRECTION);
AccelStepper z_motor(AccelStepper::DRIVER, Z_STEP, Z_DIRECTION);

// Alle Motoren. X2 ist Folger von X1: Er erhaelt immer dieselben Befehle wie X1 und laeuft
// dadurch schrittsynchron; die gespiegelte Montage gleicht setPinsInverted() in setup() aus.
AccelStepper * const motors[] = {&x1_motor, &x2_motor, &y_motor, &z_motor};
constexpr uint8_t MOTOR_COUNT = sizeof(motors) / sizeof(motors[0]);
constexpr uint8_t AXIS_COUNT = 3;  // X, Y, Z im Protokoll

char command_line[mini_farmbot_protocol::MAX_LINE_LENGTH];
unsigned int command_length = 0;
unsigned long last_status_time = 0;
long active_command_id = 0;
bool move_active = false;
bool was_busy = false;

bool motors_busy()
{
  for (uint8_t index = 0; index < MOTOR_COUNT; ++index) {
    if (motors[index]->distanceToGo() != 0) {
      return true;
    }
  }
  return false;
}

const char * current_state_name()
{
  return motors_busy() ? "MOVING" : "IDLE";
}

void print_positions(const char * state)
{
  // X wird ueber X1 gemeldet; X2 hat durch die Kopplung dieselbe Schrittzahl.
  Serial.print("STATE ");
  Serial.print(x1_motor.currentPosition());
  Serial.print(' ');
  Serial.print(y_motor.currentPosition());
  Serial.print(' ');
  Serial.print(z_motor.currentPosition());
  Serial.print(' ');
  Serial.println(state);
}

void stop_all_motors()
{
  for (uint8_t index = 0; index < MOTOR_COUNT; ++index) {
    motors[index]->stop();
  }
  move_active = false;
}

void handle_move(char * first_token)
{
  long targets[AXIS_COUNT];
  char * token = first_token;
  for (uint8_t index = 0; index < AXIS_COUNT; ++index) {
    if (token == nullptr) {
      Serial.println("ERROR INVALID_MOVE");
      return;
    }
    targets[index] = atol(token);
    token = strtok(nullptr, " ");
  }

  if (token == nullptr) {
    Serial.println("ERROR INVALID_MOVE");
    return;
  }
  float speed = atof(token);
  if (speed <= 0.0F) {
    Serial.println("ERROR INVALID_SPEED");
    return;
  }
  if (speed > mini_farmbot_protocol::MAX_SPEED_STEPS_PER_SECOND) {
    speed = mini_farmbot_protocol::MAX_SPEED_STEPS_PER_SECOND;
  }

  token = strtok(nullptr, " ");
  active_command_id = token == nullptr ? 0 : atol(token);

  for (uint8_t index = 0; index < MOTOR_COUNT; ++index) {
    motors[index]->setMaxSpeed(speed);
  }
  x1_motor.moveTo(targets[0]);
  x2_motor.moveTo(targets[0]);
  y_motor.moveTo(targets[1]);
  z_motor.moveTo(targets[2]);

  move_active = true;
  Serial.print("ACK MOVE ");
  Serial.println(active_command_id);
}

void handle_command(char * command)
{
  char * operation = strtok(command, " ");
  if (operation == nullptr) {
    return;
  }

  if (strcmp(operation, "PING") == 0) {
    Serial.println("PONG");
  } else if (strcmp(operation, "STATUS") == 0) {
    print_positions(current_state_name());
  } else if (strcmp(operation, "STOP") == 0) {
    stop_all_motors();
    Serial.println("ACK STOP");
  } else if (strcmp(operation, "MOVE") == 0) {
    handle_move(strtok(nullptr, " "));
  } else {
    Serial.println("ERROR UNKNOWN_COMMAND");
  }
}

void read_serial_commands()
{
  while (Serial.available() > 0) {
    const char character = static_cast<char>(Serial.read());
    if (character == '\n' || character == '\r') {
      if (command_length > 0) {
        command_line[command_length] = '\0';
        handle_command(command_line);
        command_length = 0;
      }
      continue;
    }

    if (command_length + 1 < mini_farmbot_protocol::MAX_LINE_LENGTH) {
      command_line[command_length++] = character;
    } else {
      command_length = 0;
      Serial.println("ERROR COMMAND_TOO_LONG");
    }
  }
}

void run_motors()
{
  for (uint8_t index = 0; index < MOTOR_COUNT; ++index) {
    motors[index]->run();
  }

  if (move_active && !motors_busy()) {
    move_active = false;
    Serial.print("DONE MOVE ");
    Serial.println(active_command_id);
  }
}

// Meldet die Position periodisch, solange sich etwas bewegt (auch beim Abbremsen nach STOP),
// und genau einmal beim Stillstand. Ohne diese letzte Meldung bliebe in ROS die Position der
// letzten periodischen Meldung stehen, also bis zu STATUS_INTERVAL_MS vor dem tatsaechlichen Ziel.
void publish_status()
{
  const bool busy = motors_busy();
  if (busy) {
    const unsigned long now = millis();
    if (now - last_status_time >= mini_farmbot_protocol::STATUS_INTERVAL_MS) {
      last_status_time = now;
      print_positions(current_state_name());
    }
  } else if (was_busy) {
    print_positions(current_state_name());
  }
  was_busy = busy;
}
}  // namespace

void setup()
{
  for (uint8_t index = 0; index < MOTOR_COUNT; ++index) {
    motors[index]->setMinPulseWidth(STEP_PULSE_WIDTH_US);
    motors[index]->setAcceleration(
      mini_farmbot_protocol::DEFAULT_ACCELERATION_STEPS_PER_SECOND_SQUARED);
  }
  // Richtung von X2 umkehren (gespiegelte Montage); STEP und ENA bleiben unveraendert.
  x2_motor.setPinsInverted(X2_DIRECTION_INVERTED, false, false);

  Serial.begin(mini_farmbot_protocol::SERIAL_BAUD_RATE);
  Serial.println("READY 1");
}

void loop()
{
  read_serial_commands();
  run_motors();
  publish_status();
}
