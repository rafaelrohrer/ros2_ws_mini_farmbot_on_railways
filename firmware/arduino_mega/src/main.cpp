#include <Arduino.h>
#include <AccelStepper.h>
#include <stdlib.h>
#include <string.h>

#include "command_protocol.hpp"
#include "pin_config.hpp"

// Serielles Protokoll zum ROS-2-Hardware-Plugin (eine Zeile pro Befehl, Abschluss mit '\n'):
//   PING                            -> PONG
//   STATUS                          -> STATE <x> <y> <z> <HOMING|MOVING|IDLE|ERROR>
//   STOP                            -> ACK STOP (alle Motoren bremsen ab)
//   MOVE <x> <y> <z> <speed> [id]   -> ACK MOVE <id>, nach Ankunft DONE MOVE <id>
//   HOME                            -> ACK HOME, Kalibrierung von Z und Y, danach READY <version>
//   LIMITS                          -> LIMITS YL=<0|1> YR=<0|1> ZT=<0|1> ZB=<0|1>  (1 = ausgeloest)
// Spontane Meldungen:
//   SPAN <Achse> <Schritte>         bei der Kalibrierung gemessener Fahrweg zwischen den Schaltern
//   READY <version>                 Kalibrierung abgeschlossen, Fahrbefehle moeglich
//   LIMIT <Schalter> measured=<alt> set=<neu>   Endschalter im Betrieb ausgeloest, Position neu gesetzt
//   ERROR <Code>                    Fehler (z.B. HOMING_FAILED_REFERENCE_Z)
// Positionen in Schritten, Geschwindigkeit in Schritten pro Sekunde.
//
// Kalibrierung beim Start, je Achse die ganze Strecke: zuerst Z (unten -> oben), dann Y
// (rechts -> links).
//   1. Fahrt zum Gegenschalter (Z unten, Y rechts).
//   2. Fahrt zum Referenzschalter (Z oben, Y links); der Weg dazwischen ist der gemessene Fahrweg.
//   3. Langsam zurueck, bis der Referenzschalter freigibt: Das ist der Nullpunkt.
// Danach steht Z oben und Y links. X = Position beim Start (keine Endschalter, Raeder).
// Der UNO startet neu, sobald ROS den seriellen Port oeffnet -> die Kalibrierung laeuft bei jedem
// Start von ROS.
namespace
{
using namespace mini_farmbot_pins;
namespace proto = mini_farmbot_protocol;

// ------------------------------------------------------------------ Endschalter (entprellt)
struct LimitSwitch
{
  const char * name;
  uint8_t pin;
  bool active;               // entprellter Zustand: true = ausgeloest
  bool raw;                  // letzter Rohwert
  unsigned long changed_ms;  // Zeitpunkt der letzten Rohwert-Aenderung
};

LimitSwitch y_left{"Y_LEFT", Y_LEFT_LIMIT, false, false, 0};
LimitSwitch y_right{"Y_RIGHT", Y_RIGHT_LIMIT, false, false, 0};
LimitSwitch z_top{"Z_TOP", Z_TOP_LIMIT, false, false, 0};
LimitSwitch z_bottom{"Z_BOTTOM", Z_BOTTOM_LIMIT, false, false, 0};
LimitSwitch * const switches[] = {&y_left, &y_right, &z_top, &z_bottom};

bool read_switch_raw(const LimitSwitch & sw)
{
  const int value = digitalRead(sw.pin);
  return LIMIT_ACTIVE_HIGH ? value == HIGH : value == LOW;
}

void update_switches()
{
  const unsigned long now = millis();
  for (LimitSwitch * sw : switches) {
    const bool raw = read_switch_raw(*sw);
    if (raw != sw->raw) {
      sw->raw = raw;
      sw->changed_ms = now;
    } else if (raw != sw->active && now - sw->changed_ms >= proto::LIMIT_DEBOUNCE_MS) {
      sw->active = raw;
    }
  }
}

// ------------------------------------------------------------------ Motoren und Achsen
AccelStepper x1_motor(AccelStepper::DRIVER, X1_STEP, X1_DIRECTION);
AccelStepper x2_motor(AccelStepper::DRIVER, X2_STEP, X2_DIRECTION);
AccelStepper y_motor(AccelStepper::DRIVER, Y_STEP, Y_DIRECTION);
AccelStepper z_motor(AccelStepper::DRIVER, Z_STEP, Z_DIRECTION);

// Alle Motoren. X2 ist Folger von X1: Er erhaelt immer dieselben Befehle wie X1 und laeuft
// dadurch schrittsynchron; die gespiegelte Montage gleicht setPinsInverted() in setup() aus.
AccelStepper * const motors[] = {&x1_motor, &x2_motor, &y_motor, &z_motor};
constexpr uint8_t MOTOR_COUNT = sizeof(motors) / sizeof(motors[0]);
constexpr uint8_t AXIS_COUNT = 3;  // X, Y, Z im Protokoll

// Achse mit Endschaltern: Referenzschalter (Nullpunkt) und Gegenschalter (Sicherheit).
struct SwitchedAxis
{
  const char * name;
  AccelStepper * motor;
  LimitSwitch * reference;
  LimitSwitch * opposite;
  int8_t homing_direction;   // Richtung zum Referenzschalter in Schritten (+1 / -1)
  long nominal_distance;     // erwarteter Fahrweg zwischen den Schaltern (Konfiguration) [Schritte]
  float homing_speed;
  long switch_distance;      // gemessener Fahrweg zwischen den Ausloesepunkten [Schritte]
  long reference_trigger;    // Ausloesepunkt Referenzschalter (relativ zum Nullpunkt)
  long opposite_trigger;     // Ausloesepunkt Gegenschalter (relativ zum Nullpunkt)
};

// Y: positiv = rechts, Referenz links  -> Referenz in negativer Richtung.
// Z: positiv = oben,   Referenz oben   -> Referenz in positiver Richtung.
SwitchedAxis y_axis{"Y", &y_motor, &y_left, &y_right, -1, proto::Y_SWITCH_DISTANCE_STEPS,
  proto::HOMING_SPEED_Y, proto::Y_SWITCH_DISTANCE_STEPS, 0, 0};
SwitchedAxis z_axis{"Z", &z_motor, &z_top, &z_bottom, +1, proto::Z_SWITCH_DISTANCE_STEPS,
  proto::HOMING_SPEED_Z, proto::Z_SWITCH_DISTANCE_STEPS, 0, 0};
// Reihenfolge der Kalibrierung: zuerst Z, sie endet oben (Werkzeug hoch). Danach faehrt Y die ganze
// Breite ab, ohne mit dem abgesenkten Arm anzustossen.
SwitchedAxis * const homing_order[] = {&z_axis, &y_axis};
SwitchedAxis * const switched_axes[] = {&y_axis, &z_axis};
constexpr uint8_t HOMING_AXIS_COUNT = sizeof(homing_order) / sizeof(homing_order[0]);

// ------------------------------------------------------------------ Zustand
enum class Mode : uint8_t { HOMING, READY, FAULT };
enum class HomingStep : uint8_t { TO_OPPOSITE, TO_REFERENCE, RELEASE };

Mode mode = Mode::HOMING;
HomingStep homing_step = HomingStep::TO_OPPOSITE;
uint8_t homing_index = 0;
long homing_trigger_position = 0;   // Ausloesepunkt Referenzschalter (temporaere Koordinate)
bool reference_was_free = false;    // Referenzschalter war waehrend der Fahrt zum Gegenschalter frei

char command_line[proto::MAX_LINE_LENGTH];
unsigned int command_length = 0;
unsigned long last_status_time = 0;
long active_command_id = 0;
bool move_active = false;
bool was_busy = false;

bool motors_busy()
{
  for (AccelStepper * motor : motors) {
    if (motor->distanceToGo() != 0) {
      return true;
    }
  }
  return false;
}

const char * current_state_name()
{
  switch (mode) {
    case Mode::HOMING: return "HOMING";
    case Mode::FAULT: return "ERROR";
    default: return motors_busy() ? "MOVING" : "IDLE";
  }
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

// Sofortiger Halt ohne Bremsrampe: setCurrentPosition() setzt Geschwindigkeit und Restweg auf 0.
void hard_stop(AccelStepper & motor)
{
  motor.setCurrentPosition(motor.currentPosition());
}

void hard_stop_all()
{
  for (AccelStepper * motor : motors) {
    hard_stop(*motor);
  }
  move_active = false;
}

// ------------------------------------------------------------------ Kalibrierung (Homing)
void enter_fault(const char * code, const char * axis_name)
{
  hard_stop_all();
  mode = Mode::FAULT;
  Serial.print("ERROR ");
  Serial.print(code);
  Serial.println(axis_name);
}

// Schritt 1: weg vom Referenzschalter, zum Gegenschalter (Z nach unten, Y nach rechts).
void start_seek(SwitchedAxis & axis)
{
  axis.motor->setCurrentPosition(0);  // temporaere Koordinate fuer die Suchfahrt
  axis.motor->setMaxSpeed(proto::MAX_SPEED_STEPS_PER_SECOND);
  axis.motor->setSpeed(-axis.homing_direction * axis.homing_speed);
  reference_was_free = !axis.reference->active;
  homing_step = HomingStep::TO_OPPOSITE;
}

long max_search_steps(const SwitchedAxis & axis)
{
  return axis.nominal_distance * (100L + proto::HOMING_SEARCH_MARGIN_PERCENT) / 100L;
}

void begin_homing()
{
  hard_stop_all();
  mode = Mode::HOMING;
  homing_index = 0;
  start_seek(*homing_order[0]);
  Serial.println("HOMING START");
}

void finish_homing()
{
  mode = Mode::READY;
  for (AccelStepper * motor : motors) {
    motor->setMaxSpeed(proto::MAX_SPEED_STEPS_PER_SECOND);
  }
  // Zuerst die gueltige Position melden, dann READY: Das ROS-Plugin uebernimmt beim READY die
  // zuletzt gemeldete Position als Startwert.
  print_positions("IDLE");
  Serial.print("READY ");
  Serial.println(MINI_FARMBOT_PROTOCOL_VERSION);
}

void run_homing()
{
  SwitchedAxis & axis = *homing_order[homing_index];
  AccelStepper & motor = *axis.motor;

  if (homing_step == HomingStep::TO_OPPOSITE) {
    if (axis.opposite->active) {
      // Gegenschalter erreicht: Ab hier wird der Weg bis zum Referenzschalter gemessen.
      hard_stop(motor);
      motor.setCurrentPosition(0);  // 0 = Ausloesepunkt Gegenschalter (temporaer)
      motor.setSpeed(axis.homing_direction * axis.homing_speed);
      homing_step = HomingStep::TO_REFERENCE;
      return;
    }
    if (axis.reference->active) {
      if (reference_was_free) {
        // Referenzschalter statt Gegenschalter: Drehrichtung falsch oder Schalter vertauscht
        enter_fault("HOMING_WRONG_DIRECTION_", axis.name);
        return;
      }
      if (labs(motor.currentPosition()) > proto::HOMING_MAX_RELEASE_STEPS) {
        enter_fault("HOMING_SWITCH_STUCK_", axis.name);  // Start auf dem Schalter, gibt nicht frei
        return;
      }
    } else {
      reference_was_free = true;
    }
    if (labs(motor.currentPosition()) > max_search_steps(axis)) {
      enter_fault("HOMING_FAILED_OPPOSITE_", axis.name);  // Gegenschalter nicht gefunden
      return;
    }
    motor.runSpeed();
    return;
  }

  if (homing_step == HomingStep::TO_REFERENCE) {
    if (axis.reference->active) {
      hard_stop(motor);
      homing_trigger_position = motor.currentPosition();
      motor.setSpeed(-axis.homing_direction * proto::HOMING_RELEASE_SPEED);
      homing_step = HomingStep::RELEASE;
      return;
    }
    if (axis.opposite->active && labs(motor.currentPosition()) > proto::HOMING_MAX_RELEASE_STEPS) {
      enter_fault("HOMING_SWITCH_STUCK_", axis.name);  // Gegenschalter gibt nicht frei
      return;
    }
    if (labs(motor.currentPosition()) > max_search_steps(axis)) {
      enter_fault("HOMING_FAILED_REFERENCE_", axis.name);  // Referenzschalter nicht gefunden
      return;
    }
    motor.runSpeed();
    return;
  }

  // RELEASE: langsam zurueck, bis der Referenzschalter wieder freigibt
  if (!axis.reference->active) {
    const long measured_span = labs(homing_trigger_position);
    if (measured_span * 100L < axis.nominal_distance * proto::HOMING_MIN_SPAN_PERCENT) {
      // Viel zu kurz: z.B. Schalter prellt oder beide Schalter an einer Stelle
      enter_fault("HOMING_SPAN_TOO_SHORT_", axis.name);
      return;
    }
    const long release_position = motor.currentPosition();
    motor.setCurrentPosition(0);  // Nullpunkt der Achse
    axis.switch_distance = measured_span;
    axis.reference_trigger = homing_trigger_position - release_position;
    axis.opposite_trigger = -release_position;  // Gegenschalter lag bei temporaer 0
    Serial.print("SPAN ");
    Serial.print(axis.name);
    Serial.print(' ');
    Serial.println(measured_span);
    homing_index++;
    if (homing_index < HOMING_AXIS_COUNT) {
      start_seek(*homing_order[homing_index]);
    } else {
      finish_homing();
    }
    return;
  }
  if (labs(motor.currentPosition() - homing_trigger_position) > proto::HOMING_MAX_RELEASE_STEPS) {
    enter_fault("HOMING_SWITCH_STUCK_", axis.name);  // klemmt oder Kabelbruch (NC)
    return;
  }
  motor.runSpeed();
}

// ------------------------------------------------------------------ Endschalter im Betrieb
long axis_min(const SwitchedAxis & axis)
{
  return min(axis.reference_trigger, axis.opposite_trigger);
}

long axis_max(const SwitchedAxis & axis)
{
  return max(axis.reference_trigger, axis.opposite_trigger);
}

// Ziel begrenzen: nie weiter als knapp ueber die Schalter hinaus, und nicht weiter in Richtung
// eines gerade betaetigten Schalters.
long limit_target(const SwitchedAxis & axis, long target)
{
  const long overtravel = axis.switch_distance * proto::SWITCH_OVERTRAVEL_PERCENT / 100L;
  target = constrain(target, axis_min(axis) - overtravel, axis_max(axis) + overtravel);
  const long current = axis.motor->currentPosition();
  const int8_t to_reference = axis.homing_direction;
  if (axis.reference->active && (target - current) * to_reference > 0) {
    target = current;
  }
  if (axis.opposite->active && (target - current) * -to_reference > 0) {
    target = current;
  }
  return target;
}

void on_limit_hit(SwitchedAxis & axis, const LimitSwitch & sw, long new_position)
{
  const long measured = axis.motor->currentPosition();
  axis.motor->setCurrentPosition(new_position);  // sofort stoppen und Position neu bestimmen
  Serial.print("LIMIT ");
  Serial.print(sw.name);
  Serial.print(" measured=");
  Serial.print(measured);
  Serial.print(" set=");
  Serial.println(new_position);
  print_positions(current_state_name());
}

void check_limits_during_operation()
{
  for (SwitchedAxis * axis : switched_axes) {
    const long to_go = axis->motor->distanceToGo();
    if (to_go == 0) {
      continue;
    }
    const int8_t direction = to_go > 0 ? 1 : -1;
    if (axis->reference->active && direction == axis->homing_direction) {
      on_limit_hit(*axis, *axis->reference, axis->reference_trigger);
    } else if (axis->opposite->active && direction == -axis->homing_direction) {
      on_limit_hit(*axis, *axis->opposite, axis->opposite_trigger);
    }
  }
}

// ------------------------------------------------------------------ Befehle
void handle_move(char * first_token)
{
  if (mode == Mode::HOMING) {
    Serial.println("ERROR BUSY_HOMING");
    return;
  }
  if (mode == Mode::FAULT) {
    Serial.println("ERROR NOT_HOMED");
    return;
  }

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
  if (speed > proto::MAX_SPEED_STEPS_PER_SECOND) {
    speed = proto::MAX_SPEED_STEPS_PER_SECOND;
  }

  token = strtok(nullptr, " ");
  active_command_id = token == nullptr ? 0 : atol(token);

  for (AccelStepper * motor : motors) {
    motor->setMaxSpeed(speed);
  }
  x1_motor.moveTo(targets[0]);
  x2_motor.moveTo(targets[0]);
  y_motor.moveTo(limit_target(y_axis, targets[1]));
  z_motor.moveTo(limit_target(z_axis, targets[2]));

  move_active = true;
  Serial.print("ACK MOVE ");
  Serial.println(active_command_id);
}

void print_limits()
{
  Serial.print("LIMITS YL=");
  Serial.print(y_left.active ? 1 : 0);
  Serial.print(" YR=");
  Serial.print(y_right.active ? 1 : 0);
  Serial.print(" ZT=");
  Serial.print(z_top.active ? 1 : 0);
  Serial.print(" ZB=");
  Serial.println(z_bottom.active ? 1 : 0);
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
  } else if (strcmp(operation, "LIMITS") == 0) {
    print_limits();
  } else if (strcmp(operation, "STOP") == 0) {
    if (mode == Mode::HOMING) {
      enter_fault("HOMING_ABORTED", "");
    } else {
      for (AccelStepper * motor : motors) {
        motor->stop();
      }
      move_active = false;
    }
    Serial.println("ACK STOP");
  } else if (strcmp(operation, "HOME") == 0) {
    Serial.println("ACK HOME");
    begin_homing();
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

    if (command_length + 1 < proto::MAX_LINE_LENGTH) {
      command_line[command_length++] = character;
    } else {
      command_length = 0;
      Serial.println("ERROR COMMAND_TOO_LONG");
    }
  }
}

void run_motors()
{
  check_limits_during_operation();
  for (AccelStepper * motor : motors) {
    motor->run();
  }

  if (move_active && !motors_busy()) {
    move_active = false;
    Serial.print("DONE MOVE ");
    Serial.println(active_command_id);
  }
}

// Meldet die Position periodisch, solange sich etwas bewegt (Kalibrierung, Fahrt, Abbremsen nach
// STOP), und genau einmal beim Stillstand. Ohne diese letzte Meldung bliebe in ROS die Position der
// letzten periodischen Meldung stehen, also bis zu STATUS_INTERVAL_MS vor dem tatsaechlichen Ziel.
void publish_status()
{
  const bool busy = mode == Mode::HOMING || motors_busy();
  if (busy) {
    const unsigned long now = millis();
    if (now - last_status_time >= proto::STATUS_INTERVAL_MS) {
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
  for (LimitSwitch * sw : switches) {
    pinMode(sw->pin, INPUT);  // externe Widerstaende, kein interner Pull-up
  }
  delay(proto::LIMIT_DEBOUNCE_MS);
  for (LimitSwitch * sw : switches) {
    sw->raw = read_switch_raw(*sw);
    sw->active = sw->raw;
    sw->changed_ms = millis();
  }

  for (AccelStepper * motor : motors) {
    motor->setMinPulseWidth(STEP_PULSE_WIDTH_US);
    motor->setMaxSpeed(proto::MAX_SPEED_STEPS_PER_SECOND);
    motor->setAcceleration(proto::DEFAULT_ACCELERATION_STEPS_PER_SECOND_SQUARED);
  }
  // Drehrichtungen an das Robotermodell anpassen; STEP und ENA bleiben unveraendert.
  x2_motor.setPinsInverted(X2_DIRECTION_INVERTED, false, false);
  y_motor.setPinsInverted(Y_DIRECTION_INVERTED, false, false);
  z_motor.setPinsInverted(Z_DIRECTION_INVERTED, false, false);

  Serial.begin(proto::SERIAL_BAUD_RATE);
  // X: aktuelle Position = 0 (AccelStepper startet bei 0). Y und Z werden kalibriert.
  begin_homing();
}

void loop()
{
  update_switches();
  read_serial_commands();
  if (mode == Mode::HOMING) {
    run_homing();
  } else if (mode == Mode::READY) {
    run_motors();
  }
  publish_status();
}
