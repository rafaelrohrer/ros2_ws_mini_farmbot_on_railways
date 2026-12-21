#include "mini_farmbot_hardware/mini_farmbot_system.hpp"

#include <cerrno>
#include <chrono>
#include <cmath>
#include <fcntl.h>
#include <thread>
#include <sstream>
#include <stdexcept>
#include <termios.h>
#include <unistd.h>
#include <utility>

#include "hardware_interface/types/hardware_interface_type_values.hpp"
#include "pluginlib/class_list_macros.hpp"

namespace mini_farmbot_hardware
{

hardware_interface::CallbackReturn MiniFarmbotSystem::on_init(
  const hardware_interface::HardwareInfo & info)
{
  if (hardware_interface::SystemInterface::on_init(info) !=
    hardware_interface::CallbackReturn::SUCCESS)
  {
    return hardware_interface::CallbackReturn::ERROR;
  }

  positions_.assign(info.joints.size(), 0.0);
  commands_.assign(info.joints.size(), 0.0);

  const auto device = info.hardware_parameters.find("device");
  if (device != info.hardware_parameters.end()) {
    device_ = device->second;
  } else {
    device_ = "/dev/ttyACM0";
  }

  const auto baud_rate = info.hardware_parameters.find("baud_rate");
  if (baud_rate != info.hardware_parameters.end()) {
    baud_rate_ = std::stoi(baud_rate->second);
  }

  const char * step_parameter_names[] = {
    "x_steps_per_meter", "y_steps_per_meter", "z_steps_per_meter"};
  for (std::size_t index = 0; index < steps_per_meter_.size(); ++index) {
    const auto parameter = info.hardware_parameters.find(step_parameter_names[index]);
    if (parameter != info.hardware_parameters.end()) {
      steps_per_meter_[index] = std::stod(parameter->second);
    }
  }

  const auto max_speed = info.hardware_parameters.find("max_speed_steps_per_second");
  if (max_speed != info.hardware_parameters.end()) {
    max_speed_steps_per_second_ = std::stod(max_speed->second);
  }

  const auto startup_timeout = info.hardware_parameters.find("startup_timeout_s");
  if (startup_timeout != info.hardware_parameters.end()) {
    startup_timeout_s_ = std::stod(startup_timeout->second);
  }

  // Ergebnis der Kalibrierung fuer andere Nodes (Task-Server: Verfahrgrenzen aus der Messung)
  calibration_node_ = rclcpp::Node::make_shared("mini_farmbot_calibration");
  calibration_pub_ = calibration_node_->create_publisher<mini_farmbot_interfaces::msg::Calibration>(
    "/mini_farmbot/calibration", rclcpp::QoS(1).reliable().transient_local());

  return hardware_interface::CallbackReturn::SUCCESS;
}

std::vector<hardware_interface::StateInterface> MiniFarmbotSystem::export_state_interfaces()
{
  std::vector<hardware_interface::StateInterface> state_interfaces;
  for (std::size_t index = 0; index < info_.joints.size(); ++index) {
    state_interfaces.emplace_back(
      info_.joints[index].name, hardware_interface::HW_IF_POSITION, &positions_[index]);
  }
  return state_interfaces;
}

std::vector<hardware_interface::CommandInterface> MiniFarmbotSystem::export_command_interfaces()
{
  std::vector<hardware_interface::CommandInterface> command_interfaces;
  for (std::size_t index = 0; index < info_.joints.size(); ++index) {
    command_interfaces.emplace_back(
      info_.joints[index].name, hardware_interface::HW_IF_POSITION, &commands_[index]);
  }
  return command_interfaces;
}

hardware_interface::CallbackReturn MiniFarmbotSystem::on_activate(
  const rclcpp_lifecycle::State &)
{
  if (!open_serial_port()) {
    RCLCPP_ERROR(logger_, "Serieller Port %s konnte nicht geoeffnet werden", device_.c_str());
    return hardware_interface::CallbackReturn::ERROR;
  }

  // Das Oeffnen des Ports startet den Arduino neu; die Firmware kalibriert dann Z und Y und meldet
  // danach READY. Erst dann werden die Controller aktiv -> keine Fahrbefehle waehrend der Kalibrierung.
  if (!wait_for_calibration()) {
    close_serial_port();
    return hardware_interface::CallbackReturn::ERROR;
  }

  commands_ = positions_;
  command_sent_ = false;
  active_ = true;
  return hardware_interface::CallbackReturn::SUCCESS;
}

bool MiniFarmbotSystem::wait_for_calibration()
{
  using clock = std::chrono::steady_clock;
  ready_received_ = false;
  calibration_error_.clear();
  travel_m_.fill(std::numeric_limits<double>::quiet_NaN());
  RCLCPP_INFO(
    logger_, "Warte auf Kalibrierung (Homing) des Arduino, hoechstens %.0f s ...", startup_timeout_s_);

  const auto start = clock::now();
  auto last_report = start;
  while (!ready_received_) {
    process_serial_input();
    if (!calibration_error_.empty()) {
      RCLCPP_ERROR(logger_, "Kalibrierung fehlgeschlagen: %s", calibration_error_.c_str());
      return false;
    }
    const auto now = clock::now();
    if (std::chrono::duration<double>(now - start).count() > startup_timeout_s_) {
      RCLCPP_ERROR(
        logger_, "Keine Meldung READY vom Arduino innerhalb von %.0f s (Kalibrierung haengt?)",
        startup_timeout_s_);
      return false;
    }
    if (now - last_report > std::chrono::seconds(5)) {
      RCLCPP_INFO(logger_, "Kalibrierung laeuft ...");
      last_report = now;
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
  }
  RCLCPP_INFO(
    logger_, "Kalibrierung abgeschlossen: X=%.4f Y=%.4f Z=%.4f m", positions_[0], positions_[1],
    positions_[2]);
  publish_calibration();
  return true;
}

void MiniFarmbotSystem::publish_calibration()
{
  if (std::isnan(travel_m_[0]) || std::isnan(travel_m_[1])) {
    RCLCPP_WARN(
      logger_, "Firmware hat keinen Fahrweg (SPAN) gemeldet; der Task-Server nutzt seine "
      "Ersatzgrenzen aus task_server.yaml");
    return;
  }
  mini_farmbot_interfaces::msg::Calibration message;
  message.y_travel = travel_m_[0];
  message.z_travel = travel_m_[1];
  calibration_pub_->publish(message);
  RCLCPP_INFO(
    logger_, "Fahrweg veroeffentlicht auf /mini_farmbot/calibration: Y %.4f m, Z %.4f m",
    message.y_travel, message.z_travel);
}

hardware_interface::CallbackReturn MiniFarmbotSystem::on_deactivate(
  const rclcpp_lifecycle::State &)
{
  active_ = false;
  send_line("STOP");
  close_serial_port();
  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::return_type MiniFarmbotSystem::read(
  const rclcpp::Time &, const rclcpp::Duration &)
{
  if (!active_) {
    return hardware_interface::return_type::ERROR;
  }

  process_serial_input();
  return hardware_interface::return_type::OK;
}

hardware_interface::return_type MiniFarmbotSystem::write(
  const rclcpp::Time &, const rclcpp::Duration &)
{
  if (!active_) {
    return hardware_interface::return_type::ERROR;
  }

  if (commands_.size() < 3) {
    return hardware_interface::return_type::ERROR;
  }

  std::array<long, 3> target_steps{};
  for (std::size_t index = 0; index < target_steps.size(); ++index) {
    target_steps[index] = meters_to_steps(commands_[index], index);
  }

  if (!command_sent_ || target_steps != last_command_steps_) {
    std::ostringstream command;
    command << "MOVE " << target_steps[0] << ' ' << target_steps[1] << ' '
            << target_steps[2] << ' ' << max_speed_steps_per_second_ << " 1";
    if (!send_line(command.str())) {
      return hardware_interface::return_type::ERROR;
    }
    last_command_steps_ = target_steps;
    command_sent_ = true;
  }

  return hardware_interface::return_type::OK;
}

bool MiniFarmbotSystem::open_serial_port()
{
  serial_fd_ = open(device_.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK);
  if (serial_fd_ < 0) {
    return false;
  }

  termios settings{};
  if (tcgetattr(serial_fd_, &settings) != 0) {
    close_serial_port();
    return false;
  }

  cfmakeraw(&settings);
  speed_t speed = B115200;
  switch (baud_rate_) {
    case 9600: speed = B9600; break;
    case 19200: speed = B19200; break;
    case 38400: speed = B38400; break;
    case 57600: speed = B57600; break;
    case 115200: speed = B115200; break;
    default:
      close_serial_port();
      return false;
  }
  cfsetispeed(&settings, speed);
  cfsetospeed(&settings, speed);
  settings.c_cflag |= (CLOCAL | CREAD);
  settings.c_cflag &= ~CSTOPB;
  settings.c_cflag &= ~CRTSCTS;
  settings.c_cflag &= ~CSIZE;
  settings.c_cflag |= CS8;
  settings.c_cc[VMIN] = 0;
  settings.c_cc[VTIME] = 0;

  if (tcsetattr(serial_fd_, TCSANOW, &settings) != 0) {
    close_serial_port();
    return false;
  }
  tcflush(serial_fd_, TCIOFLUSH);
  receive_buffer_.clear();
  return true;
}

void MiniFarmbotSystem::close_serial_port()
{
  if (serial_fd_ >= 0) {
    close(serial_fd_);
    serial_fd_ = -1;
  }
}

bool MiniFarmbotSystem::send_line(const std::string & line)
{
  if (serial_fd_ < 0) {
    return false;
  }

  const std::string message = line + "\n";
  std::size_t sent = 0;
  while (sent < message.size()) {
    const ssize_t result = ::write(serial_fd_, message.data() + sent, message.size() - sent);
    if (result > 0) {
      sent += static_cast<std::size_t>(result);
    } else if (result < 0 && (errno == EAGAIN || errno == EINTR)) {
      continue;
    } else {
      return false;
    }
  }
  return true;
}

void MiniFarmbotSystem::process_serial_input()
{
  if (serial_fd_ < 0) {
    return;
  }

  char buffer[256];
  const ssize_t received = ::read(serial_fd_, buffer, sizeof(buffer));
  if (received <= 0) {
    return;
  }
  receive_buffer_.append(buffer, static_cast<std::size_t>(received));

  std::size_t newline = receive_buffer_.find('\n');
  while (newline != std::string::npos) {
    std::string line = receive_buffer_.substr(0, newline);
    if (!line.empty() && line.back() == '\r') {
      line.pop_back();
    }
    receive_buffer_.erase(0, newline + 1);
    process_serial_line(line);
    newline = receive_buffer_.find('\n');
  }
}

void MiniFarmbotSystem::process_serial_line(const std::string & line)
{
  std::istringstream message(line);
  std::string type;
  message >> type;
  if (type == "READY") {
    ready_received_ = true;
    return;
  }
  if (type == "SPAN") {
    // Bei der Kalibrierung gemessener Fahrweg zwischen den beiden Endschaltern einer Achse
    std::string axis_name;
    long span_steps = 0;
    if (message >> axis_name >> span_steps) {
      if (axis_name == "Y" || axis_name == "Z") {
        const std::size_t axis = axis_name == "Y" ? 1 : 2;
        const double travel = steps_to_meters(span_steps, axis);
        travel_m_[axis - 1] = travel;
        RCLCPP_INFO(
          logger_, "Kalibrierung %s: Fahrweg zwischen den Endschaltern %ld Schritte = %.4f m",
          axis_name.c_str(), span_steps, travel);
      }
    }
    return;
  }
  if (type == "LIMIT") {
    // Endschalter im Betrieb ausgeloest; die Firmware hat die Position bereits neu gesetzt
    RCLCPP_WARN(logger_, "Endschalter ausgeloest, Position neu bestimmt: %s", line.c_str());
    return;
  }
  if (type == "ERROR") {
    RCLCPP_ERROR(logger_, "Arduino meldet: %s", line.c_str());
    if (line.rfind("ERROR HOMING_", 0) == 0) {
      calibration_error_ = line;
    }
    return;
  }
  if (type != "STATE") {
    return;
  }

  long steps[3]{};
  std::string state;
  if (!(message >> steps[0] >> steps[1] >> steps[2] >> state)) {
    return;
  }
  for (std::size_t index = 0; index < 3 && index < positions_.size(); ++index) {
    positions_[index] = steps_to_meters(steps[index], index);
  }
}

long MiniFarmbotSystem::meters_to_steps(double position, std::size_t axis) const
{
  return static_cast<long>(position * steps_per_meter_[axis]);
}

double MiniFarmbotSystem::steps_to_meters(long steps, std::size_t axis) const
{
  return static_cast<double>(steps) / steps_per_meter_[axis];
}

}  // namespace mini_farmbot_hardware

PLUGINLIB_EXPORT_CLASS(
  mini_farmbot_hardware::MiniFarmbotSystem, hardware_interface::SystemInterface)