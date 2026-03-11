#ifndef DIFFDRIVE_STM32_ARDUINO_COMMS_HPP
#define DIFFDRIVE_STM32_ARDUINO_COMMS_HPP

#include <string>
#include <algorithm>
#include <cstdint>
#include <libserial/SerialPort.h>
#include <sstream>
#include <iostream>
#include <stdexcept>


LibSerial::BaudRate convert_baud_rate(int baud_rate)
{
  switch (baud_rate)
  {
    case 1200: return LibSerial::BaudRate::BAUD_1200;
    case 1800: return LibSerial::BaudRate::BAUD_1800;
    case 2400: return LibSerial::BaudRate::BAUD_2400;
    case 4800: return LibSerial::BaudRate::BAUD_4800;
    case 9600: return LibSerial::BaudRate::BAUD_9600;
    case 19200: return LibSerial::BaudRate::BAUD_19200;
    case 38400: return LibSerial::BaudRate::BAUD_38400;
    case 57600: return LibSerial::BaudRate::BAUD_57600;
    case 115200: return LibSerial::BaudRate::BAUD_115200;
    case 230400: return LibSerial::BaudRate::BAUD_230400;
    default:
      std::cerr << "[WARN] Baud rate " << baud_rate << " not supported. Defaulting to 57600.\n";
      return LibSerial::BaudRate::BAUD_57600;
  }
}

class ArduinoComms
{
public:
  struct StateSample {
    int left_ticks{0};
    int right_ticks{0};
    double gyro_z{0.0};
    double yaw{0.0};
  };

  ArduinoComms() = default;

  void connect(const std::string &serial_device, int32_t baud_rate, int32_t timeout_ms)
  {
    timeout_ms_ = timeout_ms;
    std::cerr << "[INFO] ArduinoComms::connect() trying device '"
              << serial_device << "' at " << baud_rate << " baud\n";
  
    try {
      serial_conn_.Open(serial_device);
      serial_conn_.SetBaudRate(convert_baud_rate(baud_rate));
    } catch (const std::exception &e) {
      std::cerr << "[ERROR] Failed to connect to serial device '"
                << serial_device << "': " << e.what() << std::endl;
      throw;
    }
  }

  void disconnect()
  {
    try {
      if (serial_conn_.IsOpen())
        serial_conn_.Close();
    } catch (const std::exception &e) {
      std::cerr << "[ERROR] Failed to close serial connection: " << e.what() << std::endl;
    }
  }

  bool connected() const
  {
    return serial_conn_.IsOpen();
  }

  std::string send_msg(const std::string &msg_to_send, bool print_output = false)
  {
    std::string response = "";
    try
    {
      if (!serial_conn_.IsOpen()) {
        std::cerr << "[ERROR] Serial connection not open.\n";
        return "";
      }

      //serial_conn_.FlushIOBuffers(); // JIC
      serial_conn_.Write(msg_to_send);
      serial_conn_.ReadLine(response, '\r', timeout_ms_);

      if (print_output)
      {
        std::cout << "Sent: " << msg_to_send << " Recv: " << response << std::endl;
      }
    }
    catch (const LibSerial::ReadTimeout&)
    {
      std::cerr << "[WARN] Read timeout while waiting for response.\n";
    }
    catch (const std::exception &e)
    {
      std::cerr << "[ERROR] Exception in send_msg(): " << e.what() << std::endl;
    }

    return response;
  }

  std::string read_msg()
  {
    std::string response;
    try {
      if (!serial_conn_.IsOpen()) {
        std::cerr << "[ERROR] Serial connection not open for reading.\n";
        return "";
      }
      serial_conn_.ReadLine(response, '\n', timeout_ms_);
    }
    catch (const LibSerial::ReadTimeout&) {
      std::cerr << "[WARN] Timeout while reading line.\n";
    }
    catch (const std::exception &e) {
      std::cerr << "[ERROR] Exception in read_msg(): " << e.what() << std::endl;
    }
    return response;
  }

  void send_empty_msg()
  {
    send_msg("\r");
  }

  // void read_encoder_values(int &right_enc_ticks, int &left_enc_ticks)
  // {
  //   std::string response = read_msg();

  //   if (response.empty()) {
  //     right_enc_ticks = 0;
  //     left_enc_ticks = 0;
  //     return;
  //   }

  //   size_t del_pos = response.find(" ");
  //   if (del_pos == std::string::npos) {
  //     std::cerr << "[WARN] Malformed encoder response: " << response << std::endl;
  //     right_enc_ticks = 0;
  //     left_enc_ticks = 0;
  //     return;
  //   }

  //   try {
  //     right_enc_ticks = std::stoi(response.substr(0, del_pos));
  //     left_enc_ticks = std::stoi(response.substr(del_pos + 1));
  //   } catch (...) {
  //     std::cerr << "[ERROR] Failed to parse encoder ticks from: " << response << std::endl;
  //     right_enc_ticks = 0;
  //     left_enc_ticks = 0;
  //   }
  // }

  // void read_encoder_values(int &right_enc_ticks, int &left_enc_ticks)
  //   {
  //     std::string response = read_msg();

  //     if (response.find("RAW_ENC:") != std::string::npos)
  //     {
  //      try {
  //         // Example: "RAW_ENC: 47537, DELTA: -747"
  //         std::size_t pos_colon = response.find(":");
  //         std::size_t pos_comma = response.find(",");
  //         std::size_t pos_delta = response.rfind(":");

  //        if (pos_colon == std::string::npos || pos_comma == std::string::npos || pos_delta == std::string::npos) {
  //        throw std::runtime_error("Malformed encoder response");
  //        }

  //         std::string raw_enc_str = response.substr(pos_colon + 1, pos_comma - pos_colon - 1);
  //        std::string delta_str   = response.substr(pos_delta + 1);

  //         int raw_enc = std::stoi(raw_enc_str);
  //         int delta   = std::stoi(delta_str);

  //       // Send the delta as the velocity and raw_enc as position
  //         right_enc_ticks = delta;
  //        left_enc_ticks = 0;

  //        } catch (const std::exception &e) {
  //         std::cerr << "Failed to parse encoder ticks from: " << response << std::endl;
  //          right_enc_ticks = 0;
  //         left_enc_ticks = 0;
  //       }
  //     }
  //     else {
  //       std::cerr << "Malformed encoder response: " << response << std::endl;
  //      right_enc_ticks = 0;
  //       left_enc_ticks = 0;
  //     }
  //   }
  // Returns position and velocity "ticks" from one of two formats, ignores bad lines
  void read_encoder_values(int &pos_ticks, int &vel_ticks)
  {
    std::string response = read_msg();
    pos_ticks = 0; vel_ticks = 0;
    if (response.empty()) return;

    try {
      // Format 1: "RAW_ENC: 30198, DELTA: 758"
      if (response.find("RAW_ENC:") != std::string::npos) {
        size_t raw_enc_pos = response.find("RAW_ENC:");
        size_t delta_pos   = response.find("DELTA:");
        if (raw_enc_pos == std::string::npos || delta_pos == std::string::npos) return;
        std::string enc_str   = response.substr(raw_enc_pos + 8, delta_pos - (raw_enc_pos + 8));
        std::string delta_str = response.substr(delta_pos + 6);
        pos_ticks = std::stoi(enc_str);
        vel_ticks = std::stoi(delta_str);
      }
      // Format 2: "123.45,0.00"
      else if (std::count(response.begin(), response.end(), ',') == 1) {
        std::stringstream ss(response);
        std::string pos_str, vel_str;
        std::getline(ss, pos_str, ',');
        std::getline(ss, vel_str, ',');
        float pos = std::stof(pos_str);
        float vel = std::stof(vel_str);
        pos_ticks = static_cast<int>(pos * 1000);
        vel_ticks = static_cast<int>(vel * 1000);
      }
    } catch (...) {
    }
  }

  static bool parse_M1M2_line(const std::string& line, long& m1_pos, double& m1_vel,
                                                      long& m2_pos, double& m2_vel)
  {
    auto find_after = [&](const std::string& tag) -> size_t {
      auto p = line.find(tag);
      if (p == std::string::npos) return p;
      p += tag.size();
      while (p < line.size() && line[p] == ' ') ++p;
      return p;
    };
  
    size_t p1 = find_after("M1:");
    size_t p2 = find_after("M2:");
    if (p1 == std::string::npos || p2 == std::string::npos) return false;
  
    // Extract "<pos>/<vel>" after M1:
    {
      std::istringstream is(line.substr(p1));
      char slash = 0, plus = 0;
      if (!(is >> m1_pos)) return false;
      if (!(is >> slash) || slash != '/') return false;
      // velocity may include leading '+' and decimal
      if (is.peek() == '+') { is >> plus; }
      if (!(is >> m1_vel)) return false;
    }
    // Extract "<pos>/<vel>" after M2:
    {
      std::istringstream is(line.substr(p2));
      char slash = 0, plus = 0;
      if (!(is >> m2_pos)) return false;
      if (!(is >> slash) || slash != '/') return false;
      if (is.peek() == '+') { is >> plus; }
      if (!(is >> m2_vel)) return false;
    }
    return true;
  }

  bool read_state_sample(StateSample &sample)
  {
    std::string line = read_msg();
    if (line.empty()) return false;

    // Trim leading whitespace
    if (auto first = line.find_first_not_of(" \t\r\n"); first != std::string::npos) {
      line.erase(0, first);
    }

    // Trim trailing CR/LF
    while (!line.empty() && (line.back() == '\r' || line.back() == '\n')) {
      line.pop_back();
    }

    // Expected format:
    // ENC <left_ticks> <right_ticks> <gyro_z_rad_s> <yaw_rad>
    if (line.rfind("ENC", 0) != 0) {
      return false;
    }

    std::istringstream is(line.substr(3));
    if (is >> sample.left_ticks >> sample.right_ticks >> sample.gyro_z >> sample.yaw) {
      return true;
    }

    return false;
  }
  
  bool read_dual_encoders(int &lt, int &rt)
  {
    lt = 0;
    rt = 0;

    for (int tries = 0; tries < 5; ++tries) {
      std::string line = read_msg();
      if (line.empty()) {
        continue;
      }

      if (auto first = line.find_first_not_of(" \t\r\n"); first != std::string::npos)
        line.erase(0, first);
      while (!line.empty() && (line.back() == '\r' || line.back() == '\n'))
        line.pop_back();

      if (line.rfind("ENC", 0) == 0) {
        std::istringstream is(line.substr(3));
        if (is >> lt >> rt) return true;
      }

      {
        std::istringstream is(line);
        if (is >> lt >> rt) return true;
      }

      long m1_pos = 0, m2_pos = 0;
      double m1_vel = 0.0, m2_vel = 0.0;
      if (parse_M1M2_line(line, m1_pos, m1_vel, m2_pos, m2_vel)) {
        lt = static_cast<int>(m1_pos);
        rt = static_cast<int>(m2_pos);
        return true;
      }

      // ignore unrelated line and keep reading
    }

    return false;
  }

  void set_motor_values(float l, float r)
  {
    std::ostringstream ss;
    ss << "m " << l << " " << r << "\r\n";
    write_line(ss.str());
  }

  // Write-only helper (no blocking ReadLine)
  void write_line(const std::string &line)
  {
    try {
      if (!serial_conn_.IsOpen()) {
        std::cerr << "[ERROR] Serial connection not open for writing.\n";
        return;
      }
      serial_conn_.Write(line);
    } catch (const std::exception &e) {
      std::cerr << "[ERROR] write_line(): " << e.what() << std::endl;
    }
  }

  // Non-blocking PID setter 
  void set_pid_values(int k_p, int k_d, int k_i, int k_o)
  {
    std::ostringstream ss;
    ss << "u " << k_p << ":" << k_d << ":" << k_i << ":" << k_o << "\n";
    write_line(ss.str());
  }

private:
  LibSerial::SerialPort serial_conn_;
  int timeout_ms_;
};

#endif // DIFFDRIVE_STM32_ARDUINO_COMMS_HPP
