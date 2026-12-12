// rs232_bridge.hpp - cau noi /serial_tx <-> /dev/ttyUSB0, parse CURJNT -> /rc5/curjnt_deg
#pragma once
#include <fcntl.h>
#include <termios.h>
#include <unistd.h>

#include <cerrno>
#include <cstring>
#include <stdexcept>
#include <string>

#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>
#include <std_msgs/msg/string.hpp>

#include "protocol.hpp"

class Rs232Bridge : public rclcpp::Node {
public:
  explicit Rs232Bridge(const rclcpp::NodeOptions& opt = rclcpp::NodeOptions())
  : Node("rs232_bridge_node", opt) {
    port_ = declare_parameter<std::string>("port", "/dev/ttyUSB0");
    raw_chunks_left_ = declare_parameter<int>("print_raw_chunks", 5);  // in raw bytes vai lan dau de xac nhan format

    open_port();

    fb_pub_ = create_publisher<std_msgs::msg::Float64MultiArray>("/rc5/curjnt_deg", 10);
    tx_sub_ = create_subscription<std_msgs::msg::String>(
      "/serial_tx", 10, [this](std_msgs::msg::String::SharedPtr m) { on_tx(m->data); });
    rx_timer_ = create_wall_timer(std::chrono::milliseconds(10), [this] { rx_loop(); });
  }

  ~Rs232Bridge() override {
    if (fd_ >= 0) close(fd_);
  }

private:
  void open_port() {
    fd_ = open(port_.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK);
    if (fd_ < 0) {
      throw std::runtime_error("Khong mo duoc " + port_ + " (" + std::strerror(errno) +
                               "). Kiem tra: usbipd attach PL2303, sudo chmod 666 " + port_);
    }
    termios tty{};
    tcgetattr(fd_, &tty);
    cfmakeraw(&tty);                       // 8N1, khong xu ly ky tu (giu nguyen \r)
    cfsetispeed(&tty, B115200);
    cfsetospeed(&tty, B115200);
    tty.c_cflag |= (CLOCAL | CREAD);
    tty.c_cflag &= ~(CSTOPB | CRTSCTS | PARENB);
    tty.c_cc[VMIN] = 0;
    tty.c_cc[VTIME] = 0;
    tcsetattr(fd_, TCSANOW, &tty);
    tcflush(fd_, TCIOFLUSH);
    RCLCPP_INFO(get_logger(), "Da mo %s @115200 8N1", port_.c_str());
  }

  void on_tx(const std::string& frame) {
    if (fd_ < 0) return;
    size_t off = 0;
    while (off < frame.size()) {
      ssize_t n = write(fd_, frame.data() + off, frame.size() - off);
      if (n > 0) { off += static_cast<size_t>(n); continue; }
      if (n < 0 && errno == EAGAIN) { usleep(1000); continue; }
      RCLCPP_ERROR(get_logger(), "Loi ghi serial: %s", std::strerror(errno));
      return;
    }
    RCLCPP_INFO(get_logger(), ">> %s", rc5::escape(frame).c_str());
  }

  void rx_loop() {
    if (fd_ < 0) return;
    char tmp[256];
    while (true) {
      ssize_t n = read(fd_, tmp, sizeof tmp);
      if (n > 0) {
        if (raw_chunks_left_ > 0) {
          --raw_chunks_left_;
          RCLCPP_INFO(get_logger(), "RAW: \"%s\"", rc5::escape(std::string(tmp, n)).c_str());
        }
        buf_.append(tmp, static_cast<size_t>(n));
        continue;
      }
      if (n < 0 && errno != EAGAIN && errno != EWOULDBLOCK) {
        RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 2000,
                              "Loi doc serial (%s) - adapter bi rut/usbipd detach?", std::strerror(errno));
      }
      break;
    }
    if (buf_.size() > 4096) {
      RCLCPP_WARN(get_logger(), "RX buffer qua dai khong co xuong dong -> xoa");
      buf_.clear();
    }
    // Line accumulator: chi xu ly dong da hoan chinh (ket thuc \r hoac \n)
    size_t pos;
    while ((pos = buf_.find_first_of("\r\n")) != std::string::npos) {
      std::string line = buf_.substr(0, pos);
      buf_.erase(0, pos + 1);
      if (!line.empty()) handle_line(line);
    }
  }

  void handle_line(const std::string& line) {
    auto nums = rc5::parse_numbers(line);
    if (!nums || nums->size() < 6) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 1000, "Dong khong phai CURJNT: \"%s\"",
                           rc5::escape(line).c_str());
      return;
    }
    if (nums->size() != 6) {
      RCLCPP_WARN_ONCE(get_logger(), "CURJNT co %zu gia tri, lay 6 gia tri dau: \"%s\"",
                       nums->size(), line.c_str());
    }
    std_msgs::msg::Float64MultiArray msg;
    msg.data.assign(nums->begin(), nums->begin() + 6);
    fb_pub_->publish(msg);
    RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 1000,
                         "<< CURJNT %.2f %.2f %.2f %.2f %.2f %.2f",
                         msg.data[0], msg.data[1], msg.data[2], msg.data[3], msg.data[4], msg.data[5]);
  }

  std::string port_;
  int fd_{-1};
  int raw_chunks_left_{0};
  std::string buf_;
  rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr fb_pub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr tx_sub_;
  rclcpp::TimerBase::SharedPtr rx_timer_;
};
