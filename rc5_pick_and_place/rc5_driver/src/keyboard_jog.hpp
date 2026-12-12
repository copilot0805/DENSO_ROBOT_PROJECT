// keyboard_jog.hpp - jog J1..J6 bang ban phim, closed-loop gating theo CURJNT
#pragma once
#include <termios.h>
#include <unistd.h>

#include <algorithm>
#include <cctype>
#include <cstdio>
#include <deque>
#include <stdexcept>
#include <string>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>
#include <std_msgs/msg/string.hpp>

#include "protocol.hpp"

class KeyboardJog : public rclcpp::Node {
public:
  explicit KeyboardJog(const rclcpp::NodeOptions& opt = rclcpp::NodeOptions())
  : Node("keyboard_sender_node", opt) {
    // ---- Tham so ----
    // Gioi han goc VS-6577 (DOI CHIEU LAI voi manual / software limit tren RC5)
    auto lo = declare_parameter<std::vector<double>>("lim_lo", {-170, -100, -119, -190, -120, -360});
    auto hi = declare_parameter<std::vector<double>>("lim_hi", {170, 135, 169, 190, 120, 360});
    margin_ = declare_parameter<double>("margin_deg", 5.0);
    
    // [DIEM NGOT]: max_lead = 3.5 do va max_inflight = 3 de du quang duong blend @P muot ma van dung nhanh
    max_lead_ = declare_parameter<double>("max_lead_deg", 3.5);
    max_inflight_ = declare_parameter<int>("max_inflight", 3);
    
    tol_reach_ = declare_parameter<double>("tol_reach_deg", 0.3);
    timeout_s_ = declare_parameter<double>("timeout_s", 3.0);
    fb_timeout_s_ = declare_parameter<double>("fb_timeout_s", 0.5);
    std::string eol = declare_parameter<std::string>("eol", "crlf");  // "crlf" | "cr"
    eol_ = (eol == "cr") ? "\r" : "\r\n";
    if (lo.size() != 6 || hi.size() != 6) throw std::runtime_error("lim_lo/lim_hi phai co 6 phan tu");
    for (size_t i = 0; i < 6; ++i) { lo_[i] = lo[i] + margin_; hi_[i] = hi[i] - margin_; }
    max_inflight_ = std::clamp(max_inflight_, 1, 5);

    // ---- Ban phim raw, non-blocking ----
    if (tcgetattr(STDIN_FILENO, &orig_) != 0)
      throw std::runtime_error("stdin khong phai terminal -> chay bang 'ros2 run' trong tab rieng");
    termios raw = orig_;
    raw.c_lflag &= ~(ICANON | ECHO);  // giu ISIG de Ctrl+C van dung
    raw.c_cc[VMIN] = 0;
    raw.c_cc[VTIME] = 0;
    tcsetattr(STDIN_FILENO, TCSANOW, &raw);
    tty_set_ = true;

    tx_pub_ = create_publisher<std_msgs::msg::String>("/serial_tx", 10);
    fb_sub_ = create_subscription<std_msgs::msg::Float64MultiArray>(
      "/rc5/curjnt_deg", 10, [this](std_msgs::msg::Float64MultiArray::SharedPtr m) { on_fb(*m); });
    timer_ = create_wall_timer(std::chrono::milliseconds(20), [this] { tick(); });

    print_help();
    std::printf("Dang cho CURJNT tu RC5... (phim bi khoa den khi co feedback)\n");
    std::fflush(stdout);
  }

  ~KeyboardJog() override {
    if (tty_set_) tcsetattr(STDIN_FILENO, TCSANOW, &orig_);
  }

private:
  struct Sent { rc5::Joints q; };

  void print_help() {
    std::printf(
      "\n=== RC5 JOG J1-J6 ===\n"
      "  q/a: J1 +/-   w/s: J2 +/-   e/d: J3 +/-\n"
      "  r/f: J4 +/-   t/g: J5 +/-   y/h: J6 +/-\n"
      "  1/2/3: buoc 0.5 / 1 / 5 deg   (hien tai %.1f)\n"
      "  space: huy cac phim dang don  p: in trang thai  ?: help  x: thoat\n"
      "  max_inflight=%d  max_lead=%.1f  eol=%s\n\n",
      step_, max_inflight_, max_lead_, rc5::escape(eol_).c_str());
    std::fflush(stdout);
  }

  void print_status(const char* tag) {
    std::printf("[%s] target:", tag);
    for (double v : pending_) std::printf(" %7.2f", v);
    std::printf("\n          robot :");
    for (double v : cur_) std::printf(" %7.2f", v);
    std::printf("   (cho: %zu, buoc %.1f)\n", inflight_.size(), step_);
    std::fflush(stdout);
  }

  // ---- Feedback ----
  void on_fb(const std_msgs::msg::Float64MultiArray& m) {
    if (m.data.size() < 6) return;
    for (size_t i = 0; i < 6; ++i) cur_[i] = m.data[i];
    last_fb_ = now();
    if (!have_fb_) {
      have_fb_ = true;
      pending_ = cur_;
      last_sent_ = cur_;
      print_status("SEED");
      std::printf("Da mo khoa ban phim.\n");
      std::fflush(stdout);
    }
    // Danh dau lenh da xong:
    //  - lenh cuoi: robot toi dich trong tol_reach
    //  - lenh trung gian (max_inflight>=2): robot da "vuot qua" no, tuc gan lenh ke hon chinh no
    while (!inflight_.empty()) {
      const auto& f = inflight_.front().q;
      bool done;
      if (inflight_.size() == 1) {
        done = rc5::max_abs_diff(cur_, f) < tol_reach_;
      } else {
        const auto& nx = inflight_[1].q;
        done = rc5::max_abs_diff(cur_, nx) < rc5::max_abs_diff(f, nx);
      }
      if (!done) break;
      inflight_.pop_front();
      front_since_ = now();
    }
  }

  // ---- Ban phim ----
  void on_key(char c) {
    c = static_cast<char>(std::tolower(static_cast<unsigned char>(c)));
    if (c == 'x') { std::printf("Thoat.\n"); rclcpp::shutdown(); return; }
    if (c == '?') { print_help(); return; }
    if (c == '1') { step_ = 0.5; print_status("STEP"); return; }
    if (c == '2') { step_ = 1.0; print_status("STEP"); return; }
    if (c == '3') { step_ = 5.0; print_status("STEP"); return; }
    if (!have_fb_) { std::printf("Chua co CURJNT -> bo qua phim.\n"); return; }
    if (c == 'p') { print_status("STAT"); return; }
    if (c == ' ') { pending_ = last_sent_; print_status("HUY "); return; }

    static const std::string plus = "qwerty", minus = "asdfgh";
    int ax = -1; double sign = 0;
    if (auto p = plus.find(c); p != std::string::npos) { ax = int(p); sign = +1; }
    else if (auto m = minus.find(c); m != std::string::npos) { ax = int(m); sign = -1; }
    if (ax < 0) return;

    // Phat hien dao chieu dot ngot -> reset pending_ ve vi tri thuc cur_ va xoa inflight_
    if ((sign > 0 && pending_[ax] < cur_[ax] - 0.1) || (sign < 0 && pending_[ax] > cur_[ax] + 0.1)) {
      pending_[ax] = cur_[ax];
     // inflight_.clear();
    }

    double v = pending_[ax] + sign * step_;
    v = std::clamp(v, cur_[ax] - max_lead_, cur_[ax] + max_lead_);  // khong vuot qua xa robot
    // gioi han khop; neu robot dang nam ngoai vung (vd vua seed ngoai margin) thi chi cho di vao trong
    double lo_eff = std::min(lo_[ax], pending_[ax]), hi_eff = std::max(hi_[ax], pending_[ax]);
    double lim_v = std::clamp(v, lo_eff, hi_eff);
    if (lim_v != v) std::printf("J%d cham gioi han [%.1f, %.1f]\n", ax + 1, lo_[ax], hi_[ax]);
    pending_[ax] = lim_v;
    print_status("KEY ");
  }

  // ---- Vong lap 50 Hz ----
  void tick() {
    char buf[64];
    ssize_t n;
    bool got_key = false;
    while ((n = read(STDIN_FILENO, buf, sizeof buf)) > 0) {
      for (ssize_t i = 0; i < n; ++i) on_key(buf[i]);
      got_key = true;
    }
    if (!rclcpp::ok() || !have_fb_) return;

    const auto t = now();
    // Tu dong huy phan pending_ chua gui sau 250ms nha phim (tranh cat nham do delay lap phim cua OS)
    if (got_key) {
      last_key_time_ = t;
    } else if (last_key_time_.nanoseconds() > 0 && (t - last_key_time_).seconds() > 0.25) {
      pending_ = last_sent_;
    }

    if ((t - last_fb_).seconds() > fb_timeout_s_) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 1000,
                           "Mat CURJNT %.1fs -> dung gui lenh", (t - last_fb_).seconds());
      return;
    }
    if (!inflight_.empty() && (t - front_since_).seconds() > timeout_s_) {
      RCLCPP_WARN(get_logger(), "Robot khong toi dich sau %.1fs (frame bi loai? motor off?) -> resync tu CURJNT",
                  timeout_s_);
      inflight_.clear();
      pending_ = cur_;
      last_sent_ = cur_;
      return;
    }
    if (static_cast<int>(inflight_.size()) >= max_inflight_) return;
    if (rc5::max_abs_diff(pending_, last_sent_) < 1e-6) return;

    std_msgs::msg::String msg;
    msg.data = rc5::build_frame(pending_, eol_);
    tx_pub_->publish(msg);
    if (inflight_.empty()) front_since_ = t;
    inflight_.push_back({pending_});
    last_sent_ = pending_;
  }

  // tham so
  rc5::Joints lo_{}, hi_{};
  double margin_{}, max_lead_{}, tol_reach_{}, timeout_s_{}, fb_timeout_s_{};
  int max_inflight_{3};
  std::string eol_;
  // Dat buoc nhay mac dinh 1.0 do de tranh hinh tam giac van toc (Triangle Pattern)
  double step_{1.0};
  // trang thai
  bool have_fb_{false};
  rc5::Joints cur_{}, pending_{}, last_sent_{};
  std::deque<Sent> inflight_;
  rclcpp::Time last_fb_{0, 0, RCL_ROS_TIME}, front_since_{0, 0, RCL_ROS_TIME}, last_key_time_{0, 0, RCL_ROS_TIME};
  // terminal
  termios orig_{};
  bool tty_set_{false};
  // ROS
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr tx_pub_;
  rclcpp::Subscription<std_msgs::msg::Float64MultiArray>::SharedPtr fb_sub_;
  rclcpp::TimerBase::SharedPtr timer_;
};