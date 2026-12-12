// jog_all: bridge + jog trong 1 process -> 2 node chung 1 DDS participant,
// khong phu thuoc discovery (tranh loi "topic co ma khong co data" cua WSL mirrored).
#include "keyboard_jog.hpp"
#include "rs232_bridge.hpp"
int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  try {
    auto bridge = std::make_shared<Rs232Bridge>();
    auto jog = std::make_shared<KeyboardJog>();
    rclcpp::executors::SingleThreadedExecutor exec;
    exec.add_node(bridge);
    exec.add_node(jog);
    exec.spin();
  } catch (const std::exception& e) {
    std::fprintf(stderr, "[jog_all] %s\n", e.what());
  }
  rclcpp::shutdown();
  return 0;
}
