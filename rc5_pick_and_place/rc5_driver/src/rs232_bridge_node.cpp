#include "rs232_bridge.hpp"
int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  try { rclcpp::spin(std::make_shared<Rs232Bridge>()); }
  catch (const std::exception& e) { std::fprintf(stderr, "[rs232_bridge] %s\n", e.what()); }
  rclcpp::shutdown();
  return 0;
}
