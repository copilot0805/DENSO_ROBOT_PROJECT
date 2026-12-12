#include "keyboard_jog.hpp"
int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  try { rclcpp::spin(std::make_shared<KeyboardJog>()); }
  catch (const std::exception& e) { std::fprintf(stderr, "[keyboard_jog] %s\n", e.what()); }
  rclcpp::shutdown();
  return 0;
}
