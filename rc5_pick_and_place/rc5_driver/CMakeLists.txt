cmake_minimum_required(VERSION 3.8)
project(rc5_driver)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)

# rs232_bridge_node : /serial_tx (String) -> UART, UART -> /rc5/curjnt_deg (Float64MultiArray)
# keyboard_sender_node : jog bàn phím, gửi qua /serial_tx
# jog_all : hai node trên trong một process (ổn định hơn trên WSL mirrored)
foreach(exe rs232_bridge_node keyboard_sender_node jog_all)
  add_executable(${exe} src/${exe}.cpp)
  target_compile_features(${exe} PUBLIC cxx_std_17)
  ament_target_dependencies(${exe} rclcpp std_msgs)
endforeach()

install(TARGETS rs232_bridge_node keyboard_sender_node jog_all
  DESTINATION lib/${PROJECT_NAME})

ament_package()
