#!/usr/bin/env bash
# Kiểm tra môi trường trước khi build/chạy dự án RC5 (WSL2 + Ubuntu 24.04 + ROS 2 Jazzy + MoveIt 2).
# Chạy:  bash scripts/check_env.sh        (không cần quyền root, không sửa gì trên máy)
# Kết quả: [OK] đúng yêu cầu, [THIẾU] cần cài/sửa (kèm lệnh gợi ý), [CHÚ Ý] không bắt buộc.

n_miss=0
ok()   { printf '  [OK]     %s\n' "$1"; }
miss() { printf '  [THIẾU]  %s\n' "$1"; n_miss=$((n_miss + 1)); }
note() { printf '  [CHÚ Ý]  %s\n' "$1"; }
debver() { dpkg-query -W -f='${Version}' "$1" 2>/dev/null; }

echo "== Hệ điều hành =="
if [ -r /etc/os-release ]; then
  . /etc/os-release
  if [ "${VERSION_CODENAME:-}" = "noble" ]; then ok "Ubuntu ${VERSION_ID} (noble)"; else miss "đang là ${PRETTY_NAME:-?}; ROS 2 Jazzy cần Ubuntu 24.04 (noble)"; fi
fi
if grep -qi microsoft /proc/version 2>/dev/null; then
  ok "đang chạy trong WSL (kernel $(uname -r))"
  if [ -n "${WAYLAND_DISPLAY:-}${DISPLAY:-}" ]; then ok "có màn hình đồ hoạ (WSLg) cho RViz/rqt"; else miss "không thấy DISPLAY/WAYLAND_DISPLAY: RViz không mở được (cần Windows 11 + WSLg, chạy 'wsl --update' trong PowerShell)"; fi
else
  note "không phải WSL (Ubuntu cài thẳng cũng được, bỏ qua phần usbipd)"
fi
py=$(python3 -c 'import sys; print("%d.%d" % sys.version_info[:2])' 2>/dev/null)
[ "$py" = "3.12" ] && ok "Python $py" || note "Python ${py:-?} (Ubuntu 24.04 mặc định là 3.12)"

echo "== ROS 2 =="
if [ "${ROS_DISTRO:-}" = "jazzy" ]; then ok "ROS_DISTRO=jazzy"; else miss "ROS_DISTRO='${ROS_DISTRO:-}' (thêm 'source /opt/ros/jazzy/setup.bash' vào ~/.bashrc rồi mở terminal mới)"; fi
command -v ros2 >/dev/null && ok "lệnh ros2" || miss "không có lệnh ros2 (chưa cài hoặc chưa source /opt/ros/jazzy/setup.bash)"
for p in ros-jazzy-desktop ros-jazzy-rviz2 ros-dev-tools; do
  v=$(debver "$p"); [ -n "$v" ] && ok "$p $v" || miss "$p (sudo apt install $p)"
done
command -v colcon >/dev/null && ok "colcon" || miss "colcon (sudo apt install ros-dev-tools)"
command -v rosdep >/dev/null && ok "rosdep" || miss "rosdep (sudo apt install python3-rosdep)"
[ -d /etc/ros/rosdep/sources.list.d ] && ok "rosdep đã init" || miss "rosdep chưa init (sudo rosdep init && rosdep update)"
echo "  RMW_IMPLEMENTATION='${RMW_IMPLEMENTATION:-<mặc định: rmw_fastrtps_cpp>}'  ROS_DOMAIN_ID='${ROS_DOMAIN_ID:-0}'"

echo "== MoveIt 2 và các gói ROS dự án dùng =="
for p in ros-jazzy-moveit ros-jazzy-moveit-ros-move-group ros-jazzy-moveit-planners ros-jazzy-moveit-kinematics \
         ros-jazzy-moveit-simple-controller-manager ros-jazzy-moveit-configs-utils ros-jazzy-moveit-ros-visualization \
         ros-jazzy-ros2-control ros-jazzy-ros2-controllers ros-jazzy-xacro ros-jazzy-robot-state-publisher \
         ros-jazzy-joint-state-publisher-gui ros-jazzy-tf2-ros ros-jazzy-tf2-tools \
         ros-jazzy-camera-calibration ros-jazzy-rqt-image-view ros-jazzy-python-qt-binding; do
  v=$(debver "$p"); [ -n "$v" ] && ok "$p $v" || miss "$p (sudo apt install $p)"
done

echo "== Thư viện Python =="
chk_py() { # $1 = lệnh python in ra phiên bản, $2 = gói apt
  if out=$(python3 -c "$1" 2>/dev/null); then ok "${out}"; else miss "thiếu: $2 (sudo apt install $2)"; fi
}
chk_py 'import cv2; print("OpenCV", cv2.__version__)' python3-opencv
if python3 -c 'import cv2, sys; sys.exit(0 if hasattr(cv2, "aruco") else 1)' 2>/dev/null; then ok "OpenCV có module aruco (nhận AprilTag)"; else miss "OpenCV không có aruco (cần cho rc5_vision)"; fi
chk_py 'import numpy; print("numpy", numpy.__version__)' python3-numpy
chk_py 'import yaml; print("PyYAML", yaml.__version__)' python3-yaml
chk_py 'import serial; print("pyserial", serial.VERSION)' python3-serial
chk_py 'from PyQt5.QtCore import QT_VERSION_STR; print("PyQt5 / Qt", QT_VERSION_STR)' python3-pyqt5
chk_py 'import pytest; print("pytest", pytest.__version__)' python3-pytest

echo "== Thiết bị USB đã gắn vào WSL (usbipd) =="
if ls /dev/ttyUSB* >/dev/null 2>&1; then for d in /dev/ttyUSB*; do ok "$d (thường là cáp RS-232 PL2303 tới RC5)"; done
else note "không thấy /dev/ttyUSB*: chưa attach cáp RS-232 (chỉ cần khi chạy robot thật)"; fi
if ls /dev/serial/by-id/*1a86* >/dev/null 2>&1; then for d in /dev/serial/by-id/*1a86*; do ok "$d (bo kẹp Waveshare CH343)"; done
else note "không thấy bo kẹp (CH343, /dev/serial/by-id/usb-1a86_...): chưa attach hoặc chưa cắm"; fi
if ls /dev/video* >/dev/null 2>&1; then ok "camera: $(ls /dev/video* | tr '\n' ' ')"
else note "không thấy /dev/video*: chưa attach camera (chỉ cần cho M4/M5/M8)"; fi
if [ "$(id -u)" != "0" ]; then
  for g in dialout video; do id -nG | grep -qw "$g" && ok "user thuộc nhóm $g" || miss "user chưa thuộc nhóm $g (sudo usermod -aG $g \$USER, rồi 'wsl --shutdown' và mở lại)"; done
fi

echo "== Workspace =="
ws=${COLCON_PREFIX_PATH%%:*}
if [ -n "$ws" ]; then ok "đã source workspace: $ws"; else note "chưa source workspace (source ~/ros2_ws/install/setup.bash sau khi build)"; fi
if command -v ros2 >/dev/null; then
  for p in rc5_description rc5_driver rc5_control rc5_gripper rc5_moveit_config rc5_pick rc5_teach rc5_vision; do
    ros2 pkg prefix "$p" >/dev/null 2>&1 && ok "gói $p đã build" || note "gói $p chưa build/chưa source"
  done
fi

echo "== Git =="
command -v git >/dev/null && ok "git $(git --version | cut -d' ' -f3)" || miss "git (sudo apt install git)"

echo
if [ "$n_miss" -eq 0 ]; then echo "Tất cả mục bắt buộc đều OK."; else echo "Còn $n_miss mục [THIẾU]. Sửa theo gợi ý rồi chạy lại."; fi
exit 0
