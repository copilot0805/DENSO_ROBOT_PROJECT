# Hướng dẫn cài đặt, cấu hình phần cứng và chạy hệ thống

Dành cho thành viên mới của đồ án HK261-DAGD1-391 (cánh tay DENSO VS-6577E, tủ RC5, ROS 2 Jazzy, MoveIt 2).
Làm theo thứ tự từ trên xuống. Mỗi mục có lệnh kiểm tra để biết đã đúng hay chưa.

Tài liệu đi kèm:
- [`02_KIEN_THUC_DU_AN_VA_NHIEM_VU.md`](02_KIEN_THUC_DU_AN_VA_NHIEM_VU.md): khái niệm cần nắm, phạm vi dự án, các mốc, nhiệm vụ được giao.
- [`../rc5_pick_and_place/README.md`](../rc5_pick_and_place/README.md): chi tiết kỹ thuật từng mốc (M0 đến M10), các vấn đề đã biết.

Quy ước trong file này:
- Khối lệnh ghi **PowerShell (Admin)** là chạy trên Windows: bấm Start, gõ `powershell`, chuột phải, chọn *Run as administrator*.
- Khối lệnh ghi **WSL** là chạy trong terminal Ubuntu.
- `X-Y` là BUSID của thiết bị USB, đọc từ `usbipd list` trên máy của bạn (mục 5.2).

---

## 0. Tóm tắt cho người đã quen

1. Windows 11 + WSL2 + Ubuntu 24.04, cài `ros-jazzy-desktop`, `ros-jazzy-moveit` và các gói ở mục 3.5.
2. Clone repo vào `~/ros2_ws/src`, `rosdep install`, `colcon build`, `source install/setup.bash`.
3. Chạy `bash ~/ros2_ws/src/DENSO_ROBOT_PROJECT/rc5_pick_and_place/scripts/check_env.sh`: không còn dòng `[THIẾU]` là được.
4. Thử robot ảo: `ros2 launch rc5_moveit_config real.launch.py`.
5. Robot thật: `usbipd bind --force` (một lần cho mỗi thiết bị), `usbipd attach --wsl` (mỗi lần dùng), chạy launch trước rồi mới chạy `MAIN2` trên pendant.

---

## 1. Yêu cầu và phiên bản phải đúng

| Thành phần | Yêu cầu | Lệnh kiểm tra | Kết quả đúng |
|---|---|---|---|
| Windows | Windows 11 (có sẵn WSLg để mở cửa sổ RViz) | `winver` | Windows 11 |
| WSL | WSL 2 | PowerShell: `wsl -l -v` | Cột VERSION là `2` |
| Ubuntu trong WSL | 24.04 (noble) | WSL: `lsb_release -a` | `Ubuntu 24.04.x LTS`, `noble` |
| ROS 2 | Jazzy, bản desktop | WSL: `echo $ROS_DISTRO` và `dpkg-query -W ros-jazzy-desktop` | `jazzy` và một số phiên bản |
| RViz 2 | đi kèm `ros-jazzy-desktop` | WSL: `dpkg-query -W ros-jazzy-rviz2`, rồi `rviz2` | có phiên bản, cửa sổ RViz mở được |
| MoveIt 2 | bản của Jazzy | WSL: `dpkg-query -W ros-jazzy-moveit` và `ros2 pkg list \| grep moveit` | có phiên bản, liệt kê nhiều gói `moveit_*` |
| Python | 3.12 (mặc định của Ubuntu 24.04) | WSL: `python3 --version` | `Python 3.12.x` |
| OpenCV | `python3-opencv` của Ubuntu (4.6), có module `aruco` | WSL: `python3 -c "import cv2; print(cv2.__version__, hasattr(cv2,'aruco'))"` | `4.6.0 True` |
| usbipd-win | đã cài trên Windows | PowerShell: `usbipd --version` | in ra số phiên bản |

Vì sao phải đúng phiên bản:
- Mỗi bản ROS 2 đi với một bản Ubuntu: **Jazzy chạy trên Ubuntu 24.04**, Humble chạy trên Ubuntu 22.04. Không trộn hai bản.
- Code luận văn tham khảo trong `ros2_arctos_HCMUT/` viết cho **Humble** (Ubuntu 22.04). Chỉ đọc để tham khảo, không build nó trên máy Jazzy.
- Gói ROS cài bằng `apt` luôn có tiền tố `ros-jazzy-`. Gặp hướng dẫn trên mạng ghi `ros-humble-...` thì đổi thành `ros-jazzy-...`.

---

## 2. Kiểm tra tự động

Sau khi clone repo (mục 4), chạy:

```bash
# WSL
bash ~/ros2_ws/src/DENSO_ROBOT_PROJECT/rc5_pick_and_place/scripts/check_env.sh
```

Script chỉ đọc, không sửa gì trên máy. Nó in:
- `[OK]`: đúng yêu cầu, kèm phiên bản đã cài.
- `[THIẾU]`: chưa có hoặc sai, kèm lệnh cài gợi ý.
- `[CHÚ Ý]`: không bắt buộc (ví dụ chưa cắm camera thì không sao khi chỉ chạy robot ảo).

Chưa clone repo thì kiểm tra bằng tay theo bảng ở mục 1.

---

## 3. Cài đặt những gì còn thiếu

### 3.1 WSL2 và Ubuntu 24.04

```powershell
# PowerShell (Admin)
wsl --install -d Ubuntu-24.04
wsl --update
wsl -l -v          # kiểm tra: Ubuntu-24.04, VERSION 2
```

Khởi động lại máy nếu được yêu cầu, rồi mở Ubuntu từ Start để tạo user. Máy của Kiên dùng distro tên `Ubuntu-D` và chạy bằng `root`; bạn dùng user thường cũng được (xem mục 5.2, phần quyền).

Mạng của WSL: giữ chế độ mặc định (NAT). Trên máy Kiên, chế độ `networkingMode=mirrored` trong `.wslconfig` từng làm WSL mất mạng.

### 3.2 ROS 2 Jazzy

Làm theo trang chính thức: <https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debs.html>. Tóm tắt các lệnh (nếu trang đổi thì theo trang):

```bash
# WSL
locale   # phải có UTF-8; nếu không, làm phần "Set locale" trên trang
sudo apt install -y software-properties-common
sudo add-apt-repository universe
sudo apt update && sudo apt install -y curl
export ROS_APT_SOURCE_VERSION=$(curl -s https://api.github.com/repos/ros-infrastructure/ros-apt-source/releases/latest | grep -F "tag_name" | awk -F'"' '{print $4}')
curl -L -o /tmp/ros2-apt-source.deb "https://github.com/ros-infrastructure/ros-apt-source/releases/download/${ROS_APT_SOURCE_VERSION}/ros2-apt-source_${ROS_APT_SOURCE_VERSION}.$(. /etc/os-release && echo ${UBUNTU_CODENAME:-${VERSION_CODENAME}})_all.deb"
sudo dpkg -i /tmp/ros2-apt-source.deb
sudo apt update && sudo apt upgrade -y
sudo apt install -y ros-jazzy-desktop ros-dev-tools
```

`ros-jazzy-desktop` đã gồm RViz 2, rqt và các công cụ đồ hoạ. `ros-jazzy-ros-base` thì không có, đừng chọn bản đó.

### 3.3 Biến môi trường (`~/.bashrc`)

Mở `~/.bashrc` (ví dụ `nano ~/.bashrc`), thêm vào cuối:

```bash
source /opt/ros/jazzy/setup.bash
source /usr/share/colcon_argcomplete/hook/colcon-argcomplete.bash
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp      # giống máy Kiên, xem giải thích bên dưới
# export ROS_DOMAIN_ID=42                       # chỉ bật khi cần hai máy nói chuyện với nhau (mục 8)
if [ -f ~/ros2_ws/install/setup.bash ]; then source ~/ros2_ws/install/setup.bash; fi
```

Lưu, đóng mọi terminal, mở terminal mới, kiểm tra `echo $ROS_DISTRO` ra `jazzy`.

Về `RMW_IMPLEMENTATION` (lớp truyền thông DDS bên dưới ROS 2): khóa học MoveIt khuyên đổi sang CycloneDDS, nhưng dự án giữ Fast DDS mặc định vì trên WSL của Kiên CycloneDDS làm `ros2 daemon` bị treo. Hai máy muốn thấy topic của nhau thì phải dùng cùng RMW.

### 3.4 MoveIt 2

```bash
# WSL
sudo apt install -y ros-jazzy-moveit
```

### 3.5 Các gói còn lại dự án dùng

```bash
# WSL
sudo apt install -y \
  ros-jazzy-ros2-control ros-jazzy-ros2-controllers ros-jazzy-xacro \
  ros-jazzy-joint-state-publisher-gui ros-jazzy-tf2-tools \
  ros-jazzy-camera-calibration ros-jazzy-rqt-image-view \
  python3-opencv python3-numpy python3-yaml python3-serial python3-pyqt5 python3-pytest \
  python3-rosdep v4l-utils usbutils git
sudo rosdep init        # chỉ lần đầu; báo "already exists" là đã làm rồi
rosdep update
```

### 3.6 usbipd-win (trên Windows)

```powershell
# PowerShell (Admin)
winget install --interactive --exact dorssel.usbipd-win
```

Đóng rồi mở lại PowerShell, kiểm tra `usbipd --version`. Không cần cài thêm gì trong Ubuntu.

---

## 4. Lấy code và build

### 4.1 Clone

```bash
# WSL
mkdir -p ~/ros2_ws/src && cd ~/ros2_ws/src
git clone https://github.com/copilot0805/DENSO_ROBOT_PROJECT.git
```

Trong repo:
- `rc5_pick_and_place/`: code của nhóm (8 gói ROS 2). Đây là phần build.
- `ros2_arctos_HCMUT/`: code luận văn thạc sĩ để tham khảo (viết cho Humble). Thư mục có file `COLCON_IGNORE` nên `colcon` bỏ qua, không build.

Lưu ý: trong một workspace chỉ được có **một** bản của mỗi gói. Máy nào đã có sẵn `~/ros2_ws/src/rc5_pick_and_place` (như máy Kiên) thì đừng clone thêm vào cùng `src`, nếu không `colcon` báo trùng tên gói.

### 4.2 Cài phụ thuộc và build

```bash
# WSL
cd ~/ros2_ws
rosdep install --from-paths src/DENSO_ROBOT_PROJECT/rc5_pick_and_place --ignore-src -r -y
colcon build --symlink-install --packages-select \
  rc5_description rc5_driver rc5_control rc5_gripper rc5_moveit_config rc5_pick rc5_teach rc5_vision
source install/setup.bash
```

Kiểm tra: `ros2 pkg list | grep rc5_` liệt kê đủ 8 gói.

- `--symlink-install`: file Python và launch được nối thẳng tới thư mục `src`, sửa xong không cần build lại (trừ khi thêm file mới hoặc sửa `setup.py`, `package.xml`, `CMakeLists.txt`).
- Mỗi terminal mới phải `source ~/ros2_ws/install/setup.bash` (dòng cuối ở mục 3.3 làm việc này tự động).

### 4.3 Chạy test (không cần ROS chạy, không cần phần cứng)

```bash
# WSL
cd ~/ros2_ws/src/DENSO_ROBOT_PROJECT/rc5_pick_and_place
for p in rc5_control rc5_gripper rc5_pick rc5_teach rc5_vision; do (cd $p && python3 -m pytest -q test); done
```

Tất cả phải `passed`. Sửa code xong thì chạy lại trước khi commit.

---

## 5. Cấu hình phần cứng

### 5.1 Sơ đồ đấu nối

```
Laptop (Windows 11 + WSL2 Ubuntu 24.04)
 |
 |-- USB --- cáp USB-RS232 (chip PL2303GT) --- cổng RS-232 của tủ RC5 --- robot DENSO VS-6577E
 |                                                   |
 |                                                   +-- teach pendant (chạy chương trình MAIN2, nút E-STOP)
 |
 |-- USB --- Waveshare Bus Servo Driver HAT (A) (chip CH343) --- dây 3 chân --- servo ST3215 (kẹp)
 |                     +-- nguồn 12 V cắm vào jack DC của HAT (thiếu nguồn: servo không trả lời)
 |
 +-- USB --- camera UGREEN 2D, gắn CỐ ĐỊNH nhìn xiên vào vùng làm việc (eye-to-hand)
```

| Thiết bị | VID:PID | Tên trong `usbipd list` | BUSID trên máy Kiên | Tên trong WSL |
|---|---|---|---|---|
| Cáp RS-232 tới RC5 | `067b:23a3` | Prolific PL2303GT USB Serial COM Port | `1-1` | `/dev/ttyUSB0` |
| Bo kẹp (HAT) | `1a86:55d3` | USB-Enhanced-SERIAL CH343 | `2-2` | `/dev/ttyACM0`, `/dev/serial/by-id/usb-1a86_USB_Single_Serial_5ABA005110-if00` |
| Camera | `0c45:636f` | UGREEN Camera 2K | `2-4` | `/dev/video0` (thêm `/dev/video1` là luồng phụ, không dùng) |

**Không gắn vào WSL**: Integrated Webcam (`0c45:671e`), bàn phím, chuột (USB Input Device), Bluetooth. Gắn nhầm là mất bàn phím/chuột trên Windows cho tới khi detach.

BUSID phụ thuộc cổng USB vật lý. Cắm sang cổng khác, qua hub, hoặc sang máy khác thì BUSID đổi: luôn nhận thiết bị theo cột VID:PID và tên.

### 5.2 Đưa thiết bị USB vào WSL bằng usbipd

WSL không tự thấy thiết bị USB của Windows. `usbipd` chia sẻ thiết bị qua mạng ảo vào WSL. Có bốn lệnh, làm ở **PowerShell (Admin)**:

| Lệnh | Khi nào | Ghi chú |
|---|---|---|
| `usbipd bind --busid X-Y --force` | **Một lần** cho mỗi thiết bị (lần đầu cắm vào máy này) | Cần `--force` vì máy có bộ lọc USBPcap (cài kèm Wireshark). Thông báo `USB filter 'USBPcap' is known to be incompatible ... 'bind --force' will be required` là dấu hiệu đó. Trạng thái chuyển thành `Shared (forced)` và **giữ nguyên sau khi khởi động lại máy**. |
| `usbipd attach --wsl --busid X-Y` | **Mỗi lần dùng**: sau khi khởi động lại máy, sau khi rút ra cắm lại | **Không cần** `--force`. WSL phải đang chạy (mở terminal Ubuntu trước). Trạng thái chuyển thành `Attached`. |
| `usbipd detach --busid X-Y` (hoặc `usbipd detach --all`) | Dùng xong, hoặc muốn rút thiết bị | Thiết bị rời WSL, trạng thái về `Shared (forced)`. |
| `usbipd unbind --busid X-Y` (hoặc `usbipd unbind --all`) | Muốn trả hẳn thiết bị cho Windows (ví dụ nạp PAC bằng WINCAPS qua cổng COM trên Windows) | Lần sau dùng trong WSL phải `bind --force` lại. |

Quy trình mỗi buổi làm việc với robot thật:

```powershell
# PowerShell (Admin) - mở terminal Ubuntu trước để WSL đang chạy
usbipd list                          # đọc BUSID, xem cột STATE
usbipd attach --wsl --busid 1-1      # cáp RS-232 (BUSID trên máy Kiên)
usbipd attach --wsl --busid 2-2      # bo kẹp
usbipd attach --wsl --busid 2-4      # camera, chỉ khi cần
```

```bash
# WSL - kiểm tra
ls /dev/ttyUSB* /dev/ttyACM* /dev/video* 2>/dev/null
ls -l /dev/serial/by-id/
v4l2-ctl --list-devices              # camera
```

Dùng xong:

```powershell
# PowerShell (Admin)
usbipd detach --busid 1-1
usbipd detach --busid 2-2
usbipd detach --busid 2-4
```

Các lỗi hay gặp:
- `WSL is not running` hoặc không tìm thấy WSL: mở terminal Ubuntu trước rồi attach lại.
- `device is not shared`: chưa `bind`. Chạy `usbipd bind --busid X-Y --force` một lần.
- Rút cáp ra cắm lại: phải attach lại. Muốn tự gắn lại khi cắm, để một cửa sổ PowerShell chạy `usbipd attach --wsl --busid X-Y --auto-attach`.
- Thiết bị đang mở bởi phần mềm Windows (WINCAPS, Arduino IDE, app camera): đóng phần mềm đó rồi attach.
- Dùng hub USB được. BUSID khi đó có dạng `2-2`, `2-4`... theo cổng của hub. Camera và các thiết bị khác cùng hub chia băng thông; nếu camera chập chờn thì cắm camera thẳng vào laptop.
- Ở trạng thái `Shared (forced)` Windows có thể không dùng được thiết bị đó (không thấy COM hay camera trong ứng dụng Windows). Cần dùng trên Windows thì `unbind`.

Quyền truy cập (chỉ khi bạn chạy WSL bằng user thường, không phải `root`):

```bash
# WSL
sudo usermod -aG dialout,video $USER
```

Rồi trong PowerShell chạy `wsl --shutdown`, mở lại Ubuntu. Không làm bước này thì mở `/dev/ttyUSB0` báo `Permission denied`.

### 5.3 Tủ RC5 và robot

- Chương trình PAC trên RC5 nằm trong `rc5_pick_and_place/pac/` (`MAIN2`, `TASK02`, `TASK12`, `TASK32`, `GET_J2`), đã nạp sẵn vào RC5. Không sửa PAC khi chưa thống nhất với Kiên.
- Giao thức: PC gửi `j1,j2,j3,j4,j5,j6#LEN\r\n` (góc khớp độ nhân 100), 115200 baud, 8N1. RC5 gửi lại góc khớp hiện tại mỗi 20 ms.
- **Thứ tự bật**: chạy launch phía PC trước (launch mở cổng RS-232), rồi mới chạy `MAIN2` trên pendant. Làm ngược lại, hoặc tắt/mở launch khi `MAIN2` đang chạy, pendant hay báo lỗi **15A4** (Received delimiter error) và robot không nhúc nhích dù PC vẫn gửi lệnh. Cách hồi: bấm OK trên pendant, dừng hết task, chạy lại `MAIN2`. Robot để yên lâu cũng có thể báo lỗi này.
- **Tốc độ robot thật** do lệnh `SPEED` trong `TASK32` quyết định (hiện 51). Thanh Velocity Scaling trong RViz không làm robot thật chậm lại. Thử nghiệm mới thì nhờ Kiên hạ `SPEED`.
- **An toàn**: tay luôn ở gần nút E-STOP khi robot thật chạy, không ai đứng trong tầm với của robot, chạy thử trên robot ảo hoặc `--dry-run` trước. Lần đầu chạy robot thật phải có Kiên đứng cạnh.

### 5.4 Kẹp (servo ST3215 qua Waveshare HAT)

- Bật nguồn 12 V cho HAT, kiểm tra dây 3 chân từ HAT tới servo cắm chắc và đúng chiều.
- Đọc thử (khi chưa có chương trình nào khác mở cổng kẹp):

  ```bash
  # WSL
  ros2 run rc5_gripper st3215_probe        # in ticks, điện áp ~12 V, nhiệt độ; Ctrl+C để thoát
  ```

  Báo `Servo ID 1 không trả lời` nghĩa là servo chưa có nguồn 12 V hoặc dây lỏng (đã gặp ngày 13/12).
- Hành trình kẹp đã đo ngày 13/12 sau khi sửa cơ khí: chặn mở 1393, chặn đóng 2449 ticks; trong `rc5_pick_and_place/rc5_gripper/config/st3215.yaml` đặt `ticks_open: 1413`, `ticks_close: 2441`. **Tháo lắp lại kẹp thì phải đo lại** bằng `ros2 run rc5_gripper st3215_probe --free` (xoay tay tới mở hết rồi đóng hết, Ctrl+C, chép số gợi ý), nếu không servo có thể ép vào chặn và quá tải.
- Mỗi lúc chỉ một chương trình mở được cổng kẹp (probe, `gripper.launch.py`, hoặc `real.launch.py gripper:=st3215`).
- Lệnh tay khi node kẹp đang chạy:

  ```bash
  # WSL
  ros2 topic pub --once /gripper/command std_msgs/msg/String "{data: open}"
  ros2 topic pub --once /gripper/command std_msgs/msg/String "{data: close}"
  ```

### 5.5 Camera (cấu trúc eye-to-hand)

- Camera gắn **cố định** trên giá (không gắn trên robot), nhìn xiên khoảng 30 đến 45° so với phương thẳng đứng từ phía trước vùng gắp, cách vùng gắp khoảng 0,6 đến 1 m, thấy được cả vùng gắp, vùng đặt và tag trên kẹp khi kẹp tới sát vật (cần cho servo thị giác M9; nhìn thẳng từ trên xuống thì kẹp che tag vật).
- Giá phải chắc. Sau khi hiệu chuẩn camera với robot (M5), camera bị xê dịch hay bị đụng là phải hiệu chuẩn lại. Đánh dấu vị trí chân giá trên bàn.
- Định dạng dùng: MJPG 640x480. YUYV bị đứng hình khi đi qua usbipd. Tốc độ đo được qua usbipd khoảng 4 ảnh/s; đủ cho đo vật (M6) và vòng PBVS chậm (M9, hệ số khuếch đại nhỏ). Tăng được ảnh/s thì PBVS hội tụ nhanh hơn.
- Kiểm tra:

  ```bash
  # WSL
  v4l2-ctl --list-devices
  v4l2-ctl -d /dev/video0 --list-formats-ext
  ```

- Thông số nội camera sau khi hiệu chuẩn (M4) lưu ở `~/.ros/camera_info/rc5_cam.yaml` trên máy chạy camera. Đổi camera hay đổi độ phân giải thì hiệu chuẩn lại.

---

## 6. Chạy thử theo từng bước

Chỉ chạy **một** launch của robot tại một thời điểm. Tắt launch cũ (Ctrl+C) trước khi chạy cái mới.

### 6.1 Robot ảo (không cần phần cứng)

```bash
# WSL, terminal 1
ros2 launch rc5_moveit_config real.launch.py
```

RViz mở ra. Trong panel MotionPlanning: Planning Group chọn `arm`, kéo quả cầu ở đầu kẹp tới chỗ khác, bấm *Plan & Execute*. Chọn group `hand` thì quả cầu biến mất (nhóm kẹp không có quả cầu), đó là bình thường.

```bash
# WSL, terminal 2 (terminal 1 vẫn chạy)
ros2 run rc5_pick pick_place --dry-run      # lập kế hoạch chuỗi gắp đặt, xem ở Trajectory Slider, không chạy robot
ros2 run rc5_teach panel demo               # bảng dạy, để ở chế độ ẢO
```

### 6.2 Chỉ camera

```powershell
# PowerShell (Admin)
usbipd attach --wsl --busid 2-4
```

```bash
# WSL
ros2 launch rc5_vision vision.launch.py tags:=false
ros2 run rqt_image_view rqt_image_view /camera/image_raw     # terminal khác
```

Hiệu chuẩn nội camera và thử AprilTag: xem `rc5_pick_and_place/README.md`, mục M4.

### 6.3 Robot thật

1. PowerShell (Admin): attach cáp RS-232 và bo kẹp (mục 5.2).
2. WSL, terminal 1:

   ```bash
   ros2 launch rc5_moveit_config real.launch.py hw:=true port:=/dev/ttyUSB0 gripper:=st3215
   ```

3. Trên pendant: chạy `MAIN2`.
4. Thử kẹp bằng hai lệnh ở mục 5.4.
5. WSL, terminal 2: `ros2 run rc5_teach panel demo`. Bấm **THẬT** (bảng hỏi rồi bật robot thật), nhích từng khớp một góc nhỏ trước.
6. Chuỗi gắp đặt tự động: luôn `ros2 run rc5_pick pick_place --dry-run` trước, xem kỹ trong RViz, rồi mới bỏ `--dry-run`.

### 6.4 Tắt máy

1. Ctrl+C các chương trình ROS (bảng dạy, launch).
2. Dừng các task trên pendant.
3. PowerShell (Admin): `usbipd detach --busid 1-1`, `usbipd detach --busid 2-2` (và `2-4` nếu có camera).

---

## 7. Lệnh ROS 2 hay dùng để kiểm tra

```bash
ros2 node list                                      # các node đang chạy
ros2 topic list                                     # các topic
ros2 topic echo /joint_states --once                # góc khớp hiện tại (rad)
ros2 topic hz /camera/image_raw                     # tốc độ ảnh
ros2 topic echo /rc5_vision/tags                    # tư thế tag trong khung camera
ros2 run tf2_ros tf2_echo base_link tcp             # vị trí đầu kẹp so với đế robot
ros2 run tf2_tools view_frames                      # vẽ cây TF ra file PDF
ros2 param list /rc5_trajectory_executor            # tham số của bộ chạy quỹ đạo
ros2 interface show control_msgs/action/FollowJointTrajectory
rqt_graph                                           # sơ đồ node và topic
```

---

## 8. Sự cố thường gặp

| Hiện tượng | Nguyên nhân hay gặp | Cách xử lý |
|---|---|---|
| Robot không nhúc nhích, pendant báo 15A4 | Cổng RS-232 bị đóng/mở khi `MAIN2` đang chạy, hoặc robot để yên lâu | OK trên pendant, dừng hết task, chạy lại `MAIN2` (launch đã chạy sẵn) |
| `Servo ID 1 không trả lời` | Kẹp chưa có nguồn 12 V, dây servo lỏng | Cắm nguồn, kiểm dây, chạy lại `st3215_probe` |
| Kẹp kêu, nóng, báo quá tải | Hành trình trong `st3215.yaml` không khớp cơ khí | Đo lại bằng `st3215_probe --free` |
| `Permission denied` khi mở `/dev/ttyUSB0` | User không thuộc nhóm `dialout` | Mục 5.2, phần quyền |
| `colcon` báo trùng tên gói | Có hai bản `rc5_*` trong `src` | Giữ một bản |
| `ros2 topic list` treo hoặc không thấy topic | `ros2 daemon` kẹt, hoặc hai bên khác `RMW_IMPLEMENTATION` / `ROS_DOMAIN_ID` | `ros2 daemon stop` rồi `ros2 daemon start`; kiểm tra biến môi trường ở mục 3.3 |
| RViz không mở | WSLg chưa có hoặc cũ | PowerShell: `wsl --update`, rồi `wsl --shutdown` và mở lại |
| Camera đứng hình | Dùng YUYV, hoặc camera qua hub đông thiết bị | Dùng MJPG (mặc định trong `vision.yaml`), cắm camera thẳng vào laptop |
| MoveIt báo không lập được kế hoạch | Đích ngoài tầm với, vướng giới hạn khớp, hoặc tư thế đang va chạm | Thử đích gần hơn; xem log của terminal launch |

Hai máy cùng chạy ROS (ví dụ camera ở máy bạn, robot ở máy Kiên) qua WSL chưa ổn định trong dự án này. Nên chạy mọi thứ trên một máy. Nếu bắt buộc dùng hai máy: cùng `ROS_DOMAIN_ID`, cùng `RMW_IMPLEMENTATION`, và báo Kiên để cấu hình mạng.

---

## 9. Làm việc với Git

```bash
cd ~/ros2_ws/src/DENSO_ROBOT_PROJECT
git pull                                  # lấy code mới nhất trước khi làm
git checkout -b feature/<ten-viec>        # mỗi việc một nhánh, ví dụ feature/handeye-calib
# ... sửa code, chạy test ở mục 4.3 ...
git add <file đã sửa>
git commit -m "rc5_vision: thêm node hiệu chuẩn camera-robot"
git push -u origin feature/<ten-viec>     # rồi mở Pull Request trên GitHub để Kiên xem
```

- Không commit thẳng lên `main`.
- Không commit `build/`, `install/`, `log/`, ảnh/video lớn, file bí mật (đã có `.gitignore`).
- Không sửa code trong `ros2_arctos_HCMUT/` (code tham khảo). Muốn dùng lại phần nào thì chép sang `rc5_pick_and_place/` và ghi nguồn.
