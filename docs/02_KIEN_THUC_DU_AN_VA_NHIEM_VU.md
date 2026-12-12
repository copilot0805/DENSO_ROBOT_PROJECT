# Kiến thức nền, phạm vi dự án và nhiệm vụ được giao

Viết cho Nguyễn Lê Khôi Nguyên, thành viên nhận phần camera của đồ án. Đọc theo thứ tự:
1. Mục 1 và 2 để biết dự án làm gì, đã tới đâu.
2. Mục 3 và 4 để ôn khái niệm (đã gặp trong buổi demo và trong ba khóa học Kiên đã học).
3. Mục 5 và 6 là phần việc của bạn.

Cài đặt máy và đấu nối phần cứng: xem [`01_HUONG_DAN_CAI_DAT_VA_PHAN_CUNG.md`](01_HUONG_DAN_CAI_DAT_VA_PHAN_CUNG.md).

---

## 1. Dự án là gì

**Đề tài**: HK261-DAGD1-391, "Thiết kế và hiện thực hệ thống điều khiển cánh tay robot công nghiệp tích hợp camera 3D trên nền tảng ROS". Nhóm: Kiên và Nguyên.

**Phần cứng**

| Thiết bị | Vai trò |
|---|---|
| Robot DENSO VS-6577E (6 khớp) + tủ điều khiển RC5 | Cánh tay. RC5 chạy chương trình PAC (ngôn ngữ của DENSO), nhận góc khớp từ PC qua RS-232 |
| Laptop Windows 11 + WSL2 (Ubuntu 24.04, ROS 2 Jazzy, MoveIt 2) | Lập kế hoạch chuyển động, điều khiển, xử lý ảnh |
| Kẹp 2 ngón, servo Waveshare ST3215 + bo Bus Servo Driver HAT (A) | Gắp vật, nối PC qua USB |
| Camera USB UGREEN 2D (640x480) | Tạm thay camera 3D. Gắn cố định nhìn xuống bàn (eye-to-hand) |

**Mục tiêu cuối**: robot tự nhìn thấy vật bằng camera, tính ra vật ở đâu so với robot, rồi gắp và đặt vật sang chỗ khác. Ngoài ra có robot ảo trên RViz chạy trùng robot thật, và chế độ dạy rồi phát lại.

**Phạm vi hiện tại**
- Dùng camera 2D giả camera 3D: dán AprilTag (mã vuông đen trắng, biết trước kích thước) lên vật. Từ một ảnh 2D và kích thước tag, tính được vị trí và hướng 3D của tag so với camera. Về sau thay camera 3D thật, phần còn lại giữ nguyên.
- Kiểu "nhìn rồi gắp" (look-then-grasp): chụp, tính tư thế vật một lần, lập kế hoạch rồi chạy. Không bám vật liên tục khi robot đang chạy.
- Không dùng Gazebo, không dùng `ros2_control` cho robot thật (lý do ở mục 4.6).

**Tham khảo**: luận văn thạc sĩ của Trần Ngọc Cát (thư mục `ros2_arctos_HCMUT/` trong repo, nguồn <https://github.com/ngoccatt/ros2_arctos_HCMUT>) làm trên cùng robot và cùng loại kẹp, dùng ROS 2 Humble, `ros2_control`, MoveIt Servo, kính VR. Nhóm lấy URDF, mesh và cách cấu hình MoveIt từ đó rồi làm lại phần điều khiển cho Jazzy.

---

## 2. Các mốc và tiến độ

| Mốc | Nội dung | Trạng thái (13/12) | Phụ trách |
|---|---|---|---|
| M0 | Jog robot thật bằng bàn phím qua RS-232 (`rc5_driver`, PAC) | Xong, chạy trên robot thật | Kiên |
| M1 | URDF, cấu hình MoveIt, robot ảo trùng tư thế robot thật | Xong | Kiên |
| M2 | MoveIt gửi quỹ đạo xuống robot thật (`rc5_control`) | Xong, chạy trên robot thật | Kiên |
| M2b | Driver kẹp ST3215 (`rc5_gripper`), điều khiển được từ MoveIt | Xong | Kiên |
| M3 | Dạy tay và phát lại (`rc5_teach`, bảng dạy có chế độ Ảo/Thật, giữ nút để jog liên tục) | Xong, phát lại chương trình 19 bước có kẹp trên robot thật | Kiên |
| M7 | Chuỗi gắp đặt tự động với tư thế vật **gán cứng** trong file cấu hình (`rc5_pick`) | Xong, chạy trên robot thật | Kiên |
| M4 | Camera 2D, hiệu chuẩn nội camera, nhận AprilTag (`rc5_vision`) | Code xong, đã thử bằng ảnh tổng hợp; **chưa chạy với camera thật** | **Nguyên** |
| M5 | Hiệu chuẩn camera với robot, cấu trúc eye-to-hand | Chưa làm | **Nguyên** (nhiệm vụ 3) |
| M6 | Node tính tư thế vật trong khung robot (`base_link`) từ camera | Chưa làm | **Nguyên** (nhiệm vụ 1) |
| M8 | Nhìn rồi gắp: thay tư thế gán cứng của M7 bằng tư thế từ camera, chọn kiểu di chuyển theo vật | Chưa làm | **Nguyên** (nhiệm vụ 2), Kiên tích hợp |

### M4 và M5 làm gì

- **M4 (camera và AprilTag)**: làm cho camera "đo" được. Gồm (a) hiệu chuẩn **nội** camera bằng bàn cờ để biết tiêu cự, tâm ảnh và méo ống kính; (b) chạy node nhận AprilTag, kiểm tra khoảng cách đo ra có đúng không (đặt tag cách camera 300 mm bằng thước, số đo phải gần 0,30 m). Kết quả: tư thế của tag **so với camera**. Code đã có sẵn trong `rc5_vision`, việc còn lại là chạy với camera thật và chỉnh.
- **M5 (hiệu chuẩn camera với robot)**: tìm vị trí và hướng của **camera so với đế robot**. Có cái này thì tư thế tag so với camera (từ M4) đổi được sang tư thế tag so với robot, robot mới biết phải đưa kẹp tới đâu. Đây là nhiệm vụ 3 ở mục 5.

Thứ tự bắt buộc: M4 trước (camera đo đúng), rồi M5 (camera biết mình ở đâu so với robot), rồi M6 (vật ở đâu so với robot), cuối cùng M8 (gắp).

---

## 3. Bức tranh hệ thống

### 3.1 Các node và đường đi của dữ liệu

```mermaid
flowchart LR
  subgraph PC["Laptop: WSL2 + ROS 2 Jazzy"]
    RVIZ["RViz 2<br/>MotionPlanning"]
    PANEL["Bảng dạy<br/>rc5_teach"]
    PICK["Chuỗi gắp đặt<br/>rc5_pick"]
    MG["move_group<br/>MoveIt 2"]
    EXE["rc5_trajectory_executor<br/>rc5_control"]
    BR["rs232_bridge_node<br/>rc5_driver (C++)"]
    GRIP["st3215_gripper<br/>rc5_gripper"]
    RSP["robot_state_publisher"]
    CAM["camera<br/>rc5_vision"]
    TAG["tag_detector<br/>rc5_vision"]
    OBJ["object_locator<br/>(sẽ làm: nhiệm vụ 1)"]
  end
  RC5["Tủ RC5<br/>PAC: MAIN2, TASK.."]
  ROBOT["Robot VS-6577E"]
  SERVO["Servo ST3215"]
  USBCAM["Camera UGREEN"]

  RVIZ --> MG
  PICK -->|"/move_action, /compute_ik,<br/>/compute_cartesian_path"| MG
  PANEL -->|"/move_action, /compute_ik"| MG
  PANEL -->|"/rc5_trajectory_executor/jog"| EXE
  MG -->|"action /arm_controller/<br/>follow_joint_trajectory"| EXE
  MG -->|"action /hand_controller/<br/>follow_joint_trajectory"| GRIP
  EXE -->|"/serial_tx"| BR
  BR -->|"/rc5/curjnt_deg"| EXE
  BR -->|"RS-232"| RC5
  RC5 -->|"góc khớp mỗi 20 ms"| BR
  RC5 --> ROBOT
  GRIP -->|"USB"| SERVO
  GRIP -->|"/rc5/gripper/position_rad"| EXE
  EXE -->|"/joint_states"| RSP
  RSP -->|"/tf"| RVIZ
  USBCAM -->|"USB"| CAM
  CAM -->|"/camera/image_raw<br/>/camera/camera_info"| TAG
  TAG -->|"/rc5_vision/tags<br/>TF tag_N"| OBJ
  OBJ -->|"tư thế vật<br/>trong base_link"| PICK
```

Đọc sơ đồ theo một lần gắp:
1. `rc5_pick` hỏi MoveIt (node `move_group`) đường đi tới trên vật, rồi đường thẳng hạ xuống vật.
2. MoveIt gửi quỹ đạo (danh sách góc khớp) qua action `FollowJointTrajectory` tới `rc5_trajectory_executor`.
3. Bộ chạy quỹ đạo gửi từng điểm xuống RC5 qua `rs232_bridge_node`, theo dõi góc khớp thật RC5 gửi về, rồi phát `/joint_states`.
4. `robot_state_publisher` đọc `/joint_states` và URDF, phát TF của mọi khâu; RViz vẽ robot theo TF.
5. Kẹp đi đường riêng: MoveIt gửi action tới `st3215_gripper`, node này điều khiển servo qua USB.
6. Phần camera (phần của bạn): ảnh, nhận tag, đổi tư thế tag sang khung robot, đưa cho `rc5_pick` thay cho tọa độ gán cứng.

### 3.2 Cây khung tọa độ (TF)

```
base_link                       đế robot, gốc ở đáy đế, Z hướng lên, Y là phía trước robot
 ├── link_1 ── link_2 ── ... ── link_6 ── tcp       tcp: điểm giữa hai đầu ngón kẹp
 │                                                  trục z của tcp = hướng kẹp tiến vào vật
 │                                                  trục x của tcp = phương hai ngón khép lại
 └── camera_optical_frame       (SẼ CÓ sau M5: phép biến đổi tĩnh, đọc từ file hiệu chuẩn)
      └── tag_0, tag_1, ...     do tag_detector phát, cập nhật mỗi ảnh
```

`camera_optical_frame` là khung đặt tại tâm quang học của camera, **trục z hướng ra từ mắt camera** (về phía cảnh vật), trục x sang phải và trục y xuống dưới theo ảnh. Đây đúng là gốc tọa độ đề xuất cho camera trong nhiệm vụ 3, và cũng là khung mà `tag_detector` đang dùng để báo tư thế tag.

Hiện tại trong URDF, `camera_link` và `camera_optical_frame` còn treo dưới `link_6` (giá trị tạm của cách gắn camera trên đầu robot). Chuyển sang eye-to-hand thì phải sửa chỗ này (nhiệm vụ 3, bước 6).

### 3.3 Các gói trong `rc5_pick_and_place/`

| Gói | Ngôn ngữ | Làm gì | Bạn cần đụng tới? |
|---|---|---|---|
| `rc5_driver` | C++ | Cầu nối topic với cổng RS-232; jog bằng bàn phím | Không |
| `rc5_description` | URDF/xacro | Mô hình robot, khung `tcp`, khung camera | Có (nhiệm vụ 3, phần khung camera) |
| `rc5_moveit_config` | YAML/launch | Cấu hình MoveIt, launch `real.launch.py` | Chỉ chạy |
| `rc5_control` | Python | Bộ chạy quỹ đạo MoveIt xuống RC5 | Không |
| `rc5_gripper` | Python | Driver kẹp | Không |
| `rc5_pick` | Python | Chuỗi gắp đặt, client gọi MoveIt (`moveit_client.py`), hình học (`geometry.py`) | Có (nhiệm vụ 2, đọc và dùng lại) |
| `rc5_teach` | Python | Dạy và phát lại, bảng dạy | Dùng để di chuyển robot khi hiệu chuẩn |
| `rc5_vision` | Python | Camera, hiệu chuẩn nội, nhận AprilTag | **Có: gói chính của bạn** |

---

## 4. Khái niệm cần nắm

Cột "Xem lại" chỉ tới bài trong ba khóa học Kiên đã học (thư mục `Robotics_ROS2`): **B** = `ros2-for-beginners`, **T** = `ros2-tf-urdf-rviz-gazebo`, **M** = `ros2-moveit2`; số là mục trong khóa.

### 4.1 Nền tảng ROS 2

| Khái niệm | Hiểu ngắn gọn | Trong dự án | Xem lại |
|---|---|---|---|
| Workspace | Thư mục chứa code (`src/`) và kết quả build (`build/`, `install/`, `log/`) | `~/ros2_ws` | B 03 |
| Package (gói) | Đơn vị code độc lập. Gói Python (`ament_python`) hoặc C++ (`ament_cmake`) | 8 gói `rc5_*` | B 03 |
| `colcon build` | Lệnh build workspace; `--symlink-install` để sửa file Python không phải build lại | Mục 4.2 của hướng dẫn cài đặt | B 04 |
| `source install/setup.bash` | Cho terminal biết các gói vừa build. Mỗi terminal mới phải source | | B 02, 03 |
| Node | Một chương trình con, làm **một** việc. Nhiều node chạy song song, nói chuyện qua topic/service/action | `rc5_trajectory_executor`, `st3215_gripper`, `tag_detector`... | B 03 |
| Topic | Kênh phát dữ liệu một chiều, nhiều bên phát nhiều bên nghe. Giống đài radio: máy phát và máy nghe chỉ cần cùng **tên kênh** và cùng **kiểu tín hiệu** | `/joint_states`, `/camera/image_raw`, `/rc5_vision/tags` | B 05 |
| Message (kiểu tin) | Cấu trúc dữ liệu đi trên topic | `sensor_msgs/JointState`, `geometry_msgs/PoseArray`, `sensor_msgs/Image` | B 05, 07 |
| Service | Hỏi một câu, nhận một câu trả lời (client/server). Giống gọi dịch vụ thời tiết: gửi vị trí, nhận thời tiết. Mỗi service chỉ có **một** server | `/rc5_trajectory_executor/enable` (bật/tắt gửi lệnh xuống robot), `/compute_ik`, `/camera/set_camera_info` | B 06 |
| Action | Việc chạy lâu: gửi mục tiêu, nhận phản hồi giữa chừng, có thể huỷ, cuối cùng nhận kết quả | `FollowJointTrajectory` (chạy quỹ đạo), `/move_action` (MoveIt lập kế hoạch) | M 07, 09 |
| Interface tự định nghĩa | Tự viết file `.msg`, `.srv` trong một gói `ament_cmake` riêng | Chưa có; nhiệm vụ 1 có thể cần (`rc5_interfaces`) | B 07 |
| Parameter | Biến cấu hình của node, đặt từ file YAML hoặc đổi lúc đang chạy | `rc5_vision/config/vision.yaml` (`tag_size`, `device`...); `ros2 param set /rc5_trajectory_executor max_lead_deg 1.5` | B 08 |
| Launch file | File Python khởi động nhiều node cùng tham số | `real.launch.py hw:=true port:=/dev/ttyUSB0 gripper:=st3215`, `vision.launch.py tag_size:=0.05` | B 09 |
| QoS | Chất lượng truyền: tin nhắn "transient local" được giữ lại cho node đăng ký muộn | `/robot_description`, robot bóng của bảng dạy | |
| Công cụ dòng lệnh | `ros2 node/topic/service/param/interface ...`, `rqt_graph`, `ros2 bag` | Mục 7 của hướng dẫn cài đặt | B 04, 05, 06 |

### 4.2 TF, URDF, RViz

| Khái niệm | Hiểu ngắn gọn | Trong dự án | Xem lại |
|---|---|---|---|
| Frame (khung tọa độ) | Một hệ trục x, y, z gắn vào một vật | `base_link`, `link_1`..`link_6`, `tcp`, `camera_optical_frame`, `tag_0` | T 02 |
| Transform (phép biến đổi) | Khung B nằm ở đâu và quay thế nào so với khung A: **tịnh tiến (x, y, z) + phép quay**. Phép quay thường viết bằng quaternion (qx, qy, qz, qw) | `base_link -> tcp`: đầu kẹp ở đâu so với đế | T 02 |
| Cây TF | Các khung nối thành cây cha-con, mỗi transform có thời điểm. Từ cây, ROS tính được transform giữa **hai khung bất kỳ** | `ros2 run tf2_ros tf2_echo base_link tag_0` (chỉ chạy được khi cây nối liền, tức là sau M5) | T 02 |
| Transform tĩnh và động | Tĩnh: không đổi (camera gắn cố định). Động: đổi theo thời gian (khớp robot) | Camera eye-to-hand là transform tĩnh `base_link -> camera_optical_frame` | T 02, 04 |
| URDF | File XML mô tả robot: link (hình dạng `visual`, va chạm `collision`, quán tính `inertial`) và joint (khớp nối hai link) | `rc5_description/urdf/rc5.xacro` | T 03, M 03 |
| Loại khớp | `revolute` (quay có giới hạn), `continuous` (quay vô hạn), `prismatic` (tịnh tiến), `fixed` (gắn chết) | 6 khớp `revolute`; `tcp`, camera là `fixed` | T 03 |
| Xacro | URDF có biến, macro, tham số dòng lệnh | `camera_xyz`, `camera_rpy`, `tcp_z` là tham số xacro | T 05, M 03 |
| `robot_state_publisher` | Node đọc URDF (tham số `robot_description`) và `/joint_states`, phát TF của mọi link | Chạy trong `real.launch.py` | T 04 |
| `/joint_states` | Góc từng khớp hiện tại | Do `rc5_trajectory_executor` phát (robot thật hoặc ảo) | T 04 |
| RViz 2 | Công cụ xem 3D: robot, TF, ảnh, marker. *Fixed Frame* là khung gốc để vẽ | Lớp `Camera (M4)` xem ảnh có khung tag; thêm display `TF` để thấy `tag_0` | T 02, 04 |
| Gazebo | Mô phỏng vật lý | **Không dùng** trong dự án | T 06 |

### 4.3 MoveIt 2

| Khái niệm | Hiểu ngắn gọn | Trong dự án | Xem lại |
|---|---|---|---|
| MoveIt | Thư viện lập kế hoạch chuyển động: động học ngược, tìm đường, kiểm tra va chạm | Node `move_group` | M 01 |
| Setup Assistant và gói `*_moveit_config` | Công cụ sinh cấu hình MoveIt từ URDF | `rc5_moveit_config` | M 04 |
| SRDF | Bổ sung cho URDF: nhóm khớp (planning group), đầu công tác, tư thế đặt tên, cặp link không cần kiểm va chạm | Nhóm `arm` (6 khớp, đầu là `tcp`), nhóm `hand` (kẹp, tư thế `open`/`close`) | M 04, 05 |
| Động học thuận (FK) | Biết góc khớp, tính vị trí đầu kẹp | Dịch vụ `/compute_fk` | M 07 |
| Động học ngược (IK) | Biết vị trí đầu kẹp muốn tới, tính góc khớp. Thường có **nhiều nghiệm** hoặc không có nghiệm | Dịch vụ `/compute_ik` (bộ giải KDL) | M 07 |
| Joint goal và pose goal | Đích là bộ góc khớp, hoặc đích là vị trí + hướng của đầu kẹp | `rc5_pick`: tư thế trên vật là pose goal | M 07, 08 |
| Di chuyển tự do | MoveIt (OMPL) tìm đường trong không gian khớp, tránh va chạm. **Đường đi của đầu kẹp có thể cong**, không đoán trước | Đi từ chỗ bất kỳ tới **phía trên** vật | M 07 |
| Đường thẳng Cartesian | `computeCartesianPath`: đầu kẹp đi đúng đường thẳng qua các điểm cho trước. Trả về **fraction** (phần đường đi được, 0 đến 1). Chỉ hợp với đoạn ngắn | Hạ thẳng xuống vật, nhấc thẳng lên; chỉ chạy khi fraction từ 0,99 | M 07 |
| Planning scene | Môi trường MoveIt biết để tránh: bàn, vật, vật đang cầm (attached object) | `rc5_pick` có thể thêm mặt bàn (`table` trong `pick_place.yaml`) | M 07 |
| Điểm kỳ dị | Tư thế robot mất một bậc tự do; gần đó khớp quay rất nhanh dù đầu kẹp đi chậm. Với robot này: **J5 gần 0°** (cổ tay duỗi thẳng) | `rc5_pick` dừng nếu đường thẳng đi qua \|J5\| dưới 5° | |
| `ros2_control` | Khung điều khiển phần cứng: controller + hardware interface, vòng lặp đọc - cập nhật - ghi | Luận văn dùng; dự án dùng bộ chạy quỹ đạo riêng (mục 4.6) | M 09 |

### 4.4 Camera và thị giác

| Khái niệm | Hiểu ngắn gọn |
|---|---|
| Mô hình camera lỗ kim (pinhole) | Điểm 3D (X, Y, Z) trong khung camera chiếu lên ảnh tại u = fx·X/Z + cx, v = fy·Y/Z + cy. fx, fy là tiêu cự (đơn vị pixel), (cx, cy) là tâm ảnh |
| Ma trận nội K và hệ số méo | K = [[fx, 0, cx], [0, fy, cy], [0, 0, 1]]. Ống kính thật làm ảnh méo (đường thẳng bị cong), mô tả bằng các hệ số méo |
| Hiệu chuẩn nội | Chụp bàn cờ ở nhiều vị trí, góc nghiêng, khoảng cách để tính K và hệ số méo. Gói `camera_calibration` của ROS làm việc này, kết quả lưu vào file và phát trên `/camera/camera_info` |
| Ảnh 2D mất chiều sâu | Một điểm ảnh ứng với cả một tia sáng trong không gian. Muốn biết vị trí 3D phải có thêm thông tin: kích thước vật đã biết (tag), mặt phẳng đã biết (mặt bàn), hoặc camera 3D |
| AprilTag và PnP | Tag là hình vuông có cạnh đã biết. Biết 4 góc tag trên ảnh và K, bài toán PnP (`cv2.solvePnP`) tính ra tư thế 6 bậc tự do của tag so với camera. Đây là cách camera 2D "giả" camera 3D, chỉ cho vật có dán tag |
| Sai số | Sai số chiều sâu (trục z camera) lớn hơn sai số ngang. Tag càng to, càng gần, càng nhìn chính diện thì càng chính xác. Hướng quay của tag kém chính xác hơn vị trí |
| Camera 3D (về sau) | Cho thêm ảnh chiều sâu (đám mây điểm). Không cần tag nữa, nhưng vẫn cần hiệu chuẩn camera với robot y như M5 |

### 4.5 Phép biến đổi đồng nhất (cần cho nhiệm vụ 1 và 3)

Ký hiệu: **T_A_B** là tư thế của khung B nhìn từ khung A. Nó là ma trận 4x4:

```
T_A_B = | R  t |     R: ma trận quay 3x3 (hướng các trục của B trong A)
        | 0  1 |     t: vị trí gốc của B trong A (mét)
```

Ba quy tắc dùng suốt:
- **Nối tiếp**: T_A_C = T_A_B · T_B_C. Ví dụ: T_base_tag = T_base_cam · T_cam_tag.
- **Đảo ngược**: T_B_A = (T_A_B)⁻¹, với R⁻¹ = Rᵀ và t' = −Rᵀ·t.
- **Đổi tọa độ một điểm**: p_A = T_A_B · p_B (p viết dạng [x, y, z, 1]).

TF của ROS làm hộ việc nối tiếp: chỉ cần mọi khung nằm trên cùng một cây, `lookup_transform('base_link', 'tag_0', ...)` trả về T_base_tag.

### 4.6 Vì sao dự án không dùng `ros2_control` cho robot thật

RC5 không nhận lệnh theo chu kỳ cố định như servo thông thường: TASK32 lấy từng điểm từ hàng đợi rồi chạy `DRIVEA` với tốc độ `SPEED` cố định, không nhận thời gian cho từng điểm. Vì vậy nhóm viết `rc5_trajectory_executor`: nó đóng vai controller của MoveIt (nhận action `FollowJointTrajectory`), nhưng bám theo **hình dạng** đường đi chứ không bám theo thời gian, và chỉ gửi trước tối đa vài điểm. Luận văn dùng `ros2_control` và phải thêm cơ chế "Trend Learning" để chống robot giật lùi; cách của nhóm tránh được vấn đề đó.

### 4.7 Ôn tập theo thứ tự ưu tiên

1. B 03 đến 09: node, topic, service, interface, parameter, launch (bắt buộc).
2. T 02 đến 05: TF, URDF, `robot_state_publisher`, xacro (bắt buộc cho nhiệm vụ 3).
3. M 04, 07 (đặc biệt bài *Cartesian Path*), 08: cấu hình MoveIt, joint/pose goal, đường thẳng (bắt buộc cho nhiệm vụ 2).
4. M 09: `ros2_control` (đọc để hiểu, dự án không dùng).
5. T 06 đến 08 (Gazebo): bỏ qua được.

---

## 5. Nhiệm vụ của Nguyên

Ba nhiệm vụ (theo đúng yêu cầu của Kiên):

> 1. Dùng cam 2D giả cam 3D để làm một node ROS 2 gửi dữ liệu xuống cho robot để biết vật ở đâu mà gắp, thay vì gán cứng tọa độ trong code như hiện tại.
> 2. Dùng dữ liệu đó để biết vật thể trông như thế nào mà biết được khi nào dùng Cartesian path hay di chuyển tự do (mẹo: di chuyển tự do đến gần phía trên vật rồi di chuyển kiểu Cartesian path để tiếp cận vật).
> 3. Hiệu chuẩn camera và robot (cấu trúc eye-to-hand, gốc tọa độ đề xuất gắn ở mắt camera với trục z hướng ra từ mắt camera): nghiên cứu lý thuyết và ứng dụng thực tiễn.

Thứ tự làm: **phần còn lại của M4, rồi nhiệm vụ 3, rồi nhiệm vụ 1, rồi nhiệm vụ 2.** Nhiệm vụ 1 cần kết quả của nhiệm vụ 3 (không biết camera ở đâu so với robot thì không đổi được tọa độ vật sang khung robot). Trong lúc chờ có thể viết trước nhiệm vụ 1 và thử với một transform camera đo tạm bằng thước.

### 5.0 Việc chuẩn bị (phần còn lại của M4)

1. Cài máy theo `01_HUONG_DAN_CAI_DAT_VA_PHAN_CUNG.md`, chạy được robot ảo (mục 6.1 của file đó).
2. Gắn camera lên giá cố định, attach vào WSL, chạy `ros2 launch rc5_vision vision.launch.py tags:=false`, xem ảnh bằng `rqt_image_view`.
3. In bàn cờ (ví dụ 9x6 ô, cạnh 25 mm, tức 8x5 góc trong), dán phẳng lên bìa cứng, đo lại cạnh ô bằng thước kẹp. Hiệu chuẩn nội:

   ```bash
   ros2 run camera_calibration cameracalibrator --size 8x5 --square 0.025 \
     --ros-args -r image:=/camera/image_raw -p camera:=/camera
   ```

   Đưa bàn cờ khắp khung hình, gần, xa, nghiêng tới khi các thanh X, Y, Size, Skew xanh; bấm CALIBRATE, chờ, rồi COMMIT. File lưu ở `~/.ros/camera_info/rc5_cam.yaml`. Ghi lại sai số chiếu lại (reprojection error) in ra màn hình cho báo cáo.
4. In tag: `ros2 run rc5_vision make_tag --id 0 1 2 3 --size-mm 50`, in đúng tỉ lệ 100 %, đo lại cạnh ô vuông đen ngoài cùng.
5. Chạy nhận tag: `ros2 launch rc5_vision vision.launch.py tag_size:=<cạnh đo được, mét>`. Đặt tag cách camera 300, 500, 800 mm (đo bằng thước), so với `position.z` trong `ros2 topic echo /rc5_vision/tags`. Ghi bảng sai số.

**Xong M4 khi**: có file hiệu chuẩn nội, bảng sai số khoảng cách ở ba mức, ảnh debug có khung tag đúng.

### 5.1 Nhiệm vụ 3: hiệu chuẩn camera với robot (eye-to-hand), tương ứng M5

**Mục tiêu**: tìm T_base_cam, tức vị trí và hướng của khung `camera_optical_frame` (gốc tại mắt camera, trục z hướng ra cảnh vật) trong khung `base_link` của robot.

**Lý thuyết cần viết vào báo cáo**
- Hai cấu trúc: *eye-in-hand* (camera gắn trên kẹp, chạy theo robot; ẩn số là T_tcp_cam) và *eye-to-hand* (camera đứng yên ngoài robot; ẩn số là T_base_cam). Dự án chọn eye-to-hand: camera không che tầm kẹp, nhìn được cả vùng gắp và vùng đặt, giống bố trí camera 3D về sau.
- Mỗi lần đo i: robot ở tư thế A_i = T_base_tcp(i) (đọc từ TF, nhờ FK), camera thấy tag gắn trên kẹp ở B_i = T_cam_tag(i). Gọi X = T_base_cam (cần tìm) và Y = T_tcp_tag (tag gắn trên kẹp, có thể chưa biết). Đi hai đường tới tag phải ra cùng một kết quả:

  ```
  A_i · Y = X · B_i                      (dạng AX = YB, còn gọi AX = ZB)
  ```

  Lấy hai lần đo i, j và khử Y: (A_j · A_i⁻¹) · X = X · (B_j · B_i⁻¹), tức bài toán cổ điển **AX = XB**.
- Các phương pháp giải: tách quay rồi tịnh tiến (Tsai–Lenz, Park–Martin, Horaud) hoặc giải đồng thời (Andreff, Daniilidis); OpenCV có sẵn trong `cv2.calibrateHandEye`. Hàm này viết cho eye-in-hand; với **eye-to-hand** thì đưa vào tư thế **đảo** của robot (base so với gripper, tức A_i⁻¹) ở chỗ tham số gripper2base, kết quả ra là camera so với base (chính là X). OpenCV còn có `cv2.calibrateRobotWorldHandEye` giải trực tiếp dạng AX = ZB.
- Cách đơn giản hơn khi biết vị trí điểm: nếu biết vị trí tâm tag trong khung robot (p_base_i) và trong khung camera (p_cam_i) ở nhiều chỗ, tìm R, t sao cho tổng ‖R·p_cam_i + t − p_base_i‖² nhỏ nhất. Đây là bài toán khớp hai đám điểm, giải đúng bằng SVD (thuật toán Kabsch/Umeyama). Chỉ dùng vị trí, không dùng hướng tag (phần đo kém chính xác nhất của PnP). Cần ít nhất 3 điểm không thẳng hàng; nên lấy 15 đến 30 điểm trải khắp vùng làm việc, ở vài độ cao khác nhau.
- Đánh giá: sai số dư (RMS, mm) của các điểm dùng để hiệu chuẩn; sai số ở các điểm **không** dùng để hiệu chuẩn (kiểm tra chéo); so sánh các phương pháp.

**Thực hành, đề xuất hai cách, làm cách A trước**

*Cách A: chạm điểm (dễ, dùng công cụ có sẵn)*
1. Dán tag phẳng trên bàn ở một chỗ trong tầm nhìn camera.
2. Camera đọc tư thế tag: lấy vị trí tâm tag p_cam (từ `/rc5_vision/tags`, trung bình vài chục ảnh khi đứng yên).
3. Dùng bảng dạy (`ros2 run rc5_teach panel ...`) jog robot thật để **đầu kẹp chạm đúng tâm tag** (kẹp chúc thẳng xuống, nhích từng 1 mm ở cuối). Đọc p_base của `tcp` bằng `ros2 run tf2_ros tf2_echo base_link tcp` hoặc `ros2 run rc5_pick pose_capture`.
4. Đưa robot ra khỏi tầm nhìn, dời tag sang chỗ khác (trải khắp vùng làm việc, đổi độ cao bằng cách kê tag lên khối có chiều cao biết trước). Lặp lại 8 đến 15 lần.
5. Giải R, t bằng SVD, được T_base_cam. In sai số dư từng điểm.

*Cách B: tag gắn trên kẹp, AX = XB (chuẩn mực, tự động hơn)*
1. Gắn chắc một tag trên kẹp (tấm in 3D hoặc bìa cứng bắt vít), mặt tag hướng về camera.
2. Cho robot tới 15 đến 25 tư thế khác nhau trong tầm nhìn camera. Đổi hướng kẹp quanh **ít nhất hai trục** khác nhau (chỉ tịnh tiến thì bài toán không giải được); tránh gần điểm kỳ dị J5 ≈ 0°.
3. Ở mỗi tư thế, chờ robot đứng yên, ghi đồng thời A_i (TF `base_link -> tcp`) và B_i (TF `camera_optical_frame -> tag_N`).
4. Giải bằng `cv2.calibrateHandEye` (thử vài phương pháp) hoặc `cv2.calibrateRobotWorldHandEye`. So sánh với kết quả cách A.

**Sản phẩm cần giao**
1. Script hoặc node trong `rc5_vision`, ví dụ `handeye_calib.py`: ghi mẫu (bấm phím hoặc gọi service), giải, lưu kết quả.
2. File kết quả, ví dụ `rc5_vision/config/camera_extrinsics.yaml`:

   ```yaml
   parent_frame: base_link
   child_frame: camera_optical_frame
   translation: {x: 0.000, y: 0.000, z: 0.000}           # mét
   rotation: {x: 0.0, y: 0.0, z: 0.0, w: 1.0}            # quaternion
   method: kabsch            # hoặc tsai, park, ...
   n_samples: 0
   rms_mm: 0.0
   date: 2026-12-..
   ```

3. Phát transform tĩnh từ file khi chạy (thêm vào `vision.launch.py`), tương đương lệnh:

   ```bash
   ros2 run tf2_ros static_transform_publisher --x 0.1 --y 0.5 --z 0.9 \
     --qx 0 --qy 0 --qz 0 --qw 1 --frame-id base_link --child-frame-id camera_optical_frame
   ```

4. Sửa URDF cho eye-to-hand (bước 6 bên dưới), thống nhất với Kiên trước khi sửa vì URDF dùng chung.
5. Một mục trong báo cáo: lý thuyết ở trên, quy trình, bảng số liệu, sai số.

**Bước 6: sửa khung camera trong URDF.** Trong `rc5_description/urdf/rc5.xacro`, `camera_link` và `camera_optical_frame` đang là con của `link_6`. Một khung chỉ được có một cha, nên khi phát `base_link -> camera_optical_frame` từ file hiệu chuẩn thì phải bỏ chuỗi khung camera khỏi URDF. Gợi ý: thêm tham số xacro (ví dụ `camera_mount:=none|hand`) để URDF không sinh khung camera khi dùng eye-to-hand.

**Xong nhiệm vụ 3 khi**: đặt tag ở 5 chỗ mới (không dùng lúc hiệu chuẩn), `tf2_echo base_link tag_0` cho vị trí lệch không quá **10 mm** so với vị trí đo bằng cách chạm đầu kẹp (tốt: dưới 5 mm). Camera bị xê dịch thì chạy lại quy trình trong dưới 15 phút.

### 5.2 Nhiệm vụ 1: node báo vị trí vật cho robot, tương ứng M6

**Mục tiêu**: thay dòng gán cứng trong `rc5_pick/config/pick_place.yaml`

```yaml
pick:  {x: 0.0139, y: 0.6708, z: 0.0208, yaw_deg: 9.4}    # hiện đang gán cứng
```

bằng tư thế vật do camera đo, trong khung `base_link`.

**Đề xuất thiết kế** (bàn với Kiên trước khi code)
- Node mới `object_locator` trong gói `rc5_vision`.
- **Đầu vào**: TF `base_link -> tag_<id>` (TF tự nối T_base_cam từ nhiệm vụ 3 với T_cam_tag từ `tag_detector`), cùng bảng thông tin vật `objects.yaml` (nhiệm vụ 2).
- **Xử lý**:
  - Chỉ nhận số đo mới (tuổi dưới khoảng 0,5 s).
  - Lọc nhiễu: trung vị của N lần đo gần nhất; bỏ lần đo nhảy xa bất thường.
  - Từ tư thế tag (dán ở giữa mặt trên của vật) suy ra tư thế vật: tâm vật thấp hơn tag nửa chiều cao; góc xoay quanh trục Z lấy từ hướng tag.
  - Kiểm tra vật nằm phẳng (pháp tuyến tag gần thẳng đứng); nghiêng quá ngưỡng thì báo không gắp được.
- **Đầu ra**:
  - TF `base_link -> object_<id>`: gốc ở tâm vật, Z hướng lên.
  - Topic danh sách vật. Bản đầu dùng kiểu có sẵn (`geometry_msgs/PoseArray` trong `base_link`, kèm danh sách id). Bản hoàn chỉnh nên tạo gói `rc5_interfaces` với message riêng, ví dụ `ObjectArray` gồm id, tên, tư thế, kích thước, độ tin cậy, gắp được hay không (áp dụng bài B 07 về interface tự định nghĩa).
  - Service (ví dụ `/rc5_vision/get_object`, nhận id, trả tư thế ổn định gần nhất) để `rc5_pick` hỏi đúng lúc cần gắp.
- **Lưu ý với eye-to-hand**: cánh tay có thể che vật. Trước khi "nhìn", đưa robot về tư thế chờ ngoài tầm camera, đợi số đo ổn định, rồi mới lập kế hoạch.
- **Chỗ nối vào `rc5_pick`** (làm cùng Kiên): thêm tùy chọn kiểu `pick_place --from-camera <id>`, lấy tư thế từ service/TF thay cho mục `pick` trong file cấu hình. Phần còn lại của chuỗi gắp giữ nguyên.

**Xong nhiệm vụ 1 khi**: vật đứng yên thì tư thế báo ra dao động dưới 2 mm và 1°; dời vật thì cập nhật trong khoảng 1 s; `pick_place --dry-run` dùng được tư thế từ camera.

### 5.3 Nhiệm vụ 2: dùng hình dạng vật để chọn kiểu di chuyển, tương ứng M8

**Mục tiêu**: từ dữ liệu camera và thông tin vật, tự tính các thông số gắp và chọn đúng lúc nào đi tự do, lúc nào đi đường thẳng Cartesian.

**Nguyên tắc (đã chốt cho dự án, `rc5_pick` đang làm đúng như vậy với vật gán cứng)**
1. **Đi tự do** (MoveIt/OMPL, không ràng buộc đường đi) từ tư thế bất kỳ tới **điểm trên vật** (pre-grasp): cách điểm gắp một đoạn `approach_dist` (hiện 0,12 m) dọc trục kẹp, kẹp đã đúng hướng sẵn.
2. **Đi thẳng Cartesian** từ điểm trên vật hạ xuống điểm gắp, hướng kẹp giữ nguyên, bước 5 mm, chỉ chạy khi fraction từ 0,99.
3. Đóng kẹp. Kẹp đóng hết mà không gặp vật thì báo "không có vật".
4. **Đi thẳng Cartesian** nhấc lên `lift_dist`.
5. Đi tự do tới trên chỗ đặt, hạ Cartesian, mở kẹp, nhấc Cartesian, đi tự do về tư thế chờ.

Quy tắc chọn: dùng Cartesian khi đoạn đi **ngắn** (khoảng 10 đến 20 cm), **hướng kẹp không đổi**, và đoạn đó **bắt buộc phải thẳng** (tiến vào hoặc rút ra sát vật, sát bàn). Mọi đoạn còn lại đi tự do. Đoạn Cartesian không đạt (fraction dưới 0,99, khớp nhảy quá 8° giữa hai điểm, đi qua điểm kỳ dị |J5| < 5°) thì **không chạy**: thử lại với góc xoay kẹp lệch 180° (kẹp đối xứng), hoặc báo lỗi.

**Phần việc của bạn: tính các thông số này từ dữ liệu vật**
- Bảng thông tin vật, ví dụ `rc5_vision/config/objects.yaml`:

  ```yaml
  objects:
    0: {name: hop_vuong, size: [0.05, 0.05, 0.05], tag_face: top, grip_depth: 0.02}
    1: {name: hop_dai,   size: [0.12, 0.04, 0.03], tag_face: top, grip_depth: 0.015}
  ```

  (kích thước theo trục x, y, z của vật, mét; `grip_depth`: ngón kẹp ôm sâu bao nhiêu tính từ mặt trên)
- Từ tư thế vật (nhiệm vụ 1) và bảng trên, tính:
  - **Hướng kẹp**: kẹp chúc thẳng xuống; trục x của `tcp` (phương hai ngón khép lại) song song với **cạnh ngắn** theo phương ngang của vật. Kiểm tra cạnh đó nhỏ hơn độ mở tối đa của kẹp (đo bằng thước kẹp, ghi vào cấu hình).
  - **Điểm gắp**: z = mặt trên của vật − `grip_depth`, nhưng đầu ngón không thấp hơn mặt bàn + khoảng hở an toàn.
  - **Điểm trên vật**: điểm gắp nâng lên `approach_dist`. Vật cao thì tăng khoảng này cho ngón kẹp không quệt vào vật khi đi tự do tới.
  - **Planning scene**: thêm vật (hình hộp đúng kích thước) và mặt bàn vào MoveIt để đoạn đi tự do tránh chúng; ở đoạn hạ Cartesian cuối cùng thì cho phép kẹp chạm vật (hoặc bỏ vật khỏi scene); sau khi kẹp thì gắn vật vào `tcp` (attached object) để đoạn mang vật đi cũng tránh va chạm.
- Code dùng lại được: `rc5_pick/rc5_pick/geometry.py` (`top_down_rotation`, `back_off`), `sequence.py` (dựng các bước), `runner.py` (chạy và kiểm tra từng bước), `moveit_client.py` (gọi IK, lập kế hoạch, đường thẳng Cartesian).

**Mở rộng nếu còn thời gian**: vật không dán tag. Tìm vật trên ảnh theo màu hoặc đường viền (OpenCV `findContours`, `minAreaRect` cho tâm và góc xoay). Vì vật nằm trên mặt bàn có độ cao đã biết, mỗi điểm ảnh (u, v) cho một tia sáng từ camera (nhân K⁻¹), giao tia đó với mặt phẳng bàn (đổi sang khung robot bằng T_base_cam) là ra vị trí 3D. Đây cũng là một cách để camera 2D "giả" camera 3D.

**Xong nhiệm vụ 2 khi**: đặt vật ở 10 vị trí và góc xoay ngẫu nhiên trong vùng làm việc, robot gắp thành công ít nhất 8/10 lần, luôn chạy `--dry-run` trước khi chạy thật.

### 5.4 Cách làm việc

- Mỗi nhiệm vụ một nhánh git (`feature/m4-camera-calib`, `feature/handeye-calib`, `feature/object-locator`, `feature/grasp-from-vision`), mở Pull Request cho Kiên xem. Xem mục 9 của hướng dẫn cài đặt.
- Phần logic tính toán (khớp điểm SVD, lọc nhiễu, tính điểm gắp) viết thành hàm Python thuần, không phụ thuộc ROS, kèm test `pytest` trong thư mục `test/` của gói, giống các gói hiện có. Node ROS chỉ là lớp vỏ gọi các hàm đó.
- Chạy trên robot thật: lần đầu luôn có Kiên đứng cạnh, tay gần E-STOP, robot ảo hoặc `--dry-run` trước.
- Không sửa PAC trên RC5, không sửa `rc5_control`, `rc5_driver` khi chưa thống nhất với Kiên.
- Lộ trình gợi ý: tuần 1 cài máy, chạy robot ảo, xong M4; tuần 2 nhiệm vụ 3; tuần 3 nhiệm vụ 1; tuần 4 nhiệm vụ 2 và thử gắp trên robot thật cùng Kiên.

---

## 6. Tài liệu tham khảo

- ROS 2 Jazzy: <https://docs.ros.org/en/jazzy/>
- MoveIt 2: <https://moveit.picknik.ai/main/index.html>
- TF2 (khái niệm và hướng dẫn): <https://docs.ros.org/en/jazzy/Tutorials/Intermediate/Tf2/Tf2-Main.html>
- Quy ước trục và tên khung (REP 103, REP 105): <https://www.ros.org/reps/rep-0103.html>, <https://www.ros.org/reps/rep-0105.html>
- Hiệu chuẩn camera ROS: <https://docs.ros.org/en/jazzy/p/camera_calibration/>
- OpenCV hiệu chuẩn camera và hand-eye (`calibrateCamera`, `solvePnP`, `calibrateHandEye`, `calibrateRobotWorldHandEye`): <https://docs.opencv.org/4.x/d9/d0c/group__calib3d.html>
- R. Tsai, R. Lenz (1989), *A new technique for fully autonomous and efficient 3D robotics hand/eye calibration*; F. Park, B. Martin (1994), *Robot sensor calibration: solving AX = XB on the Euclidean group*.
- Luận văn tham khảo: thư mục `ros2_arctos_HCMUT/Thesis_Cat/` trong repo này.
- Chi tiết kỹ thuật các mốc đã làm: `rc5_pick_and_place/README.md`.
