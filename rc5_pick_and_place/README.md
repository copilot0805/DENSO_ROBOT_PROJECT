# rc5_pick_and_place

Đồ án HK261-DAGD1-391: điều khiển cánh tay DENSO VS-6577 (bộ điều khiển RC5) qua ROS 2 Jazzy, có MoveIt 2, camera eye-to-hand, gắp tự động: đi tự do tới gần vật rồi tiếp cận bằng servo thị giác dựa trên vị trí (PBVS) vòng kín.

Repo làm lại từ đầu. Mã nối với RC5 (PAC và `rc5_driver`) lấy lại từ repo cũ `rc5_teleop_system` của nhóm, đã chạy trên robot thật; URDF và cấu hình MoveIt lấy từ repo luận văn `ros2_arctos_HCMUT` (Apache-2.0) rồi sửa cho Jazzy và cho đồ án này. Ghi nguồn này trong báo cáo.

Hướng dẫn cài đặt máy, cấu hình phần cứng (usbipd attach/detach) và tài liệu cho thành viên mới: thư mục `docs/` ở gốc repo DENSO_ROBOT_PROJECT.

## Quyết định đã chốt

| Việc | Chọn |
|---|---|
| ROS 2 | Jazzy, chạy trong WSL2 (Ubuntu 24.04) |
| Nối với RC5 | RS-232 (UART) 115200 8N1, chuỗi `j1,...,j6#LEN` (độ nhân 100) |
| Quỹ đạo MoveIt xuống RC5 | Bộ chạy quỹ đạo `FollowJointTrajectory` của nhóm, gửi có kiểm soát như `rc5_driver` (cách b); `ros2_control` là dự phòng (cách a) |
| Đường đi | Đoạn tự do: lập kế hoạch khớp, chạy tới điểm chờ trên vật. Khoảng 10 đến 20 cm cuối: tiếp cận vật bằng PBVS vòng kín (M9); nhấc lên, hạ xuống chỗ đặt: `computeCartesianPath`. Cartesian cũng là đường dự phòng cho đoạn tiếp cận khi chưa có hoặc mất PBVS |
| Giữ hướng kẹp | Chỉ khi chuẩn bị gắp và nhấc vật |
| Servo thị giác | **PBVS vòng kín, kiểu nhìn và đi động** (dynamic look-and-move): mỗi ảnh (khoảng 4/s) đo tư thế tag trên kẹp và tag trên vật, sai số là tư thế đầu kẹp so với tư thế gắp, bước sửa = λ lần sai số (có giới hạn), gửi qua topic jog của `rc5_control`, lặp tới khi lệch dưới 2 mm và 1°. Camera thấy cả kẹp và vật (endpoint closed-loop) nên sai số hiệu chuẩn tay–mắt không làm lệch điểm gắp. (Trước 13/12 ghi "nhìn rồi gắp": đó là vòng hở, chưa đủ yêu cầu đề) |
| Cảm biến | Camera 2D giả camera 3D bằng AprilTag (biết cạnh tag thì tính được tư thế 3D). Camera 3D và đám mây điểm: M10 nếu mượn được camera |
| Nhận dạng | Bước đầu: tư thế vật gán cứng trong `base_link` (M7); sau đó từ camera (M6) |
| Ghi và phát lại | Lưu điểm khớp và trạng thái kẹp ra YAML |
| Camera | Cố định ngoài robot (eye-to-hand), nhìn xiên 30 đến 45° vào vùng gắp, gốc tọa độ tại mắt camera (`camera_optical_frame`, trục z hướng ra cảnh vật). Một tag gắn cố định trên kẹp cho hiệu chuẩn (M5) và PBVS (M9). (Trước 13/12 camera gắn tạm trên đầu robot; khung camera trong URDF vẫn treo dưới `link_6`, sẽ sửa ở M5) |

## Cấu trúc

```
rc5_pick_and_place/
├── pac/                 chương trình PAC trên RC5 (MAIN2, TASK02, TASK12, TASK32, GET_J2)
├── rc5_driver/          C++: cầu UART + jog bàn phím (M0)
├── rc5_description/     URDF, mesh, khung tcp và camera_link (M1)
├── rc5_moveit_config/   MoveIt 2 cho Jazzy, robot ảo bằng mock_components (M1)
├── rc5_control/         Python: robot ảo đi theo robot thật (M1); bộ chạy quỹ đạo MoveIt -> RC5 (M2)
├── rc5_gripper/         Python: driver kẹp Waveshare ST3215, phục vụ /hand_controller (M2b)
├── rc5_pick/            Python: chuỗi gắp đặt tự động qua MoveIt, vật gán cứng (M7)
├── rc5_teach/           Python: dạy tay và phát lại chương trình YAML (M3)
├── rc5_vision/          Python: camera USB (OpenCV), hiệu chuẩn nội, nhận AprilTag (M4); sẽ thêm M5, M6, M9
└── scripts/             check_env.sh, model_check.py (so URDF với robot thật, xem ../docs/05)
```

## Tiến độ theo mốc

| Mốc | Nội dung | Trạng thái |
|---|---|---|
| M0 | Jog robot thật qua RS-232 (`rc5_driver`, PAC) | Xong, chạy trên robot thật |
| M1 | URDF, MoveIt, robot ảo (`rc5_description`, `rc5_moveit_config`) | Xong, robot ảo trùng tư thế robot thật (12/12) |
| M2 | Bộ chạy quỹ đạo MoveIt -> RC5 (`rc5_control`) | Xong, chạy trên robot thật (12/12) |
| M2b | Driver kẹp ST3215 (`rc5_gripper`) | Xong: chạy trên kẹp thật qua topic, action và MoveIt (12/12) |
| M3 | Ghi và phát lại YAML (`rc5_teach`) | Xong trên robot thật: lệnh `teach`/`replay` và bảng dạy (13/12 dạy và phát lại `demo3` 19 bước, có kẹp) |
| M7 | Chuỗi gắp tự động với vật ở tư thế gán cứng, đoạn Cartesian giữ hướng kẹp (`rc5_pick`) | Xong, chạy trên robot thật với tư thế dạy bằng `pose_capture` (12/12) |
| M4 | Camera 2D, hiệu chuẩn nội camera, nhận AprilTag (`rc5_vision`) | Code xong, test bằng ảnh tổng hợp (OpenCV 4.6 và 5.0) đạt. Chưa chạy với camera thật |
| M5 | Hiệu chuẩn camera với robot, eye-to-hand (tìm `base_link -> camera_optical_frame` và tag kẹp so với `tcp`) | Chưa làm. Giao cho Nguyên, xem `../docs/02_KIEN_THUC_DU_AN_VA_NHIEM_VU.md` |
| M6 | Node tính tư thế vật trong `base_link` từ camera | Chưa làm. Giao cho Nguyên |
| M8 | Nhìn rồi đi (vòng hở): tư thế vật từ camera thay tư thế gán cứng của M7, tính tư thế gắp theo hình dạng vật, đi tự do tới điểm chờ | Chưa làm. Phần thị giác giao cho Nguyên, Kiên tích hợp |
| M9 | Servo thị giác PBVS vòng kín (eye-to-hand, tag trên kẹp) cho đoạn tiếp cận vật, node `pbvs_servo` | Chưa làm. Thuật toán: Nguyên; nối với robot qua topic jog: Kiên |
| M10 | Đám mây điểm từ camera 3D: tách mặt bàn, tìm vật không cần tag | Chờ có camera 3D |

## Quy ước khung toạ độ và khớp

- Khớp `joint_1` đến `joint_6` ứng với `j1` đến `j6` trong chuỗi gửi cho RC5 (thứ tự cố định).
- Giới hạn khớp theo catalog VS-6577: J1 ±170°, J2 từ −100° đến +135°, J3 từ −119° đến +169°, J4 ±190°, J5 ±120°, J6 ±360°. Bản luận văn ghi J5 ±90°, ở đây đã sửa.
- `base_link` là khung của URDF (xuất từ CAD), có thể lệch trục so với khung cơ sở trong RC5 (ở tư thế gập hiện tại, trục kẹp chỉ về phía +y). Tư thế vật gán cứng viết trong khung này, đừng lấy số đọc từ màn hình của RC5.
- `tcp`: điểm kẹp, trục z là hướng tiếp cận, trục x là phương hai ngón khép lại. Mặc định cách mặt bích 0,142 m (ước từ mesh); đo lại bằng thước rồi sửa `tcp_z` trong `rc5.xacro`.
- `camera_link` và `camera_optical_frame`: vị trí hiện là giá trị tạm; sẽ thay bằng kết quả hiệu chuẩn tay–mắt (M5).
- `pedestal`: bệ thép 30 × 60 × 2,5 cm dưới đế robot (thêm 13/12). Khung ở tâm mặt trên, mặt trên trùng đáy đế (z = 0), mặt dưới (mặt đất) ở z = −0,025; lưới trong hai file RViz hạ 2,5 cm cho trùng mặt đất. Cạnh dài 60 cm dọc trục y của `base_link` (phía trước robot): suy ra từ demo3, tia từ tâm robot ra vật cắt cạnh ngắn phía trước. Chốt robot ở giữa bệ (`pedestal_x` = `pedestal_y` = 0); nếu đo thấy lệch thì chỉnh hai tham số xacro này (công thức trong `rc5.xacro`), `pedestal:=false` để bỏ. MoveIt có tính va chạm với bệ (trừ `base_link`, `link_1`, `link_2`). Bốn góc mặt trên: `pedestal_corner_{front,back}_{left,right}`, dùng làm điểm biết trước khi hiệu chuẩn camera (cách C trong `../docs/02_KIEN_THUC_DU_AN_VA_NHIEM_VU.md`).
- Tag trên kẹp (đề xuất id 9): `camera_optical_frame -> tag_9` do `tag_detector` phát; `tcp -> tag_9` là hằng số từ hiệu chuẩn M5, chỉ dùng trong code PBVS (không phát lên cây TF dưới cùng tên vì một khung chỉ có một cha).

## Build

```bash
cd ~/ros2_ws
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install --packages-select rc5_driver rc5_description rc5_moveit_config rc5_control rc5_gripper rc5_pick rc5_teach rc5_vision
source install/setup.bash
```

## M0: jog robot thật

1. Trên RC5: nạp các file trong `pac/`, chạy `MAIN2`.
2. Đưa cổng USB–RS232 vào WSL (PowerShell quản trị: `usbipd attach --wsl --busid <id>`).
3. `ros2 run rc5_driver jog_all`, jog bằng phím (`?` xem trợ giúp).

## M1: robot ảo và MoveIt

Chỉ chạy một launch tại một thời điểm. Các launch này đều phát `/joint_states` và TF; chạy chồng lên nhau thì kẹp đóng mở liên tục và hình bị giật. Tắt launch cũ (Ctrl+C) trước khi chạy cái mới.

1. Xem URDF: `ros2 launch rc5_description view_robot.launch.py` (kéo thanh trượt, kiểm tra khung `tcp` và `camera_link`).
2. MoveIt với robot ảo: `ros2 launch rc5_moveit_config demo.launch.py`. Trong panel MotionPlanning chọn nhóm `arm`, kéo marker tới một điểm rồi Plan and Execute.
3. Robot ảo đi theo robot thật (kiểm tra chiều quay các khớp trước khi cho MoveIt gửi lệnh xuống robot):
   - Terminal 1: `ros2 run rc5_driver jog_all`
   - Terminal 2: `ros2 launch rc5_control mirror.launch.py`
   - Jog từng khớp một góc nhỏ, xem robot ảo quay cùng chiều với robot thật. Thử ba tư thế và so với góc khớp in ra.

## M2: MoveIt gửi quỹ đạo xuống robot

`rc5_trajectory_executor` (gói `rc5_control`) phục vụ `/arm_controller/follow_joint_trajectory` và `/hand_controller/follow_joint_trajectory`, nên MoveIt dùng nguyên cấu hình của robot ảo. Nó thay `ros2_control` của `demo.launch.py` và phát `/joint_states`.

RC5 không nhận thời gian cho từng điểm (TASK32 chạy `DRIVEA @P` với `SPEED` cố định), nên node bám theo hình dạng đường đi của MoveIt, không bám theo thời gian. Mỗi lần gửi, nó chọn điểm xa nhất trên đường mà vẫn cách vị trí thực không quá `max_lead_deg` (3,5°) ở mọi khớp, tối đa `max_inflight` (3) điểm chờ, giống gating của `jog_all`. Tốc độ do `SPEED` trong TASK32 quyết định. Đoạn Cartesian (hạ xuống vật, nhấc lên) được bám sát vì MoveIt đã chia nhỏ đường đi.

Trước khi chạy một quỹ đạo, node từ chối nếu: có điểm ngoài giới hạn khớp trừ lề 5°, robot cách điểm đầu quỹ đạo quá 3°, thiếu phản hồi `CURJNT`. Mất phản hồi giữa chừng thì ngừng gửi điểm mới. Huỷ hoặc lỗi chỉ ngừng gửi điểm mới, các điểm đã gửi (tối đa 3) robot vẫn đi nốt; dừng khẩn vẫn là nút E-STOP.

1. Thử bằng robot ảo trong node (không cần RC5): `ros2 launch rc5_moveit_config real.launch.py`, rồi Plan and Execute như ở M1.
2. Robot thật, chạy mỗi bước khi đã qua bước kiểm chiều khớp ở M1:
   - Đưa cổng USB–RS232 vào WSL, RC5 đang chạy `MAIN2`.
   - `ros2 launch rc5_moveit_config real.launch.py hw:=true port:=/dev/ttyUSB0`
   - Mặc định node TẮT ở chế độ này. Khi tay gần nút E-STOP: `ros2 service call /rc5_trajectory_executor/enable std_srvs/srv/SetBool "{data: true}"`
   - Bắt đầu bằng đích gần (một khớp, 5° đến 10°). Lưu ý: thanh Velocity/Acceleration Scaling của MoveIt KHÔNG làm robot thật chậm lại, vì RC5 chạy theo `SPEED` trong TASK32 (hiện 51). Muốn chạy thử chậm, hạ `SPEED` trong TASK32 (ví dụ 10 đến 20) rồi nạp lại lên RC5.
3. Kẹp mặc định là kẹp ảo (chỉ hiển thị trong RViz). Kẹp thật xem mục M2b.

## M2b: kẹp thật ST3215

Kẹp dùng servo Waveshare ST3215 nối Bus Servo Driver HAT (A) qua USB. `rc5_gripper` có ba phần:
- `st3215_gripper_node`: phục vụ `/hand_controller/follow_joint_trajectory`, phát `/rc5/gripper/position_rad` (vị trí đọc từ servo) và `/rc5/gripper/status`, nhận lệnh tay `/gripper/command` (`open`, `close` hoặc số rad).
- `st3215_probe`: công cụ đo, in vị trí servo; `--free` tắt lực giữ để bạn xoay kẹp bằng tay và ghi lại ticks.
- Khi chạy với `gripper:=st3215`, `rc5_trajectory_executor` ngừng làm kẹp ảo và chỉ đọc `/rc5/gripper/position_rad` để đưa vào `/joint_states` (chỉ một node phát `/joint_states`).

Cổng mặc định là đường dẫn cố định của HAT trên máy này: `/dev/serial/by-id/usb-1a86_USB_Single_Serial_5ABA005110-if00` (hiện trỏ tới `/dev/ttyACM0`; PL2303 của RC5 là `/dev/ttyUSB0`). Nên không cần truyền `port`.

Hành trình đo ngày 12/12 bằng `st3215_probe --free`: chặn cơ khí ở khoảng **11** và **1006** ticks. Thử trên kẹp thật: tăng ticks là đóng. Kẹp mở hẳn đọc ra ~3900, tức hành trình vắt qua mốc 0/4095; servo chế độ vị trí không đi vòng qua mốc này, nên lệnh mở từ ~3900 về 25 làm servo quay ngược và ép vào chặn. Cách sửa (một lần): `st3215_probe --center` (xoay kẹp tới nửa hành trình, Enter: vị trí đó thành 2048, lưu EEPROM), tắt/bật nguồn HAT kiểm tra, rồi `st3215_probe --free` đo lại và chép hai số gợi ý vào `ticks_open`, `ticks_close`. Node từ chối mọi lệnh khi servo nằm ngoài hành trình quá `max_outside_ticks`. Đã làm ngày 12/12: chặn mở 1245, chặn đóng 2498, config `ticks_open: 1265`, `ticks_close: 2490`, `tol_ticks: 8`. Ngày 13/12 sửa lại cơ khí kẹp, đo lại: chặn mở 1393, chặn đóng 2449, config `ticks_open: 1413`, `ticks_close: 2441` (đóng còn hở chút, giữ vậy cho đỡ hỏng vật).

Ba điều quan trọng:
- Đích không được nằm ngoài chặn cơ khí. Code cũ dùng `close = 3000`: servo ép vào chặn ở 1006, quá tải, rồi không chạy tiếp (lỗi gặp ngày 12/12).
- Khi kẹp chạm vật và dừng trước đích (đứng yên `stall_s` = 0,3 s), lệnh vẫn tính là thành công (log "có thể đang kẹp vật"), và đích được đổi thành chỗ chạm + `squeeze_ticks` (40) về phía đóng để giảm lực ép liên tục. Vật tuột thì tăng `squeeze_ticks`; `-1` là ép hết lực (dễ quá tải). `stall_is_success: false` để coi chạm vật là lỗi.
- Mỗi lúc chỉ một chương trình được mở cổng servo (probe, `gripper.launch.py`, `real.launch.py gripper:=st3215`, code kẹp cũ). Hai chương trình cùng hỏi servo thì đọc ra vị trí rác và pyserial báo `multiple access on port`. Driver khoá cổng và báo rõ nếu cổng đang bị dùng; kiểm bằng `fuser -v /dev/ttyACM0`.
- Nếu servo đang báo lỗi bảo vệ (quá tải, quá dòng, quá nhiệt), node tắt rồi bật lực giữ một lần trước lệnh kế tiếp. Lỗi servo hiện trong log của node và trong cột cuối của probe.

Các bước thử, kẹp trống và không có gì cản trong hành trình:
1. PowerShell quản trị: `usbipd list`, tìm thiết bị của HAT (khác PL2303 của RC5), rồi `usbipd bind --busid <id> --force` (một lần) và `usbipd attach --wsl --busid <id>`.
2. Trong WSL: `ls -l /dev/serial/by-id/` phải có dòng `usb-1a86_USB_Single_Serial_...`.
3. Đọc thử: `ros2 run rc5_gripper st3215_probe`. Phải thấy `ticks=...` thay đổi khi bạn xoay kẹp.
4. Đo lại hành trình nếu đổi cơ khí: `ros2 run rc5_gripper st3215_probe --free`, xoay kẹp tay tới mở hết rồi đóng hết, sửa `ticks_open`, `ticks_close` trong `rc5_gripper/config/st3215.yaml`.
5. Chạy riêng driver: `ros2 launch rc5_gripper gripper.launch.py`, rồi điều khiển tay ở terminal khác (xem khối lệnh dưới).
6. Qua MoveIt: `ros2 launch rc5_moveit_config real.launch.py gripper:=st3215`, chọn Planning Group `hand`, Goal State `close` hoặc `open`, Plan & Execute.

Lệnh tay (cần node kẹp đang chạy, qua `gripper.launch.py` hoặc `real.launch.py gripper:=st3215`):

```bash
ros2 topic pub --once /gripper/command std_msgs/msg/String "{data: open}"
ros2 topic pub --once /gripper/command std_msgs/msg/String "{data: close}"
ros2 topic pub --once /gripper/command std_msgs/msg/String "{data: '0.8'}"   # góc rad, 0.087 (đóng) .. 1.484 (mở)
ros2 topic echo /rc5/gripper/status        # [ticks, rad, tải, dòng, nhiệt độ, điện áp, lỗi]
# thử đúng đường MoveIt dùng (action), không cần RViz:
ros2 action send_goal /hand_controller/follow_joint_trajectory control_msgs/action/FollowJointTrajectory \
  "{trajectory: {joint_names: [gripper_gear_right_joint], points: [{positions: [0.087266], time_from_start: {sec: 1}}]}}"
```

Ánh xạ góc kẹp sang ticks đang tuyến tính giữa hai đầu mút; đủ cho đóng/mở. Độ rộng trung gian chính xác cần đo thêm.

## M7: chuỗi gắp đặt tự động (vật gán cứng)

`ros2 run rc5_pick pick_place` gọi MoveIt lần lượt từng bước (RViz chỉ chạy được một nhóm `arm` hoặc `hand` mỗi lần; nối tiếp các bước là việc của chương trình này):

1. mở kẹp, 2. về tư thế chờ `ready_joints_deg`, 3. đi tự do (OMPL) tới điểm trên vật, 4. hạ thẳng (Cartesian, giữ hướng kẹp), 5. đóng kẹp, 6. nhấc thẳng, 7. đi tự do tới trên chỗ đặt, 8. hạ thẳng, 9. mở kẹp, 10. rút thẳng lên, 11. về chờ.

Tư thế vật và chỗ đặt nằm trong `rc5_pick/config/pick_place.yaml` (khung `base_link`; trục Y là hướng robot vươn ra khi J1 = 0). Kẹp luôn chúc thẳng xuống; `yaw_deg` là góc của phương hai ngón khép quanh trục Z. Chương trình thử cả `yaw` và `yaw + 180°` (kẹp đối xứng nên như nhau) và chọn cái làm cổ tay xoay ít hơn.

Trước khi chạy mỗi đoạn, chương trình dừng (không chạy gì) nếu: không có IK, đoạn thẳng đi được dưới 99% (`min_fraction`), có bước nhảy khớp quá 8° giữa hai điểm liên tiếp, đoạn thẳng đi qua |J5| < 5° (điểm kỳ dị cổ tay), hoặc có điểm ngoài giới hạn khớp của bộ chạy quỹ đạo. Trước đoạn thẳng nó đổi `max_lead_deg`/`min_step_deg` của `rc5_trajectory_executor` sang 1,5°/0,5° để bám đường sát hơn, xong trả lại 3,5°/1,0°. Sau khi đóng kẹp, nếu kẹp đóng hết (không chạm gì) thì cảnh báo không có vật.

Chạy thử theo thứ tự:
1. Build: `colcon build --symlink-install --packages-select rc5_pick rc5_moveit_config` (RViz có thêm lớp `PickPlace`: khối xanh lá = vật, xanh dương = chỗ đặt, mũi tên = đoạn hạ thẳng).
2. Robot ảo, kẹp thật: `ros2 launch rc5_moveit_config real.launch.py gripper:=st3215`. Terminal khác: `ros2 run rc5_pick pick_place --dry-run` (chỉ lập kế hoạch cả chuỗi, không điều khiển kẹp; bấm Play ở Trajectory Slider để xem lại cả chuỗi, có cả lúc kẹp đóng/mở), rồi `ros2 run rc5_pick pick_place` (hỏi Enter trước mỗi bước; `s` bỏ qua bước, `q` dừng).
3. Dạy tư thế thật: `ros2 run rc5_driver jog_all` + `ros2 launch rc5_control mirror.launch.py`, jog cho kẹp ôm đúng chỗ vật (kẹp chúc thẳng xuống), chạy `ros2 run rc5_pick pose_capture --once`, dán dòng `{x: ..., y: ..., z: ..., yaw_deg: ...}` vào `pick:` trong `src/.../rc5_pick/config/pick_place.yaml`. Làm tương tự cho `place:`. Build lại `rc5_pick` (hoặc chạy với `--config <đường dẫn file trong src>`).
4. Robot thật (chỉ sau khi đạt mirror test và bài thử M2): hạ `SPEED` trong TASK32, `ros2 launch rc5_moveit_config real.launch.py hw:=true port:=/dev/ttyUSB0 gripper:=st3215`, bật executor bằng service `enable`, tay gần E-STOP, rồi `ros2 run rc5_pick pick_place`. Khi đã tin chuỗi: `--yes` (không hỏi), `--cycles 3 --swap` (gắp qua lại 3 lần).

Tuỳ chọn khác: `--only pick` (gắp và nhấc lên, giữ vật), `--only place`. Mặt bàn: bật `table.enabled` và đặt `table.z_top` khi đã đo, để OMPL không lập đường xuyên bàn. Ctrl+C huỷ lệnh đang chạy; điểm đã gửi xuống RC5 (tối đa 3) robot vẫn đi nốt, dừng khẩn vẫn là E-STOP.

Tư thế mặc định (`pick` 0; 0,55; 0,05 và `place` 0,25; 0,45; 0,05) chỉ để thử với robot ảo: mình đã kiểm bằng mô hình động học từ URDF là với kẹp chúc xuống thì cả chuỗi đi được và J5 không xuống dưới 16°. Vùng gần đế (y khoảng 0,35 đến 0,45 m, z thấp) có J5 gần 0, đoạn thẳng ở đó sẽ bị chặn.

## M3: dạy tay và phát lại

Dạy: đưa robot tới từng điểm rồi gõ lệnh để ghi. Chương trình lưu ở `~/rc5_programs/<tên>.yaml` sau mỗi lệnh (sửa tay được).

1. Có `/joint_states` của robot thật bằng một trong hai cách:
   - jog bằng bàn phím: `ros2 run rc5_driver jog_all` + `ros2 launch rc5_control mirror.launch.py`; muốn đóng/mở kẹp thật lúc dạy thì thêm `ros2 launch rc5_gripper gripper.launch.py`;
   - hoặc chạy `real.launch.py hw:=true ... gripper:=st3215`, kéo marker trong RViz rồi Plan & Execute tới từng điểm.
2. `ros2 run rc5_teach teach demo` rồi gõ: `p` (hoặc Enter) = điểm đi tự do tới cấu hình khớp hiện tại; `l` = điểm đi thẳng tới vị trí tcp hiện tại, giữ hướng kẹp lúc dạy; `o`/`c` = mở/đóng kẹp (kẹp thật đóng/mở luôn nếu node kẹp đang chạy); `w 1.5` = chờ 1,5 s; `u` = xoá bước cuối; `ls` = liệt kê; `q` = thoát. `--append` để dạy tiếp vào chương trình đã có.

Phát lại (cần `real.launch.py`; robot thật thì như M7: tắt `jog_all`, chạy launch, chạy lại MAIN2, bật service enable):

    ros2 run rc5_teach replay --list
    ros2 run rc5_teach replay demo --dry-run     # xem trong RViz
    ros2 run rc5_teach replay demo               # hỏi Enter trước mỗi bước
    ros2 run rc5_teach replay demo --yes --loop 3

Phát lại dùng cùng bộ chạy và các phép kiểm tra với M7 (IK, giới hạn khớp, đường thẳng ≥ 99%, bước nhảy khớp, điểm kỳ dị cổ tay). Điểm `p` được OMPL lập đường nên đường đi có thể khác đường jog lúc dạy, chỉ điểm đến là giống; đoạn nào cần đi đúng đường thẳng (hạ xuống vật, nhấc lên) thì dạy bằng `l`.

### Bảng dạy (cửa sổ, dễ dùng hơn RViz)

`ros2 run rc5_teach panel demo` (cần `real.launch.py` đang chạy; robot thật thì như trên: chạy lại MAIN2). Cùng file `~/rc5_programs/demo.yaml` với lệnh `teach`. Bố cục lấy theo bảng MoveIt-Servo và Joint Rotate trong luận văn (`denso_arm_metaquest`).

- **Nút − / +**: nhấn nhanh (dưới 0,3 s) là dời đúng một bước (ô "Bước khi nhấn nhanh": 0,1 đến 10 ° hoặc mm); giữ là chạy liên tục tới khi thả (thanh "Tốc độ khi giữ": tối đa 30°/s khớp, 100 mm/s XYZ, 30°/s xoay).
- **Tab "Khớp"**: mỗi khớp có số góc lớn ở giữa và thanh trượt ghi giới hạn hai đầu. Ở chế độ Ảo kéo thanh trượt để đặt thẳng góc (như tab Joints của RViz).
- **Tab "Đi thẳng XYZ"**: X±, Y± (Y+ là phía trước robot), Z±, xoay quanh Z, nút "Kẹp chúc xuống". Dòng trên cùng hiện tcp (mm), góc xoay và độ nghiêng so với phương thẳng đứng.
- **Phím (giữ được)**: Q/A J1, W/S J2, E/D J3, R/F J4, T/G J5, Y/H J6, ←/→ X, ↑/↓ Y, PgUp/PgDn Z, `,`/`.` xoay, Space = DỪNG.
- **Ảo**: chỉ robot bóng xanh trong RViz (lớp `Robot bóng (dạy)`) di chuyển. Bóng chuyển đỏ khi va chạm (kiểm bằng `/check_state_validity`), jog tự dừng trước chỗ va chạm và không cho ghi điểm đang va chạm.
- **Thật**: bấm sang Thật thì bảng hỏi rồi bật bộ chạy quỹ đạo. Jog đi thẳng xuống `rc5_trajectory_executor` qua topic `/rc5_trajectory_executor/jog` (không qua MoveIt nên phản hồi ngay); robot bóng màu cam hiện đích. Đích không vượt robot thật quá 3°, bộ chạy quỹ đạo không gửi xa hơn 2°, nên thả nút là robot dừng trong khoảng 2°. Bảng ngừng phát quá 0,3 s là bộ chạy quỹ đạo tự dừng.
- **Chương trình**: chọn một bước rồi "Đi tới" (robot tới tư thế bước đó), "Ghi đè" (thay bằng tư thế hiện tại), ▲ ▼, "Xoá". Bước mới chèn ngay sau bước đang chọn. Nháy đúp một bước = Đi tới.
- **Phát lại**: "Xem trước" lập kế hoạch từ tư thế robot bóng (bấm Play ở Trajectory Slider), "Chạy robot thật" chạy trên robot thật. "DỪNG" dừng jog, dừng phát lại sau điểm đang chạy; dừng khẩn vẫn là E-STOP.

Jog liên tục ở bộ chạy quỹ đạo (`rc5_control/jog_follower.py`): điểm mới luôn tính tiếp từ điểm đã gửi cuối, không tính lại từ vị trí thực như MoveIt Servo, nên không bị "giật lùi" khi robot chậm hơn lệnh (luận văn phải thêm Trend Learning để chặn hiện tượng này). Thông số: `jog_lead_deg` 2,0, `jog_min_step_deg` 0,5, `jog_max_inflight` 3, `jog_timeout_s` 0,3, `jog_stall_s` 3,0 (đổi bằng `ros2 param set`). Trạng thái: `ros2 topic echo /rc5_trajectory_executor/jog_state`.

Robot thật chạy mỗi đoạn ngắn với `SPEED` cố định trong TASK32, nên khi giữ nút với tốc độ thấp hơn nhiều so với `SPEED`, robot có thể đi từng nhịp nhỏ chứ không trơn hẳn. Dạy ở chế độ Ảo rồi phát lại vẫn là cách mượt nhất.

Bảng cần PyQt5 (`python_qt_binding`, có sẵn khi cài ROS desktop; nếu thiếu: `sudo apt install python3-pyqt5`).

## M4: camera và AprilTag

`rc5_vision` có node camera riêng bằng OpenCV (MJPG), vì `usb_cam` bị crash với MJPEG và đứng hình với YUYV khi camera đi qua usbipd. Node phát `/camera/image_raw`, `/camera/camera_info` và nhận lệnh lưu hiệu chuẩn `/camera/set_camera_info`. `tag_detector` nhận AprilTag 36h11 bằng OpenCV ArUco (chạy được với OpenCV 4.6 của Ubuntu 24.04), tính tư thế tag bằng `solvePnP` (IPPE_SQUARE) và phát TF `camera_optical_frame -> tag_<id>`, `/rc5_vision/tags`, `/rc5_vision/debug_image`.

Chuẩn bị (một lần):
1. `sudo apt install ros-jazzy-camera-calibration ros-jazzy-rqt-image-view v4l-utils`
2. Kiểm tra OpenCV có ArUco: `python3 -c "import cv2; print(cv2.__version__, hasattr(cv2, 'aruco'))"` phải in `True`.
3. Gắn camera vào WSL: `usbipd list`, `usbipd attach --wsl --busid <busid camera>`; trong WSL `v4l2-ctl --list-devices` (ảnh thường ở `/dev/video0`).
4. In bàn cờ (ví dụ 9×6 ô, cạnh 25 mm) và tag: `ros2 run rc5_vision make_tag --id 0 1 --size-mm 50` (file ở `~/rc5_tags`, mở từ Windows qua `\\wsl$\Ubuntu-D\root\rc5_tags`), in tỉ lệ 100%, đo lại cạnh ô vuông đen.

Chạy:
1. Chỉ camera: `ros2 launch rc5_vision vision.launch.py tags:=false`; xem bằng `ros2 run rqt_image_view rqt_image_view /camera/image_raw`. Log in số ảnh/s mỗi 10 s.
2. Hiệu chuẩn nội camera (bàn cờ 9×6 ô có 8×5 góc trong): `ros2 run camera_calibration cameracalibrator --size 8x5 --square 0.025 --ros-args -r image:=/camera/image_raw -p camera:=/camera`. Đưa bàn cờ khắp khung hình, gần xa, nghiêng, tới khi các thanh X, Y, Size, Skew xanh và nút CALIBRATE sáng; bấm CALIBRATE, chờ, rồi COMMIT. Node camera ghi ra `~/.ros/camera_info/rc5_cam.yaml` và dùng luôn.
3. Camera + tag: `ros2 launch rc5_vision vision.launch.py tag_size:=<cạnh đo được, m>`. Đặt tag cách camera một khoảng đo bằng thước (ví dụ 300 mm) rồi `ros2 topic echo /rc5_vision/tags`: `position.z` phải gần 0,30.
4. Trong RViz (đang chạy `real.launch.py` hoặc `mirror.launch.py`): tick lớp `Camera (M4)` để xem ảnh có khung tag; thêm display TF để thấy khung `tag_0`. Vị trí tag so với robot còn lệch vì `camera_link` trong URDF là giá trị tạm, sẽ sửa ở M5 (hiệu chuẩn tay–mắt).

## Thiết kế bước gắp (M7, M8, M9)

Khung `tcp`: trục z là hướng tiếp cận, trục x là phương hai ngón khép lại. Mọi tư thế dưới đây nằm trong `base_link`. Cho mỗi vật ở tư thế `P_obj`:

1. Mở kẹp.
2. Đi tự do (OMPL, không ràng buộc đường đi) tới tư thế **pre-grasp** (điểm chờ): cách vật `d_pre` (mặc định 0,15 m) dọc trục tiếp cận, hướng kẹp đã đúng vì hướng nằm trong tư thế đích. Đoạn này chạy đường nào cũng được.
3. Tiếp cận từ pre-grasp xuống **grasp**:
   - M7, M8: bằng `computeCartesianPath`, đường thẳng dọc trục tiếp cận, hướng không đổi, bước 5 mm. Chỉ chạy khi MoveIt giải được gần như trọn đường (`fraction` từ 0,99); không thì báo lỗi và không chạy.
   - M9: bằng PBVS vòng kín (mục dưới). Đích trượt dần từ pre-grasp xuống grasp, mỗi ảnh robot đi một bước sửa nhỏ. Cách Cartesian ở trên giữ làm dự phòng.
4. Đóng kẹp, dừng khi chạm vật.
5. Nhấc thẳng lên `d_lift` (10 đến 20 cm) bằng Cartesian, hướng không đổi.
6. Đi tự do tới điểm đặt, hạ Cartesian, mở kẹp, nhấc Cartesian, về home.

Hướng kẹp chỉ được giữ ở bước 3 và 5 (cộng với hướng đích ở bước 2), đúng như quyết định ở đầu file. Phần tư thế vật `P_obj` là đầu vào của bước 2: M7 gán cứng, M8 lấy từ camera. Ở M9, bước 3 không dùng `P_obj` trong `base_link` nữa mà dùng độ lệch kẹp–vật đo thẳng trong ảnh.

## Thiết kế PBVS (M9)

Ký hiệu: c là `camera_optical_frame`, G là tag trên kẹp, O là tag trên vật, T_A_B là tư thế khung B nhìn từ khung A.

```
mỗi ảnh mới (~4/s, bỏ ảnh cũ hơn 0,3 s):
  T_c_tcp  = T_c_G · (T_tcp_G)⁻¹          T_tcp_G: hằng số, từ hiệu chuẩn M5
  T_c_tcp* = T_c_O · T_O_tcp*             T_O_tcp*: tư thế gắp so với vật (M8), nâng lên d dọc trục z kẹp
  T_e      = (T_c_tcp)⁻¹ · T_c_tcp*  ->  (t_e, θu_e)
  bước     = λ·(t_e, θu_e), λ ≈ 0,3..0,5, |Δt| ≤ 5 mm, |Δθ| ≤ 2°
  T_base_cmd = T_base_tcp(lúc chụp ảnh) · bước
  /compute_ik (seed = góc hiện tại) -> /rc5_trajectory_executor/jog (JointState, rad, gửi lại mỗi ≤ 0,2 s)
  d giảm dần về 0 khi đã bám sát; xong khi |t_e| < 2 mm và góc < 1° trong 3 ảnh liền ở d = 0
dừng ngay (gửi jog rỗng) khi: mất tag kẹp > 0,5 s, quá 20 s, ra khỏi hộp an toàn, IK lỗi, jog_state báo lỗi
```

- T_base_cam (kết quả M5) không có mặt trong vòng lặp: camera thấy cả kẹp và vật nên sai số hiệu chuẩn tay–mắt bị khử. M5 vẫn cần cho bước 2 (đi tới điểm chờ) và cho T_tcp_G.
- Tag vật bị kẹp che khi tới sát: giữ tư thế vật đo trước đó (vật đứng yên), tiếp tục servo bằng tag kẹp.
- Không cần sửa `rc5_control`: lệnh jog đã chạy trên robot thật (bảng dạy). Bộ chạy đọc đích mới, đi tối đa 2° trước vị trí thật, tự dừng nếu 0,3 s không có lệnh.
- Chi tiết, cách thử trên robot ảo, tiêu chí xong: `../docs/02_KIEN_THUC_DU_AN_VA_NHIEM_VU.md` mục 5.4.

Khi chạy đoạn Cartesian trên robot thật: `rc5_trajectory_executor` bám sát đường đi nhưng RC5 chạy `DRIVEA @P` nên cắt góc nhẹ. Nên giảm `max_lead_deg` (khoảng 1,5°) và `min_step_deg` (khoảng 0,5°) trước đoạn này (`ros2 param set /rc5_trajectory_executor max_lead_deg 1.5`; node đọc lại mỗi quỹ đạo). Tốc độ hạ xuống vật vẫn là `SPEED` của TASK32; muốn chậm hơn ở đoạn gần vật cần thêm lệnh tốc độ vào giao thức (việc của M7).

## Vấn đề đã biết (làm sau)

1. **RC5 báo lỗi 15A4 ("Received delimiter error", mức 3).** Thỉnh thoảng sau một lúc jog tay, RC5 báo lỗi này, dừng chạy chương trình và robot đứng im, `CURJNT` mất, bấm OK trên pendant vẫn không hồi. Phía PC chỉ in `Mat CURJNT ... dung gui lenh`. Chưa biết nguyên nhân. Giả thuyết: (a) byte lỗi hoặc mất trên đường WSL, usbipd, PL2303, dây; (b) `FLUSH #1` trong TASK12 cắt ngang một gói đang tới; (c) gói thiếu trường làm TASK12 treo `I1` (TASK12 đang Running ở dòng 56, trong vòng lặp tách số, khi lỗi hiện). Lần sau xảy ra thì chụp danh sách chương trình đủ 6 dòng và lịch sử lỗi trên pendant. Hướng sửa: PAC chịu lỗi (bắt lỗi, xả bộ đệm, đọc tiếp, kiểm đủ 6 trường), thêm checksum thật vào gói, kiểm cài đặt cổng COM trên RC5. Ngày 12/12 lỗi này xuất hiện ngay sau khi tắt `jog_all` rồi chạy launch (cổng bị đóng/mở lại): robot không nhúc nhích dù PC đã gửi lệnh. Cách hồi đã thử thành công: bấm OK, dừng hết task, chạy lại MAIN2. Nên chạy launch (mở cổng) trước, rồi mới chạy MAIN2. Cũng ngày 12/12: để robot đứng yên lâu không làm gì, pendant cũng báo 15A4. Giả thuyết chưa kiểm: chế độ tiết kiệm điện USB của Windows (USB selective suspend) làm bộ chuyển PL2303 sinh byte rác; thử tắt USB selective suspend trong Power Options.
2. **Hàng đợi PAC có 100 ô**, chỉ về 0 khi rỗng, nên cứ khoảng 100 điểm (khoảng 160° đường đi) robot dừng ngắn một lần. Sửa bằng hàng đợi vòng trong TASK12 và TASK32 (phải nạp lại PAC).
3. **Tốc độ robot thật do `SPEED` trong TASK32** (và có thể cả hệ số tốc độ đặt trên pendant), không phụ thuộc thanh Velocity Scaling của MoveIt.
4. **Giới hạn J2 trong executor là −95°** (−100° trừ lề 5°); MoveIt vẫn có thể lập kế hoạch tới −100° rồi bị từ chối lúc chạy. Chưa siết giới hạn bên MoveIt.
5. **Chưa kiểm**: chiều quay khớp so với robot thật (mirror test), `tcp_z` = 0,142 m, khung `base_link` so với khung cơ sở RC5, hành trình ticks của kẹp (đo lại 13/12 sau khi sửa cơ khí: 1393–2449).

Test phần logic không cần ROS: `python3 -m pytest test` trong từng gói `rc5_control`, `rc5_gripper`, `rc5_pick`, `rc5_teach`, `rc5_vision`.

Kiểm tra môi trường: `bash scripts/check_env.sh`.
