# Kiểm tra mô hình URDF (RViz/MoveIt) với robot thật

Người viết: Kiên. Cập nhật: 16/12/2026. Script: [`rc5_pick_and_place/scripts/model_check.py`](../rc5_pick_and_place/scripts/model_check.py).

## 1. Mục đích

Kiểm tra robot trong RViz/MoveIt có trùng robot thật không, **chỉ xét sáu trục J1–J6**. Ở mỗi tư thế, script so:

| # | So cái gì | Lấy từ ROS | Lấy từ RC5 |
|---|---|---|---|
| 1 | Góc khớp | `/joint_states` | J1..J6 trên màn hình RC5 |
| 2 | Vị trí tâm mặt bích J6 | TF `base_link -> link_6` (khung RViz/MoveIt dùng) cộng 28 mm dọc trục z của `link_6` | X, Y, Z trên RC5 (TOOL0, WORK0) |
| 3 | Hướng mặt bích | như trên | RX, RY, RZ trên RC5 |

Thêm `--moveit` thì so luôn `/compute_fk` của MoveIt với TF, để chắc MoveIt và RViz dùng cùng một mô hình.

Không tính hai thứ:

- **Kẹp**: so tại mặt bích (TOOL0 của RC5), nên kẹp khác mô hình cũng không ảnh hưởng.
- **Bệ thép**: test tính từ `base_link` (mặt dưới đế robot). Trong URDF bệ là khâu con nằm dưới `base_link`, nên không ảnh hưởng.

Hệ đế của RC5 và `base_link` có thể xoay khác nhau quanh trục J1 (ví dụ 90°) và lệch gốc theo chiều cao. Script tự tìm phép xoay và phép dịch khớp nhất rồi mới tính sai số; phần sai số còn lại mới là chỗ mô hình khác robot (chiều dài khâu, góc lệch).

## 2. Bước 0: tự kiểm, không cần robot

Kiểm tra script chạy đúng trên máy mình (dữ liệu giả sinh từ chính URDF, kết quả phải ĐẠT, lệch cỡ 0,02 mm):

```bash
source ~/ros2_ws/install/setup.bash
cd ~/ros2_ws/src/<thư mục repo>/rc5_pick_and_place/scripts
xacro $(ros2 pkg prefix --share rc5_description)/urdf/rc5.xacro > /tmp/rc5.urdf
python3 model_check.py demo --urdf /tmp/rc5.urdf --source urdf
```

Cần `numpy` và `python3-yaml` (thường đã có cùng ROS 2 Jazzy; thiếu thì `sudo apt install python3-numpy python3-yaml`).

## 3. Đo trên robot thật

### 3.1 Chạy hệ thống

An toàn như các bài thử khác: tay gần nút E-STOP, `SPEED` trong TASK32 để thấp.

Chọn **một** trong hai cách (không chạy cùng lúc vì cùng dùng cổng RS-232):

- **Cách 1, jog bàn phím** (dễ nhất):
  ```bash
  ros2 run rc5_driver jog_all                       # terminal 1
  ros2 launch rc5_control mirror.launch.py          # terminal 2
  ```
- **Cách 2, có MoveIt** (để kiểm tra thêm MoveIt):
  ```bash
  ros2 launch rc5_moveit_config real.launch.py hw:=true port:=/dev/ttyUSB0
  ros2 service call /rc5_trajectory_executor/enable std_srvs/srv/SetBool "{data: true}"
  ```
  Di chuyển robot bằng bảng dạy (chế độ Thật) hoặc Plan & Execute trong RViz.

### 3.2 Trên RC5

- Dùng **TOOL0** và **WORK0** (không dùng tool hay work của kẹp). Nếu đang đặt tool khác, X Y Z sẽ là đầu tool chứ không phải mặt bích.
- Mở màn hình vị trí hiện tại, chọn hiển thị dạng toạ độ (X, Y, Z, RX, RY, RZ). Ghi thêm J1..J6 nếu được.
- Nếu RC5 không cho xem X, Y, Z khi chương trình PAC đang chạy: dừng lại, báo Kiên. **Không tự sửa PAC.**

### 3.3 Ghi số liệu

```bash
python3 model_check.py record              # cách 1
python3 model_check.py record --moveit     # cách 2
```

Ở mỗi tư thế:

1. Đưa robot tới tư thế, chờ robot **đứng yên** hẳn.
2. Nhấn Enter. Script lấy `/joint_states` trong 0,5 s (báo lỗi nếu robot còn chạy) và TF, in góc khớp ROS và vị trí mặt bích theo mô hình.
3. Gõ `X Y Z RX RY RZ` đọc trên RC5, cách nhau bằng dấu cách, **dấu chấm thập phân**. Ví dụ: `512.34 -20.10 640.55 179.80 1.25 -89.90`.
4. Gõ `J1 J2 J3 J4 J5 J6` trên RC5, hoặc Enter để bỏ qua.

Chưa kịp đọc RC5 thì nhấn Enter để bỏ qua, điền sau vào file YAML (mục `rc5_pose`). Gõ `q` để kết thúc, script tự in báo cáo.

File kết quả: `model_check_<ngày giờ>.yaml` và `model_check_<ngày giờ>.urdf` (mô hình đang chạy, lấy từ `/robot_description`). Chạy lại `record --out <file cũ>.yaml` để đo tiếp vào file đó.

### 3.4 Chọn tư thế

- **6–10 tư thế**, tất cả trong vùng an toàn (không va bàn, giá camera, bệ).
- J1 đổi trong khoảng ±45°; J2, J3, J5 mỗi khớp đổi ít nhất 30°; J4 và J6 lấy vài giá trị khác nhau (để kiểm tra hướng và điểm mặt bích).
- Gợi ý (kiểm tra va chạm trong RViz trước khi chạy): `(0, 0, 90, 0, 0, 0)`, `(30, 20, 70, 0, 45, 0)`, `(-30, 35, 60, 45, -30, 90)`, `(45, -10, 110, -60, 60, -45)`, `(15, 40, 40, -30, -60, 30)`, `(-15, -20, 120, 120, 75, -90)`.

## 4. Đọc kết quả

In lại báo cáo bất cứ lúc nào, không cần robot:

```bash
python3 model_check.py report model_check_<ngày giờ>.yaml
python3 model_check.py report model_check_<ngày giờ>.yaml --urdf rc5_sua.urdf   # thử URDF đã sửa
```

| Mục | Ý nghĩa | Ngưỡng |
|---|---|---|
| 1. Góc khớp | ROS và RC5 phải giống hệt (cùng nguồn CURJNT). Lệch là lỗi đọc số hoặc đổi đơn vị trong bridge | ĐẠT ≤ 0,05° |
| 2. Gắn hệ đế | Góc xoay đế phải là bội của 90°, dịch X, Y ≈ 0. dZ khác 0: gốc đế RC5 và `base_link` ở độ cao khác nhau, hoặc chiều cao J2 trong URDF lệch | ghi nhận |
| 3. Tâm mặt bích | Sai số vị trí sau khi gắn hệ đế. Đây là kết quả chính | ĐẠT ≤ 1 mm, DÙNG ĐƯỢC ≤ 3 mm |
| 4. Hướng mặt bích | Script tự chọn cách hiểu RX, RY, RZ khớp hơn và tự tìm góc lệch cố định giữa `link_6` và TOOL0 (chỉ là quy ước khung) | ĐẠT ≤ 0,2° |
| 5. Chẩn đoán | Điểm mặt bích ước lượng từ dữ liệu; cho biết lỗi do điểm mặt bích hay do chiều dài khâu | ghi nhận |

**Dự kiến**: chạy thử với robot giả có kích thước theo catalog DENSO (d1 = 335, a1 = 75, a2 = 365, a3 = 90, d4 = 405, d6 = 80 mm), hướng mặt bích khớp nhưng vị trí lệch khoảng 8 mm RMS, lớn nhất khoảng 12 mm. Nguyên nhân có thể là đoạn J2→J3 trong `rc5.xacro` lệch ngang 12,3 mm và chiều cao J2 là 333 mm. Đo thật sẽ cho biết robot thật có đúng như vậy không.

## 5. Gửi lại kết quả

Commit file `.yaml` và `.urdf` vào nhánh `test/model-check`, thư mục `rc5_pick_and_place/scripts/model_check_data/`, kèm một dòng ghi chú: cách chạy (1 hay 2), RC5 đọc X Y Z ở màn hình nào, có vấn đề gì không. Chưa sửa `rc5.xacro` cho tới khi cả nhóm xem kết quả.
