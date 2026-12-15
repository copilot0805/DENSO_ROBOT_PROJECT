# Kết quả thực hiện phần camera (M4 → M8)

Người thực hiện: Nguyễn Lê Khôi Nguyên. Cập nhật: 15/12/2026.

File này ghi **những gì đã làm và đo được**, viết dần theo từng mốc. Phần chưa làm (lý thuyết, cách làm, kế hoạch GĐ2) nằm ở [`04_LY_THUYET_VA_KE_HOACH_GD2.md`](04_LY_THUYET_VA_KE_HOACH_GD2.md). Mốc nào xong thì chuyển từ 04 sang đây.

| Mốc | Nội dung | Trạng thái 15/12 |
|---|---|---|
| M4 | Camera, hiệu chuẩn nội, kiểm tra đo khoảng cách bằng AprilTag | ✅ Xong (mục 1) |
| M5 | Hiệu chuẩn camera với robot (eye-to-hand) | ✅ Cách A, mức GĐ1 (mục 2) |
| M6 | Node `object_locator` | 🟡 Đã thiết kế, đang hiện thực (mục 3) |
| M8 | Nhìn rồi đi (vòng hở) | ⏳ Chưa làm |

---

## 1. M4: camera và hiệu chuẩn nội

### 1.1 Mục tiêu

Làm cho camera "đo" được: biết mô hình chiếu của camera (ma trận nội K, hệ số méo D), từ đó tính được tư thế 3D của AprilTag so với camera. Tiêu chí xong (docs/02 §5.0): có file hiệu chuẩn nội, sai số chiếu lại, bảng sai số khoảng cách ở nhiều mức, ảnh debug có khung tag đúng.

### 1.2 Thiết bị và cấu hình

| Hạng mục | Giá trị | Ghi chú |
|---|---|---|
| Camera | UGREEN Camera 4K, VID:PID `eba4:6579` | **Khác docs/01** (`0c45:636f`, "2K"). Nhận camera theo tên trong `usbipd list` |
| Chế độ ảnh | 640×480, MJPG | `vision.yaml` đặt 15 ảnh/s |
| Lấy nét | Tắt autofocus, `focus_absolute=675` | Lấy nét làm đổi tiêu cự nên đổi K; phải khoá trước khi hiệu chuẩn và giữ nguyên về sau. Giá trị bị mất khi rút cắm camera, phải đặt lại |
| Bàn cờ | 9×6 ô (8×5 góc trong), cạnh 25 mm, in giấy dán bìa | Đo lại cạnh ô bằng thước |
| Tag | AprilTag 36h11, id 0, cạnh 50 mm | `tag_size:=0.05` |

Lệnh khoá lấy nét:

```bash
v4l2-ctl -d /dev/video0 -c focus_automatic_continuous=0
v4l2-ctl -d /dev/video0 -c focus_absolute=675
```

### 1.3 Quy trình

1. Attach camera vào WSL (`usbipd bind --force` một lần, `usbipd attach --wsl --busid <BUSID>` mỗi lần), khoá lấy nét.
2. `ros2 launch rc5_vision vision.launch.py tags:=false`, xem ảnh bằng `rqt_image_view`.
3. Hiệu chuẩn nội bằng `camera_calibration`:

   ```bash
   ros2 run camera_calibration cameracalibrator --size 8x5 --square 0.025 \
     --ros-args -r image:=/camera/image_raw -p camera:=/camera
   ```

   Camera đặt cố định, cầm bàn cờ đưa khắp khung hình, gần, xa, nghiêng tới khi các thanh X, Y, Size, Skew đủ. CALIBRATE rồi COMMIT. Làm hai lần, giữ lần 2 (có thêm mẫu sát mép ảnh).
4. Kiểm chéo sai số chiếu lại trên bộ ảnh mới (mục 1.5).
5. Kiểm tra đo khoảng cách bằng tag: `ros2 launch rc5_vision vision.launch.py tag_size:=0.05`, so với thước (mục 1.6).

![Bàn cờ dùng để hiệu chuẩn nội](img/m4/m4_01_banco_hieu_chuan.jpg)

### 1.4 Kết quả hiệu chuẩn nội

File: `~/.ros/camera_info/rc5_cam.yaml`, bản lưu trong repo: `rc5_pick_and_place/rc5_vision/config/calib/rc5_cam_ugreen4k.yaml`.

| Tham số | Giá trị | Nhận xét |
|---|---|---|
| fx, fy | 699,35 · 703,56 px | Chênh 0,6 %: pixel gần vuông |
| cx, cy | 319,53 · 234,57 px | Lệch tâm ảnh lý tưởng (320, 240) dưới 6 px |
| D (plumb_bob: k1, k2, p1, p2, k3) | 0,06904 · −0,13837 · −0,00404 · −0,00532 · 0 | Méo nhỏ |
| Góc nhìn (tính từ K) | ngang 49,2°, dọc 37,7° | |
| Vùng thấy được khi nhìn thẳng | 0,46 × 0,34 m ở 0,5 m; 0,73 × 0,55 m ở 0,8 m | Dùng khi đặt camera |

Góc nhìn tính bằng 2·atan(320/fx) và 2·atan(240/fy).

### 1.5 Kiểm chéo sai số chiếu lại

`camera_calibration` bản 5.0.13 không in sai số chiếu lại (reprojection error) khi COMMIT. Vì vậy kiểm chéo bằng **25 ảnh bàn cờ mới, không dùng lúc hiệu chuẩn**, khoảng cách 0,26–0,48 m. Với mỗi ảnh: tìm góc bàn cờ, `solvePnP` với K, D đã có, chiếu lại các góc lên ảnh, tính RMS khoảng cách giữa góc tìm được và góc chiếu lại.

| Nhóm ảnh | RMS (px) |
|---|---|
| Toàn bộ 25 ảnh | 0,633 |
| Bàn cờ cách ≥ 0,35 m | **0,459** |
| Bàn cờ cách < 0,35 m | 0,943 |

Nhận xét:
- Ở xa (≥ 0,35 m) RMS dưới 0,5 px, mức tốt cho camera webcam.
- Ở gần sai số tăng gấp đôi, nhiều khả năng do nằm ngoài vùng nét của `focus_absolute=675` (lấy nét cho khoảng làm việc 0,6–1 m), ảnh mờ làm góc bàn cờ kém chính xác.
- Góc ở mép ảnh không lệch hơn góc ở giữa: mô hình méo đủ tốt.
- Kết luận: không cần hiệu chuẩn lại cho vùng làm việc 0,6–1 m.

### 1.6 Kiểm tra đo khoảng cách bằng tag

So khoảng cách camera báo d = √(x² + y² + z²) (số mm vẽ trên `debug_image`) với khoảng cách đo bằng thước từ mặt kính camera tới tâm tag. Tag id 0, cạnh 50 mm, một tag trong khung.

| Lần đo | Thước (mm) | Camera (mm) | Sai số |
|---|---|---|---|
| Tag kê trên hộp | 358 | 358 | ≈ 0 mm |
| Tag trên sàn | 501 | 505 | +4 mm (0,8 %) |
| Tag trên sàn, lần 2 | 499 | 501 | +2 mm (0,4 %) |
| Camera trên giá cố định, tag 50 mm (id 1) | ≈ 572 | 577 | +5 mm (0,9 %) |

| ![358 mm](img/m4/m4_02_tag_358mm.jpg) | ![505 mm](img/m4/m4_03_tag_505mm.jpg) | ![501 mm](img/m4/m4_04_tag_501mm.jpg) |
|---|---|---|

Đối chiếu với lý thuyết: khoảng cách PnP tỉ lệ nghịch với cạnh tag trên ảnh, s = fx·S/Z (S cạnh tag thật). Sai lệch δs trên ảnh cho sai số tương đối δZ/Z ≈ δs/s. Với δs ≈ 0,5 px:

| Khoảng cách | Cạnh tag 50 mm trên ảnh | Sai số chiều sâu ước lượng |
|---|---|---|
| 0,36 m | 97 px | ~2 mm |
| 0,5 m | 70 px | ~4 mm |
| 0,7 m | 50 px | ~7 mm |
| 1,0 m | 35 px | ~14 mm |

Số đo thực (0–4 mm ở 0,36–0,5 m) khớp với ước lượng. Hệ quả cho các mốc sau: ở khoảng cách làm việc 0,7–0,8 m, sai số chiều sâu của tag 50 mm cỡ 7–9 mm, gần ngưỡng 10 mm của M5. Muốn tốt hơn: đặt camera gần hơn (≤ 0,7 m), dùng tag to hơn, hoặc trung bình nhiều ảnh khi lấy mẫu M5.

Phần khoảng cách 0,6–1 m chưa đo được bằng thước khi camera còn gắn trên robot. Sẽ đo bổ sung ở vị trí giá cố định khi lấy mẫu M5.

### 1.7 Vấn đề phát hiện

**a. Tag khác cỡ phải khai báo cạnh riêng.** Lúc thử, `tag_detector` chỉ được đặt `tag_size:=0.05`, nên mọi tag đều bị coi là cạnh 50 mm. Tag in cỡ khác thì khoảng cách bị sai theo tỉ lệ cạnh giả định / cạnh thật. Ví dụ đo được: tag id 9 (in nhỏ, dự định dán lên kẹp) báo 728 mm trong khi các tag 50 mm cạnh nó báo 451–488 mm. Tỉ lệ 728/490 ≈ 1,49, suy ra cạnh thật tag id 9 khoảng 34 mm.

![Tag id 9 cỡ nhỏ bị báo sai khoảng cách](img/m4/m4_05_nhieu_tag_id9_sai.jpg)

Nguyên nhân: nếu phóng to vật lên k lần đồng thời đẩy ra xa k lần, ảnh chiếu không đổi (u = fx·X/Z + cx giữ nguyên khi X, Y, Z cùng nhân k). PnP chỉ biết kích thước tag qua `tag_size`, nên khai lớn hơn thật thì tag bị đặt xa hơn thật cùng tỉ lệ. Hướng quay của tag không bị ảnh hưởng.

Cách xử lý: node đã có sẵn tham số `tag_sizes` (cạnh riêng theo id, dạng `"9:0.034"`; id không khai báo dùng `tag_size`), chỉ cần đặt giá trị trong `rc5_vision/config/vision.yaml` sau khi đo lại cạnh tag bằng thước. `vision.launch.py` chưa có tham số dòng lệnh cho `tag_sizes`, nên đặt trong file YAML. M5 cách A, M6, M8 chỉ dùng tag 50 mm nên không bị ảnh hưởng; M5 cách B và M9 (tag nhỏ trên kẹp) phải đặt `tag_sizes`.

**b. Camera thật khác docs.** VID:PID `eba4:6579`, tên "UGREEN Camera 4K". docs/01 nên ghi thêm.

**c. Tần số ảnh.** `vision.yaml` đặt 15 ảnh/s, nhưng `ros2 topic hz /camera/image_raw` đo từ node khác chỉ ~3 Hz (ảnh thô qua Fast DDS). Chưa ảnh hưởng M8 (nhìn một lần). Ảnh hưởng tới M9 (vòng PBVS ~4 lần/s): sẽ đo lại tần số thật của `/rc5_vision/tags`.

**d. Thao tác.**
- "Không mở được camera" trong khi `v4l2-ctl` vẫn chạy: camera bị tiến trình khác giữ. Xử lý: `fuser -v /dev/video0` rồi tắt tiến trình đó, hoặc `usbipd detach` rồi `attach` lại.
- `ros2 topic echo ... | grep` không in gì: Python đệm đầu ra khi đi qua pipe. Dùng `PYTHONUNBUFFERED=1` hoặc bỏ `grep`.

### 1.8 Bố trí camera hiện tại (eye-to-hand, chuẩn bị M5)

Camera đã hiệu chuẩn được tháo khỏi đầu robot, gắn lên giá cố định: ghế inox + tay đỡ in 3D. Camera nhìn xiên xuống vùng gắp, khoảng cách tới tag trong vùng gắp ~0,7 m (camera báo 697 mm). Dùng lại đúng camera đã hiệu chuẩn nên K, D giữ nguyên (K không phụ thuộc vị trí đặt camera, chỉ phụ thuộc ống kính và lấy nét).

| ![Bố trí eye-to-hand](img/m4/m4_07_bo_tri_eye_to_hand.jpg) | ![Ảnh từ camera trên giá](img/m4/m4_06_gia_co_dinh_697mm.jpg) |
|---|---|

Còn phải làm trước khi lấy mẫu M5:
- Cố định giá: đánh dấu vị trí chân ghế trên sàn (x, y), giữ độ cao z và hướng camera không đổi. Lệch hướng 1° làm điểm ở 0,8 m dời ~14 mm, vượt ngưỡng M5.
- Kiểm tra khoảng cách an toàn giữa robot (vùng quay J1) và tay đỡ camera; cố định dây camera.
- Đo thước ở vị trí giá cố định: đã đo (bảng 1.6, dòng cuối).
- Mỗi lần giá bị xê dịch: hiệu chuẩn M5 lại (không cần hiệu chuẩn nội lại).

### 1.9 File sinh ra

| File | Vị trí | Trong repo? |
|---|---|---|
| `rc5_cam.yaml` (K, D) | `~/.ros/camera_info/` (node đọc ở đây) | Bản sao: `rc5_vision/config/calib/rc5_cam_ugreen4k.yaml` |
| Ảnh minh hoạ | `docs/img/m4/` | Có |

Máy khác dùng chung camera này: chép file bản sao vào `~/.ros/camera_info/rc5_cam.yaml` và khoá `focus_absolute=675`.

---

## 2. M5: hiệu chuẩn camera với robot (cách A, mức GĐ1)

### 2.1 Mục tiêu

Tìm X = T_base_cam, tư thế camera cố định trong khung đế robot, để đổi tư thế tag từ khung camera sang khung robot: T_base_tag = T_base_cam · T_cam_tag. Lý thuyết và so sánh phương án: 04 §2. GĐ1 làm **cách A** (khớp điểm, thuật toán Kabsch/SVD). Tiêu chí: lệch ≤ 10 mm ở các điểm kiểm tra không dùng lúc giải (tốt: < 5 mm).

### 2.2 Bố trí và khung toạ độ

- Camera trên giá cố định (mục 1.8), cách gốc `base_link` khoảng 0,92 m, nhìn xiên xuống vùng gắp.
- Khung camera: `camera_fixed_optical_frame` (đặt qua `frame_id` trong `vision.yaml`). URDF giữ nguyên, không có khung nào hai cha (04 §2.1).
- Tag: AprilTag 36h11 id 0, cạnh 50 mm, dán phẳng trên bìa cứng; hai mẫu dùng bản in cạnh 48 mm, toạ độ camera của các mẫu này đã hiệu chỉnh theo tỉ lệ 48/50 (lý do: mục 1.7a).
- Điểm chạm: mút ngón kẹp (kẹp đóng). Vị trí tính từ gốc `link_6` cộng đoạn 175 mm dọc trục z của `link_6` (đo bằng thước: đĩa bích 20 mm + adapter in 3D 20 mm + kẹp 134 mm, mục 2.6).

### 2.3 Quy trình

Script `rc5_vision/rc5_vision/m5_collect.py` (lấy mẫu) và `m5_solve.py` (giải), dùng hàm thuần `kabsch.py` (có `pytest`).

Mỗi điểm:
1. Robot ở ngoài tầm camera, đặt tag ở chỗ mới. Script lấy trung bình vị trí tâm tag trong khung camera p_cam qua 30 ảnh.
2. Jog robot bằng bàn phím (`jog_all`, bước 0,5° khi tới gần) cho mút kẹp chạm tâm tag. Script đọc TF `base_link → link_6` và tính điểm chạm q.
3. Nhấc robot ra, đo lại tag. Tag lệch > 1,5 mm so với lần đầu (bị đẩy khi chạm) thì bỏ điểm.

Điểm trải trên mặt sàn và trên vật kê cao 4–10 cm. Mỗi điểm gắn nhãn hiệu chuẩn (calib) hoặc kiểm tra (check); điểm check không tham gia lúc giải.

### 2.4 Kết quả

Độ dao động của p_cam khi tag đứng yên: 0,1–0,4 mm (30 ảnh); đo lại sau khi chạm: lệch 0,1–0,5 mm.

**Sai số dư ở 7 điểm hiệu chuẩn** e_i = ‖R·p_i + t − q_i‖:

| Điểm | Vị trí | Độ cao q_z (mm) | e_i (mm) |
|---|---|---|---|
| P1 | sàn | −12 | 8,5 |
| P2 | sàn | −1 | 7,6 |
| P3 | sàn | 5 | 8,7 |
| P4 | sàn | −12 | 10,6 |
| P5 | vật kê | 91 | 6,6 |
| P6 | vật kê | 47 | 4,4 |
| P7 | vật kê | 50 | 9,4 |
| **RMS** | | | **8,2** |

**Kiểm tra chéo ở 4 điểm mới:**

| Điểm | Vị trí | Độ cao q_z (mm) | Lệch (mm) |
|---|---|---|---|
| K1 | sàn | −11 | 7,2 |
| K2 | sàn | −12 | 6,2 |
| K3 | vật kê | 45 | 8,9 |
| K4 | vật kê, rìa vùng làm việc | 44 | 11,5 |
| **RMS** | | | **8,7** |

**Kết quả hiệu chuẩn** (`base_link → camera_fixed_optical_frame`):

| | Giá trị |
|---|---|
| Tịnh tiến t (mm) | (−295,1; 604,0; 625,0) |
| Quaternion (x, y, z, w) | (−0,7054; 0,6941; −0,0588; 0,1307) |
| Khoảng cách camera – gốc `base_link` | 918 mm |

File: `rc5_vision/config/camera_extrinsics.yaml`.

### 2.5 Đánh giá

- RMS kiểm tra chéo 8,7 mm, trong ngưỡng 10 mm; 3/4 điểm ≤ 10 mm. Điểm lệch nhất (K4, 11,5 mm) nằm trên cao, ở rìa vùng làm việc, xa trọng tâm các điểm hiệu chuẩn. Kết quả đủ cho M6, M8 với vật cỡ 5 cm; chưa đạt mức tốt (< 5 mm).
- Sai số dư cùng cỡ với sai số kiểm tra (8,2 so với 8,7 mm): không có dấu hiệu quá khớp, sai số chủ yếu là nhiễu đo của từng điểm.
- Nguồn sai số chính:
  - Chạm tâm tag bằng mắt khi jog từng khớp: bước 0,5° ở khớp gốc dời mút kẹp 3–5 mm.
  - Điểm chạm tính theo chiều dài kẹp đo bằng thước (mục 2.6); kẹp hơi nghiêng khi chạm thì sai lệch chiều dài thành sai lệch ngang.
  - Sai số chiều sâu của tag ở 0,6–0,7 m (dự đoán ở mục 1.6: 7–9 mm cho một ảnh; trung bình 30 ảnh giảm nhiễu nhưng không giảm sai lệch hệ thống).
  - Ít điểm trên cao: phần quay của nghiệm được xác định chủ yếu bởi các điểm trên sàn.
- Hướng cải thiện (GĐ2, 04 §7): 10–12 điểm trải đều theo độ cao, chạm bằng chế độ jog theo trục X-Y-Z, hiệu chuẩn TCP bằng phương pháp pivot, rồi cách B.

### 2.6 Phát hiện phụ: chiều dài kẹp so với URDF

Khi kiểm tra mô hình robot trước lúc lấy mẫu: vị trí `link_6` trong mô hình khớp với thước (64,7 so với 64 cm trên sàn), nhưng mút ngón kẹp thật cách gốc `link_6` **175 mm**, trong khi URDF đặt `tcp_z = 0,142` (mesh kẹp chưa tính đĩa bích 20 mm và adapter in 3D 20 mm). Quay J6 ±90° quanh một điểm đánh dấu, mút kẹp không vẽ vòng: không có lệch ngang. Đề xuất sửa `tcp_z = 0,175` và dời mesh kẹp xuống 40 mm (nhánh riêng, Kiên duyệt). M5 dùng trực tiếp 175 mm nên không phụ thuộc giá trị trong URDF.

## 3. M6: node `object_locator`

Đang hiện thực. Thiết kế đã chốt (chi tiết 04 §3):
- Node đọc TF `base_link → tag_<id>` (chuỗi tự nối từ hiệu chuẩn M5 và `tag_detector`), lọc theo tuổi (< 0,5 s) và trung vị 5 số đo gần nhất, suy tâm vật (hạ nửa chiều cao vật theo `objects.yaml`), tính góc xoay quanh trục z.
- Chỉ phát TF `object_<id>` khi vật đang được nhìn thấy và nằm phẳng (nghiêng ≤ 15°); kèm `PoseArray` để theo dõi.
- `rc5_pick` đọc TF này qua tuỳ chọn `--from-camera <id>`.

## 4. M8: nhìn rồi đi

Chưa có kết quả. Xem 04 §4.
