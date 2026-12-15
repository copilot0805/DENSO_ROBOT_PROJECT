# ⚠️ GHI CHÚ NỘI BỘ: CHỈ ĐỌC, KHÔNG ĐƯA VÀO BÁO CÁO

Người ghi: Nguyên. Cập nhật: 15/12/2026.

File này là sổ tay làm việc: số liệu thô, sự cố, thao tác, việc đang dở, để làm tiếp. **Nội dung dùng cho báo cáo nằm ở `docs/03_KET_QUA_CAMERA.md` và `docs/04_LY_THUYET_VA_KE_HOACH_GD2.md`.** Không chép từ file này sang báo cáo.

---

## 1. Trạng thái và việc đang dở (15/12 tối)

| Việc | Trạng thái |
|---|---|
| M5 cách A | ✅ Chốt mức GĐ1. Script `m5_solve` báo "CHƯA ĐẠT" chỉ vì 1 điểm 11,5 mm > 10 mm; RMS 8,7 mm. Giữ nguyên điểm này, không xoá |
| Phép thử J6 sau sự cố va chạm (mục 3.2) | ⏳ Chưa làm. **Phải làm trước M8** |
| Kiểm tra chuỗi TF `base_link → tag_0` (dời hộp 10 cm, so thước) | ⏳ |
| M6 `object_locator` | 🟡 Plan Claude Code đã duyệt, chưa code. Chốt: **không làm service** ở GĐ1 (chỉ phát TF `object_<id>` khi đang thấy và nghiêng ≤ 15°), `window = 5`, nhánh `feature/object-locator` tách từ `feature/handeye-calib`, `vision.launch.py` đọc `camera_extrinsics.yaml` |
| Sửa `tcp_z` 0,142 → 0,175 + mesh kẹp +0,040 | ⏳ Nhánh `fix/tcp-gripper-offset`, PR riêng cho Kiên |
| Rubik | ⏳ Đổi rubik mới; tag **ID khác 0 và khác 1**, đo cạnh tag bằng thước; sửa `tag_sizes` trong `vision.yaml` và `objects.yaml` |
| M8 | ⏳ Sau M6 + sửa TCP |

Dự tính nếu làm liên tục: M6 5–6 h, sửa TCP 1 h, M8 code + `--dry-run` 3–4 h, M8 robot thật 4–7 h.

## 2. Lưu ý cho Kiên

- Sau khi sửa `tcp_z` = 0,175, các tư thế trong `rc5_pick/config/pick_place.yaml` (M7, dạy với tcp cũ) phải **giảm z khoảng 0,033 m** hoặc dạy lại, không thì kẹp dừng cao hơn trước 33 mm.
- Khung camera cố định: `camera_fixed_optical_frame`. URDF giữ `camera_link` / `camera_optical_frame` dưới `link_6` (không dùng), theo thống nhất 15/12.
- Bệ thép thực tế dày **2 cm**, URDF đang 2,5 cm. Chưa sửa, để GĐ2 đo lại.
- Tag rubik cũ id 1 cạnh 50 mm (đo: camera 577 mm, thước ~572 mm). Rubik mới sẽ dùng ID khác.

## 3. Nhật ký M5 (chi tiết không đưa vào báo cáo)

### 3.1 Lẫn hai cỡ tag

- Có hai bản in tag id 0: **bản trên bìa 50 mm** và **bản in mới 48 mm** (dán trên hộp và khối trắng). Lúc lấy mẫu đều khai 0,05 m → với tag 48 mm camera báo xa hơn thật 4 %, điểm trên cao lệch 2–3 cm.
- Phát hiện nhờ so chiều cao trên mặt sàn: robot 102 / 56 / 61 mm, camera 76 / 34 / 23 mm; đo thước khối trắng 6,5 cm khớp robot.
- Sửa: nhân cx, cy, cz × 0,96 và đặt `size = 0.048` cho 4 dòng 09:08, 09:27, 09:29, 09:31 (giờ UTC trong CSV). Bản gốc trước khi sửa: `~/m5_samples_raw.csv`.
- Trước khi sửa: calib RMS 13,6 mm, check RMS 18,1 mm. Sau khi sửa + thêm 1 điểm: 8,2 / 8,7 mm.
- Bài học: đo cạnh mọi bản in tag bằng thước trước khi dùng; không dùng hai cỡ cùng một id.

### 3.2 Sự cố va chạm khi đo điểm trên khối trắng kê trên hộp

- Điểm check đặt trên khối trắng kê trên hộp các-tông, tag sát mép bo của khối. Khi hạ, kẹp đâm lố xuống.
- Đo lặp 2 lần cho cùng kết quả (camera lệch 0,3 mm, robot lệch 2,9 mm) nhưng sai 21–23 mm so với nghiệm; đưa vào làm điểm calib vẫn dư 15,6 mm.
- Điểm check sau đó (tag phẳng, sàn) lệch ngang 12 mm. Các điểm trước sự cố đều ổn → nghi kẹp / adapter 3D bị xê dịch. **Chưa kiểm chứng: làm phép thử J6.**
- Cả 3 dòng sau sự cố đã xoá khỏi CSV.
- Ghi nhận thêm: ở 2 điểm mới, kẹp nghiêng 10–17° so với phương đứng (x, y của `link_6` lệch x, y mút kẹp 30–50 mm). Kẹp nghiêng làm sai số chiều dài tool thành sai số ngang. Từ giờ chạm với kẹp thẳng đứng: x, y của `link_6` và `q` chênh < 10 mm.

### 3.3 Điểm đã loại trong lúc đo

- Robot chưa chạm (nhấn Enter 2 lần), z 345 mm: xoá.
- Điểm trên hộp nghi lơ lửng: xoá.
- Tag bị đẩy khi chạm (đo lại lệch 2,1–4,3 mm, tấm bìa lún): bỏ 4 lần. Sửa bằng cách kê tag trên mặt cứng, chạm nhẹ.
- Lỡ tắt terminal giữa chừng: script chỉ ghi khi xong điểm, không có dòng dở.

### 3.4 Phân tích phụ đã làm

- Sửa chiều dài tool (quét ±) không cải thiện (tốt nhất +28,5 mm, RMS 13,1, trước khi sửa tag). Hệ số tỉ lệ đồng nhất 0,987 không cải thiện.
- Riêng các điểm trên sàn: RMS 6,4 mm; cả hai tập điểm phẳng trong 2–3 mm. Mặt bìa sàn ở z ≈ −12 mm trong `base_link`.
- Phương án C (tag trên bệ) bỏ vì camera không thấy bệ, mặt bệ nhiều vật.

### 3.5 Số liệu điểm (mm), sau khi sửa tag 48 mm

Giờ là UTC (giờ VN = +7). p_cam đã nhân 0,96 cho 4 dòng tag 48 mm.

| Nhãn báo cáo | Giờ CSV | Loại | p_cam (x, y, z) | q mút kẹp (x, y, z) | Ghi chú |
|---|---|---|---|---|---|
| P1 | 08:36:21 | calib | (−18,8; −2,5; 664,5) | (−112,5; 684,6; −12,4) | sàn, tag 50 |
| P2 | 08:47:32 | calib | (−193,2; −118,9; 706,8) | (3,8; 862,1; −1,2) | sàn, tag 50 |
| P3 | 08:51:24 | calib | (−221,8; 92,0; 647,8) | (−220,0; 883,1; 4,9) | sàn, tag 50 |
| P4 | 08:57:19 | calib | (71,6; −111,1; 686,6) | (2,1; 611,9; −11,8) | sàn, tag 50 |
| P5 | 09:08:27 | calib | (54,0; 66,2; 534,6) | (−218,9; 610,8; 90,6) | hộp, tag 48 |
| P6 | 09:27:07 | calib | (−30,5; −125,9; 637,9) | (−7,8; 702,9; 46,9) | khối trắng, tag 48 |
| P7 | 09:51:12 | calib | (−0,3; 85,7; 576,6) | (−233,8; 667,2; 50,1) | khối trắng, tag 50 |
| K1 | 09:14:57 | check | (−14,2; −2,2; 660,7) | (−117,6; 680,5; −11,3) | sàn, tag 50 |
| K2 | 09:22:42 | check | (81,9; −16,1; 656,7) | (−101,3; 594,8; −11,6) | sàn, tag 50 |
| K3 | 09:29:26 | check | (115,0; 55,9; 582,4) | (−198,7; 552,4; 44,7) | khối trắng, tag 48 |
| K4 | 09:31:01 | check | (169,1; 87,1; 573,5) | (−227,4; 500,7; 43,5) | khối trắng, tag 48 |

File đầy đủ: `docs/notes/m5_samples.csv` (cột: kind, label, tag_id, size, cx, cy, cz [m], qx..qw tag trong camera, bx, by, bz [m] mút kẹp, cam_std_mm, recheck_mm, time UTC).

## 4. Đo nhanh về TCP và mô hình (14–15/12)

- `link_6` mô hình 64,7 cm, thước 64 cm trên sàn → mô hình robot đúng.
- Mút kẹp cách gốc `link_6` 175 mm = 20 (đĩa bích) + 20 (adapter 3D) + 134 (kẹp, tới mút ngón). Gốc `link_6` ở vạch trên của mặt bích (kiểm trong RViz).
- J6 ±90°: mút kẹp không vẽ vòng (14/12, trước sự cố).
- Lần lệch 1,9 cm ngày 14/12: chưa rõ nguyên nhân, đo lặp ở GĐ2.
- Tất cả đo bằng thước, GĐ2 đo kiểm lại (pivot TCP, `link_6` ở ≥ 5 tư thế, độ dày bệ).

## 5. Thao tác hay dùng

```bash
# Cổng RS-232 (số ttyUSB đổi sau mỗi lần cắm, dùng by-id; tên đuôi port0/port1 có thể đổi)
ls /dev/serial/by-id/
ros2 run rc5_driver jog_all --ros-args -p port:=/dev/serial/by-id/<tên Prolific>
# jog_all: J1 q/a, J2 w/s, J3 e/d, J4 r/f, J5 t/g, J6 y/h; bước 1=0,5°, 2=1°, 3=5°; p = in trạng thái
# Chạy jog_all trước rồi mới bật MAIN2. jog_all + mirror.launch.py cho TF; không chạy cùng real.launch.py

# usbipd (PowerShell Admin): BUSID hay đổi, xem usbipd list. Lần gần nhất: PL2303 3-1, CH343 3-3, camera 3-4
usbipd attach --wsl --busid <BUSID>

# Camera: lấy nét mất sau khi cắm lại
v4l2-ctl -d /dev/video0 -c focus_automatic_continuous=0 -c focus_absolute=675

# M5 (thư mục rc5_vision/rc5_vision)
python3 m5_collect.py --mode A --tag 0 --tool-frame link_6 --tool-offset 0 0 0.175
python3 m5_solve.py --use A
tail -1 ~/m5_samples.csv ; sed -i '$ d' ~/m5_samples.csv   # xem / xoá dòng cuối

# Static TF tạm (trước khi launch đọc camera_extrinsics.yaml)
ros2 run tf2_ros static_transform_publisher --x -0.29509 --y 0.60395 --z 0.62504 --qx -0.705432 --qy 0.694130 --qz -0.058845 --qw 0.130712 --frame-id base_link --child-frame-id camera_fixed_optical_frame
```

Lỗi hay gặp: kẹp "Servo ID 1 không trả lời" → ổ điện 12 V chưa bật; `topic pub` treo "Waiting for subscription" → node kẹp chưa chạy; `cp` từ Downloads lỗi → đường dẫn có dấu cách / dấu tiếng Việt phải đặt trong ngoặc kép, file tải trùng tên có thêm "(1)".

## 6. Việc đo kiểm ở GĐ2 (gom lại)

- TCP bằng pivot / 4 điểm (dọc + ngang), mục tiêu ~1 mm; đo lại sau sự cố va chạm.
- Mô hình robot qua `link_6` ở ≥ 5 tư thế; độ dày bệ (2 cm thực tế, URDF 2,5 cm); vị trí mặt sàn.
- M5 cách A làm lại: 1 tag duy nhất đã đo cạnh, đánh dấu tâm trên viền trắng để chạm, kẹp thẳng đứng, 10–12 điểm calib trải theo độ cao, 5 điểm check; rồi cách B.
- Giá camera chắc chắn hơn (dự định làm giá mới; đổi giá là phải làm lại M5).
