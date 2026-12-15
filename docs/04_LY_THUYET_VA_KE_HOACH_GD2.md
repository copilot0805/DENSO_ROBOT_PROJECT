# Lý thuyết, phương án và kế hoạch cho phần camera chưa hoàn thành

Người viết: Nguyễn Lê Khôi Nguyên. Cập nhật: 15/12/2026. **Bản nháp tham khảo, chờ nhóm chốt cấu trúc báo cáo.**

File này trình bày các mốc **chưa làm xong** tại thời điểm báo cáo GĐ1: mục tiêu, cơ sở lý thuyết, các phương án và lý do chọn, cách thực hiện, tiêu chí đánh giá, và kế hoạch GĐ2. Kết quả đã đo nằm ở [`03_KET_QUA_CAMERA.md`](03_KET_QUA_CAMERA.md). Làm song song: mốc nào làm xong thì chuyển kết quả sang 03 và đổi trạng thái ở bảng dưới.

Chi tiết kỹ thuật đầy đủ (tên topic, tham số, bước code) ở [`02_KIEN_THUC_DU_AN_VA_NHIEM_VU.md`](02_KIEN_THUC_DU_AN_VA_NHIEM_VU.md) §4.4–4.9 và §5. File này viết theo hướng dùng cho báo cáo, không lặp lại các chi tiết đó.

---

## 1. Tổng quan

### 1.1 Trạng thái và phụ thuộc

```
M4 camera đo được ──► M5 camera biết mình ở đâu so với robot ──► M6 vật ở đâu so với robot
      ✅                    ✅ (cách A, GĐ1)                                🟡
                                  │                                        │
                                  └── cách B (tag trên kẹp) ──┐            ▼
                                                              ├──► M9 PBVS vòng kín ◄── M8 nhìn rồi đi (vòng hở)
                                                              │          ⏳                    ⏳
M10 đám mây điểm (camera 3D) ── thay khâu M6, giữ nguyên M5, M8, M9      ⏳ chờ camera 3D
```

| Mốc | Yêu cầu đề tài | Trạng thái 15/12 | Dự kiến |
|---|---|---|---|
| M5 cách A | Y3 | ✅ Mức GĐ1: RMS kiểm tra 8,7 mm (03 §2) | GĐ2 làm lại đầy đủ để đạt < 5 mm |
| M5 cách B | Y3, cần cho M9 | ⏳ | GĐ2 |
| M6 | Y4 | 🟡 Đã thiết kế, đang hiện thực | GĐ1 |
| M8 | Y5, Y6 | ⏳ | GĐ1 nếu kịp, không thì đầu GĐ2 |
| M9 | Y5, Y6 | ⏳ | GĐ2 |
| M10 | Y2 | ⏳ chờ camera 3D | GĐ2 nếu có thiết bị |

### 1.2 Ký hiệu

T_A_B là tư thế của khung B nhìn từ khung A, ma trận 4×4 gồm phép quay R (3×3) và tịnh tiến t (3×1). Nối tiếp: T_A_C = T_A_B · T_B_C. Đảo: (T_A_B)⁻¹ = T_B_A, với R⁻¹ = Rᵀ, t' = −Rᵀt. Các khung chính: `base_link` (đế robot), `tcp` (giữa hai đầu ngón kẹp), `camera_optical_frame` (viết tắt c hoặc cam: gốc ở tâm quang học, z hướng ra cảnh vật, x sang phải, y xuống dưới theo ảnh), `tag_<id>`.

---

## 2. M5: hiệu chuẩn camera với robot (eye-to-hand)

### 2.1 Bài toán

Tìm X = T_base_cam: vị trí và hướng của camera trong khung đế robot. Camera cho T_cam_tag (M4); có X thì đổi được sang khung robot:

```
T_base_tag = T_base_cam · T_cam_tag
```

Camera đứng yên nên X là hằng số, phát lên cây TF dưới dạng transform tĩnh `base_link → camera_fixed_optical_frame`.

**Tên khung camera (chốt 15/12 với Kiên):** URDF giữ nguyên chuỗi `link_6 → camera_link → camera_optical_frame` (di sản từ lúc camera gắn trên cổ tay, nay không dùng). Camera cố định dùng khung **mới** `camera_fixed_optical_frame` (đặt qua `frame_id` trong `vision.yaml`), để không có khung nào hai cha và không phải sửa URDF dùng chung.

### 2.2 Bố trí camera: eye-to-hand hay eye-in-hand

| Tiêu chí | Eye-in-hand (camera trên kẹp) | **Eye-to-hand (camera cố định), chọn** |
|---|---|---|
| Ẩn số hiệu chuẩn | T_tcp_cam | T_base_cam |
| Tầm nhìn | Hẹp, đổi theo robot; sát vật thì mất nét hoặc bị kẹp che | Thấy cả vùng gắp, vùng đặt và kẹp cùng lúc |
| Servo thị giác | Phổ biến | Thấy cả kẹp lẫn vật → PBVS kiểu endpoint closed-loop (M9), sai số hiệu chuẩn không vào điểm gắp |
| Camera 3D về sau | Phải gắn thêm tải lên cổ tay | Giữ nguyên bố trí |
| Nhược điểm | Dây cáp đi theo robot, thêm tải cho J3–J6 | Robot có thể che vật; giá bị xê dịch là phải hiệu chuẩn lại |

Thực tế GĐ1 cũng cho thấy nhược điểm của camera gắn trên robot: dây và giá camera làm tăng tải và vướng khi jog.

### 2.3 Các phương án giải

| Phương án | Dữ liệu cần | Ưu | Nhược |
|---|---|---|---|
| Đo bằng thước / bản vẽ | Kích thước giá | Nhanh | Sai số hướng lớn (1° ≈ 14 mm ở 0,8 m), không kiểm chứng được |
| C. Tag trên bệ thép (Kabsch với các góc tag) | 2–3 tag dán trên bệ phía trước robot; vị trí tag đo bằng thước từ góc bệ (khung `pedestal_corner_*` trong URDF) | Vài phút, **không cần chạy robot**; để lại 1 tag làm mốc kiểm tra camera bị xê dịch mỗi buổi | Phụ thuộc thước đo vị trí robot trên bệ và độ song song đế–bệ (1° ≈ 5 mm ở 30 cm): chỉ dùng làm giá trị ban đầu và kiểm tra. **Không áp dụng được ở bố trí hiện tại:** từ vị trí giá, camera không thấy đủ mặt bệ |
| **A. Khớp điểm (Kabsch/SVD)**, chọn cho GĐ1 | Vị trí tâm tag trong khung camera và trong khung robot (chạm đầu kẹp), 8–15 điểm | Nghiệm đóng, chính xác tối ưu theo bình phương tối thiểu; chỉ dùng vị trí tag (phần PnP đo tốt nhất); không cần gắn gì lên robot | Phải jog robot chạm từng điểm, chậm; phụ thuộc độ chính xác `tcp` |
| **B. AX = XB / AX = ZB** (Tsai–Lenz, Park–Martin, `cv2.calibrateRobotWorldHandEye`), làm ở GĐ2 | Tag gắn trên kẹp, 15–25 tư thế robot, quay quanh ≥ 2 trục | Tự động, ra cả T_tcp_tag mà M9 cần | Dùng cả hướng tag (kém chính xác hơn vị trí); cần tag cỡ nhỏ, phải khai báo cạnh riêng qua `tag_sizes` (03 §1.7a) |
| Gói `easy_handeye2` | Như B | Có giao diện sẵn | Thêm phụ thuộc, khó tuỳ biến cho RC5 |

Thứ tự: A là kết quả chính (kiểm chứng trực tiếp bằng đầu kẹp, đủ cho M6, M8). C dự định làm giá trị ban đầu và mốc kiểm tra hằng ngày nhưng không dùng được vì camera không thấy bệ; mốc kiểm tra hằng ngày thay bằng 1–2 điểm chạm cố định đã đánh dấu trên sàn. B bắt buộc ở GĐ2 vì M9 cần thêm Y = T_tcp_tag; khi đó so sánh X của A và B (yêu cầu Y6).

### 2.4 Lý thuyết cách A: thuật toán Kabsch

Có N cặp điểm: p_i (tâm tag trong khung camera, trung bình nhiều ảnh) và q_i (tâm tag trong khung robot, đọc vị trí `tcp` khi đầu kẹp chạm tâm tag). Tìm R, t sao cho

```
min Σ ‖R·p_i + t − q_i‖²      với R là ma trận quay (RᵀR = I, det R = +1)
```

Lời giải đóng:
1. Trọng tâm: p̄ = (1/N)Σp_i, q̄ = (1/N)Σq_i. Dời về trọng tâm: p'_i = p_i − p̄, q'_i = q_i − q̄.
2. Ma trận tương quan H = Σ p'_i · q'_iᵀ (3×3).
3. Phân tích SVD: H = U·S·Vᵀ.
4. d = sign(det(V·Uᵀ)); R = V · diag(1, 1, d) · Uᵀ. Hệ số d loại nghiệm phản xạ (det = −1) khi dữ liệu nhiễu.
5. t = q̄ − R·p̄.

Kết quả là T_base_cam = [R | t]. Điều kiện: ít nhất 3 điểm không thẳng hàng. Điểm nên trải khắp vùng làm việc và ở vài độ cao khác nhau để R, t ít nhạy với nhiễu.

**Đánh giá:**
- Sai số dư từng điểm e_i = ‖R·p_i + t − q_i‖ và RMS trên các điểm dùng để hiệu chuẩn.
- Kiểm tra chéo: 5 điểm mới **không** dùng lúc giải, so `tf2_echo base_link tag_0` với vị trí chạm đầu kẹp.

**Nguồn sai số dự kiến:** sai số chiều sâu của tag (~7–9 mm ở 0,7–0,8 m với tag 50 mm, 03 §1.6, giảm khi trung bình nhiều ảnh); chạm tâm tag bằng mắt (1–2 mm); sai lệch khung `tcp` trong URDF so với đầu ngón thật; giá camera xê dịch giữa các lần đo.

### 2.5 Lý thuyết cách B (tóm tắt)

Robot ở tư thế A_i = T_base_tcp(i), camera thấy tag trên kẹp ở B_i = T_cam_tag(i). Với X = T_base_cam và Y = T_tcp_tag, hai đường từ đế tới tag cho cùng kết quả:

```
A_i · Y = X · B_i                    (dạng AX = ZB)
(A_j·A_i⁻¹) · X = X · (B_j·B_i⁻¹)    (khử Y giữa hai lần đo: dạng AX = XB)
```

Các phương pháp tách phần quay rồi phần tịnh tiến (Tsai–Lenz 1989, Park–Martin 1994) hoặc giải đồng thời. Robot chỉ tịnh tiến thì bài toán suy biến, nên phải xoay kẹp quanh ít nhất hai trục. OpenCV viết cho eye-in-hand; với eye-to-hand phải truyền các tư thế đảo (bảng đổi vai tham số ở docs/02 §5.1).

### 2.6 Thực hiện

GĐ1 đã làm cách A: 7 điểm hiệu chuẩn, 4 điểm kiểm tra, RMS kiểm tra 8,7 mm. Quy trình, số liệu và đánh giá ở 03 §2. Code: `rc5_vision/rc5_vision/kabsch.py` (hàm thuần + `pytest`), `m5_collect.py`, `m5_solve.py`.

GĐ2 làm lại cách A đầy đủ: 10–12 điểm hiệu chuẩn trải đều vùng làm việc và theo độ cao, 5 điểm kiểm tra, chạm bằng chế độ jog theo trục; TCP đã hiệu chuẩn bằng pivot. Sau đó cách B (mục 2.5).

**Xong khi:** lệch ≤ 10 mm ở 5 điểm mới (tốt: < 5 mm); làm lại toàn bộ trong < 15 phút khi giá bị xê dịch.

---|---|---|
| 1 | Cố định giá camera, đánh dấu vị trí; đổi `frame_id` trong `vision.yaml` thành `camera_fixed_optical_frame` | Không sửa URDF |
| 2 | Viết `rc5_vision/rc5_vision/kabsch.py` (hàm thuần) + `pytest`: tạo R, t giả, thêm nhiễu, kiểm tra giải lại đúng | Không cần robot |
| 3 | Script ghi mẫu: trung bình p_cam từ `/rc5_vision/tags` (vài chục ảnh), đọc q từ `tf2_echo base_link tcp` / `pose_capture` | |
| 4 | Lấy 8–15 điểm trên robot thật (kẹp đóng, chúc thẳng xuống, jog chậm bằng bảng dạy) | Có Kiên, E-STOP trong tầm tay |
| 5 | Giải, lưu `rc5_vision/config/camera_extrinsics.yaml`, phát static TF trong `vision.launch.py` | |
| 6 | Kiểm tra chéo 5 điểm mới | |

**Xong khi:** lệch ≤ 10 mm ở 5 điểm mới (tốt: < 5 mm); làm lại toàn bộ trong < 15 phút khi giá bị xê dịch.

---

## 3. M6: node `object_locator` (vị trí vật trong khung robot)

### 3.1 Bài toán và lý thuyết

Thay tư thế vật gán cứng trong `pick_place.yaml` bằng tư thế đo từ camera. Tag dán giữa mặt trên của vật; với vật hộp cao h:

```
T_base_obj = T_base_cam · T_cam_tag · T_tag_obj,     T_tag_obj = tịnh tiến (0, 0, −h/2) dọc pháp tuyến tag
```

TF của ROS tự nối chuỗi này khi `base_link → camera_fixed_optical_frame` (M5, static TF trong `vision.launch.py`) và `camera_fixed_optical_frame → tag_<id>` (`tag_detector`) cùng nằm trên một cây.

Xử lý:
- **Lọc theo tuổi:** chỉ dùng số đo mới hơn ~0,5 s.
- **Lọc trung vị** N lần đo gần nhất cho vị trí và góc xoay quanh z: trung vị chịu được giá trị nhảy bất thường tốt hơn trung bình.
- **Kiểm tra vật nằm phẳng:** góc giữa trục z của tag và trục z của `base_link` phải nhỏ hơn ngưỡng (chọn 15°), nếu không thì báo không gắp được.
- **Góc xoay vật** ψ lấy từ trục x của tag chiếu xuống mặt phẳng ngang.

Sai số vị trí vật ≈ sai số M5 + sai số tag tại vị trí đó. Đây là sai số của vòng hở, lý do cần M9.

### 3.2 Phương án thiết kế

| Quyết định | Phương án | Chọn |
|---|---|---|
| Đổi khung | Tự nhân ma trận trong node / dùng cây TF | **TF**: thống nhất với cả hệ thống, RViz xem được |
| Đầu ra | `geometry_msgs/PoseArray` / message riêng `rc5_interfaces/ObjectArray` | PoseArray trước, message riêng khi ổn định |
| Cách `rc5_pick` lấy dữ liệu | Đọc TF / gọi service | **GĐ1: đọc TF `object_<id>`**: node chỉ phát TF khi vật đang thấy và nằm phẳng, `rc5_pick` đọc một lần lúc robot đứng ngoài tầm camera; không phải thêm gói. **GĐ2: service** `/rc5_vision/get_object` (gói `rc5_interfaces`, kiểu `.srv` riêng), trả cả ước lượng gần nhất khi vật tạm bị che, cần cho M9 |
| Che khuất (eye-to-hand) | | Đưa robot về tư thế chờ ngoài tầm camera trước khi đo |

### 3.3 Kế hoạch và tiêu chí

Hàm thuần (lọc, suy tâm vật, kiểm phẳng) + `pytest` → node → nối `pick_place --from-camera <id>` cùng Kiên → `--dry-run`.

**Xong khi:** vật đứng yên dao động < 2 mm, < 1°; dời vật cập nhật trong ~1 s; `--dry-run` chạy với tư thế từ camera.

---

## 4. M8: nhìn rồi đi (vòng hở)

### 4.1 Tính tư thế gắp từ hình dạng vật

Thông tin vật trong `objects.yaml`: kích thước (x, y, z) và `grip_depth`. Từ tư thế vật (M6):

- **Hướng kẹp:** kẹp chúc thẳng xuống, z_tcp = (0, 0, −1). Hai ngón khép theo **cạnh ngắn** của vật: x_tcp = (cos ψ, sin ψ, 0), ψ là hướng cạnh ngắn. Trục còn lại y_tcp = z_tcp × x_tcp = (sin ψ, −cos ψ, 0). Kẹp đối xứng nên ψ và ψ + 180° đều đúng; chọn nghiệm làm J6 quay ít hơn. Điều kiện: cạnh ngắn nhỏ hơn độ mở tối đa của kẹp.
- **Điểm gắp:** z_g = z_mặt trên − `grip_depth`, không thấp hơn mặt bàn + khoảng hở an toàn.
- **Điểm chờ (pre-grasp):** điểm gắp nâng lên `approach_dist` (hiện 0,12 m) theo phương đứng.
- **Tư thế gắp so với vật** T_O_tcp*: viết thành hàm riêng, M9 dùng lại.
- **Planning scene:** thêm vật (hộp đúng kích thước) và mặt bàn vào MoveIt; sau khi kẹp, gắn vật vào `tcp` (attached object).

### 4.2 Chọn kiểu di chuyển

| Phương án | Ưu | Nhược |
|---|---|---|
| Đi tự do (OMPL) toàn bộ | Luôn tìm được đường, tránh va chạm | Đường đi của kẹp khó đoán, có thể quệt vật khi tới sát |
| Cartesian toàn bộ | Đường thẳng, đoán trước được | Đoạn dài dễ thất bại (IK, kỳ dị J5, giới hạn khớp) |
| **Kết hợp, chọn** | Tự do cho đoạn dài; thẳng cho đoạn ngắn 10–20 cm sát vật, hướng kẹp không đổi | Phải kiểm tra đoạn thẳng: fraction ≥ 0,99, khớp nhảy ≤ 8°, \|J5\| ≥ 5° |

M8 dùng Cartesian "mù" cho đoạn tiếp cận cuối. M9 thay đoạn này bằng PBVS, Cartesian giữ làm dự phòng.

### 4.3 Kế hoạch và tiêu chí

`objects.yaml` + hàm tính tư thế gắp (dùng lại `geometry.py`: `top_down_rotation`, `back_off`) + `pytest` → robot ảo → robot thật với `--dry-run` trước.

**Xong khi:** 10 vị trí và góc ngẫu nhiên, gắp thành công ≥ 8/10; ghi độ lệch đầu kẹp so với tâm vật lúc kẹp để so với M9.

---

## 5. M9: servo thị giác dựa trên vị trí (PBVS), vòng kín

### 5.1 Vì sao cần

Vòng hở (M8) cộng dồn mọi sai số vào điểm gắp: hiệu chuẩn M5 (mục tiêu ≤ 10 mm), sai số tag, sai lệch mô hình robot (`tcp`, gốc `base_link` so với RC5), RC5 cắt góc khi chạy. Đề tài yêu cầu "servo thị giác dựa trên vị trí", tức **vòng kín**: camera đo liên tục trong lúc robot chạy, robot sửa theo sai số đo được.

### 5.2 Phân loại và lựa chọn

| Trục phân loại | Lựa chọn | Dự án chọn |
|---|---|---|
| Sai số tính bằng gì | PBVS (tư thế 3D) / IBVS (toạ độ pixel) | **PBVS**: đúng đề, dùng được tư thế tag sẵn có |
| Camera đặt ở đâu | Eye-in-hand / eye-to-hand | **Eye-to-hand** |
| Cấu trúc điều khiển | Nhìn rồi đi tĩnh / nhìn và đi động / servo trực tiếp | **Nhìn và đi động** (dynamic look-and-move): vòng camera ~4 lần/s, RC5 tự chạy vòng khớp bên trong. Servo trực tiếp không làm được vì RC5 không nhận lệnh mô-men |
| Đo đầu kẹp | Endpoint open-loop (chỉ thấy vật) / closed-loop (thấy cả kẹp và vật) | **Closed-loop**: dán tag cố định trên kẹp |

Hai trục PBVS/IBVS và eye-in-hand/eye-to-hand độc lập (Hutchinson, Hager, Corke 1996), nên PBVS + eye-to-hand là tổ hợp hợp lệ.

### 5.3 Luật điều khiển

Ký hiệu G là tag trên kẹp, O là tag trên vật, c là camera. Mỗi ảnh mới:

```
T_c_tcp  = T_c_G · (T_tcp_G)⁻¹          đầu kẹp hiện tại, nhìn từ camera
T_c_tcp* = T_c_O · T_O_tcp*             đầu kẹp mong muốn, nhìn từ camera
T_e      = (T_c_tcp)⁻¹ · T_c_tcp*        sai số trong khung đầu kẹp → (t_e, θu_e)
```

T_base_cam không có trong công thức sai số, nên hiệu chuẩn M5 lệch vài mm không làm lệch điểm gắp. Luật PBVS cổ điển (Chaumette, Hutchinson 2006): v = λ·t_e, ω = λ·θu_e, sai số giảm theo hàm mũ. RC5 nhận điểm đặt chứ không nhận vận tốc, nên dùng dạng rời rạc: mỗi ảnh đi một bước Δt = λ·t_e, Δθu = λ·θu_e, giới hạn ≤ 5 mm và ≤ 2° mỗi bước, λ ≈ 0,3–0,5 (lớn hơn thì vọt quá đích do trễ ảnh). Bước đổi ra góc khớp bằng `/compute_ik`, gửi qua topic `/rc5_trajectory_executor/jog`.

An toàn: dừng khi mất tag kẹp > 0,5 s, quá 20 s, đầu kẹp ra khỏi hộp an toàn, IK lỗi hoặc khớp nhảy > 5°.

### 5.4 Kế hoạch thử và tiêu chí

1. `pbvs_core.py` (hàm thuần) + `pytest`: mô phỏng hội tụ, không vọt, dừng đúng khi mất tag. Làm được ngay, không cần robot.
2. Robot ảo + camera giả (nhiễu 1 mm / 0,5°, trễ 0,2 s, cố ý lệch T_base_cam).
3. Robot thật, λ = 0,2, có Kiên.

**Xong khi:** từ điểm chờ lệch ≤ 3 cm, 10/10 hội tụ < 2 mm và < 1° trong 20 s; gắp ≥ 9/10; lệch T_base_cam 10 mm vẫn gắp được. Báo cáo: đồ thị sai số theo thời gian (`ros2 bag`), bảng so sánh M8 và M9.

---

## 6. M10: đám mây điểm từ camera 3D (yêu cầu Y2)

GĐ1 dùng camera 2D + AprilTag thay camera 3D: tag biết kích thước nên PnP cho ra tư thế 3D, bỏ qua bước dựng đám mây điểm. Lý do: chưa có camera 3D, và phần hiệu chuẩn tay–mắt, chuỗi gắp, PBVS giữ nguyên khi đổi camera; chỉ khâu ước lượng tư thế vật (M6) thay đổi.

**Nguyên lý thu nhận độ sâu:** stereo thụ động (tìm điểm tương ứng giữa hai ảnh, Z = f·b/disparity); stereo chủ động (chiếu hoa văn hồng ngoại cho mặt trơn); ánh sáng cấu trúc (chiếu mẫu biết trước, đo biến dạng); thời gian bay ToF (đo thời gian ánh sáng đi về).

**Từ ảnh độ sâu ra đám mây điểm:** đảo mô hình lỗ kim, X = (u − cx)·Z/fx, Y = (v − cy)·Z/fy; kiểu tin `sensor_msgs/PointCloud2`, gói `depth_image_proc`.

**Chuỗi xử lý dự kiến:** cắt vùng quan tâm → giảm mẫu lưới voxel → lọc điểm lẻ → tách mặt bàn bằng RANSAC → phân cụm (Euclidean / DBSCAN) → mỗi cụm một vật; tâm cụm cho vị trí, PCA cho trục chính và góc ψ → đưa vào M8. Thư viện Open3D (Python) hoặc PCL.

Kế hoạch: hỏi GVHD mượn camera 3D. Không có thiết bị thì giữ ở mức lý thuyết và thử chuỗi xử lý trên dữ liệu đám mây điểm mẫu.

---

## 7. Kế hoạch giai đoạn 2

**Đề xuất, nhóm chốt lại.** Thời gian tính theo tuần của GĐ2 (❓ cần điền ngày bắt đầu). N = Nguyên, K = Kiên.

| Tuần | Nội dung | Nhân sự | Kết quả mong đợi / tiêu chí |
|---|---|---|---|
| Trước 21/12 (GĐ1) | M5 cách A ✅; M6 `object_locator` (TF); M8 nếu kịp | N; K hỗ trợ robot thật, tích hợp `rc5_pick` | M5: RMS kiểm tra 8,7 mm. M6: dao động < 2 mm, < 1° |
| 1–2 | Làm lại M5 cách A đầy đủ (10–12 điểm trải theo độ cao, chạm bằng jog X-Y-Z, mục tiêu < 5 mm); gắn tag lên kẹp, khai báo cạnh qua `tag_sizes`; **M5 cách B** | N | Có X và Y = T_tcp_tag, sai số dư < 5 mm; bảng so sánh X giữa A và B |
| 1–2 | **Đo kiểm sai số hệ thống** (GĐ1 mới đo nhanh bằng thước): TCP bằng phương pháp pivot / 4 điểm (offset dọc + ngang); kiểm mô hình robot qua `link_6` ở ≥ 5 tư thế; độ dày bệ và vị trí sàn; đo lặp lần lệch 1,9 cm ngày 14/12 | N; K duyệt sửa URDF | Bảng sai số TCP (mục tiêu ~1 mm) và mô hình robot; URDF cập nhật |
| 2–3 | **M6** hoàn thiện: service + gói `rc5_interfaces`; nối `pick_place --from-camera` (nếu GĐ1 chưa xong) | N; K tích hợp `rc5_pick` | Dao động < 2 mm, < 1°; `--dry-run` chạy với tư thế từ camera |
| 3–5 | **M8** `objects.yaml`, tư thế gắp, planning scene, thử 10 lần | N; K trên robot thật | Gắp ≥ 8/10; bảng độ lệch kẹp–vật |
| 1–4 (song song) | `pbvs_core.py` + `pytest` | N | Test hội tụ, dừng an toàn đạt |
| 5–8 | **M9** node `pbvs_servo`: robot ảo + camera giả, rồi robot thật | N thuật toán; K nối topic jog, an toàn | 10/10 hội tụ < 2 mm, < 1°; gắp ≥ 9/10 |
| 8–10 | Đánh giá: M8 vs M9 ở 10 vị trí, thí nghiệm lệch T_base_cam 10 mm, đồ thị từ `ros2 bag` | N, K | Số liệu cho yêu cầu Y6 |
| 9–12 | **M10** nếu có camera 3D | ❓ chưa giao | Tìm vật không cần tag bằng đám mây điểm |
| 12–15 | Báo cáo, video demo, slide | N, K | Báo cáo GĐ2 |

### Rủi ro và cách xử lý

| Rủi ro | Ảnh hưởng | Cách xử lý |
|---|---|---|
| Giá camera bị xê dịch | Mất hiệu chuẩn M5 | Đánh dấu vị trí; quy trình hiệu chuẩn lại < 15 phút; M9 endpoint closed-loop ít nhạy với lỗi này |
| Tần số ảnh thấp (~3–4 Hz) | PBVS chậm, dễ dao động | λ nhỏ, giới hạn bước; tối ưu truyền ảnh (nén, xử lý tag cùng node camera) |
| Tag nhỏ trên kẹp đo kém ở xa | Sai số Y và M9 | Tag to nhất có thể không che ngón; camera ≤ 0,7 m; lọc nhiễu |
| Kẹp che tag vật khi tới sát | Mất T_c_O | Vật đứng yên: giữ giá trị đo cuối; camera nhìn xiên 30–45° |
| Không có camera 3D | Y2 chỉ có lý thuyết | Thử chuỗi xử lý trên dữ liệu mẫu |
| TCP / mô hình kẹp sai (GĐ1 phát hiện kẹp dài hơn URDF 4 cm) | Sai vị trí gắp, sai M5 cách A | GĐ1 sửa theo đo thước (tcp 0,175); GĐ2 hiệu chuẩn TCP bằng pivot, kiểm sai số mô hình robot |

---

## 8. Tài liệu tham khảo

- Z. Zhang (2000), *A flexible new technique for camera calibration*, IEEE TPAMI. (Hiệu chuẩn nội bằng bàn cờ.)
- E. Olson (2011), *AprilTag: A robust and flexible visual fiducial system*, ICRA.
- W. Kabsch (1976), *A solution for the best rotation to relate two sets of vectors*, Acta Crystallographica A32; S. Umeyama (1991), *Least-squares estimation of transformation parameters between two point patterns*, IEEE TPAMI.
- R. Tsai, R. Lenz (1989), *A new technique for fully autonomous and efficient 3D robotics hand/eye calibration*, IEEE Trans. Robotics and Automation; F. Park, B. Martin (1994), *Robot sensor calibration: solving AX = XB on the Euclidean group*, IEEE Trans. Robotics and Automation.
- S. Hutchinson, G. Hager, P. Corke (1996), *A tutorial on visual servo control*, IEEE Trans. Robotics and Automation; F. Chaumette, S. Hutchinson (2006), *Visual servo control, Part I: Basic approaches*, IEEE Robotics and Automation Magazine.
- OpenCV calib3d (`calibrateCamera`, `solvePnP`, `calibrateHandEye`, `calibrateRobotWorldHandEye`): <https://docs.opencv.org/4.x/d9/d0c/group__calib3d.html>
- ROS 2 `camera_calibration`: <https://docs.ros.org/en/jazzy/p/camera_calibration/>; Open3D: <https://www.open3d.org/docs/>
