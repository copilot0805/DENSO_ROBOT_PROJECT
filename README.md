# DENSO_ROBOT_PROJECT

Đồ án HK261-DAGD1-391: **Thiết kế và hiện thực hệ thống điều khiển cánh tay robot công nghiệp tích hợp camera 3D trên nền tảng ROS**.
Cánh tay DENSO VS-6577E, tủ điều khiển RC5, ROS 2 Jazzy (WSL2, Ubuntu 24.04), MoveIt 2, kẹp servo ST3215, camera USB.

Thành viên: Kiên, Nguyễn Lê Khôi Nguyên.

## Bắt đầu từ đâu

| Bạn muốn | Đọc |
|---|---|
| Cài máy, kiểm tra phiên bản ROS 2 / RViz / MoveIt, đấu nối phần cứng, attach/detach USB vào WSL, build và chạy | [`docs/01_HUONG_DAN_CAI_DAT_VA_PHAN_CUNG.md`](docs/01_HUONG_DAN_CAI_DAT_VA_PHAN_CUNG.md) |
| Hiểu dự án làm gì, các khái niệm ROS 2/TF/MoveIt/camera, các mốc đã xong, nhiệm vụ phần camera | [`docs/02_KIEN_THUC_DU_AN_VA_NHIEM_VU.md`](docs/02_KIEN_THUC_DU_AN_VA_NHIEM_VU.md) |
| Chi tiết kỹ thuật từng mốc (M0 đến M8), giao thức RC5, các vấn đề đã biết | [`rc5_pick_and_place/README.md`](rc5_pick_and_place/README.md) |

Kiểm tra môi trường nhanh: `bash rc5_pick_and_place/scripts/check_env.sh`.

## Cấu trúc repo

```
DENSO_ROBOT_PROJECT/
├── docs/                     tài liệu cho thành viên (nhóm viết)
├── rc5_pick_and_place/       code ROS 2 của nhóm: 8 gói, phần được build
│   ├── pac/                  chương trình PAC chạy trên tủ RC5
│   ├── rc5_driver/           C++: cầu RS-232 <-> topic, jog bàn phím
│   ├── rc5_description/      URDF/xacro, mesh, khung tcp và camera
│   ├── rc5_moveit_config/    cấu hình MoveIt 2, launch real.launch.py
│   ├── rc5_control/          bộ chạy quỹ đạo MoveIt -> RC5, jog liên tục
│   ├── rc5_gripper/          driver kẹp Waveshare ST3215
│   ├── rc5_pick/             chuỗi gắp đặt tự động qua MoveIt
│   ├── rc5_teach/            dạy tay và phát lại, bảng dạy (Qt)
│   ├── rc5_vision/           camera USB, hiệu chuẩn nội, nhận AprilTag
│   └── scripts/              check_env.sh
└── ros2_arctos_HCMUT/        code và báo cáo luận văn thạc sĩ dùng để THAM KHẢO (không build)
```

Repo clone thẳng vào `~/ros2_ws/src` được: `ros2_arctos_HCMUT/` có file `COLCON_IGNORE` nên `colcon` bỏ qua.

## Code nào nhóm viết, code nào tham khảo

| Đường dẫn | Nguồn | Ghi chú |
|---|---|---|
| `docs/` | Nhóm viết | |
| `rc5_pick_and_place/rc5_control/`, `rc5_pick/`, `rc5_teach/`, `rc5_vision/`, `scripts/` | Nhóm viết | Kể cả test trong các thư mục `test/` |
| `rc5_pick_and_place/rc5_gripper/` | Nhóm viết, **trừ** `rc5_gripper/rc5_gripper/STservo_sdk/` | `STservo_sdk/` là SDK Python cho servo ST của Waveshare/Feetech, chép nguyên, không sửa |
| `rc5_pick_and_place/rc5_driver/`, `rc5_pick_and_place/pac/` | Nhóm viết | Lấy lại từ repo cũ `rc5_teleop_system` của nhóm, đã chạy trên robot thật |
| `rc5_pick_and_place/rc5_description/meshes/*.STL` | **Tham khảo**: chép nguyên từ `ros2_arctos_HCMUT/denso_description/meshes/` | Apache-2.0 |
| `rc5_pick_and_place/rc5_description/urdf/` | Nhóm viết lại **dựa trên** `ros2_arctos_HCMUT/denso_description/urdf/` | Giữ cấu trúc khâu, khớp và thông số khối lượng, quán tính của luận văn; nhóm sửa giới hạn khớp theo catalog, thêm khung `tcp`, `camera_link`, tham số xacro |
| `rc5_pick_and_place/rc5_moveit_config/` | Nhóm làm **dựa trên** `ros2_arctos_HCMUT/denso_moveit_config/` (vốn sinh bằng MoveIt Setup Assistant) | Nhóm sửa cho Jazzy và đồ án; `real.launch.py`, `moveit_controllers_real.yaml`, các lớp thêm trong `moveit.rviz` là của nhóm |
| `ros2_arctos_HCMUT/` | **Tham khảo**: luận văn thạc sĩ của Trần Ngọc Cát, ROS 2 Humble | Bản sao của <https://github.com/ngoccatt/ros2_arctos_HCMUT> (nhánh `main_denso`), giấy phép Apache-2.0 (file `ros2_arctos_HCMUT/LICENSE`). Chỉ đọc, không sửa, không build |

Về bản sao `ros2_arctos_HCMUT/`:
- Chép nguyên từ máy của nhóm, không sửa nội dung. Bỏ thư mục `.git` và các file mà `.gitignore` của chính repo đó loại ra (`.claude`, `.vscode`, file `.aux` của LaTeX, file log cục bộ).
- Thư mục con `serial/` là git submodule của repo gốc (<https://github.com/joshnewans/serial>), không có trong bản sao.
- Nhóm chỉ thêm file rỗng `COLCON_IGNORE`.
- Bố cục bảng dạy (`rc5_teach/panel.py`) lấy ý tưởng từ bảng MoveIt-Servo và Joint Rotate trong luận văn; code viết mới.

Khi viết báo cáo, ghi nguồn các phần tham khảo theo bảng trên.

## Tiến độ (13/12/2026)

Xong trên robot thật: jog qua RS-232 (M0), robot ảo trùng robot thật (M1), MoveIt điều khiển robot thật (M2), kẹp thật (M2b), dạy và phát lại (M3), chuỗi gắp đặt với tư thế vật gán cứng (M7).

Đang làm: camera và AprilTag (M4, code xong), hiệu chuẩn camera với robot kiểu eye-to-hand (M5), tư thế vật từ camera (M6), nhìn rồi gắp (M8). Chi tiết và phân công: [`docs/02_KIEN_THUC_DU_AN_VA_NHIEM_VU.md`](docs/02_KIEN_THUC_DU_AN_VA_NHIEM_VU.md).
