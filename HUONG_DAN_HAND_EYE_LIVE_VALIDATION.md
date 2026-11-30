# Kiểm chứng Hand-Eye bằng mẫu mới (READ-ONLY)

## Phạm vi

`camera2/validate_handeye_live.py` thu thập các ảnh ChArUco mới ở ít nhất 5 tư thế robot khác nhau, đọc TCP bằng `RTDEReceiveInterface`, rồi tính pose của board trong hệ Base bằng:

`T_base_board = T_base_tool @ T_tool_camera @ T_camera_board`

Chương trình **không** import RTDEControl, Dashboard, gripper hoặc gửi lệnh robot/I/O. Chỉ dùng Teach Pendant để jog robot bằng tay. Không thay đổi TCP, gá camera hoặc vị trí board trong suốt phép thử.

Đây là phép kiểm chứng lặp lại trên dữ liệu mới (held-out repeatability), chưa phải phép đo tuyệt đối độc lập. Trước khi lập kế hoạch gắp/chuyển động vẫn cần tọa độ Base của một điểm chuẩn đo độc lập.

## Chuẩn bị

1. Sao lưu project hiện tại.
2. Xác nhận các file sau đã tồn tại:
   - `config/ur3e_real.runtime.yaml` (IP đang cấu hình mặc định `192.168.1.10`; nếu máy bạn đang dùng IP khác, truyền `--ip`).
   - `config/camera2_d455f.yaml` (serial D455F `309622301084`).
   - `camera2/calibration/d455f_rgb_intrinsics_640x480.json`.
   - `config/handeye_calibration_d455f_v2.json` (kết quả PARK mới).
3. Cài dependencies của project trong đúng virtual environment: `python -m pip install -r requirements-robot.txt` và đảm bảo `pyrealsense2`, `opencv-contrib-python`, `PyYAML` đã có.
4. Board ChArUco phải đứng yên, nhìn rõ; giữ nguyên camera bracket và active TCP.

## Chạy

Từ thư mục gốc `xiangqi_ur3e_system`:

```powershell
python -m camera2.validate_handeye_live
```

Nếu IP robot hiện tại không phải IP trong `config/ur3e_real.runtime.yaml`:

```powershell
python -m camera2.validate_handeye_live --ip 192.168.1.2
```

Chỉ dùng đúng IP thực tế đã xác nhận. Chương trình không cần bật ARM hoặc bật motion.

## Thao tác

1. Bảo đảm vùng làm việc an toàn, không có người/vật cản trong vùng robot.
2. Mở chương trình; xác nhận camera và RTDE kết nối.
3. Dùng Teach Pendant đưa robot đến một tư thế nhìn rõ board, dừng hẳn.
4. Nhấn `S` để lưu một mẫu hợp lệ.
5. Lặp lại ở ít nhất 5 tư thế quan sát khác nhau, nhưng vẫn nhìn rõ cùng board. Không jog trong lúc nhấn S.
6. Nhấn `Q` để kết thúc. Chỉ khi đã có ít nhất 5 mẫu, chương trình mới tính đánh giá và lưu JSON.

## Kết quả

File mặc định: `camera2/captures/handeye_live_validation.json`.

- `held_out_repeatability_pass=true`: các mẫu mới cho pose board trong Base đủ nhất quán theo ngưỡng RMS 5 mm / 2°. Đây chỉ là repeatability, không chứng minh sai số tuyệt đối.
- `false`: dừng; không dùng cho pick planning. Kiểm tra board có bị xê dịch, TCP active có đúng, camera bracket có chắc, ảnh có đủ góc nhìn và phép đo có được chụp khi robot đứng yên không.
- Dưới 5 mẫu: không có kết luận PASS/FAIL.

Không thay đổi file Hand-Eye, không ghi cấu hình board, không gửi lệnh chuyển động. Sau phép thử này cần lập kế hoạch đo độc lập một điểm chuẩn trong Base trước khi cho robot gắp.
