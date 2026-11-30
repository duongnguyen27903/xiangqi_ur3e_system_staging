# Hiệu chuẩn nội tại Camera 2 – Intel RealSense D455f (V6)

## Phạm vi

Module `camera2.intrinsic_calibration` hiệu chuẩn **camera RGB** ở 640×480 bằng ChArUco. Mặc định:
- Board: 7×5 ô vuông (squares), không phải 7×5 inner corners
- `DICT_5X5_100`
- Cạnh ô vuông: 35.0 mm
- Cạnh marker: 26.0 mm

Các kích thước trên khớp nhãn trên tờ board người dùng đã gửi. Nếu board thực tế khác, phải truyền đúng kích thước đã đo bằng thước; không dùng mặc định một cách mù quáng.

Đây KHÔNG phải hand-eye calibration, không hiệu chuẩn depth-to-color extrinsics, TCP, mặt phẳng bàn hay Base transform. Không phát lệnh robot, move hoặc I/O.

## 1. Cài dependency một lần

Từ thư mục `xiangqi_ur3e_system`:

```powershell
.\.venv\Scripts\python.exe -m pip install -r requirements-camera2.txt
```

`opencv-contrib-python` cung cấp `cv2.aruco`. Không cài đồng thời hai gói `opencv-python` và `opencv-contrib-python` trong cùng môi trường. V6 đã chuyển dependency sang contrib.

## 2. Chụp các góc ChArUco

Đóng RealSense Viewer và mọi chương trình đang chiếm D455f. Đặt ánh sáng đều, tránh lóa trên giấy. Chạy:

```powershell
.\.venv\Scripts\python.exe -m camera2.intrinsic_calibration --mode capture --camera-config config\camera2_d455f.yaml
```

Cửa sổ hiển thị:
- Marker viền: marker ArUco được phát hiện.
- Góc ChArUco: các góc nội suy dùng để hiệu chuẩn.
- `S`: lưu một ảnh hợp lệ.
- `Q`/Esc: kết thúc.

Thu ít nhất 15 view, khuyến nghị 20–30 view. Với mỗi view:
- Board chiếm khoảng 30–80% khung hình, không quá nhỏ.
- Thay đổi vị trí board trong ảnh: trái/phải/trên/dưới/giữa.
- Thay đổi góc nghiêng quanh cả hai trục; có view gần chính diện và view nghiêng vừa phải.
- Có view ở các vùng rìa ảnh để ước lượng distortion.
- Toàn bộ board càng đầy đủ càng tốt, nét, không rung; không để phản quang/lóa.
- Tránh chỉ chụp nhiều ảnh gần như giống hệt nhau.

Mặc định file mẫu: `camera2/calibration/charuco_intrinsic_samples.json`. Chạy lại sẽ nối thêm mẫu. Muốn bắt đầu bộ mới:

```powershell
.\.venv\Scripts\python.exe -m camera2.intrinsic_calibration --mode capture --overwrite
```

## 3. Tính K và distortion

```powershell
.\.venv\Scripts\python.exe -m camera2.intrinsic_calibration --mode calibrate
```

Kết quả mặc định: `camera2/calibration/d455f_rgb_intrinsics_640x480.json`.

Các trường quan trọng:
- `camera_matrix`: ma trận K (fx, fy, cx, cy).
- `distortion_coefficients`: hệ số méo ống kính OpenCV.
- `reprojection_rms_px`: RMS lỗi tái chiếu.
- `resolution`: độ phân giải bắt buộc khớp 640×480.

RMS ≤ 0.8 px là gate sàng lọc ban đầu trong script, không phải chứng nhận độ chính xác. Nếu vượt ngưỡng: kiểm tra kích thước board, focus, lóa, độ nét và thu lại nhiều góc đa dạng. RMS thấp không đảm bảo calibration đúng nếu nhập sai kích thước board hoặc chỉ chụp các view tương tự nhau.

## 4. Sau khi hiệu chuẩn

Chưa tự động ghi đè intrinsics RealSense đang dùng trong localization. Trước tiên cần đối chiếu K/distortion với intrinsics từ RealSense SDK ở cùng stream profile 640×480; kiểm tra ảnh undistort và kiểm chứng bằng ảnh/điểm chuẩn độc lập. Chỉ sau bước đó mới tích hợp K mới vào các phép solvePnP/undistortion phù hợp.

Lưu ý: RealSense depth frame đã align sang color có pipeline/profile riêng. Không áp dụng K RGB một cách máy móc cho depth raw hoặc thay thế depth-to-color extrinsics.
