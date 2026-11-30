# Giai đoạn tiếp theo – Hiệu chuẩn định vị gắp V6

## Trạng thái hiện tại

Ảnh Camera 2 gần nhất cho thấy khoảng 32 vị trí candidate (YOLO và circle fallback). Đây là kết quả định vị ảnh có độ bao phủ cao; không đồng nghĩa mọi class đều đúng hoặc mọi Depth đều hợp lệ.

Các module đã có trong project:

- `position_first_detector.py`: YOLO confidence thấp + circle fallback.
- `detection_stabilizer.py`: theo dõi vị trí qua frame, không phụ thuộc class.
- `pick_target_localizer.py`: tâm ảnh + aligned Depth → Camera XYZ; Camera XYZ → Base XYZ chỉ khi có Hand-Eye và RTDE TCP ổn định.
- `board_geometry.py`: nội suy 90 điểm giao từ P00/P08/P90.
- `board_target_matcher.py`: ghép Base XYZ candidate với ô nguồn Camera 1 gửi qua `ROBOT_TASK_STARTED`.
- `yolo_viewer.py`: click chọn candidate, `T` đo Depth ổn định 5 frame, `S` lưu JSON.

Không module nào ở giai đoạn này phát lệnh move hoặc gripper.

## 1. Kiểm tra vị trí và Depth trước

Chạy:

```powershell
start_camera2_yolo.bat
```

- Box xanh: YOLO candidate.
- Box vàng: circle-only candidate chưa phân loại.
- Nhãn `#n`: ID candidate, không phải loại quân.
- Click vào một candidate để xem class/confidence/Depth/XYZ ở dòng trạng thái cuối ảnh.
- Nhấn `T` khi robot/camera đã đứng yên: bỏ qua settling frames, lấy 5 Depth frames, pixel-wise median và tính lại ROI của candidate đang chọn. JSON lưu vào `camera2/captures/selected_target_stable_*.json`.
- Nhấn `S`: lưu toàn bộ candidates và kết quả của frame vào `camera2/captures/pick_targets_*.json`.

Đây là kiểm tra đo lường, không điều khiển robot.

## 2. Hiệu chuẩn Board Geometry P00/P08/P90

Mục đích: biết tọa độ Base của các giao điểm bàn cờ để Camera 2 có thể đối chiếu candidate với ô nguồn `(row, col)`.

Điều kiện chuẩn bị:

- Dùng đúng robot IP hiện tại: `192.168.1.10` (đã xuất hiện trong RTDE read-only log gần nhất). Nếu IP đã được đổi, truyền IP mới bằng `--ip`.
- Dùng active TCP đã cấu hình trên pendant; không đổi active TCP trong cả quy trình.
- Dùng một TCP datum đã xác định cho toàn bộ cụm tool (có thể là tâm hình học giữa hai ngón kẹp nếu đó là datum được chọn); giữ cùng orientation và cùng mặt phẳng cao độ khi chụp ba điểm.
- Thực hiện jogging thủ công theo quy trình an toàn tại teach pendant. Script chỉ đọc RTDE.

Chạy trong thư mục project:

```powershell
.\.venv\Scripts\python.exe -m robot_controller.calibrate_board --ip 192.168.1.10 --config config\ur3e_real.yaml
```

Đưa active TCP tới đúng ba giao điểm:

- `P00`: hàng 0, cột 0 – giao điểm góc trên bên trái.
- `P08`: hàng 0, cột 8 – giao điểm góc trên bên phải.
- `P90`: hàng 9, cột 0 – giao điểm góc dưới bên trái.

Ở cả ba điểm: TCP phải ở cùng orientation và cùng mặt phẳng board; chỉ đổi X/Y theo mặt bàn. Script ghi các pose `[x,y,z,rx,ry,rz]` vào `config/ur3e_real.yaml`.

Sau đó kiểm tra hai giao điểm độc lập, ví dụ `(4,4)` và `(9,8)`:

```powershell
.\.venv\Scripts\python.exe -m robot_controller.validate_board_geometry --ip 192.168.1.10 --config config\ur3e_real.yaml --cells "4,4;9,8" --max-error-mm 8
```

Ở mỗi lời nhắc, jog thủ công TCP đến đúng giao điểm được yêu cầu rồi nhấn Enter. Script chỉ đọc pose và tính sai số; nếu sai số vượt ngưỡng, kiểm tra lại TCP datum, điểm P00/P08/P90, orientation và normal. Ngưỡng 8 mm là ngưỡng kiểm tra ban đầu, không phải độ chính xác gắp được chứng nhận.

## 3. Hiệu chuẩn Eye-in-Hand D455f

Mục đích: xác định `T_tool_camera`, tức vị trí/hướng camera so với active TCP.

Chuẩn bị một checkerboard phẳng, cứng và cố định trên bàn trong suốt quá trình. Dùng pattern có 7 cột × 5 hàng góc trong (inner corners). Đo chính xác cạnh một ô vuông; không dùng kích thước ví dụ nếu chưa đo.

Ví dụ dưới đây chỉ minh họa lệnh nếu cạnh ô thực tế đã đo đúng 20 mm:

```powershell
.\.venv\Scripts\python.exe -m camera2.capture_handeye_sample --ip 192.168.1.10 --square-size-m 0.020 --pattern-cols 7 --pattern-rows 5 --samples camera2/calibration/handeye_samples.json
```

- Dùng teach pendant/Freedrive để di chuyển thủ công camera quanh checkerboard ở ít nhất 12 tư thế.
- Có cả thay đổi vị trí và thay đổi góc camera; không chỉ tịnh tiến theo một hướng.
- Toàn bộ góc trong của checkerboard phải nhìn thấy, rõ nét và không bị lóa.
- Đứng yên trước khi nhấn `S` lưu từng sample.
- Không thay camera bracket, active TCP hoặc checkerboard trong suốt quá trình.
- Tool chỉ đọc actual TCP pose và ảnh; không gửi move, I/O hoặc gripper.

Tính Hand-Eye:

```powershell
.\.venv\Scripts\python.exe -m camera2.handeye_calibration --samples camera2/calibration/handeye_samples.json --output config/handeye_calibration_d455f.json --method TSAI
```

Solver ghi kèm kiểm tra consistency: với một checkerboard cố định, `Base_T_Tool × Tool_T_Camera × Camera_T_Target` phải cho cùng một pose target trong Base qua nhiều sample.

Kiểm tra lại độc lập:

```powershell
.\.venv\Scripts\python.exe -m camera2.validate_handeye --samples camera2/calibration/handeye_samples.json --handeye config/handeye_calibration_d455f.json
```

Mặc định script báo FAIL nếu translation RMS > 5 mm hoặc rotation RMS > 2°. Đây là gate consistency nội bộ ban đầu, không thay thế phép kiểm chứng bằng điểm chuẩn đo độc lập. Nếu FAIL, không dùng Base XYZ để lập kế hoạch gắp; cần thu lại các tư thế đa dạng hơn hoặc kiểm tra TCP/target cố định.

## 4. Kiểm tra Base XYZ trong Camera 2

Sau khi cả Board Geometry và Hand-Eye đã hợp lệ:

```powershell
start_camera2_yolo.bat
```

Yolo viewer sẽ:

- Tải `config/handeye_calibration_d455f.json`.
- Kết nối RTDE Receive read-only tới IP trong `robot_controller/.env.robot`.
- Đọc `actual_TCP_pose` trước/sau frame; nếu TCP chuyển động vượt ngưỡng, Base XYZ bị từ chối.
- Hiển thị số candidate có Depth hợp lệ và số candidate có Base XYZ.
- Khi nhận event `ROBOT_TASK_STARTED` từ Game Manager, lấy `from` và `to`, rồi dùng Board Geometry và candidate Base XYZ để tìm vị trí gần ô nguồn/đích.

Thông báo `No ROBOT_TASK_STARTED event` là trạng thái bình thường khi game chưa phát sinh một robot task; nó không phải lỗi camera. Event chỉ xuất hiện khi Game Manager bắt đầu lượt robot.

## 5. Tiêu chí trước khi tích hợp chuyển động

Không tích hợp `moveL`/gripper cho tới khi tất cả điều kiện sau được xác minh:

1. Board Geometry qua independent check ở các giao điểm không dùng khi fit.
2. Hand-Eye qua consistency check và được kiểm chứng bằng điểm chuẩn đã đo.
3. Candidate được chọn đúng tâm quân; Depth ROI ổn định; sai số tọa độ đo lặp đạt yêu cầu ứng dụng.
4. Candidate gắn với đúng ô nguồn Camera 1 bằng Board Geometry, không dựa vào tên class YOLO.
5. TCP datum, chiều cao mặt quân và offset hình học giữa camera–TCP–đầu tool được đo/kiểm chứng.
6. Workspace, approach/lift và đường đi của toàn bộ cụm robot + camera bracket + đầu kẹp + cáp được rà soát va chạm.
7. Payload/CoG của toàn bộ cụm tool được cấu hình trên pendant; cell, E-stop, risk assessment và safety mode được xác nhận.
8. Tất cả commissioning gates còn lại và ARM handshake được hoàn thành theo quy trình cell.

Bản V6 này không điều khiển điện gripper: không còn RNM/RNK, pinout, Tool DO, nguồn 24V, GND, lực kẹp hoặc capture-bin gate trong phần mềm. Tuy vậy, phần đầu kẹp vẫn là vật thể cơ khí gắn trên robot nên phải tính vào TCP, payload và collision review. Không sửa `UR3E_ENABLE_MOTION` hoặc `safety.enable_motion` để bỏ qua commissioning.

## 5. Đo sai số thực tế của một điểm gắp

Sau khi Board Geometry và Hand-Eye đã được kiểm chứng, chọn một quân đang nằm đúng tại một giao điểm đã biết:

1. Mở `start_camera2_yolo.bat`.
2. Click đúng candidate của quân tại giao điểm đó.
3. Nhấn `T` để lưu Depth median ổn định 5 frame.
4. Chạy validation bằng file vừa tạo:

```powershell
.\.venv\Scripts\python.exe -m camera2.validate_pick_point --record camera2/captures/selected_target_stable_YYYYMMDD_HHMMSS.json --robot-config config\ur3e_real.yaml --row 6 --col 4 --tolerance-mm 8
```

Thay tên file, row và col bằng dữ liệu thật của phép thử. Công cụ so sánh XY của candidate Base XYZ với XY ô cờ tính từ P00/P08/P90; không dùng nhãn class YOLO làm điều kiện. Z được báo cáo nhưng không gate vì điểm Depth nằm trên mặt quân, cao hơn mặt phẳng bàn. Lặp lại ở nhiều ô khác nhau để đánh giá sai số toàn vùng.

Có thể dùng `pick_targets_latest.json` và truyền thêm `--candidate-index N` nếu muốn kiểm tra một candidate từ snapshot toàn bàn.
