# Trạng thái thực tế của Xiangqi UR3e V6

Cập nhật dựa trên ảnh Camera 2 ngày 27/11/2026 và các log RTDE read-only người dùng đã gửi.

| Khối | Hiện trạng | Ghi chú |
|---|---|---|
| Camera 1 iVCam | Đã có | Nhận diện bàn cờ/ma trận 10x9 và gửi snapshot sang server khi trạng thái ổn định; cần giữ lại core và ONNX hiện tại. |
| Game Manager / AI | Đã có | Luật cờ, chọn phe/độ khó, xử lý nước đi và đồng bộ trạng thái. |
| Dashboard / WebSocket | Đã có | Hiển thị bàn cờ và broadcast `ROBOT_TASK_STARTED`, `ROBOT_EXECUTION_DONE` khi có robot task. |
| Robot simulator | Đã có | Simulation mode mô phỏng tiến trình task; chưa tạo chuyển động vật lý. |
| Camera 2 D455f USB 2.1 | Đang chạy | 640x480 RGB + Depth ở 15 FPS. |
| YOLO Position-First | Đang chạy | Ảnh mới nhất báo 31 YOLO boxes; class là advisory, không dùng làm căn cứ chính để chọn điểm gắp. |
| Circle fallback | Đang chạy | 1 circle-only proposal trên ảnh mới nhất; số candidate tổng là 32. Số này là kết quả một frame, không phải metric recall đã kiểm chứng. |
| Temporal position tracking | Đã có | Liên kết candidate theo hình học qua frame, chịu được class flicker. |
| Depth Camera XYZ | Một phần hoạt động | Các candidate có ROI Depth vượt điều kiện có Camera XYZ; candidate `Depth invalid` bị từ chối. `T` chụp 5-frame median cho candidate được chọn. |
| Hand-Eye `T_tool_camera` | Chưa hoàn tất | Cần checkerboard cố định, >=12 pose đa dạng, giải và validate. |
| Board Geometry P00/P08/P90 | Chưa hoàn tất | Read-only RTDE capture; cần jog thủ công đến 3 giao điểm với cùng active TCP orientation/height. |
| Base XYZ | Chưa sẵn sàng | Viewer hiện báo `NEED HAND-EYE CALIBRATION`; sau khi có Hand-Eye còn cần RTDE TCP ổn định. |
| Source-cell match | Chưa sẵn sàng | Cần Base XYZ + Board Geometry + event `ROBOT_TASK_STARTED`. |
| UR3e RTDE Receive | Đã kết nối read-only theo log gần nhất | IP `192.168.1.10`; status báo `armed=false`. |
| UR3e controller | Motion-only | Đã gỡ HITBOT driver, RTDEIO, Tool DO writes và capture-bin handling. Các motion commissioning gates vẫn giữ. |
| Physical Pick & Place | Hard-disabled | Server luôn ép `gripper_control=false`, `pick_place=false`; kể cả client cũ báo `pick_place=true`, Hardware game task vẫn bị block. |
| Chess side ownership | Guarded | Default human Red / robot Black; server và robot adapter kiểm tra source piece thuộc robotSide. `capturedPiece` chỉ là quân đối phương bị ăn, không phải quân nguồn robot. |

## Project hiện làm được

1. Nhận diện và đồng bộ trạng thái bàn cờ qua Camera 1.
2. Chạy game/AI và mô phỏng lượt robot qua server.
3. Camera 2 phát hiện vị trí có khả năng là quân bằng YOLO low-confidence và circle fallback.
4. Theo dõi vị trí qua frame, click chọn candidate, đo ROI Depth và lưu JSON.
5. Khi Depth hợp lệ, suy ra Camera-frame XYZ. Khi Hand-Eye và RTDE pose hợp lệ, suy ra Base-frame XYZ.
6. Khi có Base XYZ và Board Geometry, đối chiếu candidate với ô cờ mà Game Manager gửi trong `ROBOT_TASK_STARTED`.

## Project chưa làm được

- Không thể kết luận đúng tuyệt đối class quân từ high-recall boxes.
- Chưa có Base XYZ hợp lệ trước khi hoàn tất Hand-Eye và RTDE TCP validation.
- Chưa tự động xác định điểm gắp đạt độ chính xác yêu cầu trên toàn bàn.
- Chưa gửi moveL/moveJ hoặc Tool DO từ Camera 2.
- Không có gripper driver trong build này; chưa thể chạy Pick & Place vật lý.

`No ROBOT_TASK_STARTED event` trên viewer chỉ có nghĩa server chưa phát một robot task tại thời điểm đó; đây không phải lỗi camera.
