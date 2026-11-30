# V6 Motion-only – quy tắc phe và phạm vi điều khiển UR3e

## 1. Quy tắc phe

Mặc định: `humanSide=r` (người chơi Đỏ), `robotSide=b` (UR3e/AI Đen), `firstTurn=r`. Khi người chơi đi Đỏ, Game Manager chỉ chọn nước đi từ các quân Đen. Nếu chọn người chơi Đen trong Game Settings, robot tự đổi sang Đỏ.

Server kiểm tra ba điều kiện trước khi tạo robot task: `side == robotSide`, quân ở ô nguồn thuộc `robotSide`, và quân bị ăn (nếu có) thuộc `humanSide`. Robot adapter Python kiểm tra lại cùng điều kiện. Task không hợp lệ bị từ chối.

## 2. Vì sao đôi khi log có quân Đỏ?

Khi quân Đen ăn quân Đỏ, quân Đỏ nằm ở ô đích là `capturedPiece`; nó không phải quân nguồn robot đang di chuyển. Cách chơi vật lý đầy đủ cần đưa quân bị ăn ra khỏi ô đích trước khi đặt quân Đen vào đó. Code cũ từng dùng gripper để gắp quân bị ăn đưa vào khay, nên có thể nhìn như robot gắp quân Đỏ.

Trong V6 Motion-only, hành vi gắp quân bị ăn đã bị gỡ cùng driver gripper. `capturedPiece` chỉ còn là metadata cho luật cờ và mô phỏng.

## 3. Thành phần đã gỡ

- `robot_controller/z_efg_r.py` và driver HITBOT.
- `RTDEIOInterface`, Tool DO write, open/close, safe-idle và mọi lệnh điện gripper.
- Protocol RNM/RNK, pinout, active-low, nguồn 24 V, GND, pulse-count và capture-bin configuration/pose recorder.

`robot_controller/record_pose.py` đã bị xóa vì chỉ phục vụ hai capture-bin pose.

## 4. Hardware hiện làm được gì?

- Kết nối RTDE Receive và đọc TCP/joints/safety status.
- Đánh giá các gate commissioning cho motion channel.
- Có thể thực hiện ARM handshake để mở RTDE Control sau khi tất cả gate an toàn hoàn tất.
- **Không thực hiện nước đi cờ vật lý**: server cố định `pick_place=false` trong build này và chặn mọi Hardware chess task. Mô phỏng vẫn chơi đầy đủ.

`ready` trong robot client chỉ biểu thị các gate của motion channel đã đạt; không có nghĩa hệ thống có khả năng Pick & Place. Không bật gate để vượt qua kiểm tra.

## 5. Các gate vẫn cần giữ

- Remote/External Control đúng với PolyScope.
- `safety.enable_motion` và `UR3E_ENABLE_MOTION` được phê duyệt.
- Cell/E-stop/safety và risk assessment được xác nhận.
- TCP, payload và CoG của toàn bộ cụm tool (bao gồm đầu kẹp vật lý, camera bracket và dây) được cấu hình/kiểm tra.
- Rà soát đường đi và khoảng hở cơ khí của toàn bộ cụm.
- Safety mode NORMAL, đúng IP, board calibration, approach/lift và workspace được đo.

Không còn các gate điện gripper trong phần mềm, nhưng việc tháo driver không loại bỏ rủi ro cơ khí do đầu kẹp vẫn gắn trên robot.

## 6. Cập nhật trên máy Windows hiện tại

Sau khi giải nén bản cập nhật đè lên mã nguồn V6, đóng toàn bộ cửa sổ Server/Robot client cũ rồi chạy lại `start_all.bat`. Python process cũ sẽ vẫn giữ module đã import trước khi cập nhật nếu không restart. File runtime `config/ur3e_real.yaml`, `.env` và `robot_controller/.env.robot` được giữ lại; các mục gripper/wiring cũ trong YAML/env không còn được adapter đọc. Các gate motion/safety và calibration chưa hợp lệ vẫn tiếp tục khóa READY/ARM.
