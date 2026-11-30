The uploaded model is included in this V6 package as:
xiangqi_piece_yolo.pt

It is a YOLO11s detection checkpoint with 14 Xiangqi piece classes plus a chessboard class. See MODEL_INFO.txt and camera2/classes_xiangqi.txt for exact class IDs.

Run setup_yolo_once.bat once to install pinned Ultralytics 8.4.174.
Run start_camera2_yolo.bat or start_all.bat to start the high-recall position-first viewer.

The viewer combines low-threshold augmented YOLO boxes with Hough-circle position proposals. Circle-only candidates are labeled POS? and may include false positives.
