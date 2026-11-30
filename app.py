"""Realtime Xiangqi board recognition -> stable BOARD_SNAPSHOT -> Node WebSocket.

Keep the existing project assets beside this file:
  core/chessboard_detector.py
  onnx/pose/4_v6-0301.onnx
  onnx/layout_recognition/nano_v3-0319.onnx
  resources/*.png (optional piece images for the Gradio preview)
"""

import base64
import json
import os
import queue
import threading
import time
from pathlib import Path

import gradio as gr
import websocket
from dotenv import load_dotenv
from core.chessboard_detector import ChessboardDetector
from vision.temporal_stabilizer import TemporalBoardStabilizer

ROOT = Path(__file__).resolve().parent
load_dotenv(ROOT / ".env")
POSE_MODEL = ROOT / "onnx/pose/4_v6-0301.onnx"
CLASSIFIER_MODEL = ROOT / "onnx/layout_recognition/nano_v3-0319.onnx"
WS_URL = os.getenv("XIANGQI_WS_URL", "ws://127.0.0.1:3000/ws")
STABLE_FRAMES = int(os.getenv("BOARD_STABLE_FRAMES", "4"))

for model_path in (POSE_MODEL, CLASSIFIER_MODEL):
    if not model_path.is_file():
        raise FileNotFoundError(f"Không tìm thấy model: {model_path}")

print("Loading Xiangqi ONNX models...")
detector = ChessboardDetector(
    pose_model_path=str(POSE_MODEL),
    full_classifier_model_path=str(CLASSIFIER_MODEL),
)
print("Detector ready.")

# Detector notation -> shared game notation used by server/public/js/xiangqi.js.
LABEL_TO_CODE = {
    "K": "r_k", "A": "r_a", "B": "r_b", "N": "r_n",
    "R": "r_r", "C": "r_c", "P": "r_p",
    "k": "b_k", "a": "b_a", "b": "b_b", "n": "b_n",
    "r": "b_r", "c": "b_c", "p": "b_p", ".": None,
}
LABEL_TO_CHINESE = {
    ".": "Ô trống", "x": "Bị che khuất",
    "K": "红帅", "A": "红士", "B": "红相", "N": "红马",
    "R": "红车", "C": "红炮", "P": "红兵",
    "k": "黑将", "a": "黑仕", "b": "黑象", "n": "黑傌",
    "r": "黑車", "c": "黑砲", "p": "黑卒",
}
LABEL_TO_IMAGE = {
    "K": "red_K.png", "A": "red_A.png", "B": "red_B.png",
    "N": "red_N.png", "R": "red_R.png", "C": "red_C.png",
    "P": "red_P.png", "k": "black_k.png", "a": "black_a.png",
    "b": "black_b.png", "n": "black_n.png", "r": "black_r.png",
    "c": "black_c.png", "p": "black_p.png",
}
_image_cache = {}


def image_data(filename: str) -> str:
    if filename not in _image_cache:
        path = ROOT / "resources" / filename
        if not path.is_file():
            return ""
        _image_cache[filename] = "data:image/png;base64," + base64.b64encode(path.read_bytes()).decode("ascii")
    return _image_cache[filename]


def board_html(labels):
    rows = []
    for row in labels:
        cells = []
        for label in row:
            if label == ".":
                content = ""
            elif label == "x":
                content = '<span style="color:#dc2626;font-weight:bold">UNKNOWN</span>'
            else:
                src = image_data(LABEL_TO_IMAGE.get(label, ""))
                content = f'<img src="{src}" width="48" height="48" style="object-fit:contain">' if src else label
            title = LABEL_TO_CHINESE.get(label, label)
            cells.append(
                '<td title="{}" style="width:52px;height:52px;text-align:center;'
                'border:1px solid #9b825d;background:#f0dfbd">{}</td>'.format(title, content)
            )
        rows.append("<tr>" + "".join(cells) + "</tr>")
    return '<div style="overflow:auto"><table style="border-collapse:collapse;margin:auto">{}</table></div>'.format("".join(rows))


def parse_detector_output(labels_text: str):
    lines = ["".join(line.split()) for line in labels_text.strip().splitlines() if line.strip()]
    labels = [list(line) for line in lines]
    if len(labels) != 10 or any(len(row) != 9 for row in labels):
        raise ValueError("Kết quả không phải ma trận 10x9; độ dài từng hàng: " + str([len(row) for row in labels]))
    unknown = sorted({char for row in labels for char in row if char not in LABEL_TO_CHINESE})
    if unknown:
        raise ValueError(f"Detector trả về nhãn không xác định: {unknown}")
    board = []
    for row in labels:
        converted = []
        for char in row:
            if char == "x":
                converted.append("UNKNOWN")
            else:
                converted.append(LABEL_TO_CODE[char])
        board.append(converted)
    return labels, board


class WebSocketPublisher:
    """Background, reconnecting publisher. Camera inference never waits for network I/O."""
    def __init__(self, url):
        self.url = url
        self.messages = queue.Queue(maxsize=1)  # latest complete state wins
        self.connected = False
        self.last_error = None
        self.thread = threading.Thread(target=self._run, name="xiangqi-ws-publisher", daemon=True)
        self.thread.start()

    def publish(self, payload):
        try:
            self.messages.put_nowait(payload)
        except queue.Full:
            try:
                self.messages.get_nowait()
            except queue.Empty:
                pass
            try:
                self.messages.put_nowait(payload)
            except queue.Full:
                pass

    def status_text(self):
        if self.connected:
            return f"WebSocket: CONNECTED → {self.url}"
        if self.last_error:
            return f"WebSocket: RECONNECTING ({self.last_error})"
        return f"WebSocket: CONNECTING → {self.url}"

    def _run(self):
        while True:
            conn = None
            try:
                conn = websocket.create_connection(self.url, timeout=3)
                conn.settimeout(0.2)
                conn.send(json.dumps({"type": "HELLO", "role": "camera", "client": "app.py"}))
                self.connected = True
                self.last_error = None
                print(f"[WS] Connected to {self.url}")
                while True:
                    try:
                        payload = self.messages.get(timeout=0.2)
                        conn.send(json.dumps(payload, ensure_ascii=False))
                    except queue.Empty:
                        pass
                    try:
                        # Drain WELCOME / heartbeat messages so the socket remains healthy.
                        conn.recv()
                    except websocket.WebSocketTimeoutException:
                        pass
            except Exception as exc:  # reconnect on server restart / network interruption
                self.connected = False
                self.last_error = str(exc)[:120]
                print("[WS] Disconnected:", self.last_error)
                time.sleep(1.0)
            finally:
                self.connected = False
                if conn:
                    try:
                        conn.close()
                    except Exception:
                        pass


stabilizer = TemporalBoardStabilizer(
    window_size=int(os.getenv("BOARD_STABLE_WINDOW", "7")),
    min_votes=int(os.getenv("BOARD_STABLE_MIN_VOTES", str(STABLE_FRAMES))),
    min_ratio=float(os.getenv("BOARD_STABLE_MIN_RATIO", "0.55")),
    min_known_cells=int(os.getenv("BOARD_MIN_KNOWN_CELLS", "72")),
    republish_seconds=float(os.getenv("BOARD_REPUBLISH_SECONDS", "4.0")),
)
publisher = WebSocketPublisher(WS_URL)


def detect_frame(frame):
    if frame is None:
        return None, None, [], "<p>Đang chờ camera...</p>", "", publisher.status_text()

    started = time.perf_counter()
    try:
        keypoints_img, rectified_img, labels_text, scores, model_time = detector.pred_detect_board_and_classifier(frame)
        labels, board = parse_detector_output(labels_text)
        frame_known_cells = sum(1 for row in board for cell in row if cell != "UNKNOWN")
        stable_result = stabilizer.observe(board)
        if stable_result is not None:
            publisher.publish({
                "type": "BOARD_SNAPSHOT",
                "source": "ivcam",
                "sequence": stable_result["sequence"],
                "timestamp": int(time.time() * 1000),
                "stable": True,
                "knownCells": stable_result["known_cells"],
                "confidence": stable_result["confidence"],
                "board": stable_result["board"],
            })
            print(
                f"[BOARD] Snapshot #{stable_result['sequence']} queued: "
                f"{stable_result['known_cells']}/90 known cells, "
                f"confidence={stable_result['confidence']}"
            )

        table = [[LABEL_TO_CHINESE.get(ch, ch) for ch in row] for row in labels]
        html = board_html(labels)
        elapsed = time.perf_counter() - started
        quality = f"frame hiện tại {frame_known_cells}/90 ô rõ · chờ đồng thuận {STABLE_FRAMES}+ phiếu/ô"
        if stable_result is not None:
            quality = (
                f"frame {frame_known_cells}/90 · consensus "
                f"{stable_result['known_cells']}/90 ô rõ · confidence {stable_result['confidence']}"
            )
        timing = f"Model: {model_time} | Tổng: {elapsed:.2f}s | Temporal vote: {quality}"
        return keypoints_img, rectified_img, table, html, timing, publisher.status_text()
    except Exception as exc:
        message = f"{type(exc).__name__}: {exc}"
        print("[DETECTION ERROR]", message)
        return None, None, [], f'<p style="color:#b91c1c">{message}</p>', message, publisher.status_text()


with gr.Blocks(title="Xiangqi Realtime Recognition & WebSocket") as demo:
    gr.Markdown(
        """
        # Nhận diện bàn cờ Tướng realtime – iVCam
        Camera dùng bỏ phiếu theo từng giao điểm qua nhiều frame. Ô bị che hoặc chưa đủ độ tin cậy
        được gửi dưới dạng `UNKNOWN`; server chỉ xác nhận nước đi khi có đủ ô nhìn rõ và kết quả
        suy luận nước đi hợp lệ là duy nhất. Mở dashboard Node.js tại `http://localhost:3000`.
        """
    )
    with gr.Row():
        with gr.Column():
            webcam = gr.Image(label="Camera realtime (e2eSoft iVCam)", sources=["webcam"], type="numpy", streaming=True, height=420)
            gr.Markdown("Chọn camera **e2eSoft iVCam**, đặt camera nhìn gần vuông góc và thấy trọn bàn cờ.")
        with gr.Column():
            keypoints_output = gr.Image(label="Bước 1 – Keypoints", height=280)
            rectified_output = gr.Image(label="Bước 2 – Bàn cờ chỉnh phối cảnh", height=280)
    timing_output = gr.Textbox(label="Thời gian xử lý", interactive=False)
    socket_output = gr.Textbox(label="WebSocket publisher", interactive=False)
    with gr.Accordion("Ma trận nhận diện 10 × 9", open=True):
        board_output = gr.HTML()
    with gr.Accordion("Nhãn nhận diện", open=False):
        labels_output = gr.Dataframe(headers=[f"Cột {i + 1}" for i in range(9)], interactive=False, wrap=True)
    webcam.stream(
        fn=detect_frame,
        inputs=webcam,
        outputs=[keypoints_output, rectified_output, labels_output, board_output, timing_output, socket_output],
        stream_every=0.5,
        concurrency_limit=1,
    )

if __name__ == "__main__":
    demo.queue()
    demo.launch(server_name=os.getenv("GRADIO_HOST", "127.0.0.1"), server_port=int(os.getenv("GRADIO_PORT", "7860")))
