"""Read-only observer for robot task events broadcast by the Xiangqi server.

It registers as an additional dashboard WebSocket client and sends only HELLO.
It never sends moves, ARM, disarm, stop, robot commands or gripper commands.
"""
from __future__ import annotations
import json


class ServerMoveObserver:
    def __init__(self, url: str = "ws://127.0.0.1:3000/ws"):
        import websocket
        self.url = url
        self.ws = websocket.create_connection(url, timeout=1.0)
        self.ws.send(json.dumps({"type": "HELLO", "role": "dashboard", "client": "camera2-position-observer"}))
        self.ws.settimeout(0.001)
        self.current_task: dict | None = None
        self.last_event: dict | None = None

    def poll(self) -> dict | None:
        latest = None
        while True:
            try:
                raw = self.ws.recv()
            except Exception as exc:
                # websocket-client raises WebSocketTimeoutException for the
                # short nonblocking poll; other exceptions are also fail-soft.
                if exc.__class__.__name__ == "WebSocketTimeoutException":
                    break
                break
            try:
                data = json.loads(raw)
            except Exception:
                continue
            kind = data.get("type")
            if kind == "ROBOT_TASK_STARTED":
                self.current_task = data
                self.last_event = data
                latest = data
            elif kind in ("ROBOT_EXECUTION_DONE", "ROBOT_EXECUTION_FAILED"):
                if self.current_task and data.get("taskId") == self.current_task.get("taskId"):
                    latest = {
                        "type": "ROBOT_TASK_FINISHED",
                        "task": self.current_task,
                        "execution_status": kind,
                    }
                    self.last_event = latest
                    self.current_task = None
        return latest

    def close(self) -> None:
        if self.ws is not None:
            try:
                self.ws.close()
            except Exception:
                pass
            self.ws = None
