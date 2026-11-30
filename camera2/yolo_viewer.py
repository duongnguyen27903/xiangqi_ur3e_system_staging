"""High-recall D455f YOLO + circle fallback + pick-target XYZ preview.

This viewer may open RTDEReceiveInterface (read-only) to read the actual TCP
pose. It NEVER imports RTDEControlInterface and never sends robot/gripper IO.
Press S to save candidate estimates as JSON; click a candidate to select it.
"""
from __future__ import annotations
import argparse
import json
import os
from datetime import datetime
from pathlib import Path

import cv2
import numpy as np
import yaml

from camera2.realsense_d455f import RealSenseD455f
from camera2.position_first_detector import PositionFirstDetector
from camera2.detection_stabilizer import DetectionStabilizer
from camera2.pick_target_localizer import (
    PickTargetLocalizer, load_handeye_transform, tcp_poses_close,
)
from camera2.board_target_matcher import match_candidate_to_board_cell
from camera2.server_move_observer import ServerMoveObserver
from robot_controller.board_geometry import BoardGeometry


def _load_robot_ip(explicit: str | None) -> str | None:
    if explicit:
        return explicit
    try:
        from dotenv import load_dotenv
        load_dotenv("robot_controller/.env.robot", override=False)
    except Exception:
        pass
    return os.getenv("UR3E_IP") or None


def _fmt_xyz(point):
    if point is None:
        return "N/A"
    return ",".join(f"{v:+.3f}" for v in point)


def _draw_tag(image, text, x, y, color, *, scale=0.38):
    """Draw a compact opaque label so 30+ candidates do not cover one another."""
    (width, height), baseline = cv2.getTextSize(text, cv2.FONT_HERSHEY_SIMPLEX, scale, 1)
    x = max(0, min(int(x), image.shape[1] - width - 8))
    y = max(height + 6, min(int(y), image.shape[0] - baseline - 3))
    cv2.rectangle(image, (x, y - height - 5), (x + width + 7, y + baseline - 1), (24, 30, 36), -1)
    cv2.putText(image, text, (x + 3, y - 2), cv2.FONT_HERSHEY_SIMPLEX,
                scale, color, 1, cv2.LINE_AA)


def _rotation_error_rad(R_a, R_b):
    relative = np.asarray(R_a, dtype=np.float64).T @ np.asarray(R_b, dtype=np.float64)
    cosine = float(np.clip((np.trace(relative) - 1.0) * 0.5, -1.0, 1.0))
    return float(np.arccos(cosine))


def _detection_payload(index, det, estimate):
    depth = estimate.depth
    return {
        "candidate_index": int(index),
        "class_name": det.class_name,
        "piece_code": det.piece_code,
        "class_id": int(det.class_id),
        "detector_source": det.source,
        "yolo_confidence": float(det.confidence),
        "bbox_xyxy_px": [float(v) for v in det.bbox_xyxy],
        "center_uv_px": [float(v) for v in det.center_uv],
        "depth_valid": bool(depth.valid),
        "depth_m": depth.median_m,
        "depth_valid_ratio": float(depth.valid_ratio),
        "depth_mad_m": depth.mad_m,
        "depth_std_m": depth.std_m,
        "depth_reason": depth.reason,
        "camera_xyz_m": list(estimate.point_camera_m) if estimate.point_camera_m else None,
        "base_xyz_m": list(estimate.point_base_m) if estimate.point_base_m else None,
        "localization_method": estimate.method,
        "localization_reason": estimate.reason,
    }


def main():
    parser = argparse.ArgumentParser(description="D455f high-recall Xiangqi position-first localization preview")
    parser.add_argument("--config", default="config/camera2_d455f.yaml")
    parser.add_argument("--weights", default=None)
    parser.add_argument("--robot-ip", default=None, help="Optional read-only RTDE IP; Base XYZ also requires hand-eye calibration")
    parser.add_argument("--handeye", default="config/handeye_calibration_d455f.json")
    parser.add_argument("--no-circle-fallback", action="store_true")
    parser.add_argument("--confidence", type=float, default=None)
    parser.add_argument("--server-ws", default="ws://127.0.0.1:3000/ws")
    parser.add_argument("--no-server-observer", action="store_true")
    parser.add_argument("--robot-config", default="config/ur3e_real.yaml")
    parser.add_argument("--augment", action=argparse.BooleanOptionalAction, default=None)
    args = parser.parse_args()

    config_path = Path(args.config)
    if not config_path.exists():
        config_path = Path("config/camera2_d455f.example.yaml")
    config = yaml.safe_load(config_path.read_text(encoding="utf-8")) or {}
    loc = config.get("localization", {})
    depth_cfg = config.get("depth", {})
    weights = args.weights or loc.get("yolo_weights", "models/camera2/xiangqi_piece_yolo.pt")

    confidence = args.confidence if args.confidence is not None else float(loc.get("confidence_threshold", 0.12))
    augment = args.augment if args.augment is not None else bool(loc.get("augment", True))
    detector = PositionFirstDetector(
        str(weights),
        confidence=confidence,
        image_size=int(loc.get("image_size", 640)),
        augment=augment,
        use_circle_fallback=not args.no_circle_fallback and bool(loc.get("circle_fallback", True)),
        circle_min_radius=int(loc.get("circle_min_radius_px", 12)),
        circle_max_radius=int(loc.get("circle_max_radius_px", 28)),
        circle_param2=float(loc.get("circle_param2", 32)),
        circle_min_distance=int(loc.get("circle_min_distance_px", 24)),
    )

    camera_cfg = dict(config.get("camera", {}))
    camera_cfg["spatial_filter"] = depth_cfg.get("spatial_filter", {})
    camera = RealSenseD455f(camera_cfg)
    stabilizer = DetectionStabilizer(
        min_hits=int(loc.get("stable_min_hits", 2)),
        max_missed=int(loc.get("stable_max_missed", 3)),
        iou_threshold=float(loc.get("stable_iou_threshold", 0.18)),
        center_distance_ratio=float(loc.get("stable_center_distance_ratio", 0.35)),
    )

    T_tool_camera = None
    handeye_path = Path(args.handeye)
    if handeye_path.is_file():
        try:
            T_tool_camera = load_handeye_transform(handeye_path)
            print(f"[LOCALIZER] Loaded measured hand-eye transform: {handeye_path}")
        except Exception as exc:
            print(f"[LOCALIZER] Hand-eye file rejected; Base XYZ disabled: {exc}")
    else:
        print(f"[LOCALIZER] No hand-eye file at {handeye_path}; Camera XYZ only until calibration is completed.")

    localizer = PickTargetLocalizer(
        min_depth_m=float(depth_cfg.get("min_m", 0.34)),
        max_depth_m=float(depth_cfg.get("max_m", 2.0)),
        min_valid_ratio=float(loc.get("min_depth_valid_ratio", 0.15)),
        min_samples=int(loc.get("min_depth_samples", 6)),
        inner_fraction=float(loc.get("depth_inner_fraction", 0.55)),
        max_depth_mad_m=float(loc.get("max_depth_mad_m", 0.030)),
        T_tool_camera=T_tool_camera,
        board_plane_point_base_m=loc.get("board_plane_point_base_m"),
        board_plane_normal_base=loc.get("board_plane_normal_base"),
        piece_top_height_m=loc.get("piece_top_height_m"),
    )

    board_geometry = None
    robot_config_path = Path(args.robot_config)
    if robot_config_path.is_file():
        try:
            robot_cfg = yaml.safe_load(robot_config_path.read_text(encoding="utf-8")) or {}
            calibration = robot_cfg.get("calibration", {}) or {}
            board_geometry = BoardGeometry.from_calibration(
                calibration, int(calibration.get("normal_sign", 1))
            )
            print(f"[TARGET MATCH] Loaded calibrated board geometry: {robot_config_path}")
        except Exception as exc:
            print(f"[TARGET MATCH] Board geometry unavailable; automatic cell matching disabled: {exc}")

    server_observer = None
    if not args.no_server_observer:
        try:
            server_observer = ServerMoveObserver(args.server_ws)
            print(f"[SERVER] Observing robot task events read-only: {args.server_ws}")
        except Exception as exc:
            print(f"[SERVER] Observer unavailable; click-to-select remains available: {exc}")

    current_robot_task = None
    manual_selected = None
    receiver = None
    robot_ip = _load_robot_ip(args.robot_ip)
    if T_tool_camera is not None and robot_ip:
        try:
            from rtde_receive import RTDEReceiveInterface
            receiver = RTDEReceiveInterface(robot_ip)
            print(f"[RTDE] Read-only TCP pose connected: {robot_ip}")
        except Exception as exc:
            print(f"[RTDE] Read-only pose unavailable; Base XYZ disabled: {exc}")
    elif robot_ip and T_tool_camera is None:
        print(f"[RTDE] {robot_ip} supplied, but no valid Hand-Eye transform; skipping RTDE connection.")

    state = {"detections": [], "selected": None, "manual_selected": None}

    def on_mouse(event, x, y, flags, userdata):
        if event != cv2.EVENT_LBUTTONDOWN or not state["detections"]:
            return
        best = None
        best_distance = float("inf")
        for idx, det in enumerate(state["detections"]):
            cx, cy = det.center_uv
            distance = ((cx - x) ** 2 + (cy - y) ** 2) ** 0.5
            x1, y1, x2, y2 = det.bbox_xyxy
            radius = max(18.0, 0.65 * max(x2-x1, y2-y1))
            if distance <= radius and distance < best_distance:
                best, best_distance = idx, distance
        state["selected"] = best
        state["manual_selected"] = best
        if best is not None:
            print(f"[TARGET SELECTED] candidate={best} class={state['detections'][best].class_name} source={state['detections'][best].source}")

    window = "Camera 2 - High Recall YOLO + Position Fallback"
    camera.start()
    cv2.namedWindow(window, cv2.WINDOW_NORMAL)
    cv2.setMouseCallback(window, on_mouse)
    print("Keys: Q=quit, S=save all current candidates, T=stable 5-frame depth for selected candidate, click=select.")
    print("Position-first mode: low-confidence YOLO + circle proposals. No UR3e motion or gripper commands.")

    current_records = []
    current_tcp_pose = None
    current_tcp_stable = False
    stable_capture_note = "T=stable 5-frame depth capture"
    last_stable_target = None
    frame_counter = 0
    try:
        while True:
            pose_before = None
            if receiver is not None:
                try:
                    pose_before = [float(v) for v in receiver.getActualTCPPose()]
                except Exception as exc:
                    print(f"[RTDE] TCP read error: {exc}")

            frame = camera.get_frame()
            frame_counter += 1
            raw_detections = detector.detect(frame.color_bgr)
            detections = stabilizer.update(raw_detections)

            pose_after = None
            current_tcp_stable = False
            current_tcp_pose = None
            if receiver is not None:
                try:
                    pose_after = [float(v) for v in receiver.getActualTCPPose()]
                    if pose_before is not None and tcp_poses_close(pose_before, pose_after):
                        current_tcp_pose = pose_after
                        current_tcp_stable = True
                    else:
                        stabilizer.reset()
                except Exception as exc:
                    print(f"[RTDE] TCP read error: {exc}")

            if server_observer is not None:
                event = server_observer.poll()
                if event and event.get("type") == "ROBOT_TASK_STARTED":
                    current_robot_task = event
                    manual_selected = None
                    print(f"[TASK] Source={event.get('from')} Target={event.get('to')} Piece={event.get('piece')}")
                elif event and event.get("type") == "ROBOT_TASK_FINISHED":
                    current_robot_task = None
                    manual_selected = None
                    print(f"[TASK] Finished: {event.get('execution_status')}")

            image = frame.color_bgr.copy()
            current_records = []
            estimates = []
            yolo_count = sum(1 for d in detections if d.source.startswith("yolo"))
            circle_count = sum(1 for d in detections if d.source == "circle_fallback")

            for idx, det in enumerate(detections):
                estimate = localizer.estimate(
                    det, frame, camera,
                    tcp_pose_m_rad=current_tcp_pose if current_tcp_stable else None,
                )
                estimates.append(estimate)
                current_records.append(_detection_payload(idx, det, estimate))

            source_match = None
            destination_match = None
            if current_robot_task and board_geometry is not None:
                source_cell = current_robot_task.get("from") or {}
                destination_cell = current_robot_task.get("to") or {}
                if isinstance(source_cell.get("r"), int) and isinstance(source_cell.get("c"), int):
                    source_match = match_candidate_to_board_cell(
                        current_records, board_geometry, source_cell["r"], source_cell["c"]
                    )
                if isinstance(destination_cell.get("r"), int) and isinstance(destination_cell.get("c"), int):
                    destination_match = match_candidate_to_board_cell(
                        current_records, board_geometry, destination_cell["r"], destination_cell["c"]
                    )

            auto_selected = source_match.candidate_index if source_match and source_match.success else None
            selected_index = manual_selected if manual_selected is not None else auto_selected
            state["detections"] = detections
            state["selected"] = selected_index
            if manual_selected is not None and manual_selected >= len(detections):
                manual_selected = None
                state["selected"] = auto_selected

            depth_valid_count = sum(1 for estimate in estimates if estimate.depth.valid)
            base_valid_count = sum(1 for estimate in estimates if estimate.success_base)
            for idx, (det, estimate) in enumerate(zip(detections, estimates)):
                x1, y1, x2, y2 = [int(round(v)) for v in det.bbox_xyxy]
                cx, cy = [int(round(v)) for v in det.center_uv]
                selected = idx == state["selected"]
                if selected:
                    box_color = (255, 150, 0)
                elif det.source == "circle_fallback":
                    box_color = (0, 220, 255)
                else:
                    box_color = (0, 230, 80)
                cv2.rectangle(image, (x1, y1), (x2, y2), box_color, 3 if selected else 2)
                cv2.drawMarker(image, (cx, cy), (0, 0, 255), cv2.MARKER_CROSS, 9, 2)
                # Compact ID only; detailed confidence/depth/XYZ appears for the selected item.
                _draw_tag(image, f"#{idx}", x1, max(18, y1 - 4), box_color, scale=0.34)

            status = (
                f"D455f USB2 640x480@15 | CAND:{len(detections)} "
                f"YOLO:{yolo_count} POS:{circle_count} DEPTH:{depth_valid_count} BASE:{base_valid_count}"
            )
            _draw_tag(image, status, 8, 18, (255, 255, 0), scale=0.42)
            if T_tool_camera is None:
                calibration_status = "BASE XYZ: NEED HAND-EYE CALIBRATION"
            elif receiver is None:
                calibration_status = "BASE XYZ: NEED READ-ONLY RTDE TCP"
            elif not current_tcp_stable:
                calibration_status = "BASE XYZ: TCP MOVED/UNSTABLE - REJECTED"
            else:
                calibration_status = "BASE XYZ: TRANSFORM + STABLE TCP (VALIDATE ACCURACY)"
            _draw_tag(image, calibration_status, 8, 42, (255, 255, 255), scale=0.40)
            if board_geometry is None:
                board_status = "BOARD CELL MATCH: NEED P00 / P08 / P90 CALIBRATION"
            else:
                board_status = "BOARD GEOMETRY: LOADED"
            _draw_tag(image, board_status, 8, 65, (255, 255, 255), scale=0.38)
            task_status = "No ROBOT_TASK_STARTED event (normal until a game move is requested)"
            if current_robot_task:
                src = current_robot_task.get("from") or {}
                dst = current_robot_task.get("to") or {}
                task_status = f"TASK source=({src.get('r')},{src.get('c')}) target=({dst.get('r')},{dst.get('c')})"
                if source_match:
                    task_status += f" | {source_match.reason}"
            _draw_tag(image, task_status[:95], 8, 88, (255, 255, 255), scale=0.32)

            selected_index = state["selected"]
            if selected_index is not None and 0 <= selected_index < len(detections):
                det = detections[selected_index]
                estimate = estimates[selected_index]
                depth = estimate.depth
                depth_text = (
                    f"Z={depth.median_m:.3f}m valid={depth.valid_ratio:.0%} MAD={depth.mad_m or 0:.3f}m"
                    if depth.valid and depth.median_m is not None
                    else f"Depth invalid: {depth.reason} ({depth.valid_ratio:.0%})"
                )
                xyz_text = ("BASE XYZ=" + _fmt_xyz(estimate.point_base_m)) if estimate.success_base else (
                    "CAM XYZ=" + _fmt_xyz(estimate.point_camera_m) if estimate.success_camera else "XYZ=N/A"
                )
                detail = f"SEL #{selected_index} {det.class_name} {det.confidence:.2f} | {depth_text} | {xyz_text}"
                _draw_tag(image, detail[:82], 8, image.shape[0] - 35, (255, 200, 80), scale=0.31)
            _draw_tag(image, "CLICK=select | T=stable 5-frame depth | S=save JSON | Q=quit | NO ROBOT COMMANDS",
                      8, image.shape[0] - 10, (255, 255, 255), scale=0.34)
            if last_stable_target:
                _draw_tag(image, stable_capture_note[:110], 8, 112, (80, 255, 160), scale=0.34)
            cv2.imshow(window, image)
            key = cv2.waitKey(1) & 0xFF
            if key in (ord("q"), 27):
                break
            if key == ord("t"):
                selected_index = state["selected"]
                if selected_index is None or not (0 <= selected_index < len(detections)):
                    stable_capture_note = "T capture rejected: click a candidate first"
                    print("[STABLE DEPTH] Click a candidate first, then press T.")
                    continue
                depth_cfg_stable = depth_cfg.get("stable_capture", {}) or {}
                tcp_before_burst = None
                if receiver is not None:
                    try:
                        tcp_before_burst = [float(v) for v in receiver.getActualTCPPose()]
                    except Exception as exc:
                        print(f"[RTDE] TCP read before stable capture failed: {exc}")
                stable_frame = camera.get_stable_frame(
                    settle_frames=int(depth_cfg_stable.get("settle_frames", 2)),
                    sample_frames=int(depth_cfg_stable.get("sample_frames", 5)),
                    min_depth_m=float(depth_cfg.get("min_m", 0.34)),
                    max_depth_m=float(depth_cfg.get("max_m", 2.0)),
                    min_frame_support=int(depth_cfg_stable.get("min_frame_support", 2)),
                )
                stable_tcp_pose = None
                stable_tcp_ok = False
                if receiver is not None and tcp_before_burst is not None:
                    try:
                        tcp_after_burst = [float(v) for v in receiver.getActualTCPPose()]
                        stable_tcp_ok = tcp_poses_close(
                            tcp_before_burst, tcp_after_burst,
                            max_translation_m=0.001, max_rotation_rad=0.005,
                        )
                        if stable_tcp_ok:
                            stable_tcp_pose = tcp_after_burst
                    except Exception as exc:
                        print(f"[RTDE] TCP read after stable capture failed: {exc}")
                selected_detection = detections[selected_index]
                stable_estimate = localizer.estimate(
                    selected_detection, stable_frame, camera,
                    tcp_pose_m_rad=stable_tcp_pose if stable_tcp_ok else None,
                )
                stable_record = _detection_payload(selected_index, selected_detection, stable_estimate)
                stable_record["capture_mode"] = "stationary_5_frame_depth_median"
                stable_record["stable_frame_number"] = stable_frame.frame_number
                stable_record["tcp_stable_during_burst"] = stable_tcp_ok
                if selected_index < len(current_records):
                    current_records[selected_index] = stable_record
                last_stable_target = stable_record
                stable_capture_note = (
                    f"STABLE #{selected_index}: {stable_record['localization_method']} "
                    f"Depth={stable_record['depth_m']} Base={stable_record['base_xyz_m']}"
                )
                print("[STABLE DEPTH]", json.dumps(stable_record, ensure_ascii=False))
                stamp = datetime.now().strftime("%Y%m%d_%H%M%S_%f")
                capture_dir = Path("camera2/captures")
                capture_dir.mkdir(parents=True, exist_ok=True)
                out_path = capture_dir / f"selected_target_stable_{stamp}.json"
                out_path.write_text(json.dumps({
                    "timestamp": datetime.now().astimezone().isoformat(),
                    "camera": camera.device_info,
                    "selected_candidate": stable_record,
                    "tcp_pose_m_rad": stable_tcp_pose,
                    "tcp_stable_during_burst": stable_tcp_ok,
                    "robot_task_event": current_robot_task,
                    "motion_commands_sent": False,
                    "gripper_commands_sent": False,
                    "note": "Stable-depth inspection only; no robot actuation was sent.",
                }, indent=2), encoding="utf-8")
                print(f"[STABLE DEPTH] Saved {out_path}")
                continue
            if key == ord("s"):
                stamp = datetime.now().strftime("%Y%m%d_%H%M%S_%f")
                capture_dir = Path("camera2/captures")
                capture_dir.mkdir(parents=True, exist_ok=True)
                selected_index = state["selected"]
                payload = {
                    "timestamp": datetime.now().astimezone().isoformat(),
                    "camera": camera.device_info,
                    "frame_number": frame.frame_number,
                    "robot_ip": robot_ip,
                    "tcp_pose_m_rad": current_tcp_pose if current_tcp_stable else None,
                    "handeye_loaded": T_tool_camera is not None,
                    "selected_candidate_index": selected_index,
                    "robot_task_event": current_robot_task,
                    "source_cell_match": ({
                        "success": source_match.success,
                        "candidate_index": source_match.candidate_index,
                        "distance_xy_m": source_match.distance_xy_m,
                        "tolerance_m": source_match.tolerance_m,
                        "reason": source_match.reason,
                    } if source_match else None),
                    "last_stable_target": last_stable_target,
                    "destination_cell_match": ({
                        "success": destination_match.success,
                        "candidate_index": destination_match.candidate_index,
                        "distance_xy_m": destination_match.distance_xy_m,
                        "tolerance_m": destination_match.tolerance_m,
                        "reason": destination_match.reason,
                    } if destination_match else None),
                    "candidates": current_records,
                    "motion_commands_sent": False,
                    "gripper_commands_sent": False,
                    "warning": "Candidate coordinates are for offline inspection only; validate calibration, workspace and grasp clearance before motion.",
                }
                out_path = capture_dir / f"pick_targets_{stamp}.json"
                out_path.write_text(json.dumps(payload, indent=2), encoding="utf-8")
                latest_path = capture_dir / "pick_targets_latest.json"
                latest_path.write_text(json.dumps(payload, indent=2), encoding="utf-8")
                print(f"[SAVED] {out_path} ({len(current_records)} candidates)")
    finally:
        camera.close()
        if receiver is not None:
            try:
                receiver.disconnect()
            except Exception:
                pass
        if server_observer is not None:
            server_observer.close()
        cv2.destroyAllWindows()


if __name__ == "__main__":
    main()
