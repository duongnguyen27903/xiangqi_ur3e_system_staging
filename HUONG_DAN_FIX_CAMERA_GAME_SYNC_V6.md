# V6 – Fix Camera 1 → Game Manager synchronization when UR3e is NOT READY

## Root cause

In the previous motion-only build, `server/game_manager.js::handleHardwareVision()` checked `hardwareArmed` and `getRobotClient()` **before** it tried to infer/commit the human's physical move. Therefore an otherwise valid Red move from Camera 1 was rejected as `HARDWARE_NOT_READY` whenever the UR3e commissioning gates were incomplete.

The RTDE readiness log itself does not block the Node.js event loop. The problem was the Game Manager's ordering of the gate: robot readiness was incorrectly used to block ingestion of a human move.

## What changed

1. Camera 1 snapshots continue to be accepted and previewed.
2. In Hardware mode, once a camera baseline has been established, Game Manager now infers the human-side move first, regardless of `robotClientReady` / `hardwareArmed`.
3. A valid human move is committed to the Game Manager board, move history and revision even if UR3e is NOT READY.
4. Because this build has `HARDWARE_PICK_PLACE_ENABLED = false`, after accepting the human move the state becomes `WAITING_FOR_PICK_PLACE_CAPABILITY` / `MOTION_ONLY`.
5. No `ROBOT_EXECUTE_MOVE`, `moveL`, `moveJ`, gripper or Tool I/O command is issued. Robot reply remains unavailable in this motion-only build.
6. Repeated identical `ROBOT_READY` heartbeats are deduplicated in the dashboard event log. The dashboard still refreshes robot status, but no longer prints the same long list of readiness reasons every 5 seconds.

## Required startup sequence

1. Start Node server, Camera 1 and Camera 2 as usual.
2. Set Game Mode to **Hardware** only when you specifically want Camera 1 to feed the Hardware-mode observer. This build still cannot physically play a robot reply.
3. Place the physical board in its current correct position and wait for a stable Camera 1 snapshot.
4. Click **Bắt đầu từ camera** once to import the current board and establish the camera baseline. Choose `Human = Red` and `First turn = Red` when you are playing Red.
5. Move one Red piece physically. Wait for the next stable 90/90 (or accepted partial) snapshot.
6. Expected result: Game Manager board/revision/history update with the Red move. The turn changes to Black and the status becomes `WAITING_FOR_PICK_PLACE_CAPABILITY` because this build has no gripper.

Do not expect the hardware game to continue with a physical Black reply: Pick & Place is deliberately disabled. For a complete virtual AI reply, use Simulation mode. With Camera Input enabled, Simulation mode asks for the physical board to mirror the virtual robot's move before the next human move; this is the existing physical-mirror synchronization behavior.

## If a move is still not accepted

Check the dashboard event log:

- `VISION_PREVIEW`: Camera snapshot reached the server.
- `HUMAN_MOVE_ACCEPTED`: Game Manager committed the human move.
- `VISION_MOVE_REJECTED`: move was ambiguous, illegal or had insufficient observed cells.
- `HARDWARE_BOARD_MISMATCH`: camera baseline was not established or physical board did not match the imported starting board.

If there is no `HUMAN_MOVE_ACCEPTED`, ensure the current board was imported using **Bắt đầu từ camera** before moving. Do not try to resolve the issue by turning on motion gates.

## Verification

A new regression test simulates Hardware mode with:

- Camera connected and baseline established;
- robot client connected but no `ROBOT_READY` event;
- `hardwareArmed = false`;
- a legal physical Red move.

Expected: Red move is committed; current turn becomes Black; the status reports motion-only/Pick & Place unavailable; no `ROBOT_TASK_STARTED` or `ROBOT_EXECUTE_MOVE` is sent.
