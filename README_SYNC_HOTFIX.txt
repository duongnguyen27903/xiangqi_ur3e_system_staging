V6 CAMERA 1 -> GAME MANAGER SYNC HOTFIX
=======================================

Copy/extract these files over the same relative paths in your existing
xiangqi_ur3e_system folder:

  server/game_manager.js
  public/js/dashboard.js
  tests/smoke_test.js
  HUONG_DAN_FIX_CAMERA_GAME_SYNC_V6.md

Then completely close/restart the Node server and refresh the dashboard with
Ctrl+F5. Camera 1 / app.py and the Python virtual environment do not need to
be reinstalled.

Root fix:
- A legal human move observed by Camera 1 is committed even when UR3e reports
  ready=false or hardwareArmed=false.
- This V6 motion-only build has no gripper/Pick & Place. After committing the
  human move it waits at WAITING_FOR_PICK_PLACE_CAPABILITY and sends no
  physical robot task.
- Repeated identical robot-readiness heartbeats no longer flood the dashboard
  event log every five seconds.

Important startup:
- Establish the camera baseline first (use "Bắt đầu từ camera" on the current
  stable board, with Human=Red and First turn=Red).
- Then physically move one Red piece and wait for Camera 1 to publish a stable
  snapshot.
- Dashboard should show the updated board/revision and a HUMAN_MOVE_ACCEPTED
  log, then wait for the Black robot reply capability.

Safety:
- No RTDE motion, ARM, gripper, Tool DO or robot execution code was enabled.
- Do not set readiness gates to YES to resolve a synchronization issue.
