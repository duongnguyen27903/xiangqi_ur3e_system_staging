import numpy as np
from camera2.validate_handeye_live import evaluate


def test_fixed_board_same_pose_passes():
    T = np.eye(4).tolist()
    records = [{"T_base_board": T} for _ in range(5)]
    result = evaluate(records, 5.0, 2.0)
    assert result["held_out_repeatability_pass"] is True
    assert result["translation_rms_mm"] == 0.0
    assert result["robot_commands_sent"] is False


def test_inconsistent_translation_fails():
    records = []
    for x in (0.0, 0.0, 0.0, 0.0, 0.020):
        T = np.eye(4)
        T[0, 3] = x
        records.append({"T_base_board": T.tolist()})
    result = evaluate(records, 5.0, 2.0)
    assert result["held_out_repeatability_pass"] is False
    assert result["translation_rms_mm"] > 5.0
