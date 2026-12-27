"""Pass conditions of the fault tests (star/methods/faults.py), without running them."""
import pytest

from star.methods import faults


def result(**kw):
    return {"wrong_s": 0.0, "wrong_max_m": 0.0, "silent_s": 0.2, "launch_exit": None, "exited_after_s": None,
            "node_ended": None, "states": [[1, "searching", ""], [23, "localized", ""]], **kw}


def test_general_conditions():
    assert faults.failures({}, result()) == []
    assert "3.0 s, up to 2.0 m" in faults.failures({}, result(wrong_s=3.0, wrong_max_m=2.0))[0]
    assert "without a pose" in faults.failures({}, result(silent_s=9.0))[0]
    assert faults.failures({}, result(states=[[1, "searching", ""]])) == ["never localized"]
    assert "by itself" in faults.failures({}, result(launch_exit=3, node_ended="laserMapping-2"))[0]


@pytest.mark.parametrize("back, ok", [(106.5, True), (108.0, False), (None, False)])
def test_localized_again(back, ok):
    sc = {"drop": [["lidar", 95, 10]], "back_s": 2.0}
    states = [[23, "localized", ""], [95.5, "stale", "no_lidar"]] + ([[back, "localized", ""]] if back else [])
    assert (faults.failures(sc, result(states=states)) == []) == ok


def test_never_left_counts_as_back():
    assert faults.back_after(result(), 100.0) == 0.0


@pytest.mark.parametrize("code, after, ok", [(3, 2.0, True), (0, 2.0, False), (None, None, False), (3, 60.0, False)])
def test_exit_code_after_a_crash(code, after, ok):
    r = result(launch_exit=code, exited_after_s=after)
    assert (faults.failures({"kill": [100, "x"], "exit": 3}, r) == []) == ok


@pytest.mark.parametrize("states, expected, ok", [
    ([[1, "mapping", ""], [65, "failed", "imu_gap"]], "imu_gap", True),
    ([[1, "mapping", ""], [65, "failed", "jump"]], "imu_gap", False),
    ([[1, "mapping", ""]], "imu_gap", False),
    ([[1, "mapping", ""], [130, "stale", "no_imu"]], "", True),
])
def test_mapping_fails_with_the_reason(states, expected, ok):
    r = result(states=states, poses_after_failed=0, map_max_err_m=0.02)
    assert (faults.failures({"mapping": expected}, r) == []) == ok


def test_mapping_keeps_errors_out():
    good = result(states=[[65, "failed", "imu_gap"]], poses_after_failed=0, map_max_err_m=0.02)
    sc = {"mapping": "imu_gap"}
    assert "3 poses" in faults.failures(sc, {**good, "poses_after_failed": 3})[0]
    assert "0.8 m off" in faults.failures(sc, {**good, "map_max_err_m": 0.8})[0]
    assert faults.failures(sc, {**good, "map_max_err_m": None})  # no map at all
