# Run with pytest, after pip install .
import math
import pickle

import numpy as np
import pytest
import trochoids

START, GOAL, WIND = (0, 0, 110, 0.3), (500, 200, 110, 1), (3, 4)


def test_path_and_info():
    path, info = trochoids.get_trochoid_path(START, GOAL, WIND, v=20, max_kappa=0.02)
    assert path.shape == (len(path), 4)
    np.testing.assert_allclose(path[0], START, atol=1e-9)
    np.testing.assert_allclose(path[-1], GOAL, atol=1e-9)
    # the C++ library gives the same
    assert info.type == "RSL"
    assert info.arrival_time == pytest.approx(22.496827963637)
    assert trochoids.get_length(START, GOAL, WIND, 20, 0.02) == pytest.approx(541.527674977)
    assert pickle.loads(pickle.dumps(info)) == info


def test_lists_arrays_and_rows_work_too():
    path, info = trochoids.get_trochoid_path(START, GOAL, WIND, 20, 0.02)
    for kind in (list, np.array):
        same_path, same_info = trochoids.get_trochoid_path(kind(START), kind(GOAL), kind(WIND), 20, 0.02)
        np.testing.assert_array_equal(same_path, path)
        assert same_info == info
    next_path, _ = trochoids.get_trochoid_path(path[-1], START, WIND, 20, 0.02)
    np.testing.assert_allclose(next_path[0], path[-1], atol=1e-9)


def test_no_path_in_wind_as_fast_as_the_aircraft():
    path, info = trochoids.get_trochoid_path(START, GOAL, (20, 0), 20, 0.02)
    assert path.shape == (0, 4)
    assert info.type == "NONE"
    assert math.isinf(info.arrival_time)
    assert math.isinf(trochoids.get_length(START, GOAL, (20, 0), 20, 0.02))
    _, info = trochoids.get_trochoid_path_3d(START, GOAL, (20, 0), 20, 0.02)
    assert not info.valid
    assert math.isinf(info.xy_time_sec)


def test_waypoint_distance():
    path, _ = trochoids.get_trochoid_path(START, GOAL, (0, 0), 20, 0.02, waypoint_distance=10)
    assert np.linalg.norm(np.diff(path[:, :2], axis=0), axis=1).max() < 10 + 1e-6


@pytest.mark.parametrize("wrong, message", [
    (dict(start=(0, 0, 0)), "start must be four finite numbers"),
    (dict(start=(0, 0, math.nan, 0)), "start must be four finite numbers"),
    (dict(goal=np.zeros((1, 4))), "goal must be four finite numbers"),
    (dict(wind=(3, 4, 0)), "wind must be two finite numbers"),
    (dict(v=0), "v must be positive"),
    (dict(max_kappa=-0.02), "max_kappa must be positive"),
    (dict(waypoint_distance=-1), "waypoint_distance must be 0 or more"),
    (dict(max_climb_rate=-1), "max_climb_rate must be 0 or more"),
    (dict(max_descent_rate=math.nan), "max_descent_rate must be 0 or more"),
    (dict(max_flight_path_angle_rad=15), "max_flight_path_angle_rad must be between 0 and pi/2"),
    (dict(max_full_loops=-1), "max_full_loops must be 0 or more"),
    (dict(max_full_loops=math.inf), "max_full_loops must be 0 or more"),
])
def test_wrong_input_is_an_error(wrong, message):
    right = dict(start=START, goal=GOAL, wind=WIND, v=20, max_kappa=0.02)
    with pytest.raises(ValueError, match=message):
        trochoids.get_trochoid_path_3d(**{**right, **wrong})


def test_3d_climb_with_an_added_turn():
    climb = dict(start=(0, 0, 0, 0), goal=(200, 0, 100, 0), wind=(-10, 0), v=20, max_kappa=0.02, max_climb_rate=2.5)
    path, info = trochoids.get_trochoid_path_3d(**climb)
    assert not info.valid
    assert len(path) == 0
    path, info = trochoids.get_trochoid_path_3d(**climb, max_full_loops=5.0)
    assert info.valid
    assert info.case_used == "FULL_LOOP_EXTENSION"
    assert info.loops_added_end == 1
    assert info.xy_time_sec == pytest.approx(51.415926536)
    np.testing.assert_allclose(path[-1], (200, 0, 100, 0), atol=1e-9)
