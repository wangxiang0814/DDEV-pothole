import numpy as np
import pytest

from ddevsim.dynamics_data.lift_training import WindowRecorder, phase_label, relative_pit


def test_native_boundary_alignment_and_partial_tail():
    recorder = WindowRecorder()
    for i in range(81):
        recorder.append(i * .0005, (i + 1) * .0005, (i,), (i,) * 9,
                        (i + 1,), ("front", "LIFT", "FL"))
    arrays = recorder.arrays()
    np.testing.assert_allclose(arrays["t0_s"], [0, .02])
    np.testing.assert_allclose(arrays["t1_s"], [.02, .04])
    np.testing.assert_array_equal(arrays["state_before_native"][:, 0], [0, 40])
    np.testing.assert_array_equal(arrays["state_after_native"][:, 0], [40, 80])
    np.testing.assert_allclose(arrays["actions_native_si"][:, :, 0], np.arange(80).reshape(2, 40))
    np.testing.assert_allclose(arrays["actions_native_si"][1, 0, 8], np.deg2rad(40))
    assert recorder.tail_steps == 1


def test_phase_uses_physical_corner():
    assert phase_label("left", "front", "LIFT") == ("front", "LIFT", "FL")
    assert phase_label("left", "rear", "RR_CRAWL") == ("rear", "CRAWL", "RL")
    assert phase_label("right", "rear", "RR_CRAWL") == ("rear", "CRAWL", "RR")
    assert phase_label("left", "approach", "APPROACH") == ("approach", "APPROACH", "")


def test_ego_pit_at_known_pose():
    scene = dict(start_station_m=10, length_m=2, width_m=1, depth_m=.3, center_y_m=2)
    data = relative_pit(scene, np.array([[10., 0., 90.]]))
    np.testing.assert_allclose(data[0], [2., 1., .3, 2., -1., -np.pi/2,
                                        np.sqrt(5), np.arctan2(-1, 2)])


def test_noncontiguous_native_steps_fail():
    recorder = WindowRecorder()
    recorder.append(0, .0005, (0,), (0,) * 9, (0,), ("approach", "A", ""))
    with pytest.raises(ValueError, match="contiguous"):
        recorder.append(.001, .0015, (0,), (0,) * 9, (0,), ("approach", "A", ""))
