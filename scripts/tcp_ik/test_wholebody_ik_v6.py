"""Offline regression checks. No SDK, ROS or hardware access."""

from types import SimpleNamespace
from unittest.mock import Mock
from unittest.mock import patch

import numpy as np
import pytest
import replay_wholebody_ik_v6 as replay
import wholebody_ik_v6 as ik


class TestPlan:
    def test_transport_across_reference_pole(self):
        axis = ik.unit(np.array([0.0001, 0, 1]))
        direction = ik.unit(np.array([1, 0, -0.0001]))
        new_axis = ik.unit(np.array([-0.0001, 0, 1]))
        new = ik.transport(axis, direction, new_axis)
        assert new @ new_axis == pytest.approx(0)
        assert new @ direction > 0.999
        with pytest.raises(ValueError, match="reversal"):
            ik.transport(axis, direction, -axis)

    def test_step_is_a_hard_limit_and_small_offsets_are_searched(self):
        planner = ik.Planner.__new__(ik.Planner)
        z = np.array([0, 0, 1.0])
        planner.states = [ik.ArmState(np.zeros(7), np.zeros(7), z, np.array([1, 0, 0]), 0)]
        arms = planner.arms = Mock(step_limit=6, margin=1.5, hi=[np.full(7, 90)], lo=[np.full(7, -90)])
        arms.basis.return_value = (np.array([1, 0, 0]), np.array([0, 1, 0]))
        arms.solve.return_value = np.full(7, 6.01)
        local = np.eye(4)
        local[2, 3] = 500
        assert planner.track(0, local) is None
        arms.solve.side_effect = lambda _a, _t, _q, phi: np.full(7, 2 if np.isclose(np.degrees(phi), 0.5) else 7)
        np.testing.assert_equal(planner.track(0, local).q, np.full(7, 2))

    def test_rolling_window_hits_all_endpoints_with_bounded_differences(self):
        actions = np.zeros((40, 21))
        actions[:, 0] = 0.07 * np.sin(np.arange(40) * 0.5)
        actions[12:25, 7] = 1
        vel, acc = np.full(21, 1.5), np.full(21, 5.0)
        with patch.object(ik, "Planner") as planner, patch.object(ik, "limits", return_value=(vel, acc)):
            planner.return_value.solve.side_effect = lambda cmd: (cmd, 0, 0)
            chunks = list(ik.segments(SimpleNamespace(arm_ini=""), actions[0], actions, np.arange(40) / 30))
        np.testing.assert_array_equal([path[-1] for _, path, _ in chunks], actions)
        samples = np.vstack([actions[0], actions[0], *(path for _, path, _ in chunks), actions[-1]])
        velocity = np.diff(samples, axis=0) / ik.DT
        assert np.all(abs(velocity) <= vel + 1e-8)
        assert np.all(abs(np.diff(velocity, axis=0)) <= acc * ik.DT + 1e-8)
        assert np.all((samples[:, 7] >= 0) & (samples[:, 7] <= 1))

    def test_both_hands_torso_head_and_grippers_share_retimed_events(self):
        n = 3 * ik.LOOKAHEAD + 1
        # Make different groups the bottleneck on either side of a window boundary.
        actions = np.arange(n)[:, None] * np.linspace(0.0001, 0.0005, 21)
        actions[:, [7, 15]] = 0
        actions[ik.LOOKAHEAD : 2 * ik.LOOKAHEAD, 7] = 1
        actions[2 * ik.LOOKAHEAD :, 15] = 1
        actions[ik.LOOKAHEAD + 2 :, 18] -= 0.15
        actions[2 * ik.LOOKAHEAD - 1 :, 19] += 0.1
        vel, acc = np.ones(21), np.full(21, 10.0)
        deadlines = np.cumsum(np.resize([0.03, 0.04], n))
        deadlines -= deadlines[0]
        with patch.object(ik, "Planner") as planner, patch.object(ik, "limits", return_value=(vel, acc)):
            planner.return_value.solve.side_effect = lambda cmd: (cmd, 0, 0)
            chunks = list(ik.segments(SimpleNamespace(arm_ini=""), actions[0], actions, deadlines))
        ticks = np.array([len(path) for _, path, _ in chunks])
        assert ticks[ik.LOOKAHEAD] >= 1 / ik.DT
        assert np.all(ticks >= np.diff(np.rint(deadlines / ik.DT), prepend=-1))
        samples = np.vstack([path for _, path, _ in chunks])
        np.testing.assert_array_equal(samples[np.cumsum(ticks) - 1], actions)
        for i, path, _ in chunks:
            start, end = actions[max(0, i - 1)], actions[i]
            assert np.all(path >= np.minimum(start, end) - 1e-12)
            assert np.all(path <= np.maximum(start, end) + 1e-12)

    def test_bidirectional_timing_keeps_through_velocity_and_brakes_to_rest(self):
        # One axis moves 0.1 per segment. Stopping every time needs 49 ticks
        # per segment; a continuous pass must be faster under the same limits.
        points = np.zeros((9, 21))
        points[:, 0] = np.arange(9) * 0.1
        points[:, 8] = -points[:, 0]
        vel, acc = np.ones(21), np.full(21, 10.0)
        previous = np.empty(0, dtype=int)
        v = np.zeros(21)
        total = 0
        for i in range(8):
            ticks, following = ik.retime(points[i:], np.ones(8 - i, dtype=int), v, vel, acc, previous)
            ik.verify_motion(points[i + 1] - points[i], ticks[0], v, following, vel, acc)
            if i == 0:
                assert following[0] > 0
                assert following[8] < 0
            total += ticks[0]
            previous, v = ticks[1:], following
        np.testing.assert_allclose(v, 0, atol=1e-10)
        assert total < 8 * 49

    def test_continuous_check_rejects_interior_speed_peak(self):
        # Unit secant, zero boundary speeds: speed at u=0.5 is 1.5.
        with pytest.raises(RuntimeError, match="continuous velocity"):
            ik.verify_motion(np.ones(21), 200, np.zeros(21), np.zeros(21), np.ones(21), np.full(21, 10.0))

    def test_30_hz_does_not_round_to_210_hz(self):
        actions = np.zeros((31, 21))
        with (
            patch.object(ik, "Planner") as planner,
            patch.object(ik, "limits", return_value=(np.ones(21), np.ones(21))),
        ):
            planner.return_value.solve.side_effect = lambda cmd: (cmd, 0, 0)
            chunks = list(ik.segments(SimpleNamespace(arm_ini=""), actions[0], actions, np.arange(31) / 30))
        assert sum(len(path) for _, path, _ in chunks[1:]) == 200


class TestPublisher:
    def test_clock_does_not_burst_or_resume_after_stall(self):
        with patch.object(replay, "time") as clock:
            clock.monotonic.side_effect = [0, 0.012, 0.012, 0.012, 0.017, 0.05, 0.05]
            scheduler = replay.Clock()
            scheduler.wait()
            scheduler.wait()
            assert clock.sleep.call_args.args[0] == pytest.approx(ik.DT)
            with pytest.raises(RuntimeError, match="stalled"):
                scheduler.wait()

    def test_following_error_and_nan(self):
        cmd = np.zeros(21)
        state = cmd.copy()
        for value in (np.nan, np.radians(11)):
            state[4] = value
            with pytest.raises(RuntimeError, match="feedback"):
                replay.check_tracking(state, cmd)

    @pytest.mark.parametrize("failure", ["motion bound", "out of sync", None])
    def test_restore_input_after_replay_or_gripper_abort(self, failure):
        start = np.zeros(21)
        node = Mock()
        node.feedback.return_value = start
        node.set_input.return_value = True
        node.send.side_effect = np.copy
        node.joint_state.header.stamp = SimpleNamespace(sec=2, nanosec=123)
        args = SimpleNamespace(arm_ini="", realtime=False)
        target = start.copy()
        target[7] = 0.05 if failure == "motion bound" else 1e-5
        source = start if failure == "out of sync" else target
        log = {k: [] for k in ("sent", "t", "feedback", "feedback_stamp_ns", "end_index", "metrics", "keyframes")}
        with (
            patch.object(replay.mp, "get_context") as context,
            patch.object(replay, "limits", return_value=(np.ones(21), np.ones(21))),
            patch.object(replay.time, "sleep"),
        ):
            ctx = context.return_value
            ctx.Process.return_value.exitcode = None
            ctx.Pipe.return_value = (Mock(), Mock())
            ctx.Pipe.return_value[0].poll.return_value = False
            ctx.Queue.return_value.get.return_value = (0, [target], (0, 0, 0))
            if failure:
                with pytest.raises(RuntimeError, match=failure):
                    replay.replay(args, source[None, :], np.zeros(1), node, log)
                assert all(c.args[0][7] == 0 for c in node.send.call_args_list)
            else:
                replay.replay(args, source[None, :], np.zeros(1), node, log)
                np.testing.assert_array_equal(log["sent"], [target])
                assert log["feedback_stamp_ns"] == [2000000123]
        assert [c.args[0] for c in node.set_input.call_args_list] == [3, 0]
