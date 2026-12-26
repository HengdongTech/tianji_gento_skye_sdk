"""Check EP71 launch arguments and captured feedback without ROS or playback."""
from contextlib import redirect_stderr, redirect_stdout
from io import StringIO
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch

import live_ep71_stages as ep
from live_ep71_stages import check_observation, validate_request


def observation(mm=15.1098, angle=2.31219, body=46.2371, hands=300):
    return (
        "feedback_ns=1798282491360060308 joints=0.660065 -1.08607e-06 0.000766653 "
        "1.58458 -1.13428 -1.17156 -1.55736 -0.427775 -0.141435 0.300993 "
        "-1.57889 -1.13271 1.17844 -1.56885 0.423305 -0.14145 -0.300242 "
        f"head=0 -1.19842e-07 TCP_offset_mm/deg={mm}/{angle}\n"
        f"model_min_body/hand_mm (capped at 300)={body}/{hands}\n"
    )


class EntryChecks(unittest.TestCase):
    def test_flip_preview_and_guarded_execution(self):
        with redirect_stdout(StringIO()) as output:
            ep.main(["--status", "--trajectory", "flip", "--speed", "1"])
        self.assertIn("MoveFlipOneNewHome", output.getvalue())
        self.assertIn("15.600 秒", output.getvalue())
        args = ep.parse_args("--trajectory flip --execute --speed 1".split())
        cmd = ep.native_command(args, "program", "clip", "models", "test.csv")
        for flag in ("--full71", "--flip71", "--collision", "--filter-hz", "--clearance-mm"):
            self.assertIn(flag, cmd)
        self.assertNotIn("--seconds", cmd)
        self.assertNotIn("--flip71", ep.native_command(args, "program", "clip", "models"))
        with redirect_stderr(StringIO()), self.assertRaises(SystemExit):
            ep.parse_args(["--trajectory", "invalid"])

    def test_flip_rejects_wrong_source_and_separates_results(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            source = root / "wrong.hdf5"
            source.write_bytes(b"wrong")
            dest = root / "clip.hdf5"
            with self.assertRaises(SystemExit):
                ep.prepare(source, dest, "flip")
            self.assertFalse(dest.exists())
            for prefix in ("trial.", "flip71."):
                folder = root / (prefix + "demo")
                folder.mkdir()
                (folder / "live.csv.result.txt").write_text("result=" + prefix)
            with redirect_stdout(StringIO()) as output:
                ep.status(root, "flip")
            self.assertIn("result=flip71.", output.getvalue())
            self.assertNotIn("result=trial.", output.getvalue())

    def test_measured_start_and_upstream_limits(self):
        check_observation(observation())
        check_observation(observation(300, 60))
        for data in (observation(300.01, 0), observation(0, 60.01),
                     observation(body=19.9), observation(hands=4.9),
                     observation().replace("0.660065", "nan"), ""):
            with self.assertRaises(SystemExit):
                check_observation(data)

    def test_speed_and_optional_duration(self):
        for speed in (1.0, 0.25, 0.1, 0.5):
            validate_request(speed, None)
            validate_request(speed, 5.0)
        for speed in (None, -1, 0, 1.01, float("nan"), float("inf")):
            with self.assertRaises(SystemExit):
                validate_request(speed, None)
        for duration in (0, -1, float("nan"), float("inf")):
            with self.assertRaises(SystemExit):
                validate_request(0.5, duration)

    def test_status_preview_cannot_start_ros_or_create_trial(self):
        with patch.object(ep, "check_ros") as ros, patch.object(ep, "observe") as obs, \
                patch.object(ep.tempfile, "mkdtemp") as new, patch.object(ep.os, "execv") as run:
            for argv, wanted in [
                ([], ("未指定", "10 Hz", "20/5 mm")),
                (["--status", "--speed", "1"], ("1 倍", "11.755 秒")),
                (["--speed", ".5", "--seconds", "30"], ("0.5 倍", "23.510 秒")),
                (["--status", "--speed", ".5", "--seconds", "5", "--filter", "8",
                  "--collision", "25", "8"], ("5.000 秒", "8 Hz", "25/8 mm")),
            ]:
                with redirect_stdout(StringIO()) as stdout:
                    ep.main(argv)
                for text in wanted:
                    self.assertIn(text, stdout.getvalue())
            for mock in (ros, obs, new, run):
                mock.assert_not_called()

    def test_invalid_arguments(self):
        for line in ("--status --speed 2", "--seconds 0", "--filter 31", "--filter 0",
                     "--filter-hz nan", "--collision 19 5", "--collision 20 4",
                     "--collision 20", "--collision 20 301", "--clearance-mm 21 inf",
                     "--execute", "--exe --speed 1", "--execute --status --speed 1",
                     "--observe --execute --speed 1", "--filter 10 --filter-hz 8"):
            with self.subTest(line=line), redirect_stderr(StringIO()), self.assertRaises(SystemExit):
                ep.parse_args(line.split())

    def test_observation_and_execution_arguments(self):
        args = ep.parse_args("--execute --speed .5 --seconds 5 --filter-hz 8 --clearance-mm 25 8".split())
        base = ["program", "clip", "--model", "models", "--filter-hz", "8.0", "--collision"]
        self.assertEqual(ep.native_command(args, "program", "clip", "models"), base + ["--observe"])
        self.assertEqual(ep.native_command(args, "program", "clip", "models", "test.csv"),
                         base + ["--execute", "--full71", "--speed", "0.5", "--log", "test.csv",
                                 "--clearance-mm", "25.0", "8.0", "--seconds", "5.0"])
        for data in (observation(body=24.9), observation(hands=7.9)):
            with self.assertRaises(SystemExit):
                ep.check_observation(data, args.clearance)
        args = ep.parse_args("--execute --speed 1 --filter --collision".split())
        cmd = ep.native_command(args, "program", "clip", "models", "test.csv")
        self.assertNotIn("--seconds", cmd)
        self.assertIn("10.0", cmd)
        self.assertEqual(args.clearance, (20., 5.))
        with self.assertRaises(SystemExit):
            ep.native_command(ep.parse_args(["--status"]), "program", "clip", "models", "test.csv")

    def test_status_separates_preview_and_previous_run(self):
        with tempfile.TemporaryDirectory() as tmp:
            build = Path(tmp)
            result = build / "trial.test" / "live.csv.result.txt"
            result.parent.mkdir()
            result.write_text("speed=0.1\nreason=interrupted\n")
            with redirect_stdout(StringIO()) as stdout:
                ep.describe(ep.parse_args(["--status", "--speed", "1"]))
                ep.status(build)
            output = stdout.getvalue()
            self.assertLess(output.index("1 倍"), output.index("最近一次保存的运行结果"))
            self.assertIn("reason=interrupted", output)


if __name__ == "__main__":
    unittest.main()
