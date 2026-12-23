import json
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path
from zipfile import ZipFile


SCRIPT = Path(__file__).with_name("sensor_replay.py")
IMPORTER = Path(__file__).with_name("import_euroc.py")


def frame(slot, sequence, time):
    return {"stream": f"camera{slot}", "sequence": sequence, "timestamp_ns": time,
            "clock": "boottime_ns", "image": "frame.y8", "width": 2, "height": 2}


def imu(stream, sequence, time, offset=-50):
    return {"stream": stream, "sequence": sequence, "timestamp_ns": time - offset,
            "clock": "qtimer_ns", "qtimer_to_boottime_ns": offset, "xyz": [0, 1.5, 2]}


class ReplayTests(unittest.TestCase):
    def setUp(self):
        folder = tempfile.TemporaryDirectory()
        self.addCleanup(folder.cleanup)
        self.index = Path(folder.name) / "index.jsonl"
        self.index.with_name("frame.y8").write_bytes(bytes(range(4)))

    def write(self, records):
        self.index.write_text("".join(json.dumps(record) + "\n" for record in records), encoding="utf-8")

    def run_tool(self, mode):
        return subprocess.run([sys.executable, str(SCRIPT), mode, str(self.index)],
                              capture_output=True, text=True)

    def test_three_identical_replays_with_wrap_and_shared_boundaries(self):
        wrap = (1 << 32) - 1
        self.write([
            frame(1, 0, 100), frame(0, wrap, 100), imu("gyro", wrap, 100), imu("accel", 1, 100),
            imu("gyro", 1, 150), imu("accel", 2, 200, offset=-51),
            imu("gyro", 2, 200), frame(0, 0, 200), frame(1, 1, 200), imu("gyro", 3, 250),
        ])
        report = self.run_tool("inspect")
        self.assertEqual(report.returncode, 0, report.stderr)
        self.assertEqual(json.loads(report.stdout)["issues"], [])
        runs = [self.run_tool("replay") for _ in range(3)]
        for run in runs:
            self.assertEqual(run.returncode, 0, run.stderr)
            self.assertEqual(run.stdout, runs[0].stdout)
        events = [json.loads(line) for line in runs[0].stdout.splitlines()]
        self.assertEqual([event["frame"]["line"] for event in events], [2, 1, 8, 9])
        self.assertEqual([[item["line"] for item in event["imu"]] for event in events],
                         [[], [], [5, 6, 7], [5, 6, 7]])
        self.assertEqual(events[2]["imu"][1]["record"]["timestamp_ns"], 251)

    def test_confirmed_gap_and_long_interval_are_distinct(self):
        self.write([frame(0, 0, 100), frame(0, 1, 110), frame(0, 3, 130),
                    frame(0, 4, 140), frame(0, 5, 180)])
        run = self.run_tool("inspect")
        self.assertEqual(run.returncode, 0, run.stderr)
        issues = json.loads(run.stdout)["issues"]
        self.assertEqual([(item["line"], item["kind"]) for item in issues],
                         [(3, "sequence_gap"), (5, "long_interval")])
        self.assertEqual(issues[0]["missing"], 1)

    def test_coverage_distinguishes_edges_empty_intervals_and_shared_references(self):
        records = [frame(slot, seq, stamp) for slot in (0, 1)
                   for seq, stamp in enumerate((100, 200, 300))]
        records += [imu(stream, seq, stamp) for stream in ("accel", "gyro")
                    for seq, stamp in enumerate((100, 200, 300), 1)]
        self.write(records)
        run = self.run_tool("coverage")
        self.assertEqual(run.returncode, 0, run.stderr)
        report = json.loads(run.stdout)
        self.assertEqual(report["clock"], "boottime_ns")
        self.assertTrue(report["complete"])
        self.assertEqual(report["imu"]["gyro"]["unique_referenced"], 2)
        self.assertEqual([camera["imu"]["gyro"]["references"] for camera in report["cameras"].values()], [2, 2])

        self.write(records[:9] + [imu("gyro", 1, 110), imu("gyro", 2, 150)])
        run = self.run_tool("coverage")
        self.assertEqual(run.returncode, 1, run.stderr)
        report = json.loads(run.stdout)
        self.assertFalse(report["complete"])
        self.assertEqual(report["cameras"]["camera0"]["imu"]["gyro"],
                         {"start_uncovered_ns": 10, "end_uncovered_ns": 150,
                          "empty_intervals": 1, "references": 2})

    def test_boottime_and_raw_timestamp_reversals_are_located(self):
        self.write([imu("gyro", 1, 100), imu("gyro", 2, 90, offset=-80),
                    imu("gyro", 3, 80, offset=-80)])
        run = self.run_tool("inspect")
        self.assertEqual(run.returncode, 1)
        issues = json.loads(run.stdout)["issues"]
        self.assertEqual([(item["line"], item["kind"]) for item in issues],
                         [(2, "boottime_nonincreasing"), (3, "raw_timestamp_nonincreasing"),
                          (3, "boottime_nonincreasing")])
        run = self.run_tool("replay")
        self.assertEqual(run.returncode, 1)
        self.assertFalse(run.stdout)
        self.assertIn("line 2", run.stderr)

    def test_missing_clock_mapping_and_invalid_image(self):
        sample = imu("gyro", 1, 100)
        offset = sample.pop("qtimer_to_boottime_ns")
        self.write([sample])
        run = self.run_tool("inspect")
        self.assertEqual(run.returncode, 1)
        self.assertIn("line 1: qtimer_to_boottime_ns", run.stderr)

        sample["qtimer_to_boottime_ns"] = offset
        self.write([frame(0, 0, 100), sample, imu("accel", 1, 100), frame(0, 1, 200)])
        self.index.with_name("frame.y8").write_bytes(bytes(3))
        run = self.run_tool("replay")
        self.assertEqual(run.returncode, 1)
        self.assertFalse(run.stdout)
        self.assertIn("incorrectly sized Y8 image", run.stderr)

    def test_euroc_import_preserves_rows_and_replays_both_cameras(self):
        from io import BytesIO

        try:
            from PIL import Image
        except ImportError:
            self.skipTest("EuRoC import requires Pillow")
        stamp = 1403636580000000000
        image = BytesIO()
        Image.frombytes("L", (2, 2), bytes(range(4))).save(image, format="PNG")
        archive = self.index.with_name("clip.zip")
        with ZipFile(archive, "w") as clip:
            for slot in (0, 1):
                rows = ["#timestamp [ns],filename\n"]
                for time in (stamp, stamp + 10, stamp + 20):
                    rows.append(f"{time},{time}.png\n")
                    clip.writestr(f"sequence/mav0/cam{slot}/data/{time}.png", image.getvalue())
                clip.writestr(f"sequence/mav0/cam{slot}/data.csv", "".join(rows))
            rows = ["#timestamp [ns],gyro_xyz,accel_xyz\n\n"]
            rows.extend(f"{stamp + offset},1,2,3,4,5,6\n" for offset in (-1, 0, 5, 10, 15, 20, 21))
            clip.writestr("sequence/mav0/imu0/data.csv", "".join(rows))
        output = self.index.with_name("converted")
        imported = subprocess.run([sys.executable, str(IMPORTER), str(archive), str(output), "--frames", "3"],
                                  capture_output=True, text=True)
        self.assertEqual(imported.returncode, 0, imported.stderr)
        self.index = output / "index.jsonl"
        self.assertEqual((output / f"cam0/{stamp}.y8").read_bytes(), bytes(range(4)))
        manifest = json.loads((output / "manifest.json").read_text(encoding="utf-8"))
        self.assertEqual(manifest["source_imu_rows"], 5)
        runs = [self.run_tool("replay") for _ in range(3)]
        for run in runs:
            self.assertEqual(run.returncode, 0, run.stderr)
            self.assertEqual(run.stdout, runs[0].stdout)
        events = [json.loads(line) for line in runs[0].stdout.splitlines()]
        self.assertEqual([event["frame"]["euroc_ns"] for event in events],
                         [stamp, stamp, stamp + 10, stamp + 10, stamp + 20, stamp + 20])
        self.assertEqual([event["imu_after_euroc_ns"] for event in events],
                         [None, None, stamp, stamp, stamp + 10, stamp + 10])
        self.assertEqual([[sample["record"]["source_line"] for sample in event["imu"]] for event in events],
                         [[], [], [5, 5, 6, 6], [5, 5, 6, 6], [7, 7, 8, 8], [7, 7, 8, 8]])
        self.assertEqual([sample["record"]["xyz"] for sample in events[2]["imu"][:2]],
                         [[4, 5, 6], [1, 2, 3]])
        self.assertNotIn("boottime_ns", runs[0].stdout)

    def test_euroc_anomalies_preserve_source_lines_and_reject_mixed_clocks(self):
        records = [dict(frame(0, sequence, stamp), clock="euroc_ns", sequence_source="generated",
                        source_csv="mav0/cam0/data.csv", source_line=line)
                   for sequence, stamp, line in ((0, 100, 12), (2, 110, 14), (3, 105, 15))]
        self.write(records)
        report = self.run_tool("inspect")
        self.assertEqual(report.returncode, 1)
        issues = json.loads(report.stdout)["issues"]
        self.assertEqual([(item["kind"], item["line"], item["source_line"], item["previous_source_line"])
                          for item in issues],
                         [("index_sequence_gap", 2, 14, 12), ("raw_timestamp_nonincreasing", 3, 15, 14)])
        self.write([records[0], imu("gyro", 1, 100)])
        run = self.run_tool("replay")
        self.assertEqual(run.returncode, 1)
        self.assertIn("line 2: EuRoC and device clocks cannot share an index", run.stderr)


if __name__ == "__main__":
    unittest.main()
