"""Inspect and replay an indexed A7-P recording or EuRoC clip."""

import argparse
import json
import math
import statistics
import sys
from bisect import bisect_right
from dataclasses import dataclass
from pathlib import Path


CAMERAS = tuple(f"camera{slot}" for slot in range(4))
IMU = ("accel", "gyro")
STREAMS = CAMERAS + IMU
UINT32_MAX = (1 << 32) - 1
UINT64_MAX = (1 << 64) - 1
EUROC_CLOCK = "euroc_ns"


@dataclass(frozen=True)
class Record:
    line: int
    data: dict
    aligned_ns: int

    @property
    def aligned_clock(self):
        return EUROC_CLOCK if self.data["clock"] == EUROC_CLOCK else "boottime_ns"

    def output(self):
        return {"line": self.line, self.aligned_clock: self.aligned_ns, "record": self.data}


def integer(data, field, low, high):
    value = data.get(field)
    if type(value) is not int or not low <= value <= high:
        raise ValueError(f"{field} must be an integer in [{low}, {high}]")
    return value


def finite_number(text):
    value = float(text)
    if not math.isfinite(value):
        raise ValueError(f"non-finite JSON number: {text}")
    return value


def load_index(path):
    streams = {stream: [] for stream in STREAMS}
    is_euroc_index = None
    with path.open(encoding="utf-8-sig") as source:
        for line, text in enumerate(source, 1):
            if not text.strip():
                continue
            try:
                data = json.loads(text, parse_float=finite_number, parse_constant=finite_number)
                if not isinstance(data, dict) or data.get("stream") not in STREAMS:
                    raise ValueError("expected an object with a known stream")
                stream = data["stream"]
                integer(data, "sequence", int(stream in IMU), UINT32_MAX)
                stamp = integer(data, "timestamp_ns", 1, UINT64_MAX)
                clock = data.get("clock")
                is_euroc = clock == EUROC_CLOCK
                if is_euroc_index is not None and is_euroc != is_euroc_index:
                    raise ValueError("EuRoC and device clocks cannot share an index")
                is_euroc_index = is_euroc
                if stream in IMU:
                    xyz = data.get("xyz")
                    if not isinstance(xyz, list) or len(xyz) != 3 or any(
                        type(value) not in (int, float) or not math.isfinite(value)
                        for value in xyz
                    ):
                        raise ValueError("xyz must contain three finite numbers")
                if clock == "qtimer_ns" and stream in IMU:
                    stamp += integer(data, "qtimer_to_boottime_ns", -(1 << 63), (1 << 63) - 1)
                elif clock not in ("boottime_ns", EUROC_CLOCK) or "qtimer_to_boottime_ns" in data:
                    raise ValueError("clock mapping unknown or inconsistent")
                if not 0 < stamp <= UINT64_MAX:
                    raise ValueError("converted BOOTTIME is out of range")
                streams[stream].append(Record(line, data, stamp))
            except (ValueError, OverflowError) as error:
                raise ValueError(f"line {line}: {error}") from error
    if not any(streams.values()):
        raise ValueError("sensor index is empty")
    return streams


def inspect(streams):
    summaries = {}
    issues = []
    for stream, records in streams.items():
        if not records:
            continue
        nominal_intervals = []
        intervals = []
        candidates = []
        for previous, current in zip(records, records[1:]):
            pair = {"stream": stream, "line": current.line, "previous_line": previous.line}
            if current.aligned_clock == EUROC_CLOCK:
                pair.update(source_csv=current.data.get("source_csv"),
                            source_line=current.data.get("source_line"),
                            previous_source_line=previous.data.get("source_line"))
            if previous.data["clock"] != current.data["clock"]:
                issues.append({**pair, "kind": "clock_changed", "fatal": True})
            elif current.data["timestamp_ns"] <= previous.data["timestamp_ns"]:
                issues.append({**pair, "kind": "raw_timestamp_nonincreasing", "fatal": True})
            elapsed = current.aligned_ns - previous.aligned_ns
            if elapsed <= 0 and current.aligned_clock == "boottime_ns":
                issues.append({**pair, "kind": "boottime_nonincreasing", "fatal": True})
            previous_sequence = previous.data["sequence"]
            sequence = current.data["sequence"]
            # V4L2 uses all uint32 values. SEE skips zero on counter wrap.
            delta = (sequence - previous_sequence) % (UINT32_MAX + int(stream in CAMERAS))
            if delta == 0 or delta >= 1 << 31:
                issues.append({**pair, "kind": "sequence_discontinuity", "fatal": True})
            elif delta > 1:
                kind = "index_sequence_gap" if current.data.get("sequence_source") == "generated" else "sequence_gap"
                issues.append({**pair, "kind": kind, "missing": delta - 1, "fatal": False})
            elif elapsed > 0:
                nominal_intervals.append(elapsed)
                candidates.append((pair, elapsed))
            if elapsed > 0:
                intervals.append(elapsed)
        nominal = statistics.median(nominal_intervals) if nominal_intervals else None
        if nominal is not None:
            for pair, elapsed in candidates:
                if elapsed > 2 * nominal:
                    issues.append({**pair, "kind": "long_interval", "interval_ns": elapsed, "fatal": False})
        duration = records[-1].aligned_ns - records[0].aligned_ns
        ordered = not any(issue["fatal"] and issue["stream"] == stream for issue in issues)
        summaries[stream] = {
            "samples": len(records),
            "rate_hz": (len(records) - 1) * 1e9 / duration if ordered and duration > 0 else None,
            "min_interval_ns": min(intervals) if intervals and ordered else None,
            "median_interval_ns": statistics.median(intervals) if intervals and ordered else None,
            "max_interval_ns": max(intervals) if intervals and ordered else None,
        }
    return {"streams": summaries, "issues": sorted(issues, key=lambda issue: issue["line"])}


def validate_images(index, frames):
    root = index.resolve().parent
    for frame in frames:
        data = frame.data
        try:
            name = data.get("image")
            if not isinstance(name, str) or not name or Path(name).anchor:
                raise ValueError("expected an image path relative to the index")
            image = (root / name).resolve()
            if not image.is_relative_to(root):
                raise ValueError("image path leaves the recording directory")
            width = integer(data, "width", 1, UINT32_MAX)
            height = integer(data, "height", 1, UINT32_MAX)
            if not image.is_file() or image.stat().st_size != width * height:
                raise ValueError(f"missing or incorrectly sized Y8 image: {name}")
        except (ValueError, OSError) as error:
            raise ValueError(f"line {frame.line}: {error}") from error


def replay(index, streams):
    frames = sorted(
        (frame for stream in CAMERAS for frame in streams[stream]),
        key=lambda frame: (frame.aligned_ns, frame.data["stream"], frame.line),
    )
    if not frames or not all(streams[stream] for stream in IMU):
        raise ValueError("replay requires camera frames, accelerometer and gyroscope")
    validate_images(index, frames)
    times = {stream: [record.aligned_ns for record in streams[stream]] for stream in IMU}
    previous = {}
    for frame in frames:
        camera = frame.data["stream"]
        start = previous.get(camera)
        end = frame.aligned_ns
        samples = []
        if start is not None:
            for stream in IMU:
                lo = bisect_right(times[stream], start)
                hi = bisect_right(times[stream], end)
                samples.extend(streams[stream][lo:hi])
        samples.sort(key=lambda sample: (sample.aligned_ns, sample.data["stream"], sample.line))
        yield {"frame": frame.output(), f"imu_after_{frame.aligned_clock}": start,
               "imu": [sample.output() for sample in samples]}
        previous[camera] = end


def coverage(index, streams):
    cameras = {}
    referenced = {stream: set() for stream in IMU}
    clock = None
    for event in replay(index, streams):
        frame = event["frame"]
        camera = frame["record"]["stream"]
        if camera not in cameras:
            records = streams[camera]
            clock = records[0].aligned_clock
            first, last = records[0].aligned_ns, records[-1].aligned_ns
            cameras[camera] = {
                "frames": len(records), "first_ns": first, "last_ns": last,
                "imu": {stream: {
                    "start_uncovered_ns": max(0, streams[stream][0].aligned_ns - first),
                    "end_uncovered_ns": max(0, last - streams[stream][-1].aligned_ns),
                    "empty_intervals": 0, "references": 0,
                } for stream in IMU},
            }
        if event[f"imu_after_{clock}"] is None:
            continue
        counts = dict.fromkeys(IMU, 0)
        for sample in event["imu"]:
            stream = sample["record"]["stream"]
            counts[stream] += 1
            referenced[stream].add(sample["line"])
        for stream, count in counts.items():
            summary = cameras[camera]["imu"][stream]
            summary["references"] += count
            summary["empty_intervals"] += int(count == 0)

    complete = all(camera["frames"] >= 2 and all(
        not (imu["start_uncovered_ns"] or imu["end_uncovered_ns"] or imu["empty_intervals"])
        for imu in camera["imu"].values()
    ) for camera in cameras.values())
    return {
        "clock": clock, "complete": complete, "cameras": cameras,
        "imu": {stream: {"records": len(streams[stream]), "unique_referenced": len(referenced[stream]),
                         "first_ns": streams[stream][0].aligned_ns, "last_ns": streams[stream][-1].aligned_ns}
                for stream in IMU},
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("mode", choices=("inspect", "replay", "coverage"))
    parser.add_argument("index", type=Path, help="UTF-8 JSON Lines sensor index")
    args = parser.parse_args()
    try:
        streams = load_index(args.index)
        report = inspect(streams)
        fatal = [issue for issue in report["issues"] if issue["fatal"]]
        if args.mode == "inspect":
            print(json.dumps(report, indent=2, allow_nan=False))
        elif fatal:
            raise ValueError(f"line {fatal[0]['line']}: {fatal[0]['kind']}; run inspect for details")
        elif args.mode == "coverage":
            result = coverage(args.index, streams)
            print(json.dumps(result, indent=2, allow_nan=False))
            return 0 if result["complete"] else 1
        else:
            for event in replay(args.index, streams):
                print(json.dumps(event, allow_nan=False))
        return 1 if fatal else 0
    except (OSError, ValueError) as error:
        print(error, file=sys.stderr)
        return 1


if __name__ == "__main__":
    sys.exit(main())
