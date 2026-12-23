"""Convert a EuRoC MAV stereo clip to a sensor_replay index and Y8 frames."""

import argparse
import csv
import io
import json
import math
import sys
from bisect import bisect_left, bisect_right
from pathlib import Path, PurePosixPath
from tempfile import TemporaryDirectory
from zipfile import BadZipFile, ZipFile

from sensor_replay import EUROC_CLOCK, UINT64_MAX


def read_csv(read, name, columns):
    rows = []
    source = csv.reader(io.StringIO(read(name).decode("utf-8-sig"), newline=""), strict=True)
    while True:
        line = source.line_num + 1
        try:
            row = next(source, None)
            if row is None:
                return rows
            if not row or row[0].startswith("#"):
                continue
            if len(row) != columns:
                raise ValueError(f"expected {columns} fields")
            stamp = int(row[0])
            if not 0 < stamp <= UINT64_MAX or (rows and stamp <= rows[-1][0]):
                raise ValueError("expected strictly increasing positive nanosecond timestamps")
            rows.append((stamp, line, row[1:]))
        except (csv.Error, ValueError) as error:
            raise ValueError(f"{name}:{line}: {error}") from error


def timestamps(rows):
    return [row[0] for row in rows]


def source_fields(name, line, stamp, sequence):
    return {"clock": EUROC_CLOCK, "timestamp_ns": stamp, "sequence": sequence,
            "sequence_source": "generated", "source_csv": name, "source_line": line}


def dataset_metadata(read):
    files = {}
    for sensor in ("cam0", "cam1", "imu0"):
        name = f"mav0/{sensor}/sensor.yaml"
        try:
            content = read(name).decode("utf-8-sig")
        except (FileNotFoundError, KeyError):
            files[name] = None
            continue
        if not content.strip():
            raise ValueError(f"empty calibration file: {name}")
        files[name] = {"utf8_bytes": len(content.encode("utf-8"))}
    name = "mav0/state_groundtruth_estimate0/data.csv"
    try:
        rows = read_csv(read, name, 17)
    except (FileNotFoundError, KeyError):
        files[name] = None
    else:
        if not rows:
            raise ValueError(f"empty ground truth file: {name}")
        files[name] = {"rows": len(rows), "first_ns": rows[0][0], "last_ns": rows[-1][0]}
    return files


def import_clip(read, output, frames, start_ns, source, image_module):
    camera_csv = [f"mav0/cam{slot}/data.csv" for slot in range(2)]
    imu_csv = "mav0/imu0/data.csv"
    cameras = [read_csv(read, name, 2) for name in camera_csv]
    imu = read_csv(read, imu_csv, 7)
    if not all(cameras) or not imu:
        raise ValueError("expected two camera streams and IMU samples")
    cam0, cam1 = map(timestamps, cameras)
    imu_times = timestamps(imu)
    start = max(start_ns or 0, cam1[0], imu_times[0])
    first = bisect_left(cam0, start)
    left = cameras[0][first:first + frames]
    if len(left) != frames:
        raise ValueError("not enough camera0 frames from the requested start")
    lower, upper = left[0][0], left[-1][0]
    right = cameras[1][bisect_left(cam1, lower):bisect_right(cam1, upper)]
    if len(right) < 2 or upper > imu_times[-1]:
        raise ValueError("the selected clip needs two camera1 frames and full IMU time coverage")
    samples = imu[bisect_right(imu_times, lower) - 1:bisect_right(imu_times, upper)]
    if len(samples) < 2:
        raise ValueError("the selected clip contains fewer than two IMU samples")

    metadata = dataset_metadata(read)
    records = []
    for slot, selected in enumerate((left, right)):
        (output / f"cam{slot}").mkdir()
        for sequence, (stamp, line, (filename,)) in enumerate(selected):
            if filename != f"{stamp}.png":
                raise ValueError(f"{camera_csv[slot]}:{line}: unexpected PNG filename {filename!r}")
            member = f"mav0/cam{slot}/data/{filename}"
            name = f"cam{slot}/{stamp}.y8"
            with image_module.open(io.BytesIO(read(member))) as image:
                if image.format != "PNG" or image.mode != "L":
                    raise ValueError(f"{member}: expected an 8-bit grayscale PNG")
                (output / name).write_bytes(image.tobytes())
                records.append({**source_fields(camera_csv[slot], line, stamp, sequence),
                                "stream": f"camera{slot}", "source_image": member,
                                "image": name, "width": image.width, "height": image.height})

    for sequence, (stamp, line, axes) in enumerate(samples, 1):
        try:
            values = [float(value) for value in axes]
            if not all(map(math.isfinite, values)):
                raise ValueError("expected six finite numbers")
        except ValueError as error:
            raise ValueError(f"{imu_csv}:{line}: {error}") from error
        fields = source_fields(imu_csv, line, stamp, sequence)
        records.append({**fields, "stream": "gyro", "xyz": values[:3], "unit": "rad/s"})
        records.append({**fields, "stream": "accel", "xyz": values[3:], "unit": "m/s^2"})

    records.sort(key=lambda record: (record["timestamp_ns"], record["stream"]))
    with (output / "index.jsonl").open("w", encoding="utf-8", newline="\n") as index:
        for record in records:
            index.write(json.dumps(record, allow_nan=False) + "\n")
    manifest = {"source": source, "layout": "EuRoC MAV", "clock": EUROC_CLOCK,
                "camera0_range_ns": [lower, upper], "camera1_range_ns": [right[0][0], right[-1][0]],
                "imu_range_ns": [samples[0][0], samples[-1][0]],
                "frames": {"camera0": len(left), "camera1": len(right)},
                "source_imu_rows": len(samples), "auxiliary_files": metadata}
    (output / "manifest.json").write_text(json.dumps(manifest, indent=2) + "\n", encoding="utf-8")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("input", type=Path, help="EuRoC ZIP or directory containing mav0/")
    parser.add_argument("output", type=Path, help="new directory for index.jsonl, manifest and Y8 frames")
    parser.add_argument("--frames", type=int, default=21, help="number of camera0 frames (default: 21)")
    parser.add_argument("--start-ns", type=int, help="first admissible camera0 timestamp in source nanoseconds")
    parser.add_argument("--source", help="sequence identifier and optional archive reference")
    args = parser.parse_args()
    if not 2 <= args.frames <= 1000 or (args.start_ns is not None and args.start_ns < 1):
        parser.error("--frames must be 2–1000 and --start-ns must be positive")
    try:
        from PIL import Image
    except ImportError:
        parser.exit(1, "EuRoC PNG decoding requires Pillow. Install it with python -m pip install Pillow.\n")
    try:
        if args.output.exists():
            raise ValueError(f"output already exists: {args.output}")
        with TemporaryDirectory(prefix="euroc-", dir=args.output.parent) as staging:
            clip = Path(staging) / "clip"
            clip.mkdir()
            source = args.source or args.input.name
            if args.input.is_dir():
                import_clip(lambda name: (args.input / name).read_bytes(), clip,
                            args.frames, args.start_ns, source, Image)
            else:
                with ZipFile(args.input) as archive:
                    matches = [name for name in archive.namelist() if
                               PurePosixPath(name).parts[-3:] == ("mav0", "cam0", "data.csv")]
                    if len(matches) != 1:
                        raise ValueError("ZIP must contain a single EuRoC sequence with mav0/cam0/data.csv")
                    prefix = matches[0][:-len("mav0/cam0/data.csv")]
                    import_clip(lambda name: archive.read(prefix + name), clip,
                                args.frames, args.start_ns, source, Image)
            clip.rename(args.output)
        print(args.output / "index.jsonl")
        return 0
    except (OSError, ValueError, KeyError, BadZipFile) as error:
        print(error, file=sys.stderr)
        return 1


if __name__ == "__main__":
    sys.exit(main())
