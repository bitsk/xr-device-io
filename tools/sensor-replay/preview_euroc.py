"""Plot one EuRoC frame, its two adjacent IMU intervals, and sample spacing."""

import argparse
import json
from pathlib import Path

from sensor_replay import EUROC_CLOCK, inspect, load_index, replay


def render(index, slot, number, output):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from PIL import Image

    streams = load_index(index)
    report = inspect(streams)
    for issue in report["issues"]:
        if issue["fatal"]:
            raise ValueError(f"line {issue['line']}: {issue['kind']}; run inspect for details")
    if any(record.aligned_clock != EUROC_CLOCK for records in streams.values() for record in records):
        raise ValueError("expected a EuRoC index")
    events = list(replay(index, streams))
    camera = [event for event in events if event["frame"]["record"]["stream"] == f"camera{slot}"]
    if not 1 <= number < len(camera) - 1:
        raise ValueError("--frame must select a frame with a previous and a next frame in the same camera")
    previous, current, following = camera[number - 1:number + 2]
    frame = current["frame"]["record"]
    origin = frame["timestamp_ns"]
    before = (previous["frame"][EUROC_CLOCK] - origin) / 1e6
    after = (following["frame"][EUROC_CLOCK] - origin) / 1e6
    pixels = (index.parent / frame["image"]).read_bytes()
    image = Image.frombytes("L", (frame["width"], frame["height"]), pixels)

    figure = plt.figure(figsize=(12, 7), layout="constrained")
    grid = figure.add_gridspec(3, 2, width_ratios=(1, 1.15))
    camera_plot = figure.add_subplot(grid[:2, 0])
    camera_plot.imshow(image, cmap="gray", vmin=0, vmax=255)
    camera_plot.set_title(f"{frame['stream']}  |  {origin} ns  |  CSV line {frame['source_line']}")
    camera_plot.set_axis_off()

    for grid_row, stream, ylabel in ((0, "gyro", "Angular velocity (rad/s)"),
                                     (1, "accel", "Acceleration (m/s²)")):
        axis = figure.add_subplot(grid[grid_row, 1])
        axis.axvspan(before, 0, color="#dcebf2", label="Previous to selected")
        axis.axvspan(0, after, color="#fae8d9", label="Selected to next")
        selected = [sample for event in (current, following) for sample in event["imu"]
                    if sample["record"]["stream"] == stream]
        time_ms = [(sample[EUROC_CLOCK] - origin) / 1e6 for sample in selected]
        for coordinate, label, color in zip(range(3), "xyz", ("#175783", "#b75129", "#338168")):
            axis.plot(time_ms, [sample["record"]["xyz"][coordinate] for sample in selected],
                      ".-", label=label, color=color, linewidth=1)
        axis.axvline(0, color="#263544", linewidth=1)
        axis.set(ylabel=ylabel, xlim=(before, after))
        axis.legend(loc="best", fontsize=8, ncols=2)
        axis.grid(axis="y", alpha=0.2)
    axis.set_xlabel("Time relative to selected image (ms)")

    for column, stream in enumerate((f"camera{slot}", "gyro")):
        axis = figure.add_subplot(grid[2, column])
        intervals = [(right.aligned_ns - left.aligned_ns) / 1e6
                     for left, right in zip(streams[stream], streams[stream][1:])]
        unit = "IMU" if stream == "gyro" else stream
        axis.hist(intervals, bins=15, color="#175783")
        axis.set(xlabel=f"{unit} sample interval (ms)", ylabel="Count")
    figure.savefig(output, dpi=150)
    plt.close(figure)

    samples = streams["gyro"]
    imu_refs = [sample for event in events for sample in event["imu"] if sample["record"]["stream"] == "gyro"]
    print(json.dumps({"frames": len(events), "source_imu_rows": len(samples),
                      "unique_referenced_imu_rows": len({sample["line"] for sample in imu_refs}),
                      "imu_row_references_across_cameras": len(imu_refs),
                      "selected_frame": current["frame"],
                      "intervals": [{"start_exclusive_ns": event["imu_after_euroc_ns"],
                                     "end_inclusive_ns": event["frame"][EUROC_CLOCK],
                                     "imu_source_lines": [sample["record"]["source_line"] for sample in event["imu"]
                                                          if sample["record"]["stream"] == "gyro"]}
                                    for event in (current, following)]}, indent=2))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("index", type=Path)
    parser.add_argument("output", type=Path, help="PNG file")
    parser.add_argument("--camera", type=int, choices=(0, 1), default=0)
    parser.add_argument("--frame", type=int, default=1, help="zero-based ordinal within the camera")
    args = parser.parse_args()
    try:
        render(args.index, args.camera, args.frame, args.output)
    except (ImportError, KeyError, OSError, ValueError) as error:
        parser.exit(1, f"{error}\n")


if __name__ == "__main__":
    main()
