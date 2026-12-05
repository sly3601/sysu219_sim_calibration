"""Extract the fixed-base SYSU219 reference table from the public 219_ws archive."""

import argparse
import csv
import hashlib
import json
import shutil
from pathlib import Path
from tempfile import TemporaryDirectory
from urllib.request import urlopen


SOURCE_REVISION = "1a730c8a147fc08a91d95488110fb0d0a996d99e"
SOURCE_PATH = (
    "src/quadruped_ros2_control-humble/controllers/sysu219_guide_controller/"
    "dynamics_identification/data"
)
SOURCE_URL = f"https://raw.githubusercontent.com/sly3601/219_ws/{SOURCE_REVISION}/{SOURCE_PATH}"
SOURCE_FILES = {
    "samples.csv": (65352148, "d41a4b60e7cb4799db31119ab950a69c11446507"),
    "metadata.json": (3329, "6ff0c9dc816072c67ab0235b23b86ef37c61fa8c"),
}
JOINTS = ("FL_hip", "FL_thigh", "FL_calf")
JOINT_FIELDS = ("q", "dq", "tau", "q_cmd", "dq_cmd", "tau_ff", "kp", "kd")
IMU_FIELDS = (
    "imu_qw", "imu_qx", "imu_qy", "imu_qz", "imu_wx", "imu_wy", "imu_wz",
    "imu_ax", "imu_ay", "imu_az",
)
ACTIONS = {1: "static", 2: "hip", 3: "thigh", 4: "calf", 5: "combined", 6: "validation"}
SOURCE_JOINT_COLUMNS = tuple(f"{joint}_{field}" for joint in JOINTS for field in JOINT_FIELDS)
OUTPUT_COLUMNS = (
    "segment_id", "split", "action", "trial", "source_sequence", "time_s", "dt_s",
    "phase", "flags", "repeated_feedback",
    *(name if not name.endswith("_tau") else f"{name}_est" for name in SOURCE_JOINT_COLUMNS),
    *IMU_FIELDS,
)


def verify_archive_file(path):
    """Accept a Git working copy with either CRLF or LF line endings."""
    expected_size, expected_blob = SOURCE_FILES[path.name]
    git_hash = hashlib.sha1(f"blob {expected_size}\0".encode("ascii"))
    sha256 = hashlib.sha256()
    size = 0
    with path.open("rb") as stream:
        for line in stream:
            if line.endswith(b"\r\n"):
                line = line[:-2] + b"\n"
            git_hash.update(line)
            sha256.update(line)
            size += len(line)
    if size != expected_size or git_hash.hexdigest() != expected_blob:
        raise ValueError(f"{path} differs from the pinned 219_ws archive at {SOURCE_REVISION}")
    return {
        "url": f"{SOURCE_URL}/{path.name}",
        "git_blob": expected_blob,
        "sha256_lf": sha256.hexdigest(),
    }


def seconds(period_ns):
    whole, fraction = divmod(period_ns, 1_000_000_000)
    return f"{whole}.{fraction:09d}"


def write_csv(source_csv, destination):
    segments = {}
    previous_sequence = -1
    with source_csv.open(encoding="utf-8-sig", newline="") as source:
        with destination.open("w", encoding="utf-8", newline="") as output:
            writer = csv.writer(output, lineterminator="\n")
            writer.writerow(OUTPUT_COLUMNS)
            for row in csv.DictReader(source):
                if row["phase"] != "4":
                    continue
                action = ACTIONS[int(row["action"])]
                trial = int(row["trial"])
                split = "holdout" if action == "validation" else "fit"
                segment_id = f"{action}_{trial}"
                sequence = int(row["sequence"])
                time_ns = int(row["steady_ns"])
                previous_segment = segments.get(segment_id)
                if sequence <= previous_sequence:
                    raise ValueError(f"Source sequence is out of order at row {sequence}")
                elapsed_ns = time_ns - previous_segment["start_ns"] if previous_segment else 0
                interval_ns = time_ns - previous_segment["end_ns"] if previous_segment else None
                if interval_ns is not None and interval_ns <= 0:
                    raise ValueError(f"Non-increasing snapshot time in {segment_id} at row {sequence}")
                if previous_segment is None:
                    segments[segment_id] = {
                        "segment_id": segment_id, "split": split, "action": action, "trial": trial,
                        "start_ns": time_ns, "end_ns": time_ns, "samples": 0,
                    }
                segment = segments[segment_id]
                segment["end_ns"] = time_ns
                segment["samples"] += 1
                previous_sequence = sequence
                writer.writerow((
                    segment_id, split, action, trial, sequence, seconds(elapsed_ns),
                    "" if interval_ns is None else seconds(interval_ns),
                    row["phase"], row["flags"], row["repeated_feedback"],
                    *(row[name] for name in SOURCE_JOINT_COLUMNS),
                    *(row[name] for name in IMU_FIELDS),
                ))
    for info in segments.values():
        info["duration_s"] = float(seconds(info.pop("end_ns") - info.pop("start_ns")))
    return list(segments.values())


def extract(source_directory, output_directory):
    provenance = {
        name: verify_archive_file(source_directory / name) for name in SOURCE_FILES
    }
    source_meta = json.loads((source_directory / "metadata.json").read_text(encoding="utf-8-sig"))
    source_fields = (
        "joint_order", "units", "control_mode", "nominal_sample_rate_hz", "average_sample_rate_hz",
        "timestamp_kind", "feedback_torque", "command_sampling_point", "center_rad", "stand_kp",
        "stand_kd", "flag_bits", "repeated_feedback_note", "single_joint_frequency_hz",
        "combined_frequencies_hz", "validation_base_frequencies_hz",
        "validation_second_trial_frequency_shift_hz",
    )
    output_directory.mkdir(parents=True, exist_ok=True)
    with TemporaryDirectory(prefix=".extract-", dir=output_directory) as staging:
        output_csv = Path(staging) / "fixed_base_reference.csv"
        output_manifest = Path(staging) / "reference_manifest.json"
        segments = write_csv(source_directory / "samples.csv", output_csv)
        counts = {
            split: sum(s["samples"] for s in segments if s["split"] == split)
            for split in ("fit", "holdout")
        }
        if counts != {"fit": 52862, "holdout": 18692} or len(segments) != 11:
            raise ValueError(f"Unexpected segment/sample counts: {len(segments)}, {counts}")
        with output_csv.open("rb") as stream:
            csv_hash = hashlib.file_digest(stream, "sha256").hexdigest()
        manifest = {
            "schema_version": 1,
            "source_repository": "https://github.com/sly3601/219_ws",
            "source_revision": SOURCE_REVISION,
            "source_files": provenance,
            "source_capture": {key: source_meta[key] for key in source_fields},
            "csv_file": output_csv.name,
            "csv_sha256": csv_hash,
            "split_counts": counts,
            "segments": segments,
            "time_s": "Relative steady_ns per segment; each segment starts at zero.",
            "dt_s": "Elapsed time between consecutive recorded snapshots in a segment, blank on its first row.",
            "torque_estimate_columns": "FL_*_tau_est is a driver effort estimate, not measured joint torque.",
        }
        with output_manifest.open("w", encoding="utf-8", newline="\n") as stream:
            json.dump(manifest, stream, indent=2, ensure_ascii=False)
            stream.write("\n")
        output_csv.replace(output_directory / output_csv.name)
        output_manifest.replace(output_directory / output_manifest.name)
    print(f"Wrote {len(segments)} segments: {counts['fit']} fit + {counts['holdout']} holdout samples")
    print(f"CSV SHA-256: {csv_hash}")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--source", type=Path, help="Local archive directory, or its samples.csv file")
    parser.add_argument("--output", type=Path, default=Path(__file__).resolve().parent / "data")
    args = parser.parse_args()
    if args.source is not None:
        source_directory = args.source if args.source.is_dir() else args.source.parent
        extract(source_directory, args.output)
        return
    with TemporaryDirectory(prefix="sysu219-reference-") as temporary:
        source_directory = Path(temporary)
        for name, (expected_bytes, _) in SOURCE_FILES.items():
            with urlopen(f"{SOURCE_URL}/{name}", timeout=30) as response:
                length = response.headers.get("Content-Length")
                if length is not None and int(length) != expected_bytes:
                    raise ValueError(f"Unexpected length for {name}: {length}")
                with (source_directory / name).open("wb") as stream:
                    shutil.copyfileobj(response, stream, length=1024 * 1024)
        extract(source_directory, args.output)


if __name__ == "__main__":
    main()
