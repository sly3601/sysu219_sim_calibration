"""Archive a finalized hardware key-5 trial without talking to the controller."""

import argparse
import csv
import gzip
import hashlib
import json
import math
import os
from pathlib import Path
import re
import shutil
import signal
import time
from tempfile import TemporaryDirectory


WORKSPACE = Path(__file__).resolve().parent
TRIALS = WORKSPACE / "data" / "ground_trials"
UPSTREAM_REVISION = "1a730c8a147fc08a91d95488110fb0d0a996d99e"
RUN_FORMAT = "sysu219_suspending_run_v1"
SNAPSHOT_FORMAT = "sysu219_mpc_ik_snapshot_v1"
RUN_ID = re.compile(r"suspending_run_([1-9][0-9]*)_([1-9][0-9]*)_run([1-9][0-9]*)")
PART_ID = re.compile(r"_(chunk|rev)(0|[1-9][0-9]*)\.(csv|json)")
GITHUB_FILE_LIMIT = 95 * 1024 * 1024
REQUIRED_COLUMNS = {
    "cycle", "ros_s", "steady_s", "system_s", "period_s", "mode", "param_revision",
    "param_effective_cycle", "run_id", "diagnostic_dropped", "use_sim_time",
    *(f"imu_{i}" for i in range(10)),
    *(f"{name}_{i}" for name in ("rpy", "p", "v", "v_ref") for i in range(3)),
    *(f"{name}_{i}" for name in ("planned_contact", "planned_phase") for i in range(4)),
    *(f"{name}_{i}" for name in ("q", "qd", "q_cmd", "qd_cmd", "tau_feedback", "tau_ff_cmd",
                                "kp_cmd", "kd_cmd") for i in range(12)),
}


def checked_file(path):
    if path.is_symlink() or not path.is_file():
        raise ValueError(f"Expected a regular file: {path}")
    return path


def sha256_of(path):
    digest = hashlib.sha256()
    with path.open("rb") as stream:
        for block in iter(lambda: stream.read(1024 * 1024), b""):
            digest.update(block)
    return digest.hexdigest()


def load_json(path):
    def reject_constant(value):
        raise ValueError(f"Non-finite JSON value: {value}")

    value = json.loads(checked_file(path).read_bytes(), parse_constant=reject_constant)
    if not isinstance(value, dict):
        raise ValueError(f"Expected one JSON object in {path.name}")
    return value


def require_fields(document, expected, path):
    for key, value in expected.items():
        if key not in document or document[key] != value:
            raise ValueError(f"{path.name}: expected {key}={value!r}, got {document.get(key)!r}")


def nonnegative_int(value):
    return isinstance(value, int) and not isinstance(value, bool) and value >= 0


def source_files(source, run_name):
    manifest = checked_file(source / f"{run_name}.json")
    chunks, revisions = {}, {}
    for path in source.glob(f"{run_name}_*"):
        part = PART_ID.fullmatch(path.name[len(run_name):])
        if part is None:
            continue
        kind, index, suffix = part.groups()
        if (kind, suffix) == ("chunk", "csv"):
            chunks[int(index)] = checked_file(path)
        if (kind, suffix) == ("rev", "json"):
            revisions[int(index)] = checked_file(path)
    if not chunks or sorted(chunks) != list(range(len(chunks))):
        raise ValueError(f"{run_name}: missing CSV chunks or non-contiguous chunk indices")
    return manifest, dict(sorted(chunks.items())), dict(sorted(revisions.items()))


def stamps(paths):
    result = {}
    for path in paths:
        info = checked_file(path).stat()
        result[path.name] = (info.st_size, info.st_mtime_ns, info.st_ino)
    return result


def validate_matrices(snapshot, path):
    for key, n in (("Q", 13), ("R", 12), ("S", 12)):
        matrix = snapshot.get(key)
        if (
            not isinstance(matrix, list) or len(matrix) != n
            or any(not isinstance(row, list) or len(row) != n for row in matrix)
            or any(type(value) not in (int, float) or not math.isfinite(value)
                   for row in matrix for value in row)
        ):
            raise ValueError(f"{path.name}: {key} must be a finite {n}x{n} matrix")


def validate_capture(manifest_path, chunks, revisions, pid, run_number):
    manifest = load_json(manifest_path)
    require_fields(manifest, {"format": RUN_FORMAT, "complete": True, "control_pid": pid,
                              "run_id": run_number, "io_errors": 0}, manifest_path)
    if manifest["complete"] is not True:
        raise ValueError(f"{manifest_path.name}: the logger has not closed this run")
    for field in ("last_cycle", "diagnostic_dropped"):
        if not nonnegative_int(manifest.get(field)):
            raise ValueError(f"{manifest_path.name}: expected a nonnegative integer {field}")

    header, first_cycle, previous_cycle, previous_steady = None, None, -1, -math.inf
    row_count, first_steady, revision_first_seen = 0, None, {}
    for path in chunks.values():
        with path.open("r", encoding="utf-8", newline="") as stream:
            reader = csv.DictReader(stream, strict=True)
            names = reader.fieldnames or []
            if len(names) != len(set(names)) or not REQUIRED_COLUMNS.issubset(names):
                missing = sorted(REQUIRED_COLUMNS - set(names))
                raise ValueError(f"{path.name}: invalid CSV header (missing {missing})")
            if header is not None and header != names:
                raise ValueError(f"{path.name}: CSV schema differs from initial chunk")
            header = names
            start_count = row_count
            for row in reader:
                if None in row or any(value is None or value == "" for value in row.values()):
                    raise ValueError(f"{path.name}:{reader.line_num}: missing or extra CSV fields")
                if (int(row["run_id"]), int(row["use_sim_time"]), int(row["mode"])) != (run_number, 0, 1):
                    raise ValueError(f"{path.name}:{reader.line_num}: expected hardware key-5 samples")
                cycle, revision, effective = (int(row[key]) for key in
                                              ("cycle", "param_revision", "param_effective_cycle"))
                steady = float(row["steady_s"])
                if cycle <= previous_cycle or not math.isfinite(steady) or steady <= previous_steady:
                    raise ValueError(f"{path.name}:{reader.line_num}: non-increasing cycle or steady time")
                if revision < 0 or not 0 <= effective <= cycle:
                    raise ValueError(f"{path.name}:{reader.line_num}: invalid parameter revision/cycle")
                dropped = int(row["diagnostic_dropped"])
                if not 0 <= dropped <= manifest["diagnostic_dropped"]:
                    raise ValueError(f"{path.name}:{reader.line_num}: inconsistent diagnostic drop count")
                if first_cycle is None:
                    first_cycle, first_steady = cycle, steady
                if revision in revision_first_seen and revision_first_seen[revision][1] != effective:
                    raise ValueError(f"{path.name}:{reader.line_num}: revision effective cycle changed")
                revision_first_seen.setdefault(revision, (cycle, effective))
                previous_cycle, previous_steady = cycle, steady
                row_count += 1
            if row_count == start_count:
                raise ValueError(f"{path.name}: empty CSV chunk")

    last_cycle = manifest["last_cycle"]
    if not previous_cycle <= last_cycle <= previous_cycle + manifest["diagnostic_dropped"]:
        raise ValueError(f"{manifest_path.name}: CSV tail disagrees with the closed run")
    if set(revision_first_seen) != revisions.keys():
        raise ValueError("The CSV and runtime parameter revision files do not match")
    for revision, path in revisions.items():
        cycle, effective = revision_first_seen[revision]
        snapshot = load_json(path)
        require_fields(snapshot, {"format": SNAPSHOT_FORMAT, "control_pid": pid,
                                  "run_id": run_number, "applied_revision": revision,
                                  "effective_cycle": effective, "first_observed_cycle": cycle,
                                  "use_sim_time": 0}, path)
        validate_matrices(snapshot, path)
    return {
        "samples": row_count,
        "first_cycle": first_cycle,
        "last_captured_cycle": previous_cycle,
        "last_reported_cycle": last_cycle,
        "diagnostic_dropped": manifest["diagnostic_dropped"],
        "internal_missing_cycles": previous_cycle - first_cycle + 1 - row_count,
        "elapsed_steady_s": round(previous_steady - first_steady, 9),
        "parameter_revisions": sorted(revisions),
    }


def archive_file(path):
    result = {
        "source_name": path.name,
        "source_bytes": path.stat().st_size,
        "source_sha256": sha256_of(path),
    }
    archive = path
    if result["source_bytes"] > GITHUB_FILE_LIMIT:
        archive = path.with_name(f"{path.name}.gz")
        with path.open("rb") as original, archive.open("wb") as output:
            with gzip.GzipFile(filename="", mode="wb", fileobj=output, mtime=0) as compressed:
                shutil.copyfileobj(original, compressed)
        if archive.stat().st_size > GITHUB_FILE_LIMIT:
            raise ValueError(f"{path.name} exceeds the GitHub-safe file size even when compressed")
        path.unlink()
    result |= {"name": archive.name, "bytes": archive.stat().st_size, "sha256": sha256_of(archive)}
    return result


def same_files(first, second):
    if second.is_symlink() or not second.is_dir():
        return False

    def names_and_hashes(folder):
        return {path.name: sha256_of(checked_file(path)) for path in folder.iterdir()}

    return names_and_hashes(first) == names_and_hashes(second)


def collect_run(source, run_name, destination_root=TRIALS):
    matched = RUN_ID.fullmatch(run_name)
    if matched is None:
        raise ValueError("Use an exact suspending_run_<pid>_<timestamp>_run<N> identifier")
    pid, _, run_number = map(int, matched.groups())
    manifest_path, chunks, revisions = source_files(source, run_name)
    initial_manifest = load_json(manifest_path)
    if initial_manifest.get("complete") is not True:
        raise ValueError(f"{run_name}: run is still open or its end marker was lost")

    paths = [manifest_path, *chunks.values(), *revisions.values()]
    initial_stamps = stamps(paths)
    destination = destination_root / run_name
    destination_root.mkdir(parents=True, exist_ok=True)
    with TemporaryDirectory(prefix=".incoming-", dir=destination_root) as temporary:
        stage = Path(temporary) / run_name
        stage.mkdir()
        for path in paths:
            shutil.copyfile(path, stage / path.name)
        current_manifest, current_chunks, current_revisions = source_files(source, run_name)
        if initial_stamps != stamps([current_manifest, *current_chunks.values(), *current_revisions.values()]):
            raise ValueError("Source files changed during collection; wait for the logger to finish")

        stats = validate_capture(
            stage / manifest_path.name, {i: stage / path.name for i, path in chunks.items()},
            {i: stage / path.name for i, path in revisions.items()}, pid, run_number,
        )
        capture = {
            "format": "sysu219_ground_trial_archive_v1",
            "run": run_name,
            "reader_reference_revision": UPSTREAM_REVISION,
            "logger_format": RUN_FORMAT,
            "use_sim_time": False,
            **stats,
            "files": [archive_file(stage / path.name) for path in paths],
        }
        (stage / "capture_manifest.json").write_bytes(
            (json.dumps(capture, indent=2, ensure_ascii=False) + "\n").encode("utf-8")
        )
        if destination.exists():
            if same_files(stage, destination):
                return destination, stats, False
            raise ValueError(f"Existing archive differs and was preserved: {destination}")
        try:
            stage.rename(destination)
        except OSError:
            if same_files(stage, destination):
                return destination, stats, False
            raise
    return destination, stats, True


def list_runs(source):
    found = False
    for path in sorted(source.glob("suspending_run_*.json")):
        if RUN_ID.fullmatch(path.stem) is None:
            continue
        found = True
        try:
            info = load_json(path)
            status = "closed" if info.get("complete") is True else "open"
            first_snapshot = next(iter(sorted(source.glob(f"{path.stem}_rev*.json"))), None)
            if first_snapshot:
                sim = load_json(first_snapshot).get("use_sim_time")
                context = {0: "hardware", 1: "simulation"}.get(sim, "unknown")
            else:
                context = "no parameter snapshot yet"
            print(f"{path.stem}\t{status}\t{context}")
        except (OSError, ValueError) as exc:
            print(f"{path.stem}\tmanifest or snapshot unreadable: {exc}")
    if not found:
        print(f"No suspending run manifests in {source}")


def follow_runs(source, pid, since_us):
    """Archive only completed runs from the original controller that launched us."""
    handled = set()
    stopped_at = None

    def stop(_signum, _frame):
        nonlocal stopped_at
        if stopped_at is None:
            stopped_at = time.monotonic()

    signal.signal(signal.SIGINT, stop)
    signal.signal(signal.SIGTERM, stop)
    while stopped_at is None or time.monotonic() - stopped_at < 2.0:
        for path in sorted(source.glob(f"suspending_run_{pid}_*_run*.json")):
            run = RUN_ID.fullmatch(path.stem)
            if run is None or int(run.group(2)) < since_us or path.stem in handled:
                continue
            try:
                closed = load_json(path).get("complete") is True
            except (OSError, ValueError):
                continue  # The original background writer may be replacing the manifest.
            if not closed:
                continue
            handled.add(path.stem)
            try:
                folder, _, _ = collect_run(source, path.stem)
                print(f"[SUSPENDING_DEBUG] completed_dir={folder}", flush=True)
            except (OSError, ValueError, csv.Error) as exc:
                print(f"[SUSPENDING_DEBUG] 归档失败，原始日志仍在 {source}：{exc}", flush=True)
        try:
            os.kill(pid, 0)
        except ProcessLookupError:
            stop(None, None)
        except PermissionError:
            pass
        time.sleep(0.5)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--source", type=Path, default=Path("/tmp"),
                        help="Directory containing the original ROS 2 log files")
    action = parser.add_mutually_exclusive_group(required=True)
    action.add_argument("--list", action="store_true", help="List exact run IDs and status")
    action.add_argument("--run", help="Exact run ID printed by --list")
    action.add_argument("--follow-pid", type=int, help=argparse.SUPPRESS)
    parser.add_argument("--since-us", type=int, help=argparse.SUPPRESS)
    args = parser.parse_args()
    if args.follow_pid is not None and (args.follow_pid <= 0 or args.since_us is None or args.since_us <= 0):
        parser.error("--follow-pid and --since-us must be positive integers")
    try:
        if not args.source.is_dir():
            raise ValueError(f"Log directory does not exist: {args.source}")
        if args.list:
            list_runs(args.source)
        elif args.follow_pid is not None:
            follow_runs(args.source, args.follow_pid, args.since_us)
        else:
            path, stats, created = collect_run(args.source, args.run)
            print(f"{'Archived' if created else 'Already verified'} {stats['samples']} samples to {path}")
    except (OSError, ValueError, csv.Error) as exc:
        parser.exit(1, f"Collection failed: {exc}\n")


if __name__ == "__main__":
    main()
