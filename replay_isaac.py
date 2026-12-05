"""Replay archived SYSU219 bench commands in fixed-base Isaac Lab simulations."""

import argparse
import csv
import hashlib
import json
from dataclasses import dataclass
from pathlib import Path

import numpy as np


ROOT = Path(__file__).resolve().parent
JOINTS = ("FL_hip", "FL_thigh", "FL_calf")
COMMAND_FIELDS = ("q_cmd", "dq_cmd", "tau_ff", "kp", "kd")
BASELINE_MS = (0.0, 4.0)


@dataclass(frozen=True)
class Segment:
    name: str
    split: str
    time: np.ndarray
    command: np.ndarray
    position: np.ndarray
    velocity: np.ndarray


def load_segments(path):
    rows = {}
    with path.open(newline="", encoding="utf-8-sig") as source:
        for row in csv.DictReader(source):
            name = row["segment_id"]
            if name not in rows:
                rows[name] = (row["split"], [])
            split, samples = rows[name]
            if row["split"] != split:
                raise ValueError(f"Segment {name} crosses data splits")
            samples.append(
                [float(row["time_s"])]
                + [float(row[f"{joint}_{key}"]) for joint in JOINTS for key in COMMAND_FIELDS]
                + [float(row[f"{joint}_q"]) for joint in JOINTS]
                + [float(row[f"{joint}_dq"]) for joint in JOINTS]
            )
    if not rows:
        raise ValueError("No fixed-base replay segments found")

    segments = {}
    for name, (split, samples) in rows.items():
        data = np.asarray(samples, dtype=np.float64)
        if len(data) < 2 or not np.isfinite(data).all():
            raise ValueError(f"Segment {name} has insufficient or invalid samples")
        if abs(data[0, 0]) > 1e-8 or np.any(np.diff(data[:, 0]) <= 0):
            raise ValueError(f"Segment {name} needs increasing segment-relative timestamps")
        segments[name] = Segment(
            name, split, data[:, 0], data[:, 1:16].reshape(-1, 3, 5), data[:, 16:19], data[:, 19:22]
        )
    return segments


def select_segments(segments, fit_names, holdout_names):
    fit = fit_names or [name for name in segments if name.startswith("combined_")]
    holdout = holdout_names or [name for name in segments if segments[name].split == "holdout"]
    chosen = []
    for partition, names in (("fit", fit), ("holdout", holdout)):
        if not names:
            raise ValueError(f"No {partition} segments are selected")
        if len(set(names)) != len(names):
            raise ValueError(f"Duplicate {partition} segments")
        for name in names:
            if name not in segments or segments[name].split != partition:
                raise ValueError(f"Expected {name!r} to be an existing {partition} segment")
            chosen.append(segments[name])
    return chosen


def sampled_candidates(count, delay_max_ms, response_max_ms, seed):
    from scipy.stats import qmc

    # Uniform coverage of these two bounded, continuous dimensions.
    sampler = qmc.Halton(d=2, scramble=True, seed=seed)
    candidates = qmc.scale(sampler.random(count), [0.0, 0.0], [delay_max_ms, response_max_ms])
    axis_choices = [(0.0, min(value, response_max_ms)) for value in (0.0, 2.0, 6.0, 8.0, 12.0)]
    anchor_response = min(BASELINE_MS[1], response_max_ms)
    axis_choices.extend((min(value, delay_max_ms), anchor_response) for value in (1.0, 2.0, 4.0))
    points = dict.fromkeys([BASELINE_MS, *axis_choices, *map(tuple, candidates)])
    return np.asarray(list(points), dtype=np.float64)


def replay_inputs(segments, candidates, physics_dt, duration_limit, warmup):
    max_time = max(segment.time[-1] for segment in segments)
    duration = min(max_time, duration_limit) if duration_limit else max_time
    grid = np.arange(int(np.floor(duration / physics_dt)) + 1, dtype=np.float64) * physics_dt
    targets, positions, velocities, masks = [], [], [], []
    for segment in segments:
        source = segment.time
        interval_end = np.clip(np.searchsorted(source, grid, side="left"), 1, len(source) - 1)
        interval = source[interval_end] - source[interval_end - 1]
        mask = (grid >= warmup) & (grid <= source[-1]) & (interval <= 0.008)
        if not mask.any():
            raise ValueError(f"Segment {segment.name} has no scored samples with the chosen duration")
        masks.append(mask)
        positions.append(np.stack([np.interp(grid, source, axis) for axis in segment.position.T], axis=-1))
        velocities.append(np.stack([np.interp(grid, source, axis) for axis in segment.velocity.T], axis=-1))
        command_time = grid[:-1, None] - candidates[None, :, 0] / 1000.0
        command_index = np.maximum(np.searchsorted(source, command_time, side="right") - 1, 0)
        targets.append(segment.command[command_index])
    return grid, np.concatenate(targets, axis=1), np.stack(positions), np.stack(velocities), np.stack(masks)


def import_fixed_base_asset(model, output_folder):
    # Use the installed URDF extension directly. Some Isaac Lab 5.1 builds
    # pin a different importer minor version than the bundled extension.
    import omni.kit.app
    import omni.kit.commands

    manager = omni.kit.app.get_app().get_extension_manager()
    if not manager.get_enabled_extension_id("isaacsim.asset.importer.urdf"):
        manager.set_extension_enabled_immediate("isaacsim.asset.importer.urdf", True)
    from isaacsim.asset.importer.urdf._urdf import UrdfJointTargetType

    ok, cfg = omni.kit.commands.execute("URDFCreateImportConfig")
    if not ok:
        raise RuntimeError("Isaac Sim could not initialize the installed URDF importer")
    cfg.set_distance_scale(1.0)
    cfg.set_make_default_prim(True)
    cfg.set_create_physics_scene(False)
    cfg.set_collision_from_visuals(False)
    cfg.set_self_collision(False)
    cfg.set_merge_fixed_joints(True)
    if hasattr(cfg, "set_merge_fixed_ignore_inertia"):
        cfg.set_merge_fixed_ignore_inertia(True)
    cfg.set_fix_base(True)
    ok, desc = omni.kit.commands.execute("URDFParseFile", urdf_path=str(model.resolve()), import_config=cfg)
    if not ok:
        raise RuntimeError(f"Isaac Sim could not parse {model}")
    for joint in desc.joints.values():
        joint.drive.set_target_type(UrdfJointTargetType.JOINT_DRIVE_NONE)
        joint.drive.set_strength(0.0)
        joint.drive.set_damping(0.0)
    cache = output_folder.resolve() / "_isaac_cache"
    cache.mkdir(parents=True, exist_ok=True)
    usd_path = cache / f"{model.stem}.usd"
    ok, _ = omni.kit.commands.execute(
        "URDFImportRobot", urdf_path=str(model.resolve()), urdf_robot=desc, import_config=cfg, dest_path=str(usd_path)
    )
    if not ok or not usd_path.is_file():
        raise RuntimeError(f"Isaac Sim did not generate {usd_path}")
    return str(usd_path)


def run_physics(args, segments, candidates, replay):
    import torch

    import isaaclab.sim as sim_utils
    from isaaclab.actuators import ImplicitActuatorCfg
    from isaaclab.assets import ArticulationCfg
    from isaaclab.scene import InteractiveScene, InteractiveSceneCfg
    from isaaclab.utils import configclass

    grid, targets, positions, velocities, masks = replay
    num_envs = len(segments) * len(candidates)
    sim = sim_utils.SimulationContext(sim_utils.SimulationCfg(dt=args.physics_dt, device=args.device))
    spawn = sim_utils.UsdFileCfg(
        usd_path=import_fixed_base_asset(args.model, args.output.parent),
        articulation_props=sim_utils.ArticulationRootPropertiesCfg(
            enabled_self_collisions=False, solver_position_iteration_count=4, solver_velocity_iteration_count=0
        ),
    )

    @configclass
    class FixedBaseSceneCfg(InteractiveSceneCfg):
        robot: ArticulationCfg = ArticulationCfg(
            prim_path="{ENV_REGEX_NS}/Robot",
            spawn=spawn,
            init_state=ArticulationCfg.InitialStateCfg(
                pos=(0.0, 0.0, 1.0), joint_pos={"FL_hip_joint": 0.0, "FL_thigh_joint": 0.51, "FL_calf_joint": -1.61}
            ),
            actuators={"effort": ImplicitActuatorCfg(
                joint_names_expr=["FL_.*_joint"], stiffness=0.0, damping=0.0, effort_limit_sim=100.0
            )},
        )

    scene = InteractiveScene(FixedBaseSceneCfg(num_envs=num_envs, env_spacing=2.0))
    sim.reset()
    robot = scene["robot"]
    joint_ids, names = robot.find_joints([f"{joint}_joint" for joint in JOINTS], preserve_order=True)
    if not robot.is_fixed_base or robot.num_joints != 3 or names != [f"{joint}_joint" for joint in JOINTS]:
        raise RuntimeError(f"Expected a fixed-base three-joint FL articulation, found {robot.joint_names}")
    print(f"Running {num_envs} PhysX articulations on {sim.device}, {len(grid)-1} steps each.", flush=True)

    def tensor(value):
        return torch.as_tensor(value, dtype=torch.float32, device=sim.device)

    command = tensor(targets)
    initial_q = tensor(np.repeat(positions[:, 0], len(candidates), axis=0))
    initial_dq = tensor(np.repeat(velocities[:, 0], len(candidates), axis=0))
    effort_limit = tensor([[100.0, 100.0, 100.0]])
    nominal_speed = tensor([[22.0, 22.0, 22.0]])
    response_s = np.tile(candidates[:, 1], len(segments)) / 1000.0
    alpha = np.ones_like(response_s)
    has_response = response_s > 0.0
    alpha[has_response] = -np.expm1(-args.physics_dt / response_s[has_response])
    alpha = tensor(alpha[:, None])
    robot.write_joint_state_to_sim(initial_q, initial_dq, joint_ids=joint_ids)
    scene.reset()

    q_history = torch.empty((len(grid), num_envs, 3), device=sim.device)
    dq_history = torch.empty_like(q_history)
    q_history[0] = initial_q
    dq_history[0] = initial_dq
    effort = torch.zeros_like(initial_q)
    for i in range(len(grid) - 1):
        q_ref, dq_ref, feedforward, kp, kd = command[i].unbind(dim=-1)
        q, dq = q_history[i], dq_history[i]
        request = feedforward + kp * (q_ref - q) + kd * (dq_ref - dq)
        high = torch.minimum(effort_limit, (2 * effort_limit * (1 - dq / nominal_speed)).clamp_min(0))
        low = -torch.minimum(effort_limit, (2 * effort_limit * (1 + dq / nominal_speed)).clamp_min(0))
        effort.add_(alpha * (torch.clamp(request, min=low, max=high) - effort))
        robot.set_joint_effort_target(effort, joint_ids=joint_ids)
        scene.write_data_to_sim()
        sim.step(render=False)
        scene.update(args.physics_dt)
        q_history[i + 1] = robot.data.joint_pos[:, joint_ids]
        dq_history[i + 1] = robot.data.joint_vel[:, joint_ids]
        if (i + 1) % 2500 == 0:
            print(f"  {grid[i+1]:.1f}/{grid[-1]:.1f} simulation seconds", flush=True)
    shape = (len(grid), len(segments), len(candidates), len(JOINTS))
    q_sim = q_history.reshape(shape).permute(1, 2, 0, 3).cpu().numpy()
    dq_sim = dq_history.reshape(shape).permute(1, 2, 0, 3).cpu().numpy()
    return q_sim, dq_sim


def summarize(args, segments, candidates, replay, simulation):
    grid, _, positions, velocities, masks = replay
    q_sim, dq_sim = simulation
    if not np.isfinite(q_sim).all() or not np.isfinite(dq_sim).all():
        raise RuntimeError("Simulator produced nonfinite joint motion")
    q_error = q_sim - positions[:, None]
    dq_error = dq_sim - velocities[:, None]
    metrics = {}
    for partition in ("fit", "holdout"):
        ids = [i for i, segment in enumerate(segments) if segment.split == partition]
        q_residuals = np.concatenate([q_error[i][:, masks[i], :] for i in ids], axis=1)
        dq_residuals = np.concatenate([dq_error[i][:, masks[i], :] for i in ids], axis=1)
        q_rmse = np.degrees(np.sqrt(np.mean(q_residuals**2, axis=1)))
        dq_rmse = np.sqrt(np.mean(dq_residuals**2, axis=1))
        metrics[partition] = (q_rmse, dq_rmse)
    score = np.mean(metrics["fit"][0] ** 2, axis=1)
    best = int(np.argmin(score))

    def report_candidate(i):
        delay, response = candidates[i]
        result = {"delay_ms": round(float(delay), 6), "torque_response_ms": round(float(response), 6)}
        for split, (position, velocity) in metrics.items():
            result[split] = {
                "joint_position_rmse_deg": position[i].tolist(),
                "joint_velocity_rmse_rad_s": velocity[i].tolist(),
                "position_rmse_all_deg": float(np.sqrt(np.mean(position[i] ** 2))),
            }
        return result

    baseline, fitted = report_candidate(0), report_candidate(best)
    return {
        "model": args.model.name,
        "model_sha256": hashlib.sha256(args.model.read_bytes()).hexdigest(),
        "data": args.data.name,
        "data_sha256": hashlib.sha256(args.data.read_bytes()).hexdigest(),
        "physics_dt_s": args.physics_dt,
        "warmup_s": args.warmup,
        "max_replayed_duration_s": float(grid[-1]),
        "joint_order": list(JOINTS),
        "selection": "Minimize squared position error over the fit segments only. Holdout rows never select parameters.",
        "search": {
            "strategy": "Scrambled Halton samples plus baseline, zero-delay response anchors, and short delay anchors.",
            "delay_max_ms": args.delay_max_ms,
            "response_max_ms": args.response_max_ms,
            "halton_count": args.candidates,
            "seed": args.seed,
            "evaluated_candidates_including_baseline": len(candidates),
        },
        "segments": [{"id": segment.name, "split": segment.split, "scored_steps": int(mask.sum())}
                     for segment, mask in zip(segments, masks)],
        "baseline": baseline,
        "fitted": fitted,
        "holdout_improved": fitted["holdout"]["position_rmse_all_deg"] < baseline["holdout"]["position_rmse_all_deg"],
        "candidates": [report_candidate(i) for i in range(len(candidates))],
    }


def main():
    from isaaclab.app import AppLauncher

    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--data", type=Path, default=ROOT / "data/fixed_base_reference.csv")
    parser.add_argument("--model", type=Path, default=ROOT / "model/fixed_base_fl.urdf")
    parser.add_argument("--output", type=Path, default=ROOT / "results/fixed_base_fit.json")
    parser.add_argument("--candidates", type=int, default=24, help="Number of continuous samples in addition to the baseline and axis anchors.")
    parser.add_argument("--delay-max-ms", type=float, default=16.0)
    parser.add_argument("--response-max-ms", type=float, default=12.0)
    parser.add_argument("--physics-dt", type=float, default=0.002)
    parser.add_argument("--warmup", type=float, default=0.5)
    parser.add_argument("--max-seconds", type=float)
    parser.add_argument("--fit-segments", nargs="+")
    parser.add_argument("--holdout-segments", nargs="+")
    parser.add_argument("--seed", type=int, default=219)
    AppLauncher.add_app_launcher_args(parser)
    args = parser.parse_args()
    if args.candidates < 1 or min(args.delay_max_ms, args.response_max_ms, args.physics_dt) <= 0:
        parser.error("Search counts, bounds and physics step must be positive")
    if args.warmup < 0 or (args.max_seconds is not None and args.max_seconds <= args.warmup):
        parser.error("Replay time must exceed the nonnegative warmup")
    segments = select_segments(load_segments(args.data), args.fit_segments, args.holdout_segments)
    candidates = sampled_candidates(args.candidates, args.delay_max_ms, args.response_max_ms, args.seed)
    args.output.parent.mkdir(parents=True, exist_ok=True)
    replay = replay_inputs(segments, candidates, args.physics_dt, args.max_seconds, args.warmup)
    launcher = AppLauncher(args)
    try:
        simulation = run_physics(args, segments, candidates, replay)
        report = summarize(args, segments, candidates, replay, simulation)
        args.output.write_text(json.dumps(report, indent=2) + "\n", encoding="utf-8")
        print(f"Report: {args.output.resolve()}", flush=True)
    except Exception:
        import traceback

        traceback.print_exc()
        raise
    finally:
        launcher.app.close(wait_for_replicator=False, skip_cleanup=True)


if __name__ == "__main__":
    main()
