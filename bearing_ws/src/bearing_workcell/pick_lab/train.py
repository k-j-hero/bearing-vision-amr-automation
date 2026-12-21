"""Collect Isaac Lab demonstrations, clone, fine-tune with PPO and compare held-out picks."""
import argparse
import copy
import csv
import json
import os
import platform
import time
import traceback
from collections import defaultdict
from datetime import datetime
from importlib.metadata import PackageNotFoundError, version
from pathlib import Path


SIZES = ("606ZZ", "607ZZ", "608ZZ")


def write_csv(path, records):
    if not records:
        return
    with path.open("w", encoding="utf-8", newline="") as handle:
        writer = csv.DictWriter(handle, fieldnames=list(records[0]), lineterminator="\n")
        writer.writeheader()
        writer.writerows(records)


def write_json(path, record):
    path.write_text(json.dumps(record, indent=2, ensure_ascii=False), encoding="utf-8")


def first_batch_episodes(env, policy, seed, name, capture=False, traces=None):
    """Evaluate exactly one trial per initial lane, ignoring any later auto-reset trials."""
    import torch
    from .policy import RING_XY, policy_state

    obs, _ = env.reset(seed=seed)
    initial_xy = obs["policy"][:, RING_XY].clone()
    count = env.num_envs
    active = torch.ones(count, dtype=torch.bool, device=env.device)
    measurements, samples = [], []
    with torch.no_grad():
        for step in range(1, env.max_episode_length + 3):
            state = policy_state(obs, initial_xy)
            action = env.expert_action() if policy is None else policy(state)
            if capture:
                samples.append(torch.cat((state, action), dim=-1))
            obs, _, term, trunc, info = env.step(action)
            measurements.append(torch.stack((term | trunc, trunc, info["success"], info["lift_m"],
                                             info["hold_s"], info["bilateral"], info["spec_id"],
                                             *info["offset_xy_m"].unbind(-1)), dim=-1))
            active &= ~(term | trunc)
            # Keep all telemetry on the simulator device and poll for early completion in blocks.
            if step % 16 == 0 and not active.any():
                break
    values = torch.stack(measurements).cpu().numpy()
    done, timeout, success, lift, hold, bilateral, sku_id, dx, dy = values.transpose(2, 0, 1)
    if not done.any(axis=0).all():
        raise RuntimeError("Environment did not terminate every first episode within its declared horizon")
    sample_tensor = torch.stack(samples).cpu() if capture else None
    records, demos, seen = [], [], set()
    for lane, last in enumerate(done.argmax(axis=0)):
        end = int(last) + 1
        won = bool(success[last, lane])
        sku = SIZES[int(sku_id[last, lane])]
        outcome = "lift_and_hold" if won else ("timeout" if timeout[last, lane] else "dropped")
        records.append(dict(policy=name, seed=seed, lane=lane, sku=sku,
                            initial_x_mm=1000 * float(dx[last, lane]), initial_y_mm=1000 * float(dy[last, lane]),
                            outcome=outcome, success=int(won), control_steps=end,
                            max_lift_mm=1000 * float(lift[:end, lane].max()), max_hold_s=float(hold[:end, lane].max()),
                            final_lift_mm=1000 * float(lift[last, lane]), final_bilateral=int(bilateral[last, lane])))
        if sample_tensor is not None and won:
            states, actions = sample_tensor[:end, lane].split((state.shape[-1], action.shape[-1]), dim=-1)
            demos.append((states.clone(), actions.clone(), seed, lane))
        if traces is not None and sku not in seen:
            seen.add(sku)
            for t in range(end):
                traces.append(dict(policy=name, seed=seed, lane=lane, sku=sku, step=t + 1,
                                   t_s=(t + 1) * env.step_dt, lift_mm=1000 * float(lift[t, lane]),
                                   hold_s=float(hold[t, lane]), bilateral=int(bilateral[t, lane]),
                                   terminal=int(t == last), success=int(success[t, lane])))
    return records, demos


def evaluate(env, policy, name, seeds, traces):
    rows = []
    for i, seed in enumerate(seeds):
        batch, _ = first_batch_episodes(env, policy, seed, name, traces=traces if i == 0 else None)
        rows.extend(batch)
        print(f"{name} seed={seed} held-out picks {sum(r['success'] for r in batch)}/{len(batch)}", flush=True)
    return rows


def summarize(records):
    groups = defaultdict(list)
    for r in records:
        groups[r["policy"], r["sku"]].append(r)
        groups[r["policy"], "all"].append(r)
    result = []
    for (name, sku), rows in groups.items():
        n, wins = len(rows), sum(r["success"] for r in rows)
        result.append(dict(policy=name, sku=sku, succeeded=wins, trials=n, success_fraction=wins/n,
                           mean_peak_lift_mm=sum(r["max_lift_mm"] for r in rows)/n,
                           mean_max_hold_s=sum(r["max_hold_s"] for r in rows)/n))
    return result


def assert_paired(baseline, candidate):
    def conditions(rows):
        return [(r["seed"], r["lane"], r["sku"], r["initial_x_mm"], r["initial_y_mm"]) for r in rows]
    if conditions(baseline) != conditions(candidate):
        raise RuntimeError("Evaluation conditions differed between methods: do not compare these rates")


def paired_effects(records):
    """Count transitions on the same cases. A negative difference remains visible."""
    comparisons = []
    pairs_to_compare = (("kinematic_expert", "bc"), ("kinematic_expert", "bc_plus_ppo"),
                        ("bc", "bc_plus_ppo"))
    for reference, candidate in pairs_to_compare:
        baseline = [r for r in records if r["policy"] == reference]
        rows = [r for r in records if r["policy"] == candidate]
        if not baseline or not rows:
            continue
        assert_paired(baseline, rows)
        for sku in (*SIZES, "all"):
            pairs = [(base["success"], other["success"]) for base, other in zip(baseline, rows)
                     if sku == "all" or base["sku"] == sku]
            if pairs:
                gain, loss = pairs.count((0, 1)), pairs.count((1, 0))
                comparisons.append(dict(reference=reference, candidate=candidate, sku=sku,
                                        trials=len(pairs), failed_to_success=gain, success_to_failed=loss,
                                        both_succeeded=pairs.count((1, 1)), both_failed=pairs.count((0, 0)),
                                        change_percentage_points=100*(gain-loss)/len(pairs)))
    return comparisons


def save_evaluation(out, records, traces):
    write_csv(out / "evaluation.csv", records)
    write_csv(out / "pick_traces.csv", traces)
    write_csv(out / "summary.csv", summarize(records))
    write_csv(out / "paired.csv", paired_effects(records))


def pipeline(env, args, out):
    import numpy as np
    import torch
    from .policy import PickPolicy, clone_policy, fine_tune

    seeds = [args.seed + 100_000 + i for i in range(args.eval_batches)]
    traces = []
    all_rows = evaluate(env, None, "kinematic_expert", seeds, traces)
    baseline = all_rows.copy()
    save_evaluation(out, all_rows, traces)
    if args.phase == "baseline":
        return
    if args.phase == "eval":
        for name, path in (("bc", args.bc_checkpoint), ("bc_plus_ppo", args.ppo_checkpoint)):
            model = PickPolicy().to(env.device)
            model.load_state_dict(torch.load(path, weights_only=True, map_location=env.device))
            rows = evaluate(env, model.eval(), name, seeds, traces)
            assert_paired(baseline, rows)
            all_rows.extend(rows)
        save_evaluation(out, all_rows, traces)
        return

    attempts, demos = [], []
    for i in range(args.demo_batches):
        batch, success = first_batch_episodes(env, None, args.seed + i, "kinematic_expert", capture=True)
        attempts.extend(batch)
        demos.extend(success)
        print(f"demo batch {i+1}: {len(success)}/{len(batch)} retained", flush=True)
    write_csv(out / "demo_attempts.csv", attempts)
    coverage = {s: sum(r["success"] for r in attempts if r["sku"] == s) for s in SIZES}
    write_json(out / "demonstration_counts.json", coverage)
    if not demos:
        raise RuntimeError("No successful expert demonstration. Baseline and demo_attempts are saved; fix contact first.")
    offsets = np.cumsum([0] + [len(s) for s, *_ in demos])
    states = torch.cat([d[0] for d in demos])
    actions = torch.cat([d[1] for d in demos])
    np.savez_compressed(out / "successful_demos.npz", state=states.numpy(), action=actions.numpy(),
                        offsets=offsets, seed=np.array([d[2] for d in demos]),
                        lane=np.array([d[3] for d in demos]))
    torch.manual_seed(args.seed)
    model = PickPolicy().to(env.device)
    history = clone_policy(model, states.to(env.device), actions.to(env.device), args.bc_epochs, args.seed)
    torch.save(model.state_dict(), out / "bc.pt")
    write_csv(out / "bc_training.csv", history)
    rows = evaluate(env, model.eval(), "bc", seeds, traces)
    assert_paired(baseline, rows)
    all_rows.extend(rows)
    save_evaluation(out, all_rows, traces)
    prior = copy.deepcopy(model).eval().requires_grad_(False)
    ppo_history = fine_tune(env, model.train(), prior, args.ppo_updates, args.rollout_steps, args.seed + 50_000)
    torch.save(model.state_dict(), out / "ppo.pt")
    write_csv(out / "ppo_training.csv", ppo_history)
    rows = evaluate(env, model.eval(), "bc_plus_ppo", seeds, traces)
    assert_paired(baseline, rows)
    all_rows.extend(rows)
    save_evaluation(out, all_rows, traces)


def main():
    from isaaclab.app import AppLauncher
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--phase", choices=("train", "baseline", "eval"), default="train")
    parser.add_argument("--spec", choices=(*SIZES, "mixed"), default="mixed")
    parser.add_argument("--seed", type=int, default=7321)
    parser.add_argument("--num-envs", type=int, default=12)
    parser.add_argument("--demo-batches", type=int, default=3)
    parser.add_argument("--bc-epochs", type=int, default=45)
    parser.add_argument("--ppo-updates", type=int, default=12)
    parser.add_argument("--rollout-steps", type=int, default=64)
    parser.add_argument("--eval-batches", type=int, default=2)
    parser.add_argument("--bc-checkpoint", type=Path)
    parser.add_argument("--ppo-checkpoint", type=Path)
    default = Path(__file__).resolve().parent / "runs" / datetime.now().strftime("%Y%m%d-%H%M%S-%f")
    parser.add_argument("--output", type=Path, default=default)
    AppLauncher.add_app_launcher_args(parser)
    args = parser.parse_args()
    if min(args.num_envs, args.demo_batches, args.bc_epochs, args.ppo_updates, args.rollout_steps,
           args.eval_batches) < 1 or args.seed < 0 or args.seed >= 2**31-200_000:
        parser.error("Use positive counts and a seed between 0 and 2^31 - 200000")
    if max(args.demo_batches, args.eval_batches) >= 50_000:
        parser.error("Seed ranges for demonstrations, PPO and evaluation must remain separate")
    if args.phase == "eval" and not all(p and p.is_file() for p in (args.bc_checkpoint, args.ppo_checkpoint)):
        parser.error("--phase eval requires both saved checkpoints")
    out = args.output.resolve()
    out.mkdir(parents=True, exist_ok=True)
    if any(out.iterdir()):
        parser.error("Choose an empty output directory to preserve existing runs")
    run = {k: (str(v) if isinstance(v, Path) else v) for k, v in vars(args).items()}
    import isaaclab
    import torch
    try:
        lab_version = version("isaaclab")
    except PackageNotFoundError:
        lab_version = (Path(isaaclab.__file__).resolve().parents[3] / "VERSION").read_text().strip()
    run.update(python=platform.python_version(), isaaclab=lab_version, torch=torch.__version__,
               backend="Isaac Lab / Isaac Sim PhysX", observation="simulated state, with initial XY remembered",
               scoring="first episode of each explicitly seeded lane; no place phase")
    write_json(out / "config.json", run)
    tic = time.monotonic()
    launcher = AppLauncher(args)
    sim_version_file = Path(os.environ.get("ISAAC_PATH", "")) / "VERSION"
    if sim_version_file.is_file():
        run["isaac_sim_build"] = sim_version_file.read_text().strip()
    run["gpu"] = torch.cuda.get_device_name(args.device) if str(args.device).startswith("cuda") else None
    write_json(out / "config.json", run)
    env = None
    exit_code = 1
    try:
        from .env import make_env
        env = make_env(num_envs=args.num_envs, device=args.device, seed=args.seed, spec=args.spec)
        pipeline(env, args, out)
        print(f"Results: {out} ({time.monotonic()-tic:.1f} s)", flush=True)
        exit_code = 0
    except BaseException:
        traceback.print_exc()
        raise
    finally:
        try:
            if env is not None:
                env.close()
        finally:
            launcher.app.close(exit_code=exit_code)


if __name__ == "__main__":
    main()
