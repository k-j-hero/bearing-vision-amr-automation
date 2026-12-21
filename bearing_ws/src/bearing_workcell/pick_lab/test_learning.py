"""CPU regression tests for data boundaries, paired comparisons and training software."""
from pathlib import Path
from tempfile import TemporaryDirectory
from types import SimpleNamespace
import csv
import unittest

import numpy as np
import torch

from .train import assert_paired, first_batch_episodes, pipeline


class ShortAutoReset:
    """Three software-only test lanes with deliberately different episode lengths."""

    max_episode_length = 4
    step_dt = .02
    device = "cpu"
    num_envs = 3

    def observation(self):
        state = torch.zeros(3, 22)
        state[:, 12:14] = self.xy * 40
        state[:, 18:21] = torch.eye(3)
        state[:, 21] = self.steps / self.max_episode_length
        return {"policy": state}

    def reset(self, seed):
        rng = torch.Generator().manual_seed(seed)
        self.xy = torch.rand(3, 2, generator=rng) * .005
        self.steps = torch.zeros(3, dtype=torch.long)
        return self.observation(), {}

    def expert_action(self):
        return self.steps[:, None].expand(-1, 6).float() * .1

    def step(self, action):
        self.steps += 1
        success = self.steps == torch.tensor([2, 99, 3])
        timeout = self.steps >= 4
        done = success | timeout
        info = {"success": success, "lift_m": self.steps * .005, "hold_s": self.steps * .02,
                "bilateral": success, "spec_id": torch.arange(3), "offset_xy_m": self.xy.clone()}
        reward = -((action - .1)**2).sum(-1)
        self.steps[done] = 0
        self.xy[done] += .001
        return self.observation(), reward, success, timeout, info


class TestLearning(unittest.TestCase):
    def test_successes_trim_at_first_done_and_failures_logged(self):
        traces = []
        records, demos = first_batch_episodes(ShortAutoReset(), None, 17, "test", capture=True, traces=traces)
        self.assertEqual([r["control_steps"] for r in records], [2, 4, 3])
        self.assertEqual([len(state) for state, *_ in demos], [2, 3])
        self.assertEqual([r["outcome"] for r in records], ["lift_and_hold", "timeout", "lift_and_hold"])
        for record in records:
            frames = [r for r in traces if r["lane"] == record["lane"]]
            end = record["control_steps"]
            self.assertEqual([r["step"] for r in frames], list(range(1, end + 1)))
            self.assertEqual([r["terminal"] for r in frames], [0] * (end - 1) + [1])
            self.assertAlmostEqual(frames[-1]["t_s"], end * ShortAutoReset.step_dt)
            self.assertEqual(frames[-1]["lift_mm"], record["final_lift_mm"])
            self.assertEqual(frames[-1]["success"], record["success"])
        recheck, _ = first_batch_episodes(ShortAutoReset(), None, 17, "test")
        assert_paired(records, recheck)
        recheck[0]["initial_x_mm"] += .01
        with self.assertRaises(RuntimeError):
            assert_paired(records, recheck)

    def test_train_and_load_without_kit(self):
        args = SimpleNamespace(seed=1, phase="train", demo_batches=2, bc_epochs=2, ppo_updates=1,
                               rollout_steps=3, eval_batches=2)
        with TemporaryDirectory() as temp:
            out = Path(temp)
            pipeline(ShortAutoReset(), args, out)
            with np.load(out / "successful_demos.npz") as data:
                self.assertEqual(data["offsets"].tolist(), [0, 2, 5, 7, 10])
            with (out / "evaluation.csv").open(encoding="utf-8") as handle:
                self.assertEqual(len(list(csv.DictReader(handle))), 18)
            with (out / "pick_traces.csv").open(encoding="utf-8") as handle:
                traces = list(csv.DictReader(handle))
                self.assertEqual({r["seed"] for r in traces}, {"100001"})
                self.assertEqual({r["policy"] for r in traces}, {"kinematic_expert", "bc", "bc_plus_ppo"})
                self.assertEqual(len(traces), 3 * (2 + 4 + 3))
            with (out / "paired.csv").open(encoding="utf-8") as handle:
                ppo_vs_bc = next(row for row in csv.DictReader(handle)
                                 if row["reference"] == "bc" and row["sku"] == "all")
                self.assertEqual(ppo_vs_bc["candidate"], "bc_plus_ppo")
                self.assertEqual((ppo_vs_bc["both_succeeded"], ppo_vs_bc["both_failed"]), ("4", "2"))
            args.phase = "eval"
            args.bc_checkpoint, args.ppo_checkpoint = out / "bc.pt", out / "ppo.pt"
            pipeline(ShortAutoReset(), args, out)

    def test_pick_trace_uses_first_lane_for_each_sku(self):
        class RepeatedSpec(ShortAutoReset):
            def step(self, action):
                obs, reward, term, trunc, info = super().step(action)
                info["spec_id"] = torch.tensor([0, 0, 1])
                return obs, reward, term, trunc, info

        traces = []
        rows, _ = first_batch_episodes(RepeatedSpec(), None, 21, "test", traces=traces)
        self.assertEqual([r["lane"] for r in rows], [0, 1, 2])
        self.assertEqual({r["lane"] for r in traces}, {0, 2})


if __name__ == "__main__":
    unittest.main()
