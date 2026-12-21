"""Behavior cloning and PPO for the SO-101 joint-position pick task."""
import math

import torch
from torch import nn
from torch.distributions import Normal


# The environment exposes six positions, six velocities, local bearing xyz,
# relative TCP xyz, three SKU indicators, and normalized elapsed episode time.
RING_XY = slice(12, 14)
SKU = slice(18, 21)
TIME = 21
STATE_DIM = 24  # 22 observations plus remembered initial XY at pickup
ACTION_DIM = 6


def policy_state(observation, initial_xy):
    return torch.cat((observation["policy"], initial_xy), dim=-1)


class PickPolicy(nn.Module):
    """A demonstrated trajectory conditioned on initial pose, plus a learned state feedback."""

    def __init__(self, knots=25):
        super().__init__()
        self.register_buffer("reference", torch.zeros(3, knots, 4, ACTION_DIM))
        self.register_buffer("center", torch.zeros(STATE_DIM))
        self.register_buffer("scale", torch.ones(STATE_DIM))
        self.feedback = nn.Sequential(nn.Linear(STATE_DIM, 64), nn.Tanh(), nn.Linear(64, 64),
                                      nn.Tanh(), nn.Linear(64, ACTION_DIM))
        nn.init.zeros_(self.feedback[-1].weight)
        nn.init.zeros_(self.feedback[-1].bias)
        self.critic = nn.Sequential(nn.Linear(STATE_DIM, 64), nn.Tanh(), nn.Linear(64, 1))
        self.log_std = nn.Parameter(torch.full((ACTION_DIM,), math.log(.035)))

    @staticmethod
    def pose_features(states):
        # xy already uses the environment's dimensionless local-coordinate scale.
        x, y = states[:, -2:].unbind(-1)
        return torch.stack((torch.ones_like(x), x, y, x * y), -1)

    @torch.no_grad()
    def fit_reference(self, states, actions):
        """Fit a piecewise-linear trajectory by ridge least squares on successful demos only."""
        self.center.copy_(states.mean(0))
        self.scale.copy_(states.std(0, unbiased=False).clamp_min(.05))
        sku = states[:, SKU].argmax(-1)
        knots = self.reference.shape[1]
        t = states[:, TIME].clamp(0, 1) * (knots - 1)
        phase = t.unsqueeze(-1) - torch.arange(knots, device=t.device)
        weights = (1 - phase.abs()).clamp_min(0)
        features = (weights[:, :, None] * self.pose_features(states)[:, None]).flatten(1)
        for size in range(3):
            chosen = sku == size
            if not chosen.any():
                continue
            last = min(knots - 1, math.ceil(t[chosen].max().item()))
            # Unobserved hold time after the successful episode uses its last target.
            width = (last + 1) * 4
            xx = features[chosen, :width].double()
            yy = actions[chosen].double()
            ridge = torch.eye(width, device=xx.device, dtype=xx.dtype) * 1e-4
            coef = torch.linalg.solve(xx.T @ xx + ridge, xx.T @ yy)
            self.reference[size, :last + 1] = coef.view(last + 1, 4, ACTION_DIM).float()
            self.reference[size, last + 1:] = self.reference[size, last].clone()

    def normalized(self, states):
        return ((states - self.center) / self.scale).clamp(-8, 8)

    def location(self, states):
        sku = states[:, SKU].argmax(-1)
        t = states[:, TIME].clamp(0, 1) * (self.reference.shape[1] - 1)
        lo = t.long()
        hi = (lo + 1).clamp_max(self.reference.shape[1] - 1)
        frac = (t - lo)[:, None, None]
        coef = self.reference[sku, lo].lerp(self.reference[sku, hi], frac)
        guess = (coef * self.pose_features(states)[:, :, None]).sum(1)
        return torch.atanh(guess.clamp(-.995, .995)) + self.feedback(self.normalized(states))

    def forward(self, states):
        return self.location(states).tanh()

    def value(self, states):
        return self.critic(self.normalized(states)).squeeze(-1)

    def distribution(self, states):
        return Normal(self.location(states), self.log_std.clamp(-5.5, -1.3).exp())


def clone_policy(model, states, actions, epochs, seed):
    model.fit_reference(states, actions)
    opt = torch.optim.Adam(model.feedback.parameters(), lr=3e-4)
    generator = torch.Generator(device=states.device).manual_seed(seed)
    history = []
    for epoch in range(epochs):
        total = 0.
        order = torch.randperm(len(states), device=states.device, generator=generator)
        for idx in order.split(512):
            mse = (model(states[idx]) - actions[idx]).square().mean()
            opt.zero_grad()
            mse.backward()
            opt.step()
            total += float(mse.detach()) * len(idx)
        history.append({"epoch": epoch + 1, "training_action_mse": total / len(states)})
    return history


def fine_tune(env, model, prior, updates, horizon, seed):
    """On-policy PPO from BC; observed terminal and timeout transitions end finite pick tasks."""
    obs, _ = env.reset(seed=seed)
    xy = obs["policy"][:, RING_XY].clone()
    opt = torch.optim.Adam([
        {"params": [*model.feedback.parameters(), model.log_std], "lr": 5e-5},
        {"params": model.critic.parameters(), "lr": 4e-4},
    ])
    history = []
    for update in range(updates):
        rollout = []
        completed = succeeded = 0
        with torch.no_grad():
            for _ in range(horizon):
                state = policy_state(obs, xy)
                dist = model.distribution(state)
                latent = dist.sample()
                obs, reward, term, trunc, info = env.step(latent.tanh())
                done = term | trunc
                # PPO ratio for the stored latent normal samples is also the ratio after
                # tanh since both policies use the same invertible action transform.
                rollout.append((state, latent, dist.log_prob(latent).sum(-1), model.value(state),
                                reward.clone(), done.clone()))
                completed += int(done.sum())
                succeeded += int((done & info["success"]).sum())
                xy = torch.where(done[:, None], obs["policy"][:, RING_XY], xy)
            states, latents, old_logp, values, rewards, dones = map(torch.stack, zip(*rollout))
            next_value = model.value(policy_state(obs, xy))
            adv = torch.empty_like(rewards)
            gae = torch.zeros_like(next_value)
            for i in reversed(range(horizon)):
                keep = (~dones[i]).float()
                delta = rewards[i] + .99 * keep * next_value - values[i]
                gae = delta + .99 * .95 * keep * gae
                adv[i] = gae
                next_value = values[i]
            returns = (adv + values).flatten()
            adv = adv.flatten()
            adv = (adv - adv.mean()) / adv.std(unbiased=False).clamp_min(1e-6)
            states, latents = states.flatten(0, 1), latents.flatten(0, 1)
            old_logp = old_logp.flatten()
            target = prior(states)
        for _ in range(3):
            for idx in torch.randperm(len(states), device=states.device).split(256):
                dist = model.distribution(states[idx])
                ratio = (dist.log_prob(latents[idx]).sum(-1) - old_logp[idx]).clamp(-12, 12).exp()
                surrogate = torch.minimum(ratio * adv[idx], ratio.clamp(.8, 1.2) * adv[idx])
                value_loss = (model.value(states[idx]) - returns[idx]).square().mean()
                anchor = (dist.mean.tanh() - target[idx]).square().mean()
                loss = -surrogate.mean() + .5 * value_loss + .5 * anchor
                opt.zero_grad()
                loss.backward()
                nn.utils.clip_grad_norm_(model.parameters(), .5)
                opt.step()
        history.append({"update": update + 1, "transitions": rewards.numel(),
                        "episodes_finished": completed, "episodes_succeeded": succeeded,
                        "mean_step_reward": rewards.mean().item()})
        print(f"PPO {update+1}/{updates}: {rewards.numel()} transitions, "
              f"{succeeded}/{completed} completed training picks", flush=True)
    return history
