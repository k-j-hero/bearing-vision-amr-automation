"""SO-101 tabletop bearing pick for Isaac Lab 3.0 / Isaac Sim 6.0.

Import this module only after AppLauncher starts Kit. Robot and bearing positions
are simulator state; neither image perception nor a place policy is evaluated.
"""

from pathlib import Path
from tempfile import TemporaryDirectory

import torch
from isaaclab import sim
from isaaclab_physx.physics import PhysxCfg
from isaaclab.actuators import ImplicitActuatorCfg
from isaaclab.assets import Articulation, ArticulationCfg, RigidObject, RigidObjectCfg
from isaaclab.envs import DirectRLEnv, DirectRLEnvCfg
from isaaclab.envs.common import ViewerCfg
from isaaclab.scene import InteractiveSceneCfg
from isaaclab.sensors import ContactSensor, ContactSensorCfg
from isaaclab.utils import configclass
from isaaclab.utils.math import quat_apply

from . import arm

from .assets import (
    ACTION_HIGH,
    ACTION_LOW,
    BELT_Z,
    CLOSED,
    JITTER_M,
    OPEN,
    PICK_X,
    SPEC_NAMES,
    SPECS,
    expert_table,
    write_ring,
)


@configclass
class PickCfg(DirectRLEnvCfg):
    action_space = 6
    observation_space = 22
    state_space = 0
    episode_length_s = 4.0
    decimation = 10
    sim = sim.SimulationCfg(
        dt=0.002,
        render_interval=10,
        create_stage_in_memory=False,
        physics=PhysxCfg(
            bounce_threshold_velocity=0.05,
            friction_correlation_distance=0.0005,
            friction_offset_threshold=0.001,
        ),
        physics_material=sim.RigidBodyMaterialCfg(
            static_friction=0.65, dynamic_friction=0.65, restitution=0.0
        ),
    )
    scene = InteractiveSceneCfg(
        num_envs=12, env_spacing=0.7, replicate_physics=False, clone_in_fabric=False
    )
    viewer = ViewerCfg(
        eye=(0.42, -0.36, 0.27), lookat=(0.12, 0.0, 0.07), origin_type="env", env_index=0
    )
    spec = "mixed"


class BearingPickEnv(DirectRLEnv):
    cfg: PickCfg

    def __init__(self, cfg, render_mode=None):
        # Keep generated collision rings available for the lifetime of the stage.
        self._asset_dir = TemporaryDirectory(prefix="so101_pick_", ignore_cleanup_errors=True)
        super().__init__(cfg, render_mode)
        self.joints, _ = self.robot.find_joints(list(arm.JOINTS), preserve_order=True)
        self.hand = self.robot.find_bodies("gripper_link")[0][0]
        self.table = torch.as_tensor(expert_table(), device=self.device)
        self.low = torch.tensor(ACTION_LOW, device=self.device)
        self.high = torch.tensor(ACTION_HIGH, device=self.device)
        home = arm.joints_for_tcp(PICK_X, 0.0, BELT_Z + 0.037)
        self.home = torch.tensor([home[n] for n in arm.JOINTS], device=self.device)
        self.tcp_offset = torch.tensor(arm.TCP, device=self.device, dtype=torch.float).expand(
            self.num_envs, -1
        )
        # Initial root masses identify the actual imported shape even if USD path iteration order changes.
        nominal_mass = torch.tensor([v[3] for v in SPECS.values()], device=self.device)
        m = self.ring.data.body_mass.torch.to(self.device).reshape(self.num_envs)
        self.spec_id = (m[:, None] - nominal_mass).abs().argmin(dim=1)
        if (m - nominal_mass[self.spec_id]).abs().max().item() > 0.00003:
            raise RuntimeError("Imported ring masses disagree with fixture configuration")
        self.width = torch.tensor([v[2] for v in SPECS.values()], device=self.device)[self.spec_id]
        self.one_hot = torch.nn.functional.one_hot(self.spec_id, 3).float()
        self.xy = torch.zeros(self.num_envs, 2, device=self.device)
        self.waypoints = torch.empty(self.num_envs, 2, 6, device=self.device)
        self.hold_steps = torch.zeros(self.num_envs, dtype=torch.long, device=self.device)
        self.targets = self.home.repeat(self.num_envs, 1)
        self.bias = torch.tensor([arm.SERVO_GAINS[n][2] for n in arm.JOINTS], device=self.device)
        self.lift = torch.zeros_like(self.width)
        self.bilateral = torch.zeros_like(self.width, dtype=torch.bool)
        self.success = self.bilateral.clone()

    def _setup_scene(self):
        path = Path(self._asset_dir.name)
        gains = arm.SERVO_GAINS
        robot_cfg = ArticulationCfg(
            prim_path="/World/envs/env_.*/Robot",
            spawn=sim.UsdFileCfg(
                usd_path=str(arm.SOURCE / "so101.usda"),
                activate_contact_sensors=True,
                collision_props=sim.CollisionPropertiesCfg(contact_offset=0.0002, rest_offset=0.0),
                articulation_props=sim.ArticulationRootPropertiesCfg(
                    enabled_self_collisions=False,
                    solver_position_iteration_count=16,
                    solver_velocity_iteration_count=4,
                ),
            ),
            actuators={
                name: ImplicitActuatorCfg(
                    joint_names_expr=[name],
                    stiffness=kp,
                    damping=kd,
                    effort_limit_sim=0.24 if name == "gripper" else 2.0,
                    velocity_limit_sim=6.0,
                )
                for name, (kp, kd, _) in gains.items()
            },
        )
        self.robot = Articulation(robot_cfg)
        self.scene.articulations["robot"] = self.robot

        # A fixed belt section represents the stopped belt at pick time. No remote ground-plane USD.
        belt = sim.CuboidCfg(
            size=(0.09, 0.15, BELT_Z),
            collision_props=sim.CollisionPropertiesCfg(contact_offset=0.0002, rest_offset=0.0),
            visual_material=sim.PreviewSurfaceCfg(diffuse_color=(0.13, 0.20, 0.22)),
        )
        belt.func("/World/envs/env_.*/Belt", belt, translation=(PICK_X, 0.0, BELT_Z / 2))
        configs = []
        for model in SPEC_NAMES if self.cfg.spec == "mixed" else [self.cfg.spec]:
            file = path / (model + ".usda")
            write_ring(file, model)
            configs.append(
                sim.UsdFileCfg(
                    usd_path=str(file),
                    rigid_props=sim.RigidBodyPropertiesCfg(
                        solver_position_iteration_count=16,
                        solver_velocity_iteration_count=4,
                        max_depenetration_velocity=0.25,
                    ),
                )
            )
        count = self.cfg.scene.num_envs
        spawn = sim.MultiAssetSpawnerCfg(
            assets_cfg=[configs[i % len(configs)] for i in range(count)],
            spawn_paths=[f"/World/envs/env_{i}/Bearing" for i in range(count)],
            random_choice=False,
        )
        self.ring = RigidObject(
            RigidObjectCfg(
                prim_path="/World/envs/env_.*/Bearing",
                spawn=spawn,
                init_state=RigidObjectCfg.InitialStateCfg(pos=(PICK_X, 0.0, BELT_Z + 0.004)),
            )
        )
        self.scene.rigid_objects["bearing"] = self.ring
        self.contacts = []
        from pxr import PhysxSchema, Usd, UsdPhysics
        spawned = self.scene.stage.GetPrimAtPath("/World/envs/env_0/Robot")
        paths = {
            str(prim.GetName()): str(prim.GetPath()).replace("/env_0/", "/env_.*/")
            for prim in Usd.PrimRange(spawned) if prim.HasAPI(UsdPhysics.RigidBodyAPI)
        }
        for lane in range(self.cfg.scene.num_envs):
            for jaw in ("gripper_link", "moving_jaw_so101_v1_link"):
                prim = self.scene.stage.GetPrimAtPath(paths[jaw].replace("/env_.*/", f"/env_{lane}/"))
                PhysxSchema.PhysxContactReportAPI.Apply(prim).CreateThresholdAttr(0.0)
        for i, link in enumerate(("gripper_link", "moving_jaw_so101_v1_link")):
            sensor = ContactSensor(
                ContactSensorCfg(
                    prim_path=paths[link],
                    update_period=0.0,
                    filter_prim_paths_expr=["/World/envs/env_.*/Bearing"],
                    max_contact_data_count_per_prim=64,
                )
            )
            self.scene.sensors["jaw_" + str(i)] = sensor
            self.contacts.append(sensor)
        # replicate_physics=False creates the separate environment Xforms before spawning.
        self.scene.filter_collisions(global_prim_paths=[])
        light = sim.DomeLightCfg(intensity=1800.0)
        light.func("/World/Light", light)

    def _reset_idx(self, env_ids):
        super()._reset_idx(env_ids)
        ids = torch.as_tensor(env_ids, device=self.device, dtype=torch.long)
        xy = (torch.rand((len(ids), 2), device=self.device) * 2 - 1) * JITTER_M
        self.xy[ids] = xy
        frac = 0.5 + xy / (2 * JITTER_M)
        tx, ty = frac[:, 0, None, None], frac[:, 1, None, None]
        grid = self.table[self.spec_id[ids]]
        self.waypoints[ids] = (1 - tx) * ((1 - ty) * grid[:, :, 0, 0] + ty * grid[:, :, 0, 1]) + tx * (
            (1 - ty) * grid[:, :, 1, 0] + ty * grid[:, :, 1, 1]
        )
        root = self.ring.data.default_root_state.torch[ids].clone()
        root[:, :2] = xy
        root[:, 0] += PICK_X
        root[:, 2] = BELT_Z + self.width[ids] / 2 + 0.00008
        root[:, :3] += self.scene.env_origins[ids]
        self.ring.write_root_pose_to_sim_index(root_pose=root[:, :7], env_ids=ids)
        self.ring.write_root_velocity_to_sim_index(root_velocity=root[:, 7:], env_ids=ids)
        q = self.home.expand(len(ids), -1).contiguous()
        self.robot.write_joint_position_to_sim_index(position=q, joint_ids=self.joints, env_ids=ids)
        self.robot.write_joint_velocity_to_sim_index(velocity=torch.zeros_like(q), joint_ids=self.joints, env_ids=ids)
        self.robot.set_joint_position_target_index(target=q, joint_ids=self.joints, env_ids=ids)
        self.targets[ids] = q
        self.hold_steps[ids] = 0

    def expert_action(self):
        """IK approach, descent, closure, lift, then hold, with no object pose writes."""
        t = self.episode_length_buf.float()[:, None] * self.step_dt
        down, up = self.waypoints[:, 0], self.waypoints[:, 1]

        def ramp(start, duration):
            u = ((t - start) / duration).clamp(0, 1)
            return u * u * (3 - 2 * u)

        q = self.home + ramp(0.0, 0.40) * (up - self.home)
        q = q + (ramp(0.40, 0.82) - ramp(1.96, 0.94)) * (down - up)
        q[:, -1] = OPEN + ramp(1.22, 0.45).squeeze(1) * (CLOSED - OPEN)
        return (2 * (q - self.low) / (self.high - self.low) - 1).clamp(-1, 1)

    def _pre_physics_step(self, actions):
        self.targets = self.low + (actions.clamp(-1, 1) + 1) * 0.5 * (self.high - self.low)

    def _apply_action(self):
        self.robot.set_joint_position_target_index(target=self.targets, joint_ids=self.joints)
        self.robot.set_joint_effort_target_index(target=self.bias.expand_as(self.targets), joint_ids=self.joints)

    def _tcp(self):
        return self.robot.data.body_link_pos_w.torch[:, self.hand] + quat_apply(
            self.robot.data.body_link_quat_w.torch[:, self.hand], self.tcp_offset
        )

    def _get_observations(self):
        p = self.ring.data.root_pos_w.torch
        normalized_q = (
            2 * (self.robot.data.joint_pos.torch[:, self.joints] - self.low) / (self.high - self.low) - 1
        )
        relative = p - self.scene.env_origins
        reference = relative.new_tensor((PICK_X, 0.0, BELT_Z))
        return {
            "policy": torch.cat(
                (
                    normalized_q,
                    self.robot.data.joint_vel.torch[:, self.joints] / 4.0,
                    (relative - reference) * 40.0,
                    (self._tcp() - p) * 30.0,
                    self.one_hot,
                    self.episode_length_buf[:, None] / self.max_episode_length,
                ),
                dim=1,
            )
        }

    def _get_dones(self):
        p = self.ring.data.root_pos_w.torch - self.scene.env_origins
        self.lift = p[:, 2] - BELT_Z - self.width / 2
        contact = [
            sensor.data.force_matrix_w.torch.flatten(1, 2).norm(dim=-1).sum(dim=1) > 0.01
            for sensor in self.contacts
        ]
        self.bilateral = contact[0] & contact[1]
        stable = self.ring.data.root_lin_vel_w.torch.norm(dim=-1) < 0.025
        holding = (self.lift >= 0.020) & self.bilateral & stable
        self.hold_steps = torch.where(holding, self.hold_steps + 1, 0)
        self.success = self.hold_steps >= round(0.30 / self.step_dt)
        dropped = (self.lift < -0.012) | ((p[:, :2] - p.new_tensor((PICK_X, 0.0))).norm(dim=-1) > 0.07)
        # DirectRLEnv resets turned-over lanes before returning. Snapshot the terminal transition first.
        self.extras.update(
            success=self.success.clone(),
            lift_m=self.lift.clone(),
            hold_s=self.hold_steps * self.step_dt,
            bilateral=self.bilateral.clone(),
            spec_id=self.spec_id.clone(),
            offset_xy_m=self.xy.clone(),
            dropped=dropped.clone(),
        )
        return self.success | dropped, self.episode_length_buf >= self.max_episode_length

    def _get_rewards(self):
        distance = (self._tcp() - self.ring.data.root_pos_w.torch).norm(dim=-1)
        progress = self.lift.clamp(0.0, 0.034) / 0.034
        return (
            self.step_dt
            * (
                0.15 * torch.exp(-distance / 0.02)
                + 0.4 * self.bilateral.float()
                + progress * self.bilateral.float()
            )
            + 8 * self.success.float()
            - self.extras["dropped"].float()
        )

    def close(self):
        try:
            super().close()
        finally:
            self._asset_dir.cleanup()


def make_env(num_envs=12, device="cuda:0", seed=0, spec="mixed"):
    """Create after AppLauncher. Explicit reset(seed=...) reproduces initial offsets for a paired trial."""
    if spec not in (*SPEC_NAMES, "mixed") or num_envs < 1:
        raise ValueError(f"Use a positive environment count and spec in {(*SPEC_NAMES, 'mixed')}")
    if spec == "mixed" and num_envs % len(SPEC_NAMES):
        raise ValueError("Mixed-spec evaluations require equal-sized groups (num_envs divisible by three).")
    cfg = PickCfg()
    cfg.scene.num_envs = num_envs
    cfg.sim.device = device
    cfg.seed = seed
    cfg.spec = spec
    return BearingPickEnv(cfg)
