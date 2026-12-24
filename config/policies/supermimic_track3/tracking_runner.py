#!/usr/bin/env python3
"""Run the Pygmalion t1206 SuperMimic tracking policy. Needs only numpy and onnxruntime.

    pol = TrackingPolicy.from_files(".", "C02")
    pol.self_test()
    # move the motors to pol.start_pose, then:
    pol.reset(quat_wxyz)                      # hold phase: the robot stands in the first pose of the clip
    targets = pol.inference(gyro, quat_wxyz, joint_pos, joint_vel)   # every 20 ms
    pol.start()                               # the next inference() call starts the clip
    # after the last frame (pol.phase == "hold_end") the policy goes back to the first pose of the clip and holds it

Call inference() exactly one time in each 20 ms cycle.
"""

from __future__ import annotations

import argparse
import json
from pathlib import Path

import numpy as np

PASSIVE_COLUMNS = ("rod_A_u1", "rod_A_u2", "rod_B_u1", "rod_B_u2", "ankle_pitch_joint", "ankle_roll_joint")


def quat_to_mat(quat_wxyz) -> np.ndarray:
    """Rotation matrix (body to world) of a unit quaternion given as (w, x, y, z)."""
    w, x, y, z = np.asarray(quat_wxyz, dtype=np.float64) / np.linalg.norm(quat_wxyz)
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
        [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
        [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)],
    ])  # fmt: skip


def yaw_of(R: np.ndarray) -> float:
    """Heading angle of the body x axis."""
    return float(np.arctan2(R[1, 0], R[0, 0]))


def rot_z(angle: float) -> np.ndarray:
    c, s = np.cos(angle), np.sin(angle)
    return np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])


class LinkageTable:
    """Passive ankle-linkage joints of one leg from its two crank angles (bilinear table lookup)."""

    def __init__(self, path: Path):
        with np.load(path, allow_pickle=False) as data:
            self.grid = data["crank_grid"]
            self.table = {"R": data["R"], "L": data["L"]}
            self.valid = {"R": data["R_valid"], "L": data["L_valid"]}
        self.step = float(self.grid[1] - self.grid[0])

    def lookup(self, side: str, crank_a: float, crank_b: float) -> tuple[np.ndarray, np.ndarray, bool]:
        """Returns (6 passive angles, 6x2 derivative with respect to (crank_A, crank_B), inside the solved region)."""
        n = len(self.grid)
        ua = np.clip((crank_a - self.grid[0]) / self.step, 0.0, n - 1 - 1e-9)
        ub = np.clip((crank_b - self.grid[0]) / self.step, 0.0, n - 1 - 1e-9)
        ia, ib = int(ua), int(ub)
        ta, tb = ua - ia, ub - ib
        t = self.table[side]
        f00, f01, f10, f11 = t[ia, ib], t[ia, ib + 1], t[ia + 1, ib], t[ia + 1, ib + 1]
        value = (1 - ta) * (1 - tb) * f00 + (1 - ta) * tb * f01 + ta * (1 - tb) * f10 + ta * tb * f11
        d_da = ((1 - tb) * (f10 - f00) + tb * (f11 - f01)) / self.step
        d_db = ((1 - ta) * (f01 - f00) + ta * (f11 - f10)) / self.step
        inside = bool(self.valid[side][ia : ia + 2, ib : ib + 2].all())
        return value, np.stack((d_da, d_db), axis=1), inside


class TrackingPolicy:
    def __init__(self, contract: dict, onnx_path: Path, linkage: LinkageTable, motion: dict, motion_name: str,
                 clip_margin_deg: float | None = 0.0, end_hold: str = "first_pose"):
        import onnxruntime as ort

        self.contract = contract
        self.motion_name = motion_name
        options = ort.SessionOptions()
        options.intra_op_num_threads = 1
        self.session = ort.InferenceSession(str(onnx_path), sess_options=options, providers=["CPUExecutionProvider"])
        self.linkage = linkage
        self.joint_names = list(contract["joint_names_24"])
        self.motor_names = list(contract["motor_joint_names_12"])
        self.motor_idx = np.array(contract["motor_index_in_24"])
        self.default_q = np.array(contract["default_joint_pos_24"], dtype=np.float64)
        self.action_scale = float(contract["control"]["action_scale"])
        self.clip = np.array([contract["motors"][n]["target_clip_rad"] for n in self.motor_names])
        if clip_margin_deg is None:  # no clip: for simulation studies only
            self.clip = np.array([[-np.inf, np.inf]] * len(self.motor_names))
        else:  # keep the targets this far inside the limits
            self.clip = self.clip + np.radians(clip_margin_deg) * np.array([1.0, -1.0])
        self.hist_len = int(contract["observation"]["history"])
        self.goal_frames = int(contract["goal"]["frames"])
        self.goal_stride = int(contract["goal"]["stride_steps"])
        self._index = {n: i for i, n in enumerate(self.joint_names)}
        if list(motion["joint_names"]) != self.joint_names:
            raise ValueError("motion file joint order differs from the contract")
        self.ref_q = motion["joint_pos"].astype(np.float64)
        self.ref_qd = motion["joint_vel"].astype(np.float64)
        self.ref_p = motion["root_pos"].astype(np.float64)
        self.ref_R = motion["root_rot"].astype(np.float64)
        self.ref_v = motion["root_lin_vel_local"].astype(np.float64)
        self.ref_w = motion["root_ang_vel_local"].astype(np.float64)
        self.num_frames = len(self.ref_q)
        if end_hold not in ("last_pose", "first_pose"):
            raise ValueError("end_hold must be 'last_pose' or 'first_pose'")
        self.end_hold = end_hold
        self.phase = "not_reset"
        self.frame = 0
        self.outside_linkage_table = 0
        self.clipped_targets = 0
        self.last_raw_action = np.zeros(len(self.motor_names))
        self._hist = None
        self._yaw_offset = 0.0

    # ------------------------------------------------------------------ construction and checks
    @classmethod
    def from_files(cls, folder: str | Path, motion_name: str, clip_margin_deg: float | None = 0.0,
                   end_hold: str = "first_pose") -> "TrackingPolicy":
        folder = Path(folder)
        contract = json.loads((folder / "deploy_contract.json").read_text())
        if motion_name not in contract["motions"]:
            raise KeyError(f"unknown motion {motion_name!r}; choose from {sorted(contract['motions'])}")
        with np.load(folder / contract["motions"][motion_name]["file"], allow_pickle=False) as data:
            motion = {k: data[k] for k in data.files}
        return cls(contract, folder / contract["policy"]["onnx"], LinkageTable(folder / contract["linkage_table"]["file"]), motion, motion_name, clip_margin_deg, end_hold)

    def self_test(self, folder: str | Path = Path(__file__).resolve().parent, tolerance: float = 1e-4) -> float:
        """Compare the network with the 16 stored input/output pairs. Returns the largest difference."""
        with np.load(Path(folder) / "policy_selftest.npz") as data:
            worst = 0.0
            for obs_hist, goal, action in zip(data["obs_hist"], data["goal"], data["action"]):
                out = self.session.run(["action"], {"obs_hist": obs_hist[None], "goal": goal[None]})[0][0]
                worst = max(worst, float(np.abs(out - action).max()))
        if worst > tolerance:
            raise RuntimeError(f"self-test failed: network differs from the stored pairs by {worst:.3e}")
        return worst

    @property
    def start_pose(self) -> dict[str, float]:
        """Motor angles of the first frame of the clip. Move the robot to this pose before reset()."""
        return {n: float(self.ref_q[0, i]) for n, i in zip(self.motor_names, self.motor_idx)}

    @property
    def duration_s(self) -> float:
        return (self.num_frames - 1) * self.contract["control"]["dt_s"]

    @property
    def time_s(self) -> float:
        return self.frame * self.contract["control"]["dt_s"]

    # ------------------------------------------------------------------ phases
    def reset(self, quat_wxyz) -> None:
        """Start the hold phase. The present heading of the robot becomes the start heading of the clip."""
        self._yaw_offset = yaw_of(self.ref_R[0]) - yaw_of(quat_to_mat(quat_wxyz))
        self._hist = None
        self.last_raw_action = np.zeros(len(self.motor_names))
        self.frame = 0
        self.phase = "hold_start"
        self.outside_linkage_table = 0
        self.clipped_targets = 0

    def start(self) -> None:
        """The next inference() call plays frame 0 of the clip."""
        if self.phase != "hold_start":
            raise RuntimeError("call reset() before start()")
        self.phase = "play"
        self.frame = 0

    # ------------------------------------------------------------------ observation and goal
    def joint_state_24(self, joint_pos: dict[str, float], joint_vel: dict[str, float]) -> tuple[np.ndarray, np.ndarray]:
        """All 24 joint angles and speeds from the 12 motor values; the passive joints come from the linkage table."""
        q, qd = np.zeros(24), np.zeros(24)
        for name in self.motor_names:
            q[self._index[name]], qd[self._index[name]] = joint_pos[name], joint_vel[name]
        for side in ("R", "L"):
            a, b = self._index[f"{side}_crank_A_joint"], self._index[f"{side}_crank_B_joint"]
            value, jac, inside = self.linkage.lookup(side, q[a], q[b])
            self.outside_linkage_table += int(not inside)
            speed = jac @ np.array([qd[a], qd[b]])
            for k, column in enumerate(PASSIVE_COLUMNS):
                name = f"{side}_{column}"
                q[self._index[name]], qd[self._index[name]] = value[k], speed[k]
        return q, qd

    def observation(self, gyro, R: np.ndarray, q: np.ndarray, qd: np.ndarray) -> np.ndarray:
        gravity = -R[2, :]  # R^T (0, 0, -1)
        return np.concatenate((q - self.default_q, qd, np.asarray(gyro, dtype=np.float64), gravity, self.last_raw_action))

    def goal(self, frame: int, last_frame: int, R: np.ndarray) -> np.ndarray:
        """630 numbers: 10 future reference frames. Frames past ``last_frame`` repeat it with zero speed."""
        requested = frame + 1 + self.goal_stride * np.arange(self.goal_frames)
        future = np.minimum(requested, last_frame)
        recorded = (requested <= last_frame)[:, None]
        heading_t = rot_z(yaw_of(self.ref_R[frame])).T
        displacement = (self.ref_p[future] - self.ref_p[frame]) @ heading_t.T
        rel = np.einsum("ji,njk->nik", R, self.ref_R[future])  # R^T R_ref
        rel_6d = rel[:, :, :2].reshape(self.goal_frames, 6)
        parts = (
            self.ref_q[future], np.where(recorded, self.ref_qd[future], 0.0) * 0.1, displacement,
            np.where(recorded, self.ref_v[future], 0.0), np.where(recorded, self.ref_w[future], 0.0), rel_6d,
        )  # fmt: skip
        return np.concatenate(parts, axis=1).reshape(-1)

    def hold_goal(self, pose_q: np.ndarray, pose_R: np.ndarray, R: np.ndarray) -> np.ndarray:
        """Goal that asks for one fixed pose: the 10 future frames are this pose with zero speed."""
        rel_6d = (R.T @ pose_R)[:, :2].reshape(6)
        frame = np.concatenate((pose_q, np.zeros(24 + 9), rel_6d))
        return np.tile(frame, self.goal_frames)

    # ------------------------------------------------------------------ one control cycle
    def inference(self, gyro, quat_wxyz, joint_pos: dict[str, float], joint_vel: dict[str, float]) -> dict[str, float]:
        """Motor target angles [rad] for this 20 ms cycle.

        gyro: angular velocity of base_link in the body frame [rad/s].
        quat_wxyz: orientation of base_link in a z-up world frame, (w, x, y, z).
        joint_pos, joint_vel: the 12 motor joints by name [rad], [rad/s].
        """
        if self.phase == "not_reset":
            raise RuntimeError("call reset() first")
        R = rot_z(self._yaw_offset) @ quat_to_mat(quat_wxyz)
        q, qd = self.joint_state_24(joint_pos, joint_vel)
        obs = self.observation(gyro, R, q, qd)
        if self._hist is None:
            self._hist = np.repeat(obs[None], self.hist_len, axis=0)
        else:
            self._hist = np.concatenate((self._hist[1:], obs[None]), axis=0)
        last = self.num_frames - 1
        if self.phase == "hold_start":
            goal = self.hold_goal(self.ref_q[0], self.ref_R[0], R)
        elif self.phase == "hold_end" and self.end_hold == "first_pose":
            # the first pose of the clip, turned to the heading of the last frame
            turn = rot_z(yaw_of(self.ref_R[last]) - yaw_of(self.ref_R[0]))
            goal = self.hold_goal(self.ref_q[0], turn @ self.ref_R[0], R)
        else:
            goal = self.goal(self.frame, last, R)
        action = self.session.run(
            ["action"], {"obs_hist": self._hist[None].astype(np.float32), "goal": goal[None].astype(np.float32)}
        )[0][0].astype(np.float64)
        self.last_raw_action = action
        self.last_obs, self.last_goal, self.last_q24, self.last_qd24 = obs, goal, q, qd
        raw_target = self.default_q[self.motor_idx] + self.action_scale * action
        target = np.clip(raw_target, self.clip[:, 0], self.clip[:, 1])
        self.clipped_targets += int((target != raw_target).any())
        if self.phase == "play":
            self.frame += 1
            if self.frame >= last:
                self.frame, self.phase = last, "hold_end"
        return {n: float(t) for n, t in zip(self.motor_names, target)}


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--folder", type=Path, default=Path(__file__).resolve().parent)
    parser.add_argument("--self-test", action="store_true")
    args = parser.parse_args()
    contract = json.loads((args.folder / "deploy_contract.json").read_text())
    for name, info in contract["motions"].items():
        pol = TrackingPolicy.from_files(args.folder, name)
        worst = pol.self_test(args.folder) if args.self_test else float("nan")
        print(f"{name}: {info['source']}, {pol.num_frames} frames, {pol.duration_s:.2f} s, self-test max difference {worst:.3e}")


if __name__ == "__main__":
    main()
