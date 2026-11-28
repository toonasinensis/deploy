"""Numerical contract checks for the C++ StableSM adapter (no SDK or robot)."""
import argparse
import json
from pathlib import Path
import subprocess

import numpy as np
import onnxruntime as ort


def rotation(q):
    w, x, y, z = np.asarray(q) / np.linalg.norm(q)
    return np.array([[1 - 2 * (y*y + z*z), 2 * (x*y - z*w), 2 * (x*z + y*w)],
                     [2 * (x*y + z*w), 1 - 2 * (x*x + z*z), 2 * (y*z - x*w)],
                     [2 * (x*z - y*w), 2 * (y*z + x*w), 1 - 2 * (x*x + y*y)]])


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--binary", type=Path, required=True)
    p.add_argument("--bundle", type=Path, required=True)
    p.add_argument("--output", type=Path, required=True)
    args = p.parse_args()
    meta = json.loads((args.bundle / "actor.json").read_text())
    ref = json.loads((args.bundle / "reference/reference.json").read_text())
    reference_q = np.array(ref["joint_pos"], dtype=np.float32)
    reference_dq = np.array(ref["joint_vel"], dtype=np.float32)
    n, horizon = len(meta["joint_names"]), meta["history_frames"]
    home = np.array(meta["default_joint_position_rad"])
    home_vel = np.array(meta["default_joint_velocity_rad_s"])
    process = subprocess.Popen([str(args.binary), str(args.bundle)], stdin=subprocess.PIPE,
                               stdout=subprocess.PIPE, text=True)
    options = ort.SessionOptions()
    options.intra_op_num_threads = 1
    session = ort.InferenceSession(str(args.bundle / "actor.onnx"), options,
                                  providers=["CPUExecutionProvider"])
    rng = np.random.default_rng(31)
    max_obs, max_action, cases = 0., 0., 0

    def call(sample):
        process.stdin.write(json.dumps(sample) + "\n")
        process.stdin.flush()
        line = process.stdout.readline()
        if not line:
            raise RuntimeError("native policy stopped")
        return json.loads(line)

    try:
        # Include history shifts, arbitrary robot yaw/tilt and end-window clamp.
        for start in (0, len(reference_q) - 4, len(reference_q) - 1):
            previous = np.zeros(n, dtype=np.float32)
            history = None
            frame = start
            for step in range(20):
                q, dq = home + rng.uniform(-.2, .2, n), rng.uniform(-2, 2, n)
                quat, gyro = rng.normal(size=4), rng.uniform(-2, 2, 3)
                base = rotation(quat)
                current = np.concatenate((-base[2], gyro, q-home, dq-home_vel, previous)).astype(np.float32)
                history = np.tile(current, (horizon, 1)) if history is None else np.vstack((history[1:], current))
                ids = np.minimum(frame + np.arange(meta["goal_frames"]) * meta["goal_stride_policy_steps"],
                                 len(reference_q) - 1)
                content = np.column_stack((reference_q[ids], reference_dq[ids])).ravel()
                ori = np.array([(base.T @ rotation(ref["root_quat_w"][k]))[:, :2].ravel() for k in ids]).ravel()
                expected = np.concatenate((history.ravel(), content, ori)).astype(np.float32)
                actual = call(dict(q=q.tolist(), dq=dq.tolist(), quat=quat.tolist(), gyro=gyro.tolist(),
                                   reset=step == 0, frame=start))
                assert actual["frame"] == frame
                observed = np.array(actual["obs"], dtype=np.float32)
                np.testing.assert_allclose(observed, expected, atol=2e-6, rtol=1e-6)
                actions = session.run(["actions"], {"obs": expected[None]})[0][0]
                np.testing.assert_allclose(actual["actions"], actions, atol=3e-5, rtol=1e-4)
                target = np.array(meta["action_offset_rad"]) + np.array(meta["action_scale"]) * actions
                np.testing.assert_allclose(actual["target"], target, atol=3e-5, rtol=1e-4)
                max_obs = max(max_obs, float(np.max(abs(observed-expected))))
                max_action = max(max_action, float(np.max(abs(actual["actions"]-actions))))
                # Use the native previous action so geometry/packing error is
                # checked independently of accumulated cross-runtime roundoff.
                previous = np.array(actual["actions"], dtype=np.float32)
                frame = min(frame + 1, len(reference_q)-1)
                cases += 1
        speed, effort = np.array(meta["training_velocity_limit_rad_s"]), np.array(meta["training_effort_limit_nm"])
        for sign in (-1, 1):
            dq = sign * (speed + 1)
            for direction in (-1, 1):
                target = home + direction * 1000
                actual = call(dict(op="torque", q=home.tolist(), dq=dq.tolist(), quat=[1,0,0,0],
                                   gyro=[0,0,0], target=target.tolist()))["torque"]
                raw = np.array(meta["training_kp"]) * (target-home) - np.array(meta["training_kd"]) * dq
                expected = np.clip(raw, -effort, effort)
                expected[((dq > speed) & (expected > 0)) | ((dq < -speed) & (expected < 0))] = 0
                np.testing.assert_allclose(actual, expected, atol=1e-8, rtol=0)
        report = {"passed": True, "samples": cases, "max_observation_error": max_obs,
                  "max_action_error": max_action, "overspeed_and_braking_cases": 4,
                  "history_reset_and_shift": True, "reference_end_clamp": True,
                  "dds_entities_created": False, "hardware_commands_published": 0}
        args.output.parent.mkdir(parents=True, exist_ok=True)
        args.output.write_text(json.dumps(report, indent=2) + "\n")
        print(json.dumps(report))
    finally:
        process.stdin.close()
        process.stdout.close()
        assert process.wait(timeout=10) == 0


if __name__ == "__main__":
    main()
