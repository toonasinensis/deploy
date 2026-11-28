"""CPU MuJoCo + the platform C++ StableSM module, using pipes only (no DDS)."""

import argparse
from contextlib import nullcontext
import copy
import json
import multiprocessing as mp
import os
from pathlib import Path
import queue
import subprocess
import struct
import threading
import time

import mujoco as mj
import numpy as np


class Joystick:
    """Read Linux joystick events; LB+X engages, LB+RB has stop priority."""
    def __init__(self, path):
        self.fd = os.open(path, os.O_RDONLY | os.O_NONBLOCK) if Path(path).exists() else None
        self.buttons = {}

    def poll(self):
        engage = False
        if self.fd is None:
            return None
        while True:
            try:
                raw = os.read(self.fd, 8)
            except BlockingIOError:
                break
            except OSError:
                # An active controller losing its joystick should soft-stop.
                return "limp"
            if len(raw) != 8:
                return "limp"
            _, value, kind, number = struct.unpack("IhBB", raw)
            if kind & 1:
                previous = self.buttons.get(number, 0)
                self.buttons[number] = value
                if not kind & 0x80 and number == 2 and value and not previous and self.buttons.get(4):
                    engage = True
        if self.buttons.get(4) and self.buttons.get(5):
            return "limp"
        return "policy" if engage else None

    def close(self):
        if self.fd is not None:
            os.close(self.fd)


class NativePolicy:
    def __init__(self, binary, bundle, torque_speed_curves=None):
        self.process = subprocess.Popen(
            [str(binary), str(bundle)] + ([str(torque_speed_curves)] if torque_speed_curves else []), stdin=subprocess.PIPE,
            stdout=subprocess.PIPE, text=True, bufsize=1,
        )

    def call(self, **sample):
        self.process.stdin.write(json.dumps(sample) + "\n")
        self.process.stdin.flush()
        line = self.process.stdout.readline()
        if not line:
            raise RuntimeError(f"StableSM C++ stopped: {self.process.wait()}")
        return json.loads(line)

    def close(self):
        self.process.stdin.close()
        self.process.stdout.close()
        status = self.process.wait(timeout=10)
        if status:
            raise RuntimeError(f"StableSM C++ exit status {status}")


def launch_viewer(model, data, callback):
    # Join the native viewer before GLFW cleanup; launch_passive uses a daemon
    # thread, which raced process shutdown in the previous sim2sim player.
    import mujoco.viewer

    ready = queue.SimpleQueue()

    def render():
        try:
            mujoco.viewer._launch_internal(model, data, run_physics_thread=False,
                                          handle_return=ready, key_callback=callback)
        except Exception as error:
            ready.put(error)

    thread = threading.Thread(target=render, name="leju StableSM viewer")
    thread.start()
    viewer = ready.get()
    if isinstance(viewer, Exception):
        thread.join()
        raise viewer
    return viewer, thread


class Simulation:
    def __init__(self, config):
        self.bundle = Path(config["bundle"])
        self.meta = json.loads((self.bundle / "actor.json").read_text())
        if mj.__version__ != config["mujoco_version"]:
            raise RuntimeError("compiled model requires MuJoCo " + config["mujoco_version"])
        self.model = mj.MjModel.from_binary_path(str(self.bundle / "simulation/model.mjb"))
        self.data = mj.MjData(self.model)
        self.names = self.meta["joint_names"]
        joints = np.array([self.model.joint("robot/" + name).id for name in self.names])
        self.qids = self.model.jnt_qposadr[joints]
        self.vids = self.model.jnt_dofadr[joints]
        self.aids = np.array([np.flatnonzero(self.model.actuator_trnid[:, 0] == j).item()
                              for j in joints])
        self.base = self.model.body("robot/base_link").id
        self.gyro = self.model.sensor("robot/imu_ang_vel").adr[0]
        self.home = np.array(self.meta["default_joint_position_rad"])
        self.effort = np.array(self.meta["training_effort_limit_nm"])
        self.period = self.meta["control_period_s"]
        self.decimation = round(self.period / self.model.opt.timestep)
        assert abs(self.decimation * self.model.opt.timestep - self.period) < 1e-9
        np.testing.assert_allclose(self.model.dof_armature[self.vids], self.meta["training_armature"])
        np.testing.assert_allclose(self.model.actuator_gainprm[self.aids, 0], self.meta["training_kp"])
        np.testing.assert_allclose(-self.model.actuator_biasprm[self.aids, 2], self.meta["training_kd"])
        np.testing.assert_allclose(self.model.actuator_forcerange[self.aids, 1], self.effort)
        # Apply the same joint-space torque produced by StableSMController;
        # the direct torque executor must not add the MJCF's PD a second time.
        self.model.actuator_gainprm[self.aids, 0] = 1
        self.model.actuator_biasprm[self.aids] = 0
        self.model.actuator_forcerange[self.aids] = np.column_stack((-self.effort, self.effort))
        robot_geoms = self.model.body_rootid[self.model.geom_bodyid] == self.model.body_rootid[self.base]
        self.model.geom_friction[robot_geoms, 0] = config.get("body_friction", .8)
        self.model.geom_friction[~robot_geoms, 0] = config.get("ground_friction", .3)
        self.reference = dict(np.load(self.bundle / "reference/dance1_subject2.npz", allow_pickle=False))
        self.reference_frame = 0
        self.ghost_model = copy.deepcopy(self.model)
        self.ghost_model.geom_matid[:] = -1
        self.ghost_model.geom_rgba[:] = [.1, .65, 1., .35]
        self.ghost_data = mj.MjData(self.ghost_model)
        self.native = NativePolicy(config["binary"], self.bundle, config.get("torque_speed_curves"))
        self.torque_speed_enabled = False
        if config.get("torque_speed_enabled", False):
            self.set_torque_speed(True)
        self.reset(config.get("initial_pose", "supine"))

    def sensor(self):
        return dict(q=self.data.qpos[self.qids].tolist(), dq=self.data.qvel[self.vids].tolist(),
                    quat=self.data.xquat[self.base].tolist(),
                    gyro=self.data.sensordata[self.gyro:self.gyro + 3].tolist())

    def reset(self, pose):
        m, d = self.model, self.data
        mj.mj_resetData(m, d)
        d.qpos[:3] = [0, 0, 1]
        angle = {"default": 0., "supine": -np.pi / 2, "prone": np.pi / 2}[pose]
        d.qpos[3:7] = [np.cos(angle / 2), 0, np.sin(angle / 2), 0]
        d.qpos[self.qids] = self.home
        mj.mj_forward(m, d)
        # Rotated geometry bounds place the entire robot above the plane.
        geoms = np.array([g for g in range(m.ngeom) if m.body_rootid[m.geom_bodyid[g]] ==
                          m.body_rootid[self.base] and (m.geom_contype[g] or m.geom_conaffinity[g])])
        rotation = d.geom_xmat[geoms].reshape(-1, 3, 3)
        centers = d.geom_xpos[geoms] + np.einsum("nij,nj->ni", rotation, m.geom_aabb[geoms, :3])
        extents = np.einsum("nij,nj->ni", abs(rotation), m.geom_aabb[geoms, 3:])
        d.qpos[2] += .015 - np.min(centers[:, 2] - extents[:, 2])
        mj.mj_forward(m, d)
        self.reference_frame = 0
        self.reset_policy = True
        self.target = self.home.copy()
        self.mode = "hold"
        self.steps = 0

    def set_torque_speed(self, enabled):
        self.native.call(op="torque_speed", enabled=bool(enabled))
        self.torque_speed_enabled = bool(enabled)
        print(f"Torque-speed curves: {'ON' if enabled else 'OFF'} (leg/arm joint curves; waist/ankles unchanged)", flush=True)

    def engage(self):
        self.reset_policy = True
        self.reference_frame = 0
        self.mode = "policy"

    def step(self, on_substep=None):
        if self.mode == "policy":
            result = self.native.call(**self.sensor(), reset=self.reset_policy)
            self.reset_policy = False
            self.target = np.asarray(result["target"])
            self.reference_frame = result["frame"]
        else:
            result = None
        for _ in range(self.decimation):
            tau = (np.zeros(len(self.names)) if self.mode == "limp" else
                   self.native.call(**self.sensor(), op="torque", target=self.target.tolist())["torque"])
            self.data.ctrl[self.aids] = tau
            mj.mj_step(self.model, self.data)
            if not np.isfinite(self.data.qpos).all() or not np.isfinite(self.data.qvel).all():
                raise RuntimeError("non-finite MuJoCo state")
            if on_substep:
                on_substep()
        self.steps += 1
        return result

    def draw_reference(self, viewer):
        d, m, ref = self.ghost_data, self.ghost_model, self.reference
        frame = self.reference_frame
        d.qpos[:3] = ref["root_pos_w"][frame] + [0, 1.2, 0]
        d.qpos[3:7] = ref["root_quat_w"][frame]
        d.qpos[self.qids] = ref["joint_pos"][frame]
        mj.mj_forward(m, d)
        opt = mj.MjvOption()
        viewer.user_scn.ngeom = 0
        mj.mjv_addGeoms(m, d, opt, mj.MjvPerturb(), mj.mjtCatBit.mjCAT_DYNAMIC, viewer.user_scn)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--config", type=Path, required=True)
    parser.add_argument("--headless", action="store_true")
    parser.add_argument("--steps", type=int, default=1000)
    parser.add_argument("--auto-start", action="store_true")
    parser.add_argument("--initial-pose", choices=["supine", "prone", "default"])
    parser.add_argument("--no-curves", action="store_true")
    parser.add_argument("--torque-speed", choices=["off", "on"], default="off")
    parser.add_argument("--torque-speed-curves", type=Path)
    parser.add_argument("--no-joystick", action="store_true")
    parser.add_argument("--gui-seconds", type=float, help="Close the GUI after this wall time (UI check).")
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    config = json.loads(args.config.read_text())
    if args.torque_speed_curves:
        config["torque_speed_curves"] = str(args.torque_speed_curves.resolve())
    config["torque_speed_enabled"] = args.torque_speed == "on"
    if args.initial_pose:
        config["initial_pose"] = args.initial_pose
    args.output.mkdir(parents=True, exist_ok=True)
    sim = Simulation(config)
    joystick = Joystick("/dev/input/js0") if not args.headless and not args.no_joystick else None
    viewer, viewer_thread, curve_process, channel = None, None, None, None
    keys = queue.SimpleQueue()
    paused, reference = False, True
    try:
        if not args.headless:
            if not args.no_curves:
                from .joint_curves import show_curves
                context = mp.get_context("spawn")
                channel = context.Queue(maxsize=256)
                limits = sim.model.jnt_range[sim.model.dof_jntid[sim.vids]].copy()
                curve_process = context.Process(target=show_curves, args=(
                    channel, sim.names, limits, np.array(sim.meta["training_velocity_limit_rad_s"]),
                    sim.effort, str(args.output / "joint_telemetry.csv"), sim.meta["iteration"]))
                curve_process.start()
            viewer, viewer_thread = launch_viewer(sim.model, sim.data, keys.put)
            with viewer.lock():
                viewer.cam.lookat[:] = sim.data.xpos[sim.base] + [0, .55, .2]
                viewer.cam.distance, viewer.cam.azimuth, viewer.cam.elevation = 3, 135, -20
                viewer.opt.flags[mj.mjtVisFlag.mjVIS_PERTFORCE] = True
                viewer.opt.flags[mj.mjtVisFlag.mjVIS_PERTOBJ] = True
        if args.auto_start:
            sim.engage()
        print(f"Leju native StableSM | model_{sim.meta['iteration']} | CPU MuJoCo | "
              "P / LB+X policy, H default PD, T / LB+RB zero torque, R reset, Space pause, G reference, V torque-speed curves", flush=True)
        samples = []
        start = time.monotonic()
        wall_next = start
        while (sim.steps < args.steps if args.headless else viewer.is_running()):
            if args.gui_seconds and time.monotonic() - start >= args.gui_seconds:
                break
            joystick_op = joystick.poll() if joystick else None
            if joystick_op == "limp":
                sim.mode = "limp"
            elif joystick_op == "policy":
                sim.engage()
            while not keys.empty():
                key = keys.get()
                if key == 80:
                    sim.engage()
                elif key == 72:
                    sim.mode, sim.target = "hold", sim.home.copy()
                elif key == 84:
                    sim.mode = "limp"
                elif key == 82:
                    sim.reset(config.get("initial_pose", "supine"))
                elif key == 32:
                    paused = not paused
                elif key == 86:
                    sim.set_torque_speed(not sim.torque_speed_enabled)
                elif key == 71:
                    reference = not reference
                print(f"mode={sim.mode}, paused={paused}, ref_frame={sim.reference_frame}", flush=True)
                if channel is not None and curve_process.is_alive():
                    try:
                        channel.put_nowait(("reset", sim.mode))
                    except queue.Full:
                        pass
            if joystick_op == "limp":
                sim.mode = "limp"
            with viewer.lock() if viewer else nullcontext():
                if not paused:
                    def telemetry():
                        samples.append(np.concatenate(([sim.data.time], sim.data.qpos[sim.qids],
                            sim.data.qvel[sim.vids], sim.data.qfrc_actuator[sim.vids])))
                    sim.step(telemetry)
                if viewer:
                    if reference:
                        sim.draw_reference(viewer)
                    else:
                        viewer.user_scn.ngeom = 0
            if channel is not None and curve_process.is_alive() and samples:
                try:
                    channel.put_nowait(("samples", np.asarray(samples)))
                except queue.Full:
                    pass
            samples.clear()
            if viewer:
                viewer.set_texts((mj.mjtFont.mjFONT_NORMAL, mj.mjtGridPos.mjGRID_TOPLEFT,
                    f"v017S / model_{sim.meta['iteration']} | {sim.mode.upper()}\n"
                    "P / LB+X policy | H default PD | T / LB+RB zero torque\n"
                    f"R reset | Space pause | G reference | V T-N curves: {'ON' if sim.torque_speed_enabled else 'OFF'}\n"
                    f"Tracking: D1S2 / frame {sim.reference_frame} | local pipes / no DDS", ""))
                viewer.sync()
                wall_next += sim.period
                time.sleep(max(0, wall_next - time.monotonic()))
                if wall_next < time.monotonic() - sim.period:
                    wall_next = time.monotonic()
        report = {"iteration": sim.meta["iteration"], "steps": sim.steps, "finite_state": True,
                  "sim_seconds": sim.data.time, "wall_seconds": time.monotonic() - start,
                  "backend": "leju C++ StableSMPolicy + platform ONNXRuntimeModel",
                  "transport": "stdin/stdout pipes", "dds_entities_created": False,
                  "hardware_commands_published": 0}
        (args.output / "result.json").write_text(json.dumps(report, indent=2) + "\n")
        print(json.dumps(report), flush=True)
    finally:
        if viewer:
            viewer.close()
            viewer_thread.join(timeout=10)
        if curve_process:
            channel.put(("close", None))
            curve_process.join(timeout=5)
            if curve_process.is_alive():
                curve_process.terminate()
                curve_process.join()
        sim.native.close()
        if joystick:
            joystick.close()


if __name__ == "__main__":
    main()
