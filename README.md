# deploy

Roban S17 deployment workspace with the StableSM CPU MuJoCo player.

## Supported scope

- **Verified:** standalone C++ StableSM policy + ONNX Runtime + CPU MuJoCo.
- Existing platform hardware, DDS, joystick and MCAP recording code is retained.
- **StableSM hardware execution is not enabled or verified.** Its controller still requires `LEJU_STABLE_SM_SIM_ONLY=1` and uses simulation-only direct joint torque (mode 3). Do not use that mode on a real robot.
- The unverified hardware adaptation draft is not included.

This is a fresh source snapshot of the upstream `dev` tree, including the local StableSM additions. Provenance is in `docs/source_snapshot.json`. Original third-party license and notice files are retained; this repository does not relicense those components.

## StableSM simulation

On Ubuntu, install the C++ and GUI dependencies:

```bash
sudo apt-get install build-essential cmake libeigen3-dev python3-venv python3-tk
python3 -m venv .venv
.venv/bin/pip install -r requirements-sim.txt
```

Provide an **external exported bundle** with this structure:

```text
bundle/
  actor.onnx
  actor.json
  reference/reference.json
  reference/dance1_subject2.npz
  simulation/model.mjb
```

The MJB must match the Python MuJoCo version (the verified bundle uses 3.16.0). ONNX models, checkpoints, reference motions and MJBs are deliberately not committed. The native ONNX Runtime libraries and headers required for compilation are included.

```bash
export LEJU_STABLE_SM_BUNDLE=/absolute/path/to/bundle
export LEJU_STABLE_SM_PYTHON="$PWD/.venv/bin/python"
bash scripts/run_stable_sm_sim2sim.sh --auto-start
```

The script builds the native policy binary and opens one CPU MuJoCo robot, the reference ghost, and joint position/velocity/torque curves. Camera interaction is free. Controls: `R` reset, Space pause, `G` reference, `P` policy, `H` default-pose PD, `T` zero torque, `V` toggle the Box-v15 joint torque-speed curves. The default is OFF; start with `--torque-speed on` to enable. Only the supplied leg/arm joint curves are applied; waist/ankle limits and parallel transmission are unchanged. Gamepad policy trigger is LB+X; LB+RB requests zero torque.

## Full platform compilation

On an appropriately provisioned Ubuntu development machine:

```bash
bash scripts/build_deploy.sh
```

This builds `run_rl_controller`, `leju-hardware`, `leju-mujoco-sim`, `lejusdk_recorder` and `leju-joystick`. The full build additionally needs Eigen, yaml-cpp, GLFW/OpenGL, ACL, libusb, ncurses and gflags development packages. The existing `docker/Dockerfile.sim` describes the build dependencies. VR/Drake and audio nodes are disabled by this deployment build entry. Existing platform launch scripts remain under `src/leju_launch/scripts/`; they do not automatically select the external StableSM actor.

## What was removed

No upstream Git history, old policy ONNX/checkpoints, dance music, packaged archives or other robot models are included. S17 assets and required x86_64/aarch64 SDK/runtime dependencies are retained. `docs/omitted_assets.json` lists the initially excluded inputs. Generated builds, model bundles, logs and validation outputs are ignored.

## Verification

See `docs/verification.md`. Compilation and the offline simulation startup were checked locally. No real robot was connected or commanded.
