# Verification — 2026-11-28

- Standalone `stable_sm_offline`: Release compilation passed from this source snapshot.
- Portable `scripts/run_stable_sm_sim2sim.sh`: loaded the external action-rate -0.2 model_192000, input [1,1170], output [1,21], completed 10 policy steps (0.2 simulated seconds), finite simulation state. This is a startup check, not a policy performance evaluation.
- Full platform targets compiled in an isolated Ubuntu 20.04/GCC9 container: run_rl_controller, leju-hardware, leju-mujoco-sim, lejusdk_recorder, leju-joystick. The test container supplied libacl.so via its installed libacl.so.1; install libacl1-dev in a normal development environment.
- No DDS hardware chain or real robot was run. StableSM remains simulation-only.
- Test outputs and compiled artifacts are outside this Git repository.

## Optional joint torque-speed curves

Default OFF. `--torque-speed on` enables the supplied Box-v15 leg/arm curves; `V` switches live. Braking retains nominal peak torque. Waist/ankle and parallel transmission are unchanged. Breakpoint/interpolation, positive/negative speed, braking, endpoint and off/on/off checks passed. The original 60-sample observation/action parity and overspeed/braking tests still pass with curves OFF. A paired model_192000 supine rollout for 10 simulated seconds ended at base height 0.75674 m OFF / 0.75681 m ON; peak sampled joint torque 134.82 Nm OFF / 128 Nm ON. This single initial state is not a general performance conclusion.
