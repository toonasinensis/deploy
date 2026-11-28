# Verification — 2026-11-28

- Standalone `stable_sm_offline`: Release compilation passed from this source snapshot.
- Portable `scripts/run_stable_sm_sim2sim.sh`: loaded the external action-rate -0.2 model_192000, input [1,1170], output [1,21], completed 10 policy steps (0.2 simulated seconds), finite simulation state. This is a startup check, not a policy performance evaluation.
- Full platform targets compiled in an isolated Ubuntu 20.04/GCC9 container: run_rl_controller, leju-hardware, leju-mujoco-sim, lejusdk_recorder, leju-joystick. The test container supplied libacl.so via its installed libacl.so.1; install libacl1-dev in a normal development environment.
- No DDS hardware chain or real robot was run. StableSM remains simulation-only.
- Test outputs and compiled artifacts are outside this Git repository.
