# Push-T SCARA — teleop, recording and policy scripts

2-link SCARA, L1 = 150 mm shoulder→elbow, L2 = 150 mm elbow→pusher. One step_servo
per joint on one bus: shoulder = ID 1 (NEMA17 behind a 10:1 planetary, `Gear_Ratio`
= 1000), elbow = ID 2 (direct drive). Overhead camera (an iPhone through Camo in this
build), 8BitDo game controller.

Run everything in a Python env with LeRobot installed (this build used LeRobot at
commit 4d2361ef plus `feetech-servo-sdk` 1.0.0).

| File | What |
|---|---|
| `kinematics.py` | FK/IK, fixed elbow side (never flips), reach clamp, joint limits |
| `robot.py` | `ScaraArm` on LeRobot's FeetechMotorsBus; calibration; `command_xy()`; per-connect register setup |
| `calibrate.py` | straight-out zero + CCW direction per joint + firmware angle limits (`--step zero / dir / finish / check`) |
| `record.py` | gamepad teleop + LeRobot dataset (state/action = pusher x,y mm; overhead video). `--dry-run` = teleop only |
| `run_policy.py` | runs a trained ACT or Diffusion Policy checkpoint (local path or Hub repo) on the arm |
| `common.py` | ports, threaded camera, controller map, stick→table mapping |
| `teleop_bare.py` | minimal X/Y teleop or canned paths, no LeRobot or camera |
| `viz_arm.py`, `field.py` | live top-down view of the arm; reachable-workspace analysis |
| `analyze_dataset.py`, `analyze_runs.py` | dataset statistics; Push-T coverage scoring of policy-run videos |
| `motion_bench.py` | streams canned goal paths through the same path the policy uses |
| `sim_check.py`, `guard_check.py` | exercise the scripts against two simulated servos (`firmware/build/sim_pty`) |
| `ident.py`, `ident_fit.py`, `tune.py`, `tune_model.py` | single-joint plant identification and tuning workbench; see `firmware/IDENT_AND_DAMPER.md` |
| other `*.py` | single-joint bench tools (sweeps, step responses, enable checks) |

## Ports

Either both boards on one daisy-chained bus through a 3.3 V USB-TTL adapter
(`--port /dev/cu.usbserial-…`), or each board on its own USB-C, using its STS port
(`--port shoulder=/dev/cu.usbmodemXXXX3,elbow=/dev/cu.usbmodemYYYY3`).

## First time

1. Flash both boards; set IDs (`firmware/tools/sts_cli.py PORT setid 2 1` for the shoulder);
   set the shoulder gear ratio (`Gear_Ratio`, reg 37, = 1000 for 10:1).
2. `python calibrate.py --port … --step zero` with the arm straight out along +x, then
   `--step dir shoulder`, `--step dir elbow`, `--step finish`. Writes `scara_calibration.json`
   (the one in this repo is from this build; yours will differ).
3. `python calibrate.py --port … --step check` at the start of every session with the arm
   straight out. It should read about (300, 0). A shoulder off by ~36° means a lost motor turn.
4. `python record.py --port … --dry-run` to check teleop, then record with
   `--repo-id <you>/<dataset> --num-episodes N`.
5. Train with `training/train_dp_colab.ipynb` (or the ACT notebook), then
   `python run_policy.py --port … --policy-repo-id ToleranceStack/scara-pusht-diffusion`.
