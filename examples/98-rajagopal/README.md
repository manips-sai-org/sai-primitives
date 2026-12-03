# Rajagopal singularity tuning

Model-specific tuning and a reproducible headless controller for `Rajagopal2015.urdf`, using `robot->updateModel(true)` and `BOUNDED_CONDITION_NUMBER` throughout. The controller uses `MRegInv()`; SaiModel's default mass condition-number limit remains 10,000.

The implementation and all generated files stay in this directory. The original URDF and shared controller sources are unchanged. **Use the local controller build for these results:** copying the numeric thresholds alone into the stock handler does not reproduce the hierarchy correction and transition behavior described below.

## Task order and available motion

| Priority | Link | Requested task | Generic remaining rank |
| --- | --- | --- | --- |
| 1 | pelvis | 6D pose | 6 |
| 2 | torso | Orientation | 3 |
| 3 | calcn_r | 6D pose | 6 |
| 4 | calcn_l | 6D pose | 6 |
| 5 | hand_r | 6D pose | 6 |
| 6 | hand_l | 6D pose | 6 |
| 7 | tibia_r | Orientation | 0 |
| 8 | tibia_l | Orientation | 0 |
| 9 | ulna_r | Orientation | 1 |
| 10 | ulna_l | Orientation | 1 |

All targets use the link origin and world coordinates. Pelvis targets move during the dynamic checks. The ranks describe available motion after higher-priority tasks, not the instantaneous numerical rank: a genuine rank loss still activates singularity handling.

The heel tasks consume all six leg coordinates affecting each tibia. Tibia orientation errors therefore remain visible in `Hierarchy::tasks[i].error`, but these tasks produce no torque in this order. Each hand leaves one independent arm motion for the corresponding ulna orientation task. Treating the unavailable directions as Type 2 singularities creates permanent false detections. A final posture hold regulates the unused toe coordinates in the remaining nullspace.

## Settings

The source of truth is [`RajagopalSingularity.h`](RajagopalSingularity.h).

| Task | Neighborhood bound | Type 1 curvature tolerance | Type 2 speed |
| --- | ---: | ---: | ---: |
| pelvis | 0.005 | 0.020 | 0.50 |
| torso | 0.010 | 0.100 | 0.15 |
| calcn_r, calcn_l | 0.020 | 0.020 | 0.50 |
| hand_r, hand_l | 0.040 | 0.014 to 0.035 | 0.30 |
| ulna_r, ulna_l | 0.500 conditioning cutoff | Not classified as a multi-axis singularity | Not used |

The neighborhood bound applies to eigenvalues of `J_projected * MRegInv * J_projected.transpose()`, not to Jacobian singular values. The pelvis's smallest eigenvalue in the 300-posture scan is about 0.0134 despite a healthy Jacobian; the generic 0.05 bound incorrectly marks its translation modes as singular.

Shared settings:

- Type 1 approach/retraction joint-direction speeds: **0.35 / 0.60 rad/s**.
- Singularity damping gains: **20 / 20** for Type 1 / Type 2.
- Type 1 and Type 2 ramp factors: **2**; Type 1 alignment factor: **5**.
- Classification perturbation step: **1 degree**.
- Outer transition shell: **50% of the bound**, with cubic smoothstep interpolation between the regular task torque and singularity strategy. The regular inverse is evaluated only in this outer shell.
- Pose feedback: `kp = 80`, `kv = 20`, linear/angular velocity limits **0.12 m/s / 0.5 rad/s**.

Hand curvature tolerance changes smoothly with the corresponding elbow coordinate: 0.014 below 0.35 rad, 0.035 above 0.50 rad, and a cubic interpolation in between. The elbow fold has weaker curvature than the finite shoulder alignment neighborhood; a single fixed tolerance caused label changes during shoulder recovery. These values cover the tested isolated neighborhoods; simultaneous elbow/shoulder rank losses require additional validation.

The rank-one ulna controller fades its torque with `smoothstep(lambda / 0.5)` as its remaining direction loses conditioning. The stock rank-one handler otherwise bypasses neighborhood handling. The unused-joint posture servo uses a 0.3 rad/s velocity limit and damping 8.

## Local hierarchy correction

[`prepare_handler.py`](prepare_handler.py) prepares a copy of the current shared `SingularityHandler.cpp` in `build/`. It changes the classification joint directions from the SVD's `v` to normalized `N_prec * v`.

For a dynamically consistent projector, `N_prec` is generally not symmetric. The right vectors of `J * N_prec` lie in the row space of that projector and can contain motion forbidden by preceding tasks. Classification must perturb along admissible joint motion. Since `N_prec` is idempotent, `J * N_prec * N_prec * v = J * N_prec * v`; the projection preserves the task-motion direction before normalization. The raw geometric singular values remain unchanged. The finite-difference and admissibility checks in the validation harness verify this correction on the sampled hierarchy.

The patch script requires an exact source anchor and fails if it changes. Shared files are never rewritten. The example also supplies the generic remaining ranks explicitly and passes through tasks whose entire projected authority is below the handler's absolute tolerance, avoiding classification of numerical null directions.

## Reproduce

From the repository root, with the repository's existing SaiModel, SaiUrdfreader, Eigen, tinyxml2 and NLopt dependencies built:

```sh
cmake -S examples/98-rajagopal -B examples/98-rajagopal/build -DCMAKE_BUILD_TYPE=Release
cmake --build examples/98-rajagopal/build --target validate_rajagopal -j 4
```

This runs a 300-posture full-model scan, seven joint sweeps, 7,000 perturbed classification cases with seed 982018, and two entry/exit cycles for seven dynamic scenarios. Each scenario includes all ten tasks, moving pelvis targets, and the final posture hold. Individual commands:

```sh
examples/98-rajagopal/build/tune_rajagopal scan
examples/98-rajagopal/build/tune_rajagopal sweep
examples/98-rajagopal/build/tune_rajagopal validate 982018 1000
examples/98-rajagopal/build/tune_rajagopal simulate shoulder_l 2
```

To regenerate figures, run `plot_results.py` with a Python interpreter that has NumPy and Matplotlib. Its Matplotlib cache also stays inside this folder's build directory.

## Results and acceptance criteria

[`validation_summary.json`](validation_summary.json) records full-rate extrema, classification counts, and source hashes. Trajectory CSVs are sampled every 10 ms; torque changes and limit checks are measured every **1 ms**. See [`neighborhood_behavior.svg`](neighborhood_behavior.svg) and [`classification.svg`](classification.svg).

The independent 7,000-posture sample agrees with the expected isolated-family labels on **6,973 cases (99.61%)**. All 27 exceptions are weak-curvature elbow cases; the complete configurations are retained in [`classification_exceptions.csv`](classification_exceptions.csv). These are expected-family comparisons, not a proof of globally correct classification. Directional Hessian values agree with independent central differences to within **8.8e-12**; admissibility errors are below **3.3e-14**. The classification acceptance check requires at least 99% agreement, no missed neighborhoods, and finite-difference/admissibility errors below 1e-6; it does not silently require or claim perfect labels.

The dynamic checks require entry and exit on each cycle, an inactive neighborhood at the end, finite control outputs, no joint position/velocity limit violations, final position and orientation errors below 6 mm and 0.006 rad, and maximum generalized-effort change below 1 per 1 ms step. The tested knee/elbow scenarios exercise Type 1 approach and retraction; shoulder/lumbar scenarios exercise Type 2 alignment recovery. The intended fold postures are near knee angle 0.014 rad and elbow flexion 0.13 rad, reflecting this converted URDF's offsets.

These are **free-space, bias-compensated, regularized dynamics** checks: `ddq = MRegInv() * tau`, integrated semi-implicitly at 1 ms. They do not include ground contact, unactuated floating-base dynamics, actuator dynamics, or collisions. Joint limits are measured, not enforced by clamping or torque saturation. Shoulder target motions can exceed the chosen Cartesian speed cap, so transient tracking error includes deliberate speed limiting; final recovery is checked separately.

## Use the tuned hierarchy

Link against the local CMake target `rajagopal_controller`, include `RajagopalSingularity.h`, and use this order each control cycle:

```cpp
robot->setQ(q);
robot->setDq(dq);
robot->updateModel(true);
Rajagopal::Hierarchy controller(robot);  // construct once, outside the loop
auto goals = controller.targets();      // ten world-frame targets in the listed order

// Each cycle, after updating q, dq and updateModel(true):
controller.update();
Eigen::VectorXd tau = controller.torques(goals);
```

Update `goals[i].position` and `goals[i].orientation` to command motion; position is ignored for orientation-only tasks. The returned torque excludes gravity/Coriolis compensation. `Parameters::apply()` exposes the numeric handler settings, while `Hierarchy` adds the rank handling, scheduled hand tolerance, boundary blending, and posture hold needed for the reported behavior. A different contact model, task order, control-point offset, or mass regularization limit needs fresh validation.
