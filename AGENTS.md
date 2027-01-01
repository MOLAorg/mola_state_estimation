# AGENTS.md - mola_state_estimation

> **Maintaining this file.** Describe WHAT exists: components, behavior,
> parameters, conventions. Do not add why/history: no changelog entries, bug
> stories, "was fixed" notes, dataset anecdotes or measurements. Those belong
> in commit messages and code comments. Edit the relevant entry in place, keep
> each entry to a few lines, and keep the whole file under ~300 lines. If
> something needs a paragraph, document it in the code and point to it here.

## Overview

State estimation and sensor fusion for [MOLA](https://docs.mola-slam.org/latest/):
fuses pose, wheel odometry, IMU, GNSS and twist measurements into a vehicle's
pose, velocity and orientation over time. Also provides offline
georeferencing of keyframe-based maps.

Rules: keep this file in sync with code changes. American spelling. No en/em
dashes. Don't sign commits as an AI agent. Run clang-format-14 before
committing. License: GNU GPL v3 (commercial options available upon request).

## Repository layout

```
mola_state_estimation/            <- ROS 2 metapackage (dependency grouping only)
mola_state_estimation_simple/     <- Lightweight constant-velocity estimator
mola_state_estimation_smoother/   <- iSAM2 sliding-window factor-graph smoother
mola_gtsam_factors/               <- Reusable custom GTSAM factors
mola_georeferencing/              <- Offline georeferencing of SimpleMaps
docs/                             <- Sphinx/RST documentation
scripts/                          <- clang-format helpers, status table generator
```

## 1. `mola_state_estimation_simple`

Constant-velocity kinematic estimator with velocity extrapolation.

| Item | Path |
|------|------|
| Main class | `include/mola_state_estimation_simple/StateEstimationSimple.h` |
| Parameters | `include/mola_state_estimation_simple/Parameters.h` |
| Implementation | `src/StateEstimationSimple.cpp` |
| Test | `tests/test-state-estimation-simple.cpp` |

- Inherits `mola::NavStateFilter`. Ignores `frame_id`.
- Fuses pose, wheel odometry, IMU and twist. GNSS is optional
  (`gnss_enabled`, default false): low-sigma fixes nudge the pose anchor once
  a geo-reference is set via `set_geo_reference()`.
- IMU and odometry readings are buffered and fused in timestamp order up to
  the time of interest of each call (`fuse_pending_imu_up_to()`,
  `fuse_pending_odometry_up_to()`), so results depend on measurement
  timestamps, not on delivery order.
- Velocity is low-pass filtered (`velocity_filter_enabled`, default true).
- `imu_propagation` (default false): accelerometer units from `imu_accel_scale`
  (0 = automatic: units of g if the mean norm of the valid readings over their
  first 0.5 s is below 3; kept across resets, like `imu_history`).
  `imu_propagation_sigma_position` (0 = `sigma_relative_pose_linear`) replaces that
  noise only in the inertial velocity and in the floor of propagated predictions.
- `fuse_pose_deferred()`: the reading is fused by the next call that reads or
  changes the estimate (`apply_deferred_pose()` at the top of every public
  method except `fuse_imu()`), which waits for the covariance outside
  `state_mtx_` and fuses only a reading whose covariance is ready. Readings are
  fused in call order: a second `fuse_pose_deferred()` waits for an earlier
  pending covariance. Internal paths that already hold the lock use the
  `*_locked()` bodies (e.g. GNSS in `onNewObservation()`).
- `initial_twist` (+ `initial_twist_sigma_lin`/`_ang`) seeds the twist on
  `initialize()`/`reset()`; a source's first pose does not clear it.
  `loadFrom()` rejects non-positive sigmas when `initial_twist` is non-zero.
- Prior covariance returned by `estimated_navstate()`: see the class docs.
- Optional planar motion (`enforce_planar_motion`).

## 2. `mola_state_estimation_smoother`

Sliding-window factor-graph smoother on GTSAM's iSAM2
(`IncrementalFixedLagSmoother`). The primary multi-sensor estimator.

| Item | Path |
|------|------|
| Main class | `include/mola_state_estimation_smoother/StateEstimationSmoother.h` |
| Parameters | `include/mola_state_estimation_smoother/Parameters.h` |
| Implementation | `src/StateEstimationSmoother.cpp` |
| Async serving | `src/FastPredictor.{h,cpp}`, `src/Snapshot.h`, `src/extrapolation.h` |
| GTSAM 4.2 smoother ordering | `src/NewestLastFixedLagSmoother.{h,cpp}` |
| Default config | `params/state-estimation-smoother.yaml` |
| ROS 2 launches | `ros2-launchs/ros2-state-estimator.launch.py`, `ros2-fuse-two-odometries.launch.py`, `ros2-demo-simulated-sensors.launch.py` (+ `rviz2/state_estimation_demo.rviz`) |
| MOLA-CLI launches | `mola-cli-launchs/state_estimator_ros2.yaml`, `demo_lidar_odom_plus_wheel_odom_fusion.yaml` |
| CLI app | `apps/mola-navstate-cli.cpp` |
| Unit tests (61) | `tests/test-*.cpp` |
| Integration tests | `test/integration/test_*.py` (real time; run serially) |

Structure:
- Inherits `mola::NavStateFilter`, `mola::LocalizationSourceBase`,
  `mola::MapSourceBase`, and `mola::ImuBiasSource` when both mola_kernel and
  mola_imu_preintegration have it (`MOLA_SMOOTHER_HAS_IMU_BIAS_SOURCE`). GTSAM details are hidden in the `GtsamImpl` pimpl.
- State is guarded by `stateMutex_` (`std::mutex`); `*_locked()` methods
  assume it is held.
- Per keyframe: pose `T(k)`, body linear velocity `V(k)`, body angular velocity
  `W(k)`. Per odometry frame `i`: `T_map_to_odom_i`. Plus `T_enu_to_map`.
  With `imu_preintegration.enabled`, once an IMU has been seen, also IMU biases
  `Z(k)` (`imuBias::ConstantBias`), chained by a random walk on every link
  between keyframes having them (prior if the closest one has none; link sigma
  floored at 1/1000 of `initial_*_bias_sigma`, so fast keyframes stay
  factorable: `MAX_BIAS_PRIOR_TO_LINK_SIGMA_RATIO`); with
  `gyro_only` and `max_imus` > 1, one chain per extra IMU (`Y(k)`, `X(k)`,
  `bias_key()`), also only once that IMU has been seen
  (`test-imu-bias-chains-unseen-imu`).
- Keyframes are created per timestamp, reusing an existing one closer than
  `min_time_difference_to_create_new_frame` (the first neighbor found; GNSS asks
  for the closest one); consecutive keyframes are linked
  by kinematic factors (`ConstantVelocity` or `Tricycle` model).
- Window length `sliding_window_length` [s].
- YAML supports `${ENV_VAR|default}` substitution.

Sensor inputs:
- `fuse_pose()`: poses in `{map}` (prior factor), or in a source frame
  `{odom_i}`, always fused as relative increments (see below).
- `fuse_odometry()`: wheel odometry, always fused as relative increments with
  a motion-model covariance (`odom_motion_model_a1..a4`, `_min_std_*`, plus a
  `1e-4` variance floor). Its frame is named after its label, or
  `<label>_wheels` if a `fuse_pose()` source uses that name, in either arrival
  order: two sources never share a frame (`test-wheel-odometry-frame-collision`).
  Out of plane (z, pitch, roll) it asserts planar motion in the vehicle frame
  unless `odom_out_of_plane_std_z/_roll_pitch` add uncertainty there (default
  0; raise on uneven terrain or for legged/handheld carriers:
  `test-planar-odometry-out-of-plane`).
- `fuse_imu()`: attitude, gravity (`MeasuredGravityFactor`) and a Huber-robust
  angular-velocity prior on `W(k)` (`imu_angular_velocity_sigma`, 0 disables).
  Before averaging, the accelerometer is corrected by the centripetal term
  gyro x newest estimated velocity (`imu_gravity_compensate_centripetal`).
  Attitude at most once per `imu_attitude_min_sample_period` per sensor label.
  With `imu_attitude_yaw_bias_sigma_deg > 0`, attitude readings share an azimuth
  bias state `B(k)` (double, one per keyframe with attitude,
  `Pose3RotationYawBiasFactor`), a first-order Gauss-Markov chain
  (`imu_attitude_yaw_bias_time_constant`; prior on the chain's first variable,
  restarted if its tail was marginalized). While only the IMU observes the
  heading, its sigma stays near (~0.7x, fixed-lag linearization) that sigma.
  `estimated_imu_yaw_bias()`; `publish_imu_yaw_bias` publishes it as module
  diagnostics (`imu_yaw_bias_deg`, `imu_yaw_bias_sigma_deg`).
- IMU preintegration (`imu_preintegration`, default on): raw readings of one IMU
  are buffered before decimation; each kinematic link gets a
  `FactorImuPreintegrationBodyVelEnu` (gtsam::ImuFactor with body-frame
  velocities, gravity along -z of `{enu}` through `T_enu_to_map`, so `{map}` may
  be tilted; before its first solve, `level_enu_to_map_locked()` sets the roll and
  pitch of `T_enu_to_map` from the accelerometer at the pinned first pose, the
  first pose reading, or the first reading of a wheel odometry that defines `{map}`;
  if the IMU starts after the first solve, `level_enu_to_map_late_locked()` averages its
  first 0.1 s and, for a tilt over 30 deg, resets the graph keeping the frames, with the
  right roll and pitch)
  once the readings cover it (`attach_imu_factors_locked()`, integrated by
  `integrate_imu_readings()`, see `mola_gtsam_factors`), with a
  covariance floor (`min_sigma_*`); while an estimated geo-reference still has its
  azimuth pinned by the gauge anchor, links get the plain factor with gravity
  fixed in `{map}` at the leveled tilt instead. The constant-velocity linear
  factors stay, weaker (`linear_kinematics_sigma_scale`) once an IMU has been seen,
  so without any IMU the estimates are those with preintegration off.
  `gyro_only` (vibrating vehicles, whose accelerometer is useless to integrate):
  rotation-only `FactorGyroPreintegration` links instead (gtsam AHRS
  preintegration; GTSAM 4.2 corrects the bias in the body frame, so readings are
  rotated to the body frame before integrating), no gravity, no leveling of
  `T_enu_to_map`, linear kinematic factors at full strength, and `_lin`'s automatic
  value is 2 cm. `max_imus` (1-3, gyro_only only): more IMUs matching
  `sensor_label_re`, each with its own bias chain (`ExtraGyro`,
  `attach_extra_gyro_factors_locked()`), so rotation stays observed if one stops.
  Accelerometer units: `accel_scale` (0 = automatic: units of g if the mean norm of
  the first 0.5 s of readings is below 3, kept across resets like `recentAccel_`);
  links wait in `imuLinksAwaiting` until it is known.
  The per-keyframe gravity and angular-velocity factors stay on with it.
- `relative_pose_increment_from_source_covariance` (default off): odometry-frame
  increments take each reading's own covariance instead of
  `relative_pose_increment_sigma_*`.
- `fuse_pose_deferred()` (needs the mola_kernel with it): a pose whose
  covariance is a future; with `async_backend` the backend waits for it before
  taking `stateMutex_` (`deferredCovs_`), otherwise it is awaited at once.
- `fuse_gnss()`: ENU position, robust kernel `gnss_robust_kernel` (Huber by default;
  Cauchy, Geman-McClure, DCS) scaled by `gnss_huber_threshold`, sigmas floored
  at `gnss_min_sigma_floor_xy` / `_z` (also for the azimuth baselines). Before that,
  `gnss_gate_locked()`: admission tests (fix qualities, finite positive variances,
  `gnss_max_horizontal_sigma`, `gnss_max_sigma_ratio` against the lowest sigma in the last
  `gnss_sigma_ratio_window` s (off by default: it only helps if the odometry beats the degraded
  fixes), `gnss_max_height_deviation`); the datum only after
  `gnss_datum_min_consistent_fixes` consistent fixes; fix-to-fix consistency while
  there is no prediction (bounded by the odometry's antenna motion when there is any;
  a short gap in it rejects; else `gnss_max_plausible_speed`); predictions only from solved keyframes; once converged (or relocalized), a chi2 innovation gate
  against the predicted antenna, whose sigma grows with the path since the last
  accepted fix; a run of `gnss_gate_reacquire_after` rejected fixes that move like
  the prediction over `gnss_gate_reacquire_min_path` is reacquired. The horizontal
  residual is followed between precise fixes (sigma up to `gnss_gate_reacquire_max_sigma`,
  RTK fixed): a rejected one (height within the gate) is reacquired at once when it grew
  smoothly (noise + half the predicted path, per fix and in total) since one within the
  nominal gate, over `gnss_gate_reacquire_after` fixes and `gnss_gate_reacquire_min_path`;
  a jump restarts it and the rejected run; one chain per antenna; `reacquired_by_continuity` counts it. Counters in
  `gnss_gate_stats()` (kept across resets), throttled warnings. The fix goes
  to the closest keyframe within
  `gnss_nearby_keyframe_stamp_tolerance`; a nonzero time offset uses
  `FactorGnssMapEnuConstVel`, which moves the antenna to the fix time with that
  keyframe's `V`/`W`.
- After a gap in the preintegrated IMU (`max_reading_gap`) that started with poses or
  odometry alive, nothing observes the velocity until new ones arrive
  (`velocity_unknown_after_gap_locked()`: marginal of the newest `V(k)`). Fixes wait
  meanwhile in `State::heldGnss`, up to `gnss_max_hold_after_imu_gap` (2 s, 0 = off), or
  one a few ms away from a pose would set the velocity from their disagreement. If the
  poses do not come back, the fixes are then fused with a gate as wide as the solved
  position covariance. `test-gnss-after-imu-gap`.
- GNSS receiver bias states (off unless `gnss_bias_sigma_xy` > 0 and a receiver matches
  `gnss_bias_labels_re`): a Gauss-Markov chain of ENU biases per receiver
  (`gnss_bias_variable_locked()`, `gnss_bias_key()`, `GaussMarkovPoint3`) observed through
  `FactorGnssMapEnuBias` / `...ConstVelBias`; gate in `predicted_gnss_bias_locked()` and
  `solvedEnuPosVar`. Settings, gate and theory: docs, "GNSS receiver bias states".
  `test-gnss-bias-state`.
- `fuse_twist()`: velocity priors.
- IMU biases (`imu_bias_tracking`, default off): one `mola::imu::ImuBiasTracker` for all
  IMUs matching `imu_bias_labels_re` (raw readings from `onNewObservation()`, even if not
  fused), under its own leaf `imuBiasMutex_`. Motion hints from the increments (>=
  `imu_bias_hint_min_period`, hinted along the whole increment) of every pose input by frame
  name (including the reference frame), wheel odometry and twists; thresholds above LIO jitter
  at rest. Updates are advertised from `spinOnce()` only (never from callers' threads). Gyro
  bias subtracted from fused angular velocities. Kept across `reset()`.
  `publish_imu_biases`: diagnostics `imu_bias_<label>_gyro_*` and hint counts.
- `imu_bias_from_preintegration` (default on, `MOLA_NAVSTATE_SHARE_PREINT_BIASES`): the
  preintegrated IMU's biases (newest solved `Z(k)`, sensor frame, accelerometer in reading
  units, marginal once per second of data) are served as its `ImuBiasSource` estimate (it
  replaces the tracker's for that IMU), as measured only after
  `imu_bias_from_preintegration_min_time` (5 s); cleared by resets
  (`share_preintegration_bias_locked()`, `test-imu-preintegration-bias-source`). LiDAR
  odometry removes only the gyroscope bias of such an estimate.

Relative formulation (wheel odometry and every non-`{map}` `fuse_pose()` source):
- One absolute factor on the source's first reading resolves
  `T_map_to_odom_i`; after that, one `BetweenFactor` per keyframe change.
- Readings landing on an existing keyframe hold the chain anchor at the first
  of them, so their motion goes into the next increment.
- A factor whose previous keyframe was already marginalized is skipped.
- For `fuse_pose()` sources, the increment covariance is diagonal, from
  `relative_pose_increment_sigma_lin`/`_ang` (defaults tuned for LiDAR odometry:
  `_ang` 1e-5 rad; `_lin` 0 = automatic, chosen per increment
  (`relative_pose_increment_sigma_lin_in_use()`): 0.1 mm once an IMU is being
  preintegrated (not `gyro_only`), 2 cm otherwise); the supplied covariance is
  only used by the anchor factor. `relative_pose_increment_sigma_per_sqrt_meter`/`_per_sqrt_rad` add
  a variance growing linearly with the increment size (random walk).
  `relative_pose_increment_sigma_tilt` (default 0 = off): if > 0, that sigma about
  the two horizontal axes and `_ang` about the vertical only
  (`src/tilt_yaw_covariance.h`). The vertical comes from the last solved
  `T_enu_to_map` and previous-keyframe pose (dead-reckoned along the chain,
  `RelativePoseChain::last_pose_in_map`, while that keyframe is not solved yet),
  evaluated once at factor creation; before the first solve, `_ang` on the three axes.

Other behavior:
- `pose_robust_huber_threshold` (0 = off): Huber kernel on every per-reading
  `fuse_pose()` factor, not on the one-time anchor. `odometry_robust_huber_threshold`
  (0 = off): the same on the wheel odometry increments (`fuse_odometry()`).
- `pose_max_lead_time` (0.5 s, 0 = off): a `fuse_pose()` reading stamped more than
  this after both its source's previous reading and the newest reading of the other
  inputs that delivered readings since then is dropped (`accept_pose_stamp()`, in
  the caller's thread, before the async queue; stamps per input in `inputStamps_`,
  kept across resets). After 10 in a row, that source is accepted again.
  `pose_lead_drops()`; `test-pose-lead-guard`.
- Decimation (0 = off): `odometry_min_sample_period` and
  `pose_min_sample_period` merge dropped readings into the next kept one (no
  motion lost); `imu_min_sample_period` averages readings (`mola::imu::ImuAverager`),
  one fused reading per period, so vibration does not alias into the factors.
  `pose_min_sample_period` applies to every `fuse_pose()` source; a dropped
  reading still refreshes that source's own-frame anchor.
- `estimated_navstate(t, {odom_i})` is frame-local: it extrapolates from the
  source's own last raw pose (`State::last_raw_pose_by_source`) by the
  body-twist increment, falling back to the `{map}` conversion before the
  source's first reading.
- Estimated `T_map_to_odom_i` of an odometry source is computed as
  `X(chain tail kf) (+) pose_in_odom(tail)^-1`, not read from the graph
  variable (which only the anchor factor constrains). Its covariance (the
  graph variable's marginal) is computed on first use after each solve
  (`complete_odom_frame_covariance_locked()`); the async `Snapshot` carries
  it only for sources without a raw pose yet.
- Extrapolation (`extrapolate_pose_pdf()`) propagates covariance: anchor
  covariance through the composition plus velocity and acceleration noise.
- Predict-twist low-pass (`predict_twist_filter_enabled`,
  `predict_twist_filter_time_const`, 0.1 s): the extrapolation velocity is a
  dt-aware EMA of the newest keyframe's twist. Longer constants lag at turn
  exits and the front end follows the prior into a heading error. Applied only
  when extrapolating: a query at the keyframe's own stamp (about 1 us, any
  frame) gets its twist (sync path and `FastPredictor`, via
  `Snapshot::predictTwist`). In async mode a query right after `fuse_pose()`
  may still hit the snapshot of the previous keyframe and get the filtered
  twist.
- Gyroscope propagation of predictions (`imu_propagation`, default on, shared
  env var `MOLA_NAVSTATE_IMU_PROPAGATION` with the simple estimator): the rotation
  of every extrapolation since its anchor (keyframe or a source's raw pose) is
  the integral of the gyroscope readings since then (`src/GyroHistory.h`, fed in
  `fuse_imu()` before the async queue, bias from the first preintegrated IMU);
  translation, covariance and the returned twist are unchanged (the LO's
  map-update thresholds and de-skew read that twist: the raw interval rate is
  too noisy for them). Readings that do not cover the interval (gap over
  50 ms) fall back to the constant twist. Without it, a hand-held sensor
  swinging between scans seeds ICP several degrees off, and a registration can
  take a wrong basin. Where the readings cover the interval, predictions extend
  to `imu_propagation_max_time` (3 s, env `MOLA_NAVSTATE_IMU_PROPAGATION_MAX_TIME`,
  shared with the simple estimator, whose default is 2 s: a 2 s scan outage leaves
  2.1 s between scans) instead of `max_time_to_use_velocity_model`
  (0.75 s), so a front end bridges a LiDAR gap of that length (`prediction_max_time()`,
  both prediction paths, fed the same gyroscope rotation the prediction then uses, read
  once; the prediction-residual statistics keep 0.75 s). The
  history keeps the largest of both and `sliding_window_length`, plus 1 s.
- Accelerometer propagation (`accelerometer_propagation`, default on, env
  `MOLA_NAVSTATE_ACC_PROPAGATION`): later than `accelerometer_propagation_min_time`
  (0, i.e. always, by default; env `..._MIN_TIME`) after a source's last raw pose, the
  translation of a frame-local prediction integrates the specific force since that pose
  (`imu_translation_for_prediction()`, `GyroHistory::increment_between()`), from the
  solved velocity and attitude of its keyframe (`motion_for_prediction_locked()`;
  `Snapshot::RawSourcePose::motion` in async mode), not from the filtered twist. Bias,
  units and lever arm from the preintegrated IMU. Twist and covariance unchanged.
  Same coverage rules as the gyroscope; also constant velocity with a planar model
  (`test-accelerometer-propagation`). Shocks are integrated; broken accelerometer
  readings hold the last good one up to `GyroHistory::MAX_GAP`. With this
  option, `imu_propagation_max_time` can be 6 s.
- Prediction covariance in an odometry source's frame
  (`predict_covariance_from_residuals`, default on): twist covariance from the
  running mean (`predict_residual_time_const`) of that source's squared
  one-step prediction errors (`State::prediction_residuals`, copied into the
  `Snapshot`), no random-walk term on top; the graph's twist marginal until 10
  errors are in, whose per-axis median seeds the mean (a start-up transient
  must not set it: `test-prediction-residual-seed`). While the window holds a
  gap in every input longer than `max_time_to_use_velocity_model`
  (`State::last_input_gap_end`), each twist variance is at least the marginal's: the
  velocity over the gap was never observed (`test-prediction-after-input-gap`).
- `predict_twist_from_poses` (default off, `MOLA_NAVSTATE_TWIST_FROM_POSES`), only
  for frame-local predictions that no gyroscope covers: `UnaidedPrediction`
  (`Snapshot.h`) takes the linear and the angular velocity from the source's own
  last poses where their running errors are smaller than those of the graph's
  twist, each with its own errors; with `async_backend` the anchor is the newest
  pose, solved or not; the error rate grows over gaps. For cars, not for
  hand-held sensors (`test-predict-twist-from-poses`).
- Linear kinematics (`sigma_random_walk_acceleration_linear` 5 m/s²,
  `sigma_integrator_position` 1 m, YAML and C++): a prior on accelerations,
  centripetal included. An accurate odometry-frame pose source must come out
  unchanged (`test-odometry-pose-source-fidelity`).
- iSAM2 relinearization: per variable type, `isam2_relinearize_threshold`
  (0.01) for poses `T`/`F`, a fixed 0.1 for `V`/`W`/`Z`/`B` and the GNSS biases
  (`test-imu-gyro-solver-stability`).
- iSAM2 ordering (`isam2_newest_keys_last`, default on, GTSAM 4.2 only):
  `NewestLastFixedLagSmoother` re-implements 4.2's fixed-lag `update()` so the
  keys of new factors and those at the newest stamp are eliminated last (root
  of the Bayes tree), and the cliques of marginalized keys are re-eliminated
  (4.2's `marginalizeLeaves()` needs those keys first in their cliques). A third
  constraint group only with >= 3 new-factor keys: 4.2's CCOLAMD overflows if a
  group number reaches the reordered size.
- The angular constant-velocity factor sigma is
  `sigma_random_walk_acceleration_angular * dt` combined in quadrature with
  `sqrt(2) * imu_angular_velocity_sigma` (`angular_const_vel_sigma()`).
- `async_backend` (C++ default false): solve in a backend thread;
  `estimated_navstate()` served lock-free by `FastPredictor` from the latest
  `Snapshot`. The synchronous path is deterministic.
- `estimated_trajectory()` (`keep_finalized_trajectory`): keyframes' final values,
  plus the window's current ones after solving what is pending (a keyframe not yet
  solved holds its neighbor's value: the last pose of an offline run),
  only those holding a pose or odometry observation (`State::pose_keyframes`);
  IMU-, twist- or GNSS-only keyframes are left out, their attitude is poorly observed.
  A full reset (or a `reset_motion()` falling back to one) closes a segment
  (`finalizedSegments_`) with the odometry-frame transforms valid then. At the first
  solve that estimates one of those frames in the new {map},
  `merge_closed_segments_locked()` carries the segment into it through that frame,
  so every output frame sees one trajectory with no step at the reset; until then
  it is served through the reset-time transforms. A frame change
  `transform_frame()` could not apply (it still returns false) is applied by the
  next reset to every segment, and a `reset_motion()` right after it becomes full.
- `estimated_navstate()` returns empty, instead of throwing, while the graph
  cannot be solved yet. Any exception in the solve (`solve_locked()`: update,
  estimate or marginals) is logged and resets the smoother; it never reaches callers.
  `solve_failures()` counts them (tests that must stay well-conditioned assert 0).
- Two resets: `reset()` (also after a failed solve) starts from scratch: the next
  poses define {map} again, as after a re-localization. `reset_motion()` keeps
  {map}: odometry frames come back anchored at their live T_map_to_odom_i, whichever
  comes first (`test-reset-motion-drifted-odometry`; a frame
  not kept waits a window length for a kept one before anchoring {map}), the
  first keyframe is not linked to the origin, and with IMU preintegration
  T_enu_to_map keeps the leveling that preintegration used (leveling again while
  moving reads acceleration as gravity; the solved tilt is not used, attitude
  factors may bend it) with its last solved azimuth. A second `reset_motion()` with no successful solve in
  between resets from scratch.
- `reset_motion()` with a converged estimated geo-reference (`state_.geo_reference`,
  not a fixed one) keeps it, still published, as `keptGeoReference_` (datum, and
  T_enu_to_map as last solved with its marginal) while GNSS fixes wait. The first
  solve with {map} anchored again checks it (`check_kept_geo_reference_locked()`):
  {map} observed directly, or defined by a kept frame whose source's increments
  over the gap leave the vehicle within 1 m and 5 deg of where the solve puts it,
  restores T_enu_to_map as a prior (azimuth not pinned), and the GNSS bias chains
  of the receivers in it restart without their zero-mean horizontal prior;
  otherwise it is dropped and estimated again (new datum).
  `test-reset-motion-keeps-georef`, `test-gnss-bias-state`.
- Gauge anchors (strong priors on never-marginalized variables, withdrawn once
  observed; weak priors there break GTSAM>=4.3 Cholesky): `{map}` is pinned to
  the first odometry frame until a `{map}` pose arrives (or, with a fixed
  geo-reference, GNSS/IMU attitude); the azimuth of `T_enu_to_map` until IMU
  attitude or a GNSS baseline long enough for
  `convergence_max_orientation_sigma_deg`. Estimated geo-references do not
  converge while pinned. `georef_convergence_in_enu`: test the vehicle pose sigmas in
  `{enu}` (`vehicle_enu_sigmas_locked()`, joint marginal of `T_enu_to_map` and `T(k)`)
  instead of both marginals, which grow without bound when no odometry frame anchors
  `{map}` (wheel odometry only). `georef_track_after_convergence`: once converged, keep
  updating and publishing the geo-reference even if those marginals grow. `LocalizationUpdate::enu_position_cov`
  is that joint position covariance (once per second of data, one joint marginal per
  solve shared with convergence and GNSS gate), only while the solve updates the
  published geo-reference and for 3 s at most; the ROS 2 `geo_fix` composes the
  marginals otherwise. Until something places the vehicle in `{map}`
  (a `{map}` anchor or pose, the first-pose pin, `odomFrameAnchor`, or GNSS through a
  fixed geo-reference), solving is deferred (up to one window). When `{map}` is observed only in
  part, `odomFrameAnchor` keeps pinning the rest of that odometry frame: with
  GNSS through a fixed geo-reference and no attitude, its orientation (roll/pitch
  until IMU gravity or attitude, yaw until IMU attitude or a GNSS baseline good
  for ~5 deg); with IMU attitude through a fixed geo-reference, its position
  (until GNSS); all by a `{map}` pose. `has_converged_localization()`, the async snapshot and the
  GNSS gate report what was pinned in the last solve as unknown (position sigma
  1 km, yaw pi, roll/pitch pi/2; `inflate_pinned_cov_locked()`), so a robot without
  IMU converges on position only if `convergence_max_orientation_sigma_deg` allows it,
  and odometry plus IMU attitude never converges without a position source. Feature
  macro `MOLA_STATE_ESTIMATION_SMOOTHER_HAS_ORIENTATION_GAUGE` (`Parameters.h`).
- A new `T_map_to_odom_i` is seeded from its first reading. A new key is never
  marginalized in the update that inserts it.
- `link_first_pose_to_reference_origin_sigma` pins the first keyframe; if it has no
  pose or odometry reading (e.g. IMU ahead of the first pose), the pin moves once to
  the first keyframe that has one, while it is not marginalized
  (`pin_first_pose_locked()`, `firstPoseAnchor`). GNSS+IMU-only setups keep it on
  the first keyframe (`test-gnss-imu-only-first-pose-pin`).
- Observations labeled `ground_truth` are ignored by both estimators unless
  `fuse_ground_truth_label: true`.
- Optional planar motion (`enforce_planar_motion`).

Georeferencing and relocalization:
- `estimate_geo_reference: true`: `T_enu_to_map` estimated from GNSS/IMU,
  published (and reported by `current_georeferencing()`) only once its sigmas pass
  `convergence_max_position_sigma`/`convergence_max_orientation_sigma_deg` (roll/pitch
  only if observed). Without an attitude source, while its azimuth is pinned by the
  gauge anchor, neither GNSS nor gravity factors are added: once marginalized at the
  pinned azimuth (standing still longer than the window), they biased it for good.
  The fix completing the baseline (both ends from the same receiver; its sigma
  includes the bias change in between) replaces the anchor with a rotation-only
  prior at the azimuth measured by the GNSS vs. {map} antenna displacement; that
  fix is fused as usual, and its solve runs at least 3 iSAM2 updates.
- `get_geo_reference()`: the fixed one, or the datum (first fix) plus
  `T_enu_to_map` as of the last solve (`lastSolvedGeoref`) once its azimuth is
  unpinned, converged or not. It also serves the `enu` frame in
  `estimated_navstate()` (T of that solve, causal) and `estimated_trajectory()`
  (each keyframe through the T it was finalized with once the georef converged,
  `finalizedTrajectoryEnu_`, cleared on reset; latest T for the rest). {map} moves with respect to ENU
  while T is refined, so a {map} trajectory is not rigidly related to ENU.
  `save_final_georef_to_file` (`MOLA_SE_SAVE_GEOREF_FILE`) writes it on
  destruction, as mp2p_icp YAML.
- `set_geo_reference()` / `fixed_geo_reference`: fixes `T_enu_to_map` and
  resets the estimator. Zero variances are floored to 1e-6 (singular otherwise).
- `has_converged_localization()`: with `estimate_geo_reference=true`, true once
  the geo-reference is known; otherwise, when `{map}` is observed in the last
  solve (not just pinned by its gauge anchor, which makes the pose look certain
  at the odometry origin; directions still pinned count as unknown) and the
  vehicle's own pose sigmas pass the same thresholds.
  Steady-state position sigma is bounded by the raw GNSS noise, so the
  thresholds must match the receiver.
- `fuse_imu()` applies a fixed +90 deg yaw so North-referenced IMU yaw becomes
  ENU; sources already reporting ENU yaw (e.g. simulators) need
  `imu_attitude_azimuth_offset_deg: -90`.

Large `MeasuredGravityFactor` residuals for a whole run: one known cause is an
IMU driver publishing a constant placeholder orientation (with covariance >= 0)
that fights the accelerometer. `fuse_imu()` warns when attitude and
accelerometer disagree by > 30 deg; `imu_attitude_sigma_deg: 0` ignores attitude.
By default (-1, `Parameters::imu_attitude_sigma_in_use()`), it is only fused with a
geo-reference, estimated or fixed, at 2 deg.

### Shipped YAML defaults that differ from the C++ `Parameters` defaults

The shipped YAML targets real-time deployment; unit tests use inline YAML and
the C++ defaults.

| Param (env var) | YAML | C++ |
|---|---|---|
| `async_backend` (`MOLA_ASYNC_BACKEND`) | true | false |
| `odometry_min_sample_period` (`MOLA_ODOMETRY_MIN_SAMPLE_PERIOD`) | 0.1 | 0 |
| `imu_min_sample_period` (`MOLA_IMU_MIN_SAMPLE_PERIOD`) | 0.1 | 0 |
| `sliding_window_length` (`MOLA_NAVSTATE_SLIDING_WINDOW_SEC`) | 6.0 | 5.0 |
| `imu_attitude_min_sample_period` (`MOLA_IMU_ATTITUDE_MIN_SAMPLE_PERIOD`) | 0.5 | 0 |
| `sigma_integrator_orientation` (`MOLA_NAVSTATE_SIGMA_INTEGRATOR_ANG`) | 1.0 | 0.1 |

Set `async_backend: false` for offline, reproducible runs
(`mola-navstate-cli`, `mola-lidar-odometry-cli`).

### Diagnostics (env vars, off by default)

- `MOLA_NAVSTATE_DUMP=<file>` (both estimators): one CSV row per
  `estimated_navstate()` result (pose, twist, covariance, information, `dt`).
- `MOLA_NAVSTATE_PRED_SPLIT_DUMP=<file>` (smoother, `%p` = process id): per
  frame-local prediction, its covariance split into the transported anchor
  (registration) part and the extrapolated-increment part. Both backends
  (`src/prediction_split_dump.{h,cpp}`); `res_count` is -1 in the asynchronous one.
- `NAVSTATE_PRINT_FG`, `NAVSTATE_PRINT_FG_ERRORS` (+
  `NAVSTATE_PRINT_FG_ERRORS_THRESHOLD`): print the smoother graph / its
  largest factor errors.
- `MOLA_VEL_FILTER_DUMP=<file>`: velocity-filter trace (simple estimator).

## 3. `mola_gtsam_factors`

Headers in `include/mola_gtsam_factors/`, sources in `src/`.

| Class | Base | Purpose |
|---|---|---|
| `FactorAngularVelocityIntegration`, `...Pose` | `ExpressionFactorN` | Rotation integration from angular velocity |
| `FactorConstLocalVelocity`, `...Pose` | `ExpressionFactorN` | Constant body-frame velocity |
| `FactorTrapezoidalIntegrator` | `ExpressionFactorN` | Trapezoidal velocity integration |
| `FactorTricycleKinematic` | `NoiseModelFactor4` | Ackermann / tricycle kinematics |
| `FactorGnssEnu` | `ExpressionFactorN` | GNSS position in ENU |
| `FactorGnssMapEnu` | `ExpressionFactorN` | GNSS with explicit `T_enu_to_map` |
| `FactorGnssMapEnuConstVel` | `ExpressionFactorN` | Same, fix time offset from its keyframe (uses `V`, `W`) |
| `FactorGnssMapEnuBias` | `ExpressionFactorN` | `FactorGnssMapEnu` plus a receiver position bias variable (Point3, ENU) |
| `FactorGnssMapEnuConstVelBias` | `ExpressionFactorN` | `FactorGnssMapEnuConstVel` plus that bias |
| `GaussMarkovPoint3` | (helper) | Prior noise and link factors of a first-order Gauss-Markov Point3 chain (axes with sigma 0 held at zero) |
| `MeasuredGravityFactor` | `ExpressionFactorN` | Up-vector leveling relative to `T_enu_to_map` |
| `MapGravityFactor` | `ExpressionFactorN` | Up-vector leveling in a z-up map frame (no geo-reference) |
| `Pose3RotationFactor` | `ExpressionFactorN` | Rotation-only constraint |
| `Pose3RotationYawBiasFactor` | `ExpressionFactorN` | Rotation-only, with a scalar azimuth bias variable |
| `FactorGyroPreintegration` | `NoiseModelFactorN<Pose3, Pose3, ConstantBias>` | Rotation-only gyro preintegration (wraps `AHRSFactor`; sensor-frame bias) |

`imu_helpers.h`: accelerometer/quaternion sanity checks and the ENU azimuth
correction shared by the estimators and georeferencing.

`imu_preintegration.h`: `integrate_imu_readings()`, raw readings between two
stamps into a `PreintegratedImuMeasurements`: readings linearly interpolated at
each sub-interval midpoint, and the tangential lever-arm acceleration
(dw/dt x r), which gtsam's `body_P_sensor` correction leaves out, removed.
`integrate_gyro_readings()`: the same for the gyroscope only, into a
`PreintegratedAhrsMeasurements`, readings rotated to the body frame
(`FactorGyroPreintegration`, `test_gyro_preintegration_factor`).

## 4. `mola_georeferencing`

| Item | Path |
|------|------|
| Library API | `include/mola_georeferencing/simplemap_georeference.h` |
| Implementation | `src/simplemap_georeference.cpp` |
| CLI: georeference a simplemap | `apps/mola-sm-georeferencing-cli.cpp` |
| CLI: georeference a trajectory | `apps/mola-trajectory-georef-cli.cpp` |
| CLI: add geodetic info to maps | `apps/mola-mm-add-geodetic-cli.cpp` |
| Tests | `tests/test_*.cpp` |

- `simplemap_georeference()`: optimal `T_enu_to_map` (+ RMSE) from the GNSS
  and IMU observations stored in a `CSimpleMap`.
- `recenter_georeference()`: re-datums a geo-reference to a desired
  `T_enu_to_map` translation, geometrically equivalent.
- Graph convention: one `T(0)` (`T_enu_to_map`) and one `P(i)` per keyframe,
  with `P(i)` the vehicle pose in `{map}` (anchored by `PriorFactor`). Every
  measurement factor composes `T(0)` itself: `FactorGnssMapEnu(T(0), P(i))`,
  `MeasuredGravityFactor`/`Pose3RotationFactor` on `(T(0), P(i))`.
  `test_gnss_and_imu_attitude` covers GNSS and IMU together.
- Azimuth degeneracy check (`extract_gnss_frames_from_sm()`) is horizontal
  only. Without IMU attitude in the keyframes, yaw rests on GNSS alone (and a
  warning is printed); MOLA-LO stores IMU only with
  `simplemap.save_imu_max_age`.
- Diagnostics (env vars): `MOLA_SM_GEOREF_PRINT_FACTOR_GRAPH`,
  `MOLA_SM_GEOREF_PRINT_FG_ERRORS`, `MOLA_SM_GEOREF_PRINT_GNSS_FRAMES`,
  `MOLA_SM_GEOREF_PRINT_LARGE_FACTOR_ERRORS` (+ `..._THRESHOLD`,
  `..._MAX_PRINT`); `MOLA_SM_GEOREF_DUMP_GNSS=<file>` and
  `MOLA_SM_GEOREF_DUMP_IMU_ATTITUDE=<file>` write per-observation measurement,
  prediction, residual and timestamp offset from the keyframe.

## Dependencies

GTSAM (iSAM2), MRPT (poses, obs, maps), `mola_kernel` (`NavStateFilter`,
module lifecycle), `mola_imu_preintegration`, `mola_yaml`, `mp2p_icp`
(georeferencing). All packages use `ament_cmake` and C++17.

## Build and test

```bash
cd ~/ros2_ws
colcon build --packages-select mola_gtsam_factors mola_state_estimation_simple \
  mola_state_estimation_smoother mola_georeferencing mola_state_estimation
colcon test --packages-select mola_state_estimation_simple \
  mola_state_estimation_smoother mola_georeferencing
colcon test-result --verbose
```

Test binaries need `/opt/ros/<distro>/setup.bash` sourced as well as the
workspace overlay.

- **ABI and versions**: shared libraries get the SOVERSION `MAJOR.MINOR` of `package.xml`, so a
  patch release must keep the ABI. Changing the layout of a public type (data members added,
  removed or reordered, virtual functions) or an exported signature needs a minor bump
  (`catkin_prepare_release --bump minor`): otherwise packages built against the previous patch
  release load the new library and silently corrupt memory (e.g. a struct grown by the library
  overruns the caller's stack copy).
- **Compatibility gates:** when code is gated by a header check, feature macro or version test (`__has_include`, `*_HAS_*`, `MRPT_VERSION >= ...`) only so it builds against dependency versions already released in the active ROS 2 distros, add it to "Compatibility gates" below (gate, dependency, first version with it, date). About once a month, check whether every active (non-EOL) ROS 2 distro ships that version (`ros/rosdistro` `<distro>/distribution.yaml`, then the binary sync); once all do, delete the fallback code and the entry.

## ROS 2 integration

Runs inside `mola_launcher`, with sensors bridged from ROS 2.
`ros2-state-estimator.launch.py` takes `imu_topic_name`, `imu2_topic_name`, `gnss_topic_name`
and `odom{1,2,3}_topic` (+ `_label`, + `_as_robot_pose`: `False` for planar wheel odometry
with the wheel motion model, needs a `mola_bridge_ros2` with per-entry
`odometry_as_robot_pose_observation`), topics empty (disabled) by default; its `navstate_*`
and `imu_preintegration_{gyro_only,max_imus}` args are empty by default, meaning "use the
params YAML value" (two IMUs need both). `use_sim_time:=True` for bag replay.
`ros2-fuse-two-odometries.launch.py` uses the same topic argument names. The fused
`map -> base_link` pose is advertised; the bridge publishes it to `/tf`.

`ros2-demo-simulated-sensors.launch.py` (`mode:=wheels_imu|wheels_imu_gnss|two_odometries|imu_gnss`)
runs `mola_demos`' `fake_sensor_publisher.py` (circle scenario), includes
`ros2-state-estimator.launch.py`, and opens RViz; its static identity TFs rely
on the simulated odometries and ground truth starting at the `{enu}` origin.

Optional extra outputs (default off, distinct `method` suffixes):
- `publish_map_to_odom_tf`: `map -> odom` under method `<label>/map_odom`,
  from the estimated `T_map_to_odom_i` of the source named by
  `map_to_odom_frame_name` (auto if only one is known; a name matching no
  source publishes nothing). `map_to_odom_child_frame` sets the `/tf` child
  (empty = source label) and must equal the odom frame of the external
  `odom -> base_link`. Route the bridge's TF source to `<label>/map_odom` with
  `mola_lidar_odometry`'s `localization_publish_tf_source`.
- `publish_fused_vehicle_tf`: fused pose in child frame
  `fused_vehicle_frame_name` (default `base_link_fused`), method `/fused`.

## Code style

`.clang-format` at the repo root (clang-format-14), enforced by
`.github/workflows/check-clang-format.yml`. Braced statements, no one-liners.

## Compatibility gates

Last checked 2026-12-11, against the binary sync of humble, jazzy and lyrical (kilted is EOL), and
rosdistro for rolling (no synced binaries for its platform yet).
MRPT is the `mrpt3` release: MRPT 3 is required, so tests against MRPT 2.x versions are dead code.

| Gate | Used in | Provided by | First version | Added | In all active distros |
|---|---|---|---|---|---|
| `MOLA_KERNEL_NAVSTATE_FILTER_HAS_FUSE_POSE_DEFERRED` | `StateEstimationSimple.{h,cpp}`, `StateEstimationSmoother.{h,cpp}`, `test-deferred-pose-covariance.cpp`, `test-state-estimation-simple.cpp` | mola_kernel | 3.5.0 | 2026-11-04 | no: jazzy (3.4.0) |
| `MOLA_KERNEL_NAVSTATE_FILTER_HAS_RESET_MOTION` | `StateEstimationSmoother.h` | mola_kernel | 3.5.0 | 2026-11-10 | no: jazzy (3.4.0) |
| `__has_include(<mola_kernel/interfaces/ImuBiasSource.h>)` and `__has_include(<mola_imu_preintegration/ImuBiasTracker.h>)` (`MOLA_SMOOTHER_HAS_IMU_BIAS_SOURCE`) | `StateEstimationSmoother.{h,cpp}`, `test-imu-bias-provider.cpp` | mola_kernel, mola_imu_preintegration | 3.5.0, 3.1.0 | 2026-11-04 | no: jazzy (3.4.0, 3.0.1) |

GTSAM checks (`IncrementalFixedLagSmoother.h`, `NoiseModelFactorN.h`, `GTSAM_USES_BOOST`) are not
listed: they support two GTSAM versions on purpose.
