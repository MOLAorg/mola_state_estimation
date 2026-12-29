^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
Changelog for package mola_state_estimation_smoother
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

3.7.0 (2026-12-29)
------------------
* Merge pull request `#154 <https://github.com/MOLAorg/mola_state_estimation/issues/154>`_ from MOLAorg/fix/gnss-after-sensor-gap
  Smoother: GNSS fixes wait for a known velocity after a gap in the IMU
* Merge pull request `#151 <https://github.com/MOLAorg/mola_state_estimation/issues/151>`_ from MOLAorg/perf/newest-last-gtsam43
  Smoother: keep the newest states at the root also with GTSAM 4.3
* Merge branch 'pr151' into campaign/int
* Merge pull request `#153 <https://github.com/MOLAorg/mola_state_estimation/issues/153>`_ from MOLAorg/feat/accelerometer-after-gaps-default
  Smoother: bridge gaps in an odometry with the accelerometer by default
* Merge pull request `#152 <https://github.com/MOLAorg/mola_state_estimation/issues/152>`_ from MOLAorg/feat/accelerometer-in-prediction
  Smoother: option to bridge gaps in an odometry with the accelerometer
* Merge pull request `#149 <https://github.com/MOLAorg/mola_state_estimation/issues/149>`_ from MOLAorg/fix/georef-prior-double-count
  Smoother: no position prior from the GNSS azimuth baseline (overconfident geo-reference)
* Merge pull request `#148 <https://github.com/MOLAorg/mola_state_estimation/issues/148>`_ from MOLAorg/feat/localization-enu-position-cov
  Smoother: publish the vehicle position covariance in ENU (joint marginal)
* Merge pull request `#146 <https://github.com/MOLAorg/mola_state_estimation/issues/146>`_ from MOLAorg/fix/respect-build-testing
  Respect BUILD_TESTING in every package
* Contributors: Jose Luis Blanco-Claraco

3.6.0 (2026-12-11)
------------------
* Smoother: predictions integrate the gyroscope up to imu_propagation_max_time (default 3 s) across gaps of the other inputs, and the prediction covariance covers the velocity over a gap in every input (`#138 <https://github.com/MOLAorg/mola_state_estimation/issues/138>`_, `#139 <https://github.com/MOLAorg/mola_state_estimation/issues/139>`_, `#142 <https://github.com/MOLAorg/mola_state_estimation/issues/142>`_)
* Smoother: optional separate tilt sigma for odometry increments; the tilt/yaw increment covariance dead-reckons the attitude across keyframes not solved yet (`#140 <https://github.com/MOLAorg/mola_state_estimation/issues/140>`_)
* Smoother: serve the preintegration IMU biases to other modules by default (ImuBiasSource) (`#137 <https://github.com/MOLAorg/mola_state_estimation/issues/137>`_)
* Smoother: solve what is pending before serving the smoothed trajectory (`#138 <https://github.com/MOLAorg/mola_state_estimation/issues/138>`_)
* Smoother: frame changes reach every earlier trajectory segment, finalized keyframes keep their frames across a full reset, and closed segments join the current map only through the source that owned the frame (`#141 <https://github.com/MOLAorg/mola_state_estimation/issues/141>`_, `#143 <https://github.com/MOLAorg/mola_state_estimation/issues/143>`_)
* Optional dump of the prediction covariance split, for diagnostics (`#136 <https://github.com/MOLAorg/mola_state_estimation/issues/136>`_)
* Remove compatibility gates for MRPT 3.6.2, mola_kernel 3.2.0 and mola_imu_preintegration 3.0.1 (`#144 <https://github.com/MOLAorg/mola_state_estimation/issues/144>`_)
* Contributors: Jose Luis Blanco-Claraco

3.5.0 (2026-12-01)
------------------
* Smoother: the rotation of every prediction integrates the gyroscope readings received since its anchor, instead of extrapolating a constant angular velocity (new imu_propagation parameter, on by default; env var MOLA_NAVSTATE_IMU_PROPAGATION). Translation, covariance and the returned twist are unchanged. (`#131 <https://github.com/MOLAorg/mola_state_estimation/issues/131>`_)
* Remove build compatibility code for mola_kernel < 3.2.0. (`#132 <https://github.com/MOLAorg/mola_state_estimation/issues/132>`_)
* Contributors: Jose Luis Blanco-Claraco

3.4.0 (2026-11-20)
------------------
* Optional GNSS receiver bias state, for low-cost receivers.
* Gyro-only IMU preintegration, with up to 3 IMUs.
* GNSS gate: reacquire by the continuity of the residual.
* Geo-reference convergence in ENU and tracking after convergence; robust wheel odometry.
* IMU bias variables and IMU-specific choices only once an IMU has been seen; floor of the bias random-walk sigma on short links.
* Better conditioning of the pose chain when {map} is only partially observed.
* Generic launch file: second IMU, IMU preintegration args, use_sim_time, per-slot planar wheel odometry (odomN_as_robot_pose).
* Requires mola_bridge_ros2 >= 3.6.0.
* Contributors: Jose Luis Blanco-Claraco

3.3.0 (2026-11-15)
------------------
* IMU preintegration, on by default, with LiDAR-grade increment sigmas; accelerometer units detected; T_enu_to_map leveled from the accelerometer before the first solve.
* Optional IMU bias tracking (ImuBiasTracker), offered to other modules as a mola::ImuBiasSource.
* reset_motion(): a reset that keeps {map} and a converged estimated geo-reference; reset() keeps the window keyframes in the finalized trajectory.
* GNSS: motion-compensated factors, per-axis sigma floors, innovation gating and reacquisition, optional admission by sigma relative to the best recent fix; geo-reference only published once converged, with its convergence as diagnostics.
* With a fixed geo-reference, the vehicle pose (and map->odom) is not published until the position of {map} is observed.
* fuse_pose_deferred(); map -> <frame> published for extra odometry sources.
* GTSAM 4.2: newest states kept at the root of the iSAM2 Bayes tree, and marginalized cliques re-eliminated (fixes out-of-order marginalization crashes); no GTSAM exception escapes the solve.
* Odometry-frame covariances computed only when read; exact GTSAM->MRPT pose covariance conversions.
* Configurable out-of-plane uncertainty of planar wheel odometry; predict-twist low-pass time constant 0.1 s by default.
* Twist at the newest keyframe's stamp; no hang just before the last pose.
* Contributors: Jose Luis Blanco-Claraco

3.2.0 (2026-11-01)
------------------
* Optional IMU attitude azimuth bias state (Gauss-Markov), attitude decimation and bias diagnostics (`#89 <https://github.com/MOLAorg/mola_state_estimation/issues/89>`_)
* Average the IMU gravity factor over ~1 s (imu_gravity_min_sample_period), default sigma 2 deg (`#90 <https://github.com/MOLAorg/mola_state_estimation/issues/90>`_)
* Integration tests: skip, instead of failing, when the package is not installed yet (`#87 <https://github.com/MOLAorg/mola_state_estimation/issues/87>`_)
* Contributors: Jose Luis Blanco-Claraco

3.1.0 (2026-10-19)
------------------
* Smoother: IMU label filter settable with MOLA_NAVSTATE_IMU_SENSOR_NAME.
* Smoother: pin the orientation while only positions observe the map (GNSS without IMU), with a feature macro for dependent packages.
* Relocalize mode: not converged while {map} is only pinned by its gauge anchor.
* Contributors: Jose Luis Blanco-Claraco

3.0.4 (2026-10-09)
------------------
* Merge pull request `#83 <https://github.com/MOLAorg/mola_state_estimation/issues/83>`_ from MOLAorg/fix/imu-attitude-and-georef-cov
  Smoother: allow ignoring IMU attitude, warn on placeholder orientation; fix zero-covariance geo-reference
* smoother: allow ignoring IMU attitude, warn if it contradicts gravity
  - imu_attitude_sigma_deg: 0 now disables IMU attitude factors, like the
  other IMU sigmas already do.
  - Warn when the attitude reported by an IMU disagrees with its own
  accelerometer by more than 30 deg. Some drivers publish a constant
  placeholder orientation without flagging it as unavailable, which
  makes the attitude and gravity factors fight each other.
  - New unit test, also covering a zero-covariance geo-reference.
* smoother: floor zero variances of a fixed geo-reference
  A geo-reference given with an all-zero covariance (the default for an
  "exactly known" T_enu_to_map, e.g. as loaded from a map file) produced
  a singular prior and GTSAM failures. Floor its variances to the same
  tiny value already used for YAML-defined geo-references.
* Contributors: Jose Luis Blanco-Claraco

3.0.3 (2026-10-06)
------------------
* Smoother: fuse every non-map odometry frame as relative increments (remove relative_factors_frame_ids_re; relative_pose_increment_sigma_lin/_ang now required)
* Add simulated-sensors + RViz demo launch and a 'try it yourself' docs section
* Fix launch files: env vars not reaching mola-cli, empty navstate args defer to YAML, consistent imu/gnss topic argument names
* Fix deprecated CPose3D::getYawPitchRoll() and unchecked nodiscard load results
* Contributors: Jose Luis Blanco-Claraco

3.0.2 (2026-10-01)
------------------

3.0.1 (2026-09-28)
------------------
* Smoother: work with GTSAM 4.3 (Kilted, Lyrical, Rolling)
* Anchor gauge freedoms ({map} origin and T_enu_to_map azimuth) instead of relying on weak priors
* test-gauge-anchors: require estimates in the late-map window; document anchor helpers
* test-two-odometries: fix covariance indices of the simulated sources
* Contributors: Jose Luis Blanco-Claraco

3.0.0 (2026-09-28)
------------------
* Average IMU readings when decimating instead of keeping one raw sample
* Random-walk increment sigma growth and a Huber kernel on pose factors; make a drifting pose source usable through fuse_pose()
* Always fuse wheel odometry as relative increments
* Implement estimated_trajectory(): read back the optimized keyframe poses
* Port to MRPT 3.x
* Never fuse a dataset's ground truth; add relative-pose factors to fuse_pose()
* Expose additional_isam2_update_steps as an environment knob
* Add a covariance floor on the pose reported to a front end
* Don't throw when writing back a keyframe the fixed-lag smoother marginalized
* Optional relative BetweenFactors for wheel odometry
* Wheel odometry's absolute covariance must accumulate
* MOLA_NAVSTATE_DUMP instrumentation and tunable integrator sigmas
* Never take a time difference through Clock::toDouble()
* Make wheel-odometry motion-model sigmas tunable
* Fix deprecation warning for fixed lag smoother, moved to stable
* Fuse raw IMU gyro readings as angular-velocity observations
* Covariance-aware short-term extrapolation
* Test coverage for the predict-twist low-pass filter
* Preserve predict-twist EMA history on same-stamp solves
* Smooth the predicted motion prior (predict-twist low-pass) and moderate default accel sigmas
* Default the shipped config to the real-time path
* Decouple the map->odom /tf child frame from the odometry source frame
* Publish map->odom from the estimator's own graph variable, plus optional base_link_fused
* Sub-ms estimated_navstate() via async backend and high-rate keyframe decimation
* Add nested profiler entries in the estimated_navstate path
* Don't let a late measurement drag the published stamp backwards
* Don't double-count the motion model when splicing a keyframe
* Actually rebuild the smoother on GTSAM failure
* Fix relocalize mode (GNSS+IMU init against a known map) crashing or never converging
* Fuse IMU absolute attitude into georeferencing and state estimation
* Default viz module to MolaVizImGui with a per-app imgui_app_name
* Serve the {odom_i} prediction frame-local, not via {map}
* Don't crash on estimated_navstate() for an unregistered odometry frame
* Contributors: Jose Luis Blanco-Claraco

2.4.2 (2026-06-04)
------------------

2.4.1 (2026-06-02)
------------------

2.4.0 (2026-05-11)
------------------
* FIX: reset() should reinitialize gtsam
* FIX: don't let gtsam exceptions to crash the node
* fix: support building in ROS2 humble with newer cmake
* Merge pull request `#30 <https://github.com/MOLAorg/mola_state_estimation/issues/30>`_ from MOLAorg/bump-cmake-version
  bump min req cmake version to 3.22
* bump min req cmake version to 3.22
* Contributors: Jose Luis Blanco-Claraco

2.3.1 (2026-05-04)
------------------
* Merge pull request `#27 <https://github.com/MOLAorg/mola_state_estimation/issues/27>`_ from MOLAorg/feature/ros2-integration-tests
  Add ROS 2 launch-testing integration tests for StateEstimationSmoother
* fix missing test dep
* workaround for older mola_yaml
* Fix frames of reference for the test checker
* Progress fixing integration test
* mock test code clean up
* More debug traces in python mock integration test
* Add ROS 2 launch-testing integration tests for StateEstimationSmoother
  Two end-to-end test scenarios driven by a Python sensor mock node.
* Merge pull request `#26 <https://github.com/MOLAorg/mola_state_estimation/issues/26>`_ from MOLAorg/fix/smoother-issues
  Fix misc smoother issues
* Clarify docs and fix test noise thresholds
* Remove copies of RegexCache.h and use the shared version in mola_kernel
* fix: make RegexCache move-assignable after adding std::mutex
* fix: guard IMU quaternion path against NaN components in fuse_imu
* fix: make RegexCache::get_regex thread-safe
* fix: replace ASSERT\_ with descriptive exception in get_latest_state_and_covariance
* fix: use monotonic counter for odometry frame IDs
* fix: check both link sets before inserting in add_kinematic_factor_between
* fix: make GNSS Huber threshold a configurable parameter
* fix: skip BetweenFactor on first fuse_odometry call
* feat: Print number of active factors in DEBUG log level
* Contributors: Jose Luis Blanco-Claraco

2.3.0 (2026-04-29)
------------------
* Merge pull request `#23 <https://github.com/MOLAorg/mola_state_estimation/issues/23>`_ from MOLAorg/feat/fuse-ros2-demos
  Add ros2 launch demo files to fuse 2 odometries
* mola cli launch file: made generic for multiple odometry sources
* harden frame name usage
* Odometry sources: use CObservationRobotPose::sensorLabel as 'tf' frame name
* Add ros2 launch demo files to fuse 2 odometries
* Merge pull request `#22 <https://github.com/MOLAorg/mola_state_estimation/issues/22>`_ from MOLAorg/feat/refactor-mutexes
  Feat/refactor mutexes
* Refactor to use regular mutex instead of recursive_mutex
* Merge pull request `#21 <https://github.com/MOLAorg/mola_state_estimation/issues/21>`_ from MOLAorg/fix-misc
  Fixes for 2D motion
* FIX: Planar constraints didn't constraint roll / pitch, only tz
* FIX: 2D probabilistic model used wrong XY uncertainty
* Contributors: Jose Luis Blanco-Claraco

2.2.0 (2026-03-03)
------------------
* Merge pull request `#14 <https://github.com/MOLAorg/mola_state_estimation/issues/14>`_ from MOLAorg/feature/use-imu-for-georef-hint
  Feature/use-imu-for-georef-hint
* clang-format
* Contributors: Jose Luis Blanco-Claraco

2.1.0 (2026-02-14)
------------------
* Merge pull request `#13 <https://github.com/MOLAorg/mola_state_estimation/issues/13>`_ from MOLAorg/feat/publish-georef-on-converge
  Publish geo-ref on convergence
* get onObservation() and has_converged_localization() method tested too
* Refactor publish georef and sensor label regex
  fix filtering observations by sensor label regex
  refactor to publish georef on converged automatically
  fix build against older mola_kernel
  Fix wrong logic in GNSS fuse
* remove old mola version guards
* unit test: relax threshold to avoid spurious failures
* Publish geo-ref on convergence
  add new params to yaml file
* Contributors: Jose Luis Blanco-Claraco

2.0.1 (2026-01-15)
------------------
* test: less strict limits to avoid random failures
* cmake: Remove non-used find_package() for ament_lint_auto
* Merge pull request `#11 <https://github.com/MOLAorg/mola_state_estimation/issues/11>`_ from MOLAorg/feat/improve-docs
  Improve docs for mola_gtsam_factors
* Contributors: Jose Luis Blanco-Claraco

2.0.0 (2026-01-14)
------------------
* Merge pull request `#7 <https://github.com/MOLAorg/mola_state_estimation/issues/7>`_ from MOLAorg/feature/tricycle-kinematic
  Add tricycle kinematics
* Use bad initial pose for unit test
* unit test: same conditions for different kinematic models
* Copyright year bump
* Add FactorTricycleKinematic
* Implement twist fusion
* Add twist unit test
* Unit test: include tricycle tests too
* Enable connection to MolaViz for console messages
* converted into ament_cmake; update template yaml params file
* Add templates to launch the estimator as a standalone ROS 2 node
* Merge pull request `#5 <https://github.com/MOLAorg/mola_state_estimation/issues/5>`_ from MOLAorg/feature/fuse-gnss-imu-odom
  Refactor: new packages mola_georeferencing, mola_gtsam_factors, functional smoother state estimator
* More realistic drift case: IMU helps LO
* fix test: correct IMU acc simulation
* Default params: more common case of starting near static
* fixed imu acc gravity alignment
* Add two-odometry unit test
* fix error, and add support for azimuth offset
* add IMU+GPS  based azimuth estimation
* Refactor: symbolic factor classes moved as internal smoother classes
* Make mola_gtsam_factors non headers-only and rename GNSS2ENU as GnssEnu for consistency
* fixed missing extrapolation steps
* implement basic pose extrapolation
* honor initial twist
* Fixed odom+gnss fusion
* implement correct auto geo-referenciation
* Support fusing poses wrt map frame too
* marginals for uncertainty
* refactor to use Pose3 instead of P+R
* initialize georef gtsam variables
* Make important parameters mandatory in yaml config files
* New unit test for fusing GPS+odometry
* process CObservationRobotPose
* One further fix for cmake
* integrate code coverage in cmake
* Update .h docs to match the new design
* Enable code coverage
* Update parameters to hold new geo-ref fields
* Refactor to expose all gtsam factors into a new library 'mola_gtsam_factors'
* Contributors: Jose Luis Blanco-Claraco

1.11.1 (2025-10-20)
-------------------
* Update to build against MOLA>=2.1.0 with ConstPtr API
* Contributors: Jose Luis Blanco-Claraco

1.11.0 (2025-10-05)
-------------------
* Move LocalVelocityBuffer class here from mp2p_icp repository
* Contributors: Jose Luis Blanco-Claraco

1.10.0 (2025-09-07)
-------------------
* Fix build against gtsam>=4.3
* Update copyright notice
* Make unhandled sensor input topic message less verbose
* Contributors: Jose Luis Blanco-Claraco

1.9.0 (2025-06-06)
------------------
* State estimation interface is now raw data consumer too
* FIX: Error if sensor labels were provided in config yaml file
* Contributors: Jose Luis Blanco-Claraco

1.8.1 (2025-05-25)
------------------
* Update copyright year
* fixes for clang-tidy
* Contributors: Jose Luis Blanco-Claraco

1.8.0 (2025-03-15)
------------------
* const correctness
* State estimation modules now are proper MOLA raw inputs, so they automatically subscribe and consume input sensors (IMU, GPS, wheels odometry)
* Contributors: Jose Luis Blanco-Claraco

1.7.0 (2025-02-22)
------------------
* Use more generic localization source name
* make it thread safe; fix replaying extrapolated poses using past timestamps
* Documentation: explain the different types of factors and kinematic models
* Smoother: observe the enforce_planar_motion parameter
* FIX: use last guess as initial values to improve optimization stability; expose more parameters
* StateEstimationSmoother: Publish pose updates in a timely manner
* Add parameter enforce_planar_motion
* Fix gtsam must be a runtime depend too
* Contributors: Jose Luis Blanco Claraco, Jose Luis Blanco-Claraco

1.6.1 (2025-01-10)
------------------
* Shorter logger name
* Contributors: Jose Luis Blanco-Claraco

1.6.0 (2025-01-03)
------------------

1.5.0 (2024-12-26)
------------------

1.4.1 (2024-12-20)
------------------

1.4.0 (2024-12-18)
------------------

1.3.0 (2024-12-11)
------------------
* Start integrating GNSS observation. Added a new CLI program mola-navstate-cli for testing state fusion
* Contributors: Jose Luis Blanco-Claraco

1.2.1 (2024-09-29)
------------------

1.2.0 (2024-09-16)
------------------

1.1.3 (2024-08-28)
------------------
* Depend on new mrpt_lib packages (deprecate mrpt2)
* Contributors: Jose Luis Blanco-Claraco

1.1.2 (2024-08-26)
------------------

1.1.1 (2024-08-23)
------------------

1.1.0 (2024-08-18)
------------------
* Update test-navstate-basic.cpp: less noisy test data for more predictable results
* Merge pull request `#62 <https://github.com/MOLAorg/mola/issues/62>`_ from MOLAorg/docs-fixes
  Docs fixes
* Fix ament_xmllint warnings in package.xml
* Contributors: Jose Luis Blanco-Claraco

1.0.8 (2024-07-29)
------------------
* ament_lint_cmake: clean warnings
* Contributors: Jose Luis Blanco-Claraco

1.0.7 (2024-07-24)
------------------
* Fix GNSS typo
* Contributors: Jose Luis Blanco-Claraco

1.0.6 (2024-06-21)
------------------
* Create new NavStateFilter interface and separate the simple fuser and the factor-graph approach in two packages
* Contributors: Jose Luis Blanco-Claraco

1.0.5 (2024-05-28)
------------------

1.0.4 (2024-05-14)
------------------
* bump cmake_minimum_required to 3.5
* Contributors: Jose Luis Blanco-Claraco

1.0.3 (2024-04-22)
------------------
* Fix package.xml website URL
* Contributors: Jose Luis Blanco-Claraco

1.0.2 (2024-04-04)
------------------

1.0.1 (2024-03-28)
------------------

1.0.0 (2024-03-19)
------------------
* use odometry
* add new package mola_state_estimation_simple
* Contributors: Jose Luis Blanco-Claraco

0.2.2 (2023-09-08)
------------------
