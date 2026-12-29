^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
Changelog for package mola_gtsam_factors
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

3.7.0 (2026-12-29)
------------------
* Merge pull request `#147 <https://github.com/MOLAorg/mola_state_estimation/issues/147>`_ from MOLAorg/fix/config-find-gtsam
  mola_gtsam_factors: installed config finds GTSAM, linked publicly
* Merge pull request `#146 <https://github.com/MOLAorg/mola_state_estimation/issues/146>`_ from MOLAorg/fix/respect-build-testing
  Respect BUILD_TESTING in every package
* Contributors: Jose Luis Blanco-Claraco

3.6.0 (2026-12-11)
------------------
* mrpt_gtsam_compat.h only aliases the mrpt::gtsam_wrappers conversions: requires MRPT >= 3.6.2 (`#144 <https://github.com/MOLAorg/mola_state_estimation/issues/144>`_)
* Contributors: Jose Luis Blanco-Claraco

3.5.0 (2026-12-01)
------------------

3.4.0 (2026-11-20)
------------------
* Reusable GNSS receiver bias factors and a Gauss-Markov helper.
* Factors for gyro-only IMU preintegration.
* Contributors: Jose Luis Blanco-Claraco

3.3.0 (2026-11-15)
------------------
* IMU preintegration (also with GTSAM 4.2): interpolated readings, tangential lever-arm term, gravity taken from T_enu_to_map.
* Motion-compensated GNSS factors with per-axis sigma floors.
* FactorTricycleKinematic: fix the arc-branch Jacobians.
* Contributors: Jose Luis Blanco-Claraco

3.2.0 (2026-11-01)
------------------
* New Pose3RotationYawBiasFactor: absolute attitude with a scalar azimuth bias variable (`#89 <https://github.com/MOLAorg/mola_state_estimation/issues/89>`_)
* Contributors: Jose Luis Blanco-Claraco

3.1.0 (2026-10-19)
------------------

3.0.4 (2026-10-09)
------------------

3.0.3 (2026-10-06)
------------------

3.0.2 (2026-10-01)
------------------
* Fix build against GTSAM 4.3.0 builds without NoiseModelFactorN.h
* Contributors: Jose Luis Blanco-Claraco

3.0.1 (2026-09-28)
------------------
* Fix build against GTSAM >= 4.3
* Contributors: Jose Luis Blanco-Claraco

3.0.0 (2026-09-28)
------------------
* Port to MRPT 3.x
* Fuse IMU absolute attitude into georeferencing and state estimation
* Add MapGravityFactor: unary gravity-leveling in a z-up map frame
* Contributors: Jose Luis Blanco-Claraco

2.4.2 (2026-06-04)
------------------

2.4.1 (2026-06-02)
------------------

2.4.0 (2026-05-11)
------------------
* Merge pull request `#30 <https://github.com/MOLAorg/mola_state_estimation/issues/30>`_ from MOLAorg/bump-cmake-version
  bump min req cmake version to 3.22
* bump min req cmake version to 3.22
* Contributors: Jose Luis Blanco-Claraco

2.3.1 (2026-05-04)
------------------

2.3.0 (2026-04-29)
------------------

2.2.0 (2026-03-03)
------------------

2.1.0 (2026-02-14)
------------------

2.0.1 (2026-01-15)
------------------
* Fix potential bug in sm_georeferencing
* Merge pull request `#11 <https://github.com/MOLAorg/mola_state_estimation/issues/11>`_ from MOLAorg/feat/improve-docs
  Improve docs for mola_gtsam_factors
* Improve docs for mola_gtsam_factors
* Contributors: Jose Luis Blanco-Claraco

2.0.0 (2026-01-14)
------------------
* Merge pull request `#7 <https://github.com/MOLAorg/mola_state_estimation/issues/7>`_ from MOLAorg/feature/tricycle-kinematic
  Add tricycle kinematics
* fix jacobians
* remove now unused ctor param
* Fix build for gtsam>=4.3
* Copyright year bump
* Add FactorTricycleKinematic
* Merge pull request `#9 <https://github.com/MOLAorg/mola_state_estimation/issues/9>`_ from MOLAorg/fix/build-deps
  Fix wrong dep name
* Fix wrong dep name
* Merge pull request `#5 <https://github.com/MOLAorg/mola_state_estimation/issues/5>`_ from MOLAorg/feature/fuse-gnss-imu-odom
  Refactor: new packages mola_georeferencing, mola_gtsam_factors, functional smoother state estimator
* fixed imu acc gravity alignment
* add IMU+GPS  based azimuth estimation
* Refactor: symbolic factor classes moved as internal smoother classes
* Make mola_gtsam_factors non headers-only and rename GNSS2ENU as GnssEnu for consistency
* implement correct auto geo-referenciation
* refactor to use Pose3 instead of P+R
* One further fix for cmake
* integrate code coverage in cmake
* package.xml: add FILE to license tags
* Fix build with gtsam>2.3
* Refactor to expose all gtsam factors into a new library 'mola_gtsam_factors'
* Contributors: Jose Luis Blanco-Claraco
