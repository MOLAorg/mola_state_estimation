^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
Changelog for package mola_georeferencing
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

3.7.0 (2026-12-29)
------------------
* Merge pull request `#146 <https://github.com/MOLAorg/mola_state_estimation/issues/146>`_ from MOLAorg/fix/respect-build-testing
  Respect BUILD_TESTING in every package
* Contributors: Jose Luis Blanco-Claraco

3.6.0 (2026-12-11)
------------------

3.5.0 (2026-12-01)
------------------
* Remove build compatibility code for mp2p_icp < 2.5.0. (`#132 <https://github.com/MOLAorg/mola_state_estimation/issues/132>`_)
* Contributors: Jose Luis Blanco-Claraco

3.4.0 (2026-11-20)
------------------

3.3.0 (2026-11-15)
------------------
* Exact GTSAM->MRPT SE(3) pose covariance conversions.
* IMU attitude sigmas; azimuth along the ENU vertical instead of the sensor z axis.
* recenter_georeference(): use the same T_enu_to_map convention as the rest of the code.
* Contributors: Jose Luis Blanco-Claraco

3.2.0 (2026-11-01)
------------------
* mola-trajectory-georef: accept YAML geo-referencing files, as sm2mm and mm-georef do (`#88 <https://github.com/MOLAorg/mola_state_estimation/issues/88>`_)
* Contributors: Jose Luis Blanco-Claraco

3.1.0 (2026-10-19)
------------------

3.0.4 (2026-10-09)
------------------

3.0.3 (2026-10-06)
------------------
* Fix deprecated CPose3D::getYawPitchRoll() and unchecked nodiscard load results
* Contributors: Jose Luis Blanco-Claraco

3.0.2 (2026-10-01)
------------------

3.0.1 (2026-09-28)
------------------

3.0.0 (2026-09-28)
------------------
* Port to MRPT 3.x
* Keep P(i) in the map frame so GNSS and IMU factors agree; share one keyframe time reference between the diagnostic dumps
* Georeferencing with IMU: prefer gravity alignment from averaged velocity windows
* Add MOLA_SM_GEOREF_PRINT_LARGE_FACTOR_ERRORS diagnostic
* Don't let GNSS altitude drift hide an unobservable azimuth; warn when IMU attitude alignment has no orientation data to use
* Fix missing iomanip include
* Add georeferencing test for GNSS sensorPose antenna offset
* Fuse IMU absolute attitude into georeferencing and state estimation
* Optional georeferencing ENU custom origin; tunable GNSS Huber kernel threshold; harden fuse_gnss()/recenter_georeference()
* Detect degenerate GNSS configurations
* Expose new params in the georeference CLI app
* Contributors: Jose Luis Blanco-Claraco

2.4.2 (2026-06-04)
------------------

2.4.1 (2026-06-02)
------------------
* cmake: remove mola_yaml as dep, added GTSAM as public dep
* Contributors: Jose Luis Blanco-Claraco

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
* FIX: Filter out invalid geodetic coordinates (0,0,0)
* Merge pull request `#20 <https://github.com/MOLAorg/mola_state_estimation/issues/20>`_ from MOLAorg/fix/wrong-enu-map-transform
  FIX: Wrong transformation applied to ENU-MAP
* FIX: Wrong transformation applied to ENU-MAP
* Merge pull request `#19 <https://github.com/MOLAorg/mola_state_estimation/issues/19>`_ from MOLAorg/feat/georef-output-yaml
  mola-sm-georeferencing: support yaml output format
* mola-sm-georeferencing: support yaml output format
* Contributors: Jose Luis Blanco-Claraco

2.2.0 (2026-03-03)
------------------
* Merge pull request `#18 <https://github.com/MOLAorg/mola_state_estimation/issues/18>`_ from MOLAorg/fix/should-fail-on-missing-mm
  Add guards against failures for missing input .mm files
* Add guards against failures for missing input .mm files
* Merge pull request `#17 <https://github.com/MOLAorg/mola_state_estimation/issues/17>`_ from MOLAorg/feat/mm-add-geodetic-handle-null-geodetics
  mola-mm-add-geodetic: Don't create output map if input geodetics are …
* mola-mm-add-geodetic: Don't create output map if input geodetics are missing.
  We may still have a valid input .georef, obtained from IMU only, but without geodetics coordinates
* Merge pull request `#16 <https://github.com/MOLAorg/mola_state_estimation/issues/16>`_ from MOLAorg/feat/imu-align-without-gps
  Use IMU even without GPS data
* improved unit tests
* fix potential UB
* Use IMU even without GPS data
* IMU frames: use averaged gravity measurements per key-frame
* Merge pull request `#15 <https://github.com/MOLAorg/mola_state_estimation/issues/15>`_ from MOLAorg/fix/use-lvb
  georeferencing: correctly use IMU data in the LocalVelocityBuffer too…
* georeferencing: correctly use IMU data in the LocalVelocityBuffer too for gravity alignment
* Merge pull request `#14 <https://github.com/MOLAorg/mola_state_estimation/issues/14>`_ from MOLAorg/feature/use-imu-for-georef-hint
  Feature/use-imu-for-georef-hint
* Fix potential errors
* georeferencing now optionally uses IMU acceleration measurements to help with gravity-alignment
* Contributors: Jose Luis Blanco-Claraco

2.1.0 (2026-02-14)
------------------
* simplemap_georeference(): returns std::optional to reflect lack of GNSS data enough
* Merge pull request `#12 <https://github.com/MOLAorg/mola_state_estimation/issues/12>`_ from MOLAorg/feat/mm-geodetic
  Feat/mm-geodetic
* Add mola-mm-add-geodetic-cli app
* Contributors: Jose Luis Blanco-Claraco

2.0.1 (2026-01-15)
------------------
* Fix potential bug in sm_georeferencing
* Merge pull request `#11 <https://github.com/MOLAorg/mola_state_estimation/issues/11>`_ from MOLAorg/feat/improve-docs
  Improve docs for mola_gtsam_factors
* Add missing #include for gtsam
* Contributors: Jose Luis Blanco-Claraco

2.0.0 (2026-01-14)
------------------
* Merge pull request `#7 <https://github.com/MOLAorg/mola_state_estimation/issues/7>`_ from MOLAorg/feature/tricycle-kinematic
  Add tricycle kinematics
* lint clean ups
* Copyright year bump
* Merge pull request `#10 <https://github.com/MOLAorg/mola_state_estimation/issues/10>`_ from MOLAorg/feature/add-georef-tests
  Add georeference unit tests
* Add georef unit test
* Merge pull request `#5 <https://github.com/MOLAorg/mola_state_estimation/issues/5>`_ from MOLAorg/feature/fuse-gnss-imu-odom
  Refactor: new packages mola_georeferencing, mola_gtsam_factors, functional smoother state estimator
* Make mola_gtsam_factors non headers-only and rename GNSS2ENU as GnssEnu for consistency
* process CObservationRobotPose
* integrate code coverage in cmake
* package.xml: add FILE to license tags
* Refactor to expose all gtsam factors into a new library 'mola_gtsam_factors'
* new package mola_georeferencing, imported and refactored from mola_sm_loop_closure
* Contributors: Jose Luis Blanco-Claraco
