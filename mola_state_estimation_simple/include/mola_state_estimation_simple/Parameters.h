/*               _
 _ __ ___   ___ | | __ _
| '_ ` _ \ / _ \| |/ _` | Modular Optimization framework for
| | | | | | (_) | | (_| | Localization and mApping (MOLA)
|_| |_| |_|\___/|_|\__,_| https://github.com/MOLAorg/mola

 Copyright (C) 2018-2026 Jose Luis Blanco, University of Almeria,
                         and individual contributors.
 SPDX-License-Identifier: GPL-3.0
 See LICENSE for full license information.
 Closed-source licenses available upon request, for this odometry package
 alone or in combination with the complete SLAM system.
*/

/**
 * @file   Parameters.h
 * @brief  Parameters for StateEstimationSimple
 * @author Jose Luis Blanco Claraco
 * @date   Jan 22, 2024
 */

#pragma once

#include <mrpt/containers/yaml.h>
#include <mrpt/math/TPoint3D.h>
#include <mrpt/math/TTwist3D.h>

namespace mola::state_estimation_simple
{
/** Parameters needed by StateEstimationSimple.
 *
 * \ingroup mola_state_estimation_grp
 */
class Parameters
{
   public:
    Parameters() = default;

    /// Loads all parameters from a YAML map node.
    void loadFrom(const mrpt::containers::yaml& cfg);

    /** Valid estimations will be extrapolated only up to this time since the
     * last incorporated observation. */
    double max_time_to_use_velocity_model = 2.0;  // [s]

    /** Optional initial guess for the twist. The seed stays in effect until it
     *  is overwritten by an accepted velocity update: fuse_odometry(),
     *  fuse_imu(), fuse_twist(), or a second fuse_pose() only consume it when
     *  their data actually yields a valid, time-bearing velocity update
     *  within the velocity-model window (see max_time_to_use_velocity_model);
     *  otherwise the seed remains available. Useful for datasets that start
     *  already in motion (e.g. a highway-speed KITTI sequence), where waiting
     *  for two ICP poses to derive velocity would give the first scan's ICP
     *  prior no usable motion guess. */
    mrpt::math::TTwist3D initial_twist;

    /// Uncertainty of initial_twist, expressed as a one-sigma value applied
    /// to its linear (vx,vy,vz) and angular (wx,wy,wz) components.
    double initial_twist_sigma_lin = 20.0;  // [m/s]
    double initial_twist_sigma_ang = 3.0;  // [rad/s]

    double sigma_random_walk_acceleration_linear  = 1.0;  // [m/s²]
    double sigma_random_walk_acceleration_angular = 10.0;  // [rad/s²]

    double sigma_relative_pose_linear  = 1.0;  // [m]
    double sigma_relative_pose_angular = 0.1;  // [rad]

    double sigma_imu_angular_velocity = 0.05;  // [rad/s]

    /** \name Wheel-odometry velocity fusion (fuse_odometry(), CObservationOdometry
     *  readings with hasVelocities=true)
     *  Kept tighter than sigma_relative_pose_linear/angular by default: wheel
     *  encoders give a direct, uncontaminated velocity reading over one control
     *  cycle, unlike a pose difference derived from ICP or another lower-rate
     *  source. Lower further for platforms with known-accurate encoders and no
     *  wheel slip; raise for loose terrain (mud, gravel, vegetation) where slip
     *  makes the reading less trustworthy than these defaults assume.
     *  @{ */
    double sigma_wheel_odom_linear_vel  = 0.1;  // [m/s]
    double sigma_wheel_odom_angular_vel = 0.05;  // [rad/s]
    /** @} */

    /** If true, velocity estimates are smoothed via a per-component scalar
     *  Kalman filter. The process noise reuses
     *  sigma_random_walk_acceleration_linear/angular [m/s^2, rad/s^2], and
     *  measurement noise comes from the covariance already computed by each
     *  fuse_*() call. Default: true.
     *
     *  Enabled by default because raw velocities are obtained by differentiating
     *  consecutive poses (pose increment / dt), which amplifies pose noise; that
     *  velocity is then fed back into the LiDAR-odometry motion model (ICP
     *  initial guess + prior), so without smoothing the loop can oscillate.
     *  Set to false to recover the legacy direct pass-through behavior. */
    bool velocity_filter_enabled = true;

    bool enforce_planar_motion = false;

    /** \name Inertial propagation between pose updates (opt-in)
     *  If enabled, estimated_navstate() propagates the last fused pose with the
     *  IMU readings received since then, instead of extrapolating a constant
     *  twist: the gyroscope integrates orientation, and the accelerometer
     *  (minus gravity) velocity and position. This predicts accelerations,
     *  and keeps predicting across a gap in pose updates (e.g. a few rejected
     *  LiDAR scans in a row) for up to imu_propagation_max_time, which may be
     *  longer than max_time_to_use_velocity_model.
     *
     *  Requires an IMU with accelerometer, and a reference frame whose +Z
     *  points up (gravity along -Z), e.g. one initialized from IMU pitch/roll.
     *  The IMU lever arm is neglected. Without IMU readings covering the
     *  queried interval, the constant-twist extrapolation is used. The
     *  accelerometer units are given by imu_accel_scale, or decided
     *  automatically: units of g if the mean norm of the valid readings
     *  (finite, not near zero) over their first 0.5 s is below 3, else m/s².
     *  Propagation is not used until then.
     *  @{ */
    bool   imu_propagation          = false;
    double imu_propagation_max_time = 2.0;  // [s]
    double gravity_magnitude        = 9.81;  // [m/s²]
    /// Accelerometer noise, bias and gravity leakage from attitude errors,
    /// used to grow the position uncertainty of a propagated pose [m/s²].
    double imu_propagation_sigma_acc = 0.5;
    /// Random walk of the estimated acceleration bias [m/s²/sqrt(s)].
    double imu_propagation_sigma_bias = 0.1;
    /// Noise of the motion between two consecutive poses, for the velocity that
    /// the propagation starts from, and floor of the position uncertainty of a
    /// propagated pose [m]. It does not change the constant-twist model. If it is
    /// much larger than the actual error of the poses, the velocity is corrected
    /// too slowly and mostly integrates the errors of the accelerometer.
    /// 0: that of sigma_relative_pose_linear.
    double imu_propagation_sigma_position = 0;
    /// Multiplier taking the accelerometer readings to m/s² (>= 0). 0: automatic.
    double imu_accel_scale = 0;

    /// The value in use of imu_propagation_sigma_position [m].
    [[nodiscard]] double sigma_position_for_imu_propagation() const
    {
        return imu_propagation_sigma_position > 0 ? imu_propagation_sigma_position
                                                  : sigma_relative_pose_linear;
    }
    /** @} */

    /// regex for IMU sensor labels (ROS topics) to accept as IMU readings.
    std::string do_process_imu_labels_re = ".*";

    /// regex for odometry inputs labels (ROS topics) to be accepted as inputs
    std::string do_process_odometry_labels_re = ".*";

    /** Allow fusing CObservationRobotPose observations labeled "ground_truth",
     *  which is how MOLA's dataset sources publish their reference trajectory.
     *  Off by default: fusing it makes any accuracy number measured against
     *  that same trajectory meaningless. */
    bool fuse_ground_truth_label = false;

    /// regex for GNSS (GPS) labels (ROS topics) to be accepted as inputs
    std::string do_process_gnss_labels_re = ".*";

    /** \name GNSS (GPS/RTK) absolute-position fusion
     *  When enabled AND a geo-reference has been provided (see
     *  StateEstimationSimple::set_geo_reference), low-uncertainty GNSS fixes
     *  (e.g. RTK) nudge the pose anchor toward the absolute map-frame position
     *  to arrest slow drift, without collapsing the ICP prior below what the
     *  motion model needs to cover the next step.
     *  @{ */

    /// Master switch. Default false preserves the legacy "GNSS ignored" behavior.
    bool gnss_enabled = false;

    /** Reject any GNSS fix whose reported horizontal sigma
     *  (sqrt of the larger of the ENU east/north variances) exceeds this [m].
     *  The default 0.20 m cleanly selects RTK-fixed samples and rejects
     *  RTK-float / no-fix (and the UINT32_MAX no-fix covariance sentinel). */
    double gnss_max_horizontal_sigma = 0.20;  // [m]

    /** Lower bound on the horizontal measurement sigma actually used to correct
     *  the anchor [m]. A 2 cm RTK fix is softened to this floor so the prior
     *  Gaussian sent to the ICP still spans the next-step motion at speed. */
    double gnss_min_sigma_floor_xy = 0.10;  // [m]

    /// Same floor for the vertical component [m] (used only if gnss_fuse_z).
    double gnss_min_sigma_floor_z = 0.30;  // [m]

    /** If true, also correct the Z of the anchor. Default false: vehicle-frame
     *  vertical is usually poorly observed and GNSS altitude is noisier. */
    bool gnss_fuse_z = false;

    /** @} */
};

}  // namespace mola::state_estimation_simple
