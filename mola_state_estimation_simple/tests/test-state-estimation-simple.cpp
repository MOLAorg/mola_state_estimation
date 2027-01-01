/* _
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
 * @file   test-state-estimation-simple.cpp
 * @brief  Unit tests for StateEstimationSimple
 * @author Jose Luis Blanco Claraco
 * @date   Dec 10, 2025
 */

#include <mola_state_estimation_simple/StateEstimationSimple.h>
#include <mrpt/core/get_env.h>
#include <mrpt/obs/CObservationGPS.h>
#include <mrpt/obs/CObservationIMU.h>
#include <mrpt/obs/CObservationRobotPose.h>
#include <mrpt/obs/gnss_messages.h>
#include <mrpt/poses/CPose3D.h>
#include <mrpt/system/filesystem.h>
#include <mrpt/topography/conversions.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <future>
#include <iostream>
#include <thread>
#include <utility>
#include <vector>

using namespace std::string_literals;
using namespace mrpt::literals;

namespace
{
const bool VERBOSE = mrpt::get_env<bool>("VERBOSE", false);

// Helper to create a configuration
mrpt::containers::yaml get_default_config()
{
    const char* yaml_text = R"###(
params:
    max_time_to_use_velocity_model: 2.0
    sigma_random_walk_acceleration_linear: 1.0
    sigma_random_walk_acceleration_angular: 1.0
    sigma_relative_pose_linear: 0.1
    sigma_relative_pose_angular: 0.1
    sigma_imu_angular_velocity: 0.05
    enforce_planar_motion: false
)###";
    return mrpt::containers::yaml::FromText(yaml_text);
}

// --------------------------------------------------------------------------
// Test 1: Pose Fusion & Twist Calculation
// --------------------------------------------------------------------------
// Feed two poses. The estimator should calculate the velocity (twist) between
// them and be able to extrapolate to a future time.
void test_pose_and_twist()
{
    std::cout << "[Test 1] Pose Fusion & Twist Calculation... ";

    mola::state_estimation_simple::StateEstimationSimple estimator;
    estimator.setMinLoggingLevel(mrpt::system::LVL_DEBUG);
    estimator.initialize(get_default_config());

    const double v_x = 2.0;  // m/s

    // t=0: Initial Pose at origin
    {
        auto pdf = mrpt::poses::CPose3DPDFGaussian(
            mrpt::poses::CPose3D::Identity(), mrpt::math::CMatrixDouble66::Identity());
        estimator.fuse_pose(mrpt::Clock::fromDouble(0.0), pdf, "map");
    }

    // t=1: Moved 2 meters in X
    {
        auto pdf = mrpt::poses::CPose3DPDFGaussian(
            mrpt::poses::CPose3D(v_x, 0, 0), mrpt::math::CMatrixDouble66::Identity());
        estimator.fuse_pose(mrpt::Clock::fromDouble(1.0), pdf, "map");
    }

    // Check 1: Twist should have been calculated
    auto twistOpt = estimator.get_last_twist();
    ASSERT_(twistOpt.has_value());
    ASSERT_NEAR_(twistOpt->vx, v_x, 1e-3);
    ASSERT_NEAR_(twistOpt->vy, 0.0, 1e-3);

    // Check 2: Extrapolation to t=1.5
    // Should be at x = 2.0 + (0.5 * 2.0) = 3.0
    auto stateOpt = estimator.estimated_navstate(mrpt::Clock::fromDouble(1.5), "map");
    ASSERT_(stateOpt.has_value());
    ASSERT_NEAR_(stateOpt->pose.mean.x(), 3.0, 1e-3);

    std::cout << "OK\n";
}

// --------------------------------------------------------------------------
// Test 2: Odometry Fusion
// --------------------------------------------------------------------------
// Initialize, then feed differential odometry.
void test_odometry_fusion()
{
    std::cout << "[Test 2] Odometry Fusion... ";

    mola::state_estimation_simple::StateEstimationSimple estimator;
    estimator.setMinLoggingLevel(mrpt::system::LVL_DEBUG);
    estimator.initialize(get_default_config());

    // 1. Must initialize with a known pose
    estimator.fuse_pose(
        mrpt::Clock::fromDouble(0.0),
        mrpt::poses::CPose3DPDFGaussian(
            mrpt::poses::CPose3D::Identity(), mrpt::math::CMatrixDouble66::Identity()),
        "map");

    // 2. Initialize Odometry baseline (t=0)
    {
        mrpt::obs::CObservationOdometry odom;
        odom.timestamp = mrpt::Clock::fromDouble(0.0);
        odom.odometry  = mrpt::poses::CPose2D::Identity();
        estimator.fuse_odometry(odom);
    }

    estimator.fuse_pose(
        mrpt::Clock::fromDouble(0.1),
        mrpt::poses::CPose3DPDFGaussian(
            mrpt::poses::CPose3D::Identity(), mrpt::math::CMatrixDouble66::Identity()),
        "map");

    // 3. Feed Odometry increment (t=1)
    // Robot moved 1m in X according to wheel encoders
    {
        mrpt::obs::CObservationOdometry odom;
        odom.timestamp = mrpt::Clock::fromDouble(1.0);
        odom.odometry  = mrpt::poses::CPose2D(1.0, 0, 0);  // 1m forward

        // Could be: estimator.fuse_odometry(odom);
        // But let's test the RawDataConsumer API:
        estimator.onNewObservation(std::make_shared<const mrpt::obs::CObservationOdometry>(odom));
    }

    // Check: Current state should reflect the odometry increment
    // Note: StateEstimationSimple logic sums the increment to the last pose.
    auto stateOpt = estimator.estimated_navstate(mrpt::Clock::fromDouble(1.0), "map");
    ASSERT_(stateOpt.has_value());
    ASSERT_NEAR_(stateOpt->pose.mean.x(), 1.0, 1e-3);

    std::cout << "OK\n";
}

// --------------------------------------------------------------------------
// Test 2b: Pre-anchor odometry is discarded, not carried across fuse_pose()
// --------------------------------------------------------------------------
// Odometry can start streaming before the first LiDAR pose is ever fused
// (fuse_odometry() is called with no last_pose yet, so it records a baseline
// but applies no increment). That baseline must not survive past the first
// fuse_pose(): otherwise the next post-anchor odometry reading computes its
// delta against a pre-anchor value, injecting motion that predates the
// anchor into the fresh pose.
void test_pre_anchor_odometry_discarded()
{
    std::cout << "[Test 2b] Pre-anchor odometry discarded at first fuse_pose()... ";

    mola::state_estimation_simple::StateEstimationSimple estimator;
    estimator.setMinLoggingLevel(mrpt::system::LVL_DEBUG);
    estimator.initialize(get_default_config());

    // 1. Odometry arrives BEFORE any pose: records a baseline, no last_pose
    //    to apply an increment to yet.
    {
        mrpt::obs::CObservationOdometry odom;
        odom.timestamp = mrpt::Clock::fromDouble(0.0);
        odom.odometry  = mrpt::poses::CPose2D::Identity();
        estimator.fuse_odometry(odom);
    }
    // 2. More pre-anchor motion: if this baseline survived to after the
    //    anchor, the next post-anchor reading would jump by ~5m.
    {
        mrpt::obs::CObservationOdometry odom;
        odom.timestamp = mrpt::Clock::fromDouble(0.5);
        odom.odometry  = mrpt::poses::CPose2D(5.0, 0, 0);
        estimator.fuse_odometry(odom);
    }

    // 3. First LiDAR pose ever: the anchor. A second call at the same
    //    position follows immediately, purely so estimated_navstate() below
    //    has a twist to work with (it needs two consecutive per-source poses
    //    to compute one, per fuse_pose()'s own logic) -- unrelated to what
    //    this test is actually checking.
    estimator.fuse_pose(
        mrpt::Clock::fromDouble(1.0),
        mrpt::poses::CPose3DPDFGaussian(
            mrpt::poses::CPose3D::Identity(), mrpt::math::CMatrixDouble66::Identity()),
        "map");
    estimator.fuse_pose(
        mrpt::Clock::fromDouble(1.05),
        mrpt::poses::CPose3DPDFGaussian(
            mrpt::poses::CPose3D::Identity(), mrpt::math::CMatrixDouble66::Identity()),
        "map");

    // 4. First post-anchor odometry reading: must only re-establish the
    //    baseline (no increment applied yet), NOT jump by "0.1 - 5.0".
    {
        mrpt::obs::CObservationOdometry odom;
        odom.timestamp = mrpt::Clock::fromDouble(1.1);
        odom.odometry  = mrpt::poses::CPose2D(0.1, 0, 0);
        estimator.fuse_odometry(odom);
    }
    {
        auto stateOpt = estimator.estimated_navstate(mrpt::Clock::fromDouble(1.1), "map");
        ASSERT_(stateOpt.has_value());
        ASSERT_NEAR_(stateOpt->pose.mean.x(), 0.0, 1e-3);
    }

    // 5. Second post-anchor reading: NOW a real 0.1m increment applies,
    //    relative to step 4's baseline.
    {
        mrpt::obs::CObservationOdometry odom;
        odom.timestamp = mrpt::Clock::fromDouble(1.2);
        odom.odometry  = mrpt::poses::CPose2D(0.2, 0, 0);
        estimator.fuse_odometry(odom);
    }
    {
        auto stateOpt = estimator.estimated_navstate(mrpt::Clock::fromDouble(1.2), "map");
        ASSERT_(stateOpt.has_value());
        ASSERT_NEAR_(stateOpt->pose.mean.x(), 0.1, 1e-3);
    }

    std::cout << "OK\n";
}

// --------------------------------------------------------------------------
// Test 3: IMU Fusion (Angular Velocity)
// --------------------------------------------------------------------------
// The simple estimator uses IMU to overwrite the angular velocity (twist)
// for extrapolation.
void test_imu_angular_velocity()
{
    std::cout << "[Test 3] IMU Angular Velocity... ";

    mola::state_estimation_simple::StateEstimationSimple estimator;
    estimator.setMinLoggingLevel(mrpt::system::LVL_DEBUG);
    estimator.initialize(get_default_config());

    // Initialize at origin
    estimator.fuse_pose(
        mrpt::Clock::fromDouble(0.0),
        mrpt::poses::CPose3DPDFGaussian(
            mrpt::poses::CPose3D::Identity(), mrpt::math::CMatrixDouble66::Identity()),
        "map");

    // Force a twist via IMU at t=0.1
    // Rotating around Z at 1.0 rad/s
    {
        mrpt::obs::CObservationIMU imu;
        imu.timestamp = mrpt::Clock::fromDouble(0.1);
        imu.set(mrpt::obs::IMU_WX, 0.0);
        imu.set(mrpt::obs::IMU_WY, 0.0);
        imu.set(mrpt::obs::IMU_WZ, 1.0);  // 1 rad/s
        imu.sensorPose = mrpt::poses::CPose3D::Identity();  // IMU aligned with body

        // Could be also: estimator.fuse_imu(imu);
        estimator.onNewObservation(std::make_shared<const mrpt::obs::CObservationIMU>(imu));
    }

    // Check if twist was updated
    auto twist = estimator.get_last_twist();
    ASSERT_(twist.has_value());
    ASSERT_NEAR_(twist->wz, 1.0, 1e-3);

    // Predict state at t=1.1 (delta = 1.0s from last *twist* update?
    // Wait, estimated_navstate calculates dt from last_pose_obs_tim (t=0.0)
    // So dt = 1.1s.
    // Rotation = w * dt = 1.0 * 1.1 = 1.1 rad.
    auto stateOpt = estimator.estimated_navstate(mrpt::Clock::fromDouble(1.1), "map");

    ASSERT_(stateOpt.has_value());

    const auto [y, p, r] = stateOpt->pose.mean.getYawPitchRoll();

    // Logic check: The class uses the *last stored twist* to extrapolate from *last stored pose*.
    // Last pose t=0.0. Last twist is the one set by IMU. Target t=1.1. dt=1.1.
    // Expected yaw = 1.1 rad.
    ASSERT_NEAR_(y, 1.1, 1e-3);

    std::cout << "OK\n";
}

// --------------------------------------------------------------------------
// Test 4: Planar Motion Enforcement
// --------------------------------------------------------------------------
// Verify that Z, Pitch, and Roll are zeroed out if config requests it.
void test_planar_motion()
{
    std::cout << "[Test 4] Planar Motion Constraint... ";

    mola::state_estimation_simple::StateEstimationSimple estimator;
    auto                                                 cfg = get_default_config();
    cfg["params"]["enforce_planar_motion"]                   = true;
    estimator.initialize(cfg);

    // Feed a non-planar pose (Z height, Roll, Pitch)
    auto nonPlanarPose = mrpt::poses::CPose3D::FromXYZYawPitchRoll(
        1.0, 2.0, 5.0,  // X, Y, Z=5
        1.0, 0.5, 0.2);  // Yaw, Pitch=0.5, Roll=0.2

    estimator.fuse_pose(
        mrpt::Clock::fromDouble(0.0),
        mrpt::poses::CPose3DPDFGaussian(nonPlanarPose, mrpt::math::CMatrixDouble66::Identity()),
        "map");
    estimator.fuse_pose(
        mrpt::Clock::fromDouble(0.05),
        mrpt::poses::CPose3DPDFGaussian(nonPlanarPose, mrpt::math::CMatrixDouble66::Identity()),
        "map");

    // Check immediate estimate
    auto stateOpt = estimator.estimated_navstate(mrpt::Clock::fromDouble(0.1), "map");

    ASSERT_(stateOpt.has_value());

    // Z should be 0, Pitch 0, Roll 0. X/Y/Yaw should remain (approximately).
    const auto& p = stateOpt->pose.mean;
    ASSERT_NEAR_(p.z(), 0.0, 1e-5);

    const auto [y, pit, rol] = p.getYawPitchRoll();
    ASSERT_NEAR_(pit, 0.0, 1e-5);
    ASSERT_NEAR_(rol, 0.0, 1e-5);
    ASSERT_NEAR_(y, 1.0, 1e-5);  // Yaw should be preserved

    std::cout << "OK\n";
}

// --------------------------------------------------------------------------
// Test 5: GNSS Ignored
// --------------------------------------------------------------------------
// Verify that GNSS messages don't crash the system (explicitly ignored in source).
void test_gnss_ignored()
{
    std::cout << "[Test 5] GNSS Ignored... ";

    mola::state_estimation_simple::StateEstimationSimple estimator;
    estimator.initialize(get_default_config());

    // Init
    estimator.fuse_pose(
        mrpt::Clock::fromDouble(0.0),
        mrpt::poses::CPose3DPDFGaussian(
            mrpt::poses::CPose3D::Identity(), mrpt::math::CMatrixDouble66::Identity()),
        "map");
    estimator.fuse_pose(
        mrpt::Clock::fromDouble(0.05),
        mrpt::poses::CPose3DPDFGaussian(
            mrpt::poses::CPose3D::Identity(), mrpt::math::CMatrixDouble66::Identity()),
        "map");

    // Feed GNSS
    mrpt::obs::CObservationGPS gps;
    gps.timestamp = mrpt::Clock::fromDouble(0.5);
    // Just ensure it doesn't throw
    try
    {
        estimator.fuse_gnss(gps);
    }
    catch (...)
    {
        std::cerr << "fuse_gnss threw an exception!\n";
        throw;
    }

    // State should remain unchanged/valid
    auto stateOpt = estimator.estimated_navstate(mrpt::Clock::fromDouble(0.0), "map");
    ASSERT_(stateOpt.has_value());

    std::cout << "OK\n";
}

// --------------------------------------------------------------------------
// Test 6: CObservationRobotPose via onNewObservation
// --------------------------------------------------------------------------
// Verify that incoming CObservationRobotPose observations are dispatched to
// fuse_pose(), and that a non-identity sensorPose is correctly compensated.
void test_robot_pose_observation()
{
    std::cout << "[Test 6] CObservationRobotPose dispatch... ";

    mola::state_estimation_simple::StateEstimationSimple estimator;
    estimator.setMinLoggingLevel(mrpt::system::LVL_DEBUG);
    estimator.initialize(get_default_config());

    const auto cov = mrpt::math::CMatrixDouble66::Identity();

    // t=0: Initial pose at origin via CObservationRobotPose
    {
        auto obs         = mrpt::obs::CObservationRobotPose::Create();
        obs->timestamp   = mrpt::Clock::fromDouble(0.0);
        obs->sensorLabel = "lidar_odom";
        obs->pose        = mrpt::poses::CPose3DPDFGaussian(mrpt::poses::CPose3D::Identity(), cov);
        estimator.onNewObservation(obs);
    }

    // t=1: Sensor reports pose (3,0,0) but the sensor is mounted 1m forward
    // of the vehicle frame. Vehicle pose should therefore be (2,0,0).
    {
        auto obs         = mrpt::obs::CObservationRobotPose::Create();
        obs->timestamp   = mrpt::Clock::fromDouble(1.0);
        obs->sensorLabel = "lidar_odom";
        obs->sensorPose  = mrpt::poses::CPose3D(1.0, 0, 0, 0, 0, 0);
        obs->pose        = mrpt::poses::CPose3DPDFGaussian(mrpt::poses::CPose3D(3.0, 0, 0), cov);
        estimator.onNewObservation(obs);
    }

    // Twist should reflect 2 m/s in X (vehicle frame went 0 -> 2 in 1 s)
    auto twistOpt = estimator.get_last_twist();
    ASSERT_(twistOpt.has_value());
    ASSERT_NEAR_(twistOpt->vx, 2.0, 1e-3);

    // Extrapolation to t=1.5 should give vehicle x = 2 + 0.5*2 = 3.0
    auto stateOpt = estimator.estimated_navstate(mrpt::Clock::fromDouble(1.5), "map");
    ASSERT_(stateOpt.has_value());
    ASSERT_NEAR_(stateOpt->pose.mean.x(), 3.0, 1e-3);

    std::cout << "OK\n";
}

// --------------------------------------------------------------------------
// Test 7: Mixed ICP + 3-D wheel-odometry source
// --------------------------------------------------------------------------
// LiDAR ICP supplies the ground-truth trajectory via fuse_pose() at 1 Hz.
// Wheel odometry arrives as CObservationRobotPose at 2 Hz and advances the
// state between ICP scans via fuse_odometry_3d_pose().
//
// Key invariants checked:
//  (a) The twist derived from two consecutive ICP poses is the true ICP-to-ICP
//      velocity and is NOT contaminated by odometry deltas applied to
//      state_.last_pose between those scans.
//  (b) estimated_navstate() extrapolates correctly from the odom-advanced pose
//      while an ICP scan is still pending.
//  (c) estimated_navstate() extrapolates correctly from the ICP pose once a
//      new scan has been fused.
void test_icp_and_3d_odometry_fusion()
{
    std::cout << "[Test 7] ICP + 3-D odometry fusion... ";

    mola::state_estimation_simple::StateEstimationSimple estimator;
    estimator.setMinLoggingLevel(mrpt::system::LVL_DEBUG);
    estimator.initialize(get_default_config());

    const auto   cov = mrpt::math::CMatrixDouble66::Identity();
    const double v_x = 1.0;  // m/s — robot moves steadily in +X

    // Helper: inject a CObservationRobotPose for the wheel-odometry source.
    auto send_wheel_odom = [&](double t, double x)
    {
        auto obs         = mrpt::obs::CObservationRobotPose::Create();
        obs->timestamp   = mrpt::Clock::fromDouble(t);
        obs->sensorLabel = "wheel_odom";
        obs->pose        = mrpt::poses::CPose3DPDFGaussian(mrpt::poses::CPose3D(x, 0, 0), cov);
        estimator.onNewObservation(obs);
    };

    // --- t=0: both sources initialise at origin ---
    estimator.fuse_pose(
        mrpt::Clock::fromDouble(0.0),
        mrpt::poses::CPose3DPDFGaussian(mrpt::poses::CPose3D::Identity(), cov), "map");
    send_wheel_odom(0.0, 0.0);

    // --- t=0.5: odom fires mid-scan, advancing state_.last_pose to x=0.5 ---
    send_wheel_odom(0.5, 0.5);

    // (b) Mid-scan extrapolation: odom twist (1 m/s) from (0.5,0,0) at t=0.5
    //     queried at t=0.7 → expected x = 0.5 + 1.0*0.2 = 0.7
    {
        auto s = estimator.estimated_navstate(mrpt::Clock::fromDouble(0.7), "map");
        ASSERT_(s.has_value());
        ASSERT_NEAR_(s->pose.mean.x(), 0.7, 1e-3);
    }

    // --- t=1: LiDAR ICP delivers the true vehicle position (1,0,0) ---
    estimator.fuse_pose(
        mrpt::Clock::fromDouble(1.0),
        mrpt::poses::CPose3DPDFGaussian(mrpt::poses::CPose3D(v_x, 0, 0), cov), "map");

    // (a) Twist must equal the ICP-to-ICP velocity (1.0 m/s).
    //     A regression would give 0.5 m/s because the broken code used the
    //     odom-advanced state_.last_pose=(0.5,0,0) as the base instead of the
    //     per-source ICP pose=(0,0,0).
    {
        auto tw = estimator.get_last_twist();
        ASSERT_(tw.has_value());
        ASSERT_NEAR_(tw->vx, v_x, 1e-3);
    }

    // (c) Post-ICP extrapolation: ICP pose (1,0,0) at t=1, query at t=1.5
    //     → expected x = 1.0 + 1.0*0.5 = 1.5
    {
        auto s = estimator.estimated_navstate(mrpt::Clock::fromDouble(1.5), "map");
        ASSERT_(s.has_value());
        ASSERT_NEAR_(s->pose.mean.x(), 1.5, 1e-3);
    }

    std::cout << "OK\n";
}

// --------------------------------------------------------------------------
// Test 8: Velocity Kalman filter
// --------------------------------------------------------------------------
// The filter should smooth pose-derived velocities. We feed three consecutive
// ICP pose pairs whose finite-difference velocities are 2.0, 3.0, 2.0 m/s.
// The middle "spike" (3.0) must be attenuated, and the estimate must then
// converge back toward 2.0 after the consistent third measurement.
//
// Parameters chosen so that smoothing is clearly visible:
//   sigma_relative_pose_linear = 1.0  -> R = 1.0  (m/s)^2 at dt=1 s
//   sigma_random_walk_acceleration_linear = 0.1  -> process noise = 0.01/step
//
// Analytic values for the linear vx component (dt=1 s throughout):
//   After t=1 (bootstrap): vx = 2.0, P = 1.0
//   After t=2 (raw 3.0):   P_pred=1.01, K=0.5025, vx=2.502, P=0.502
//   After t=3 (raw 2.0):   P_pred=0.512, K=0.339, vx=2.332
void test_velocity_kalman_filter()
{
    std::cout << "[Test 8] Velocity Kalman filter... ";

    const char* yaml_text = R"###(
params:
    max_time_to_use_velocity_model: 5.0
    sigma_random_walk_acceleration_linear: 0.1
    sigma_random_walk_acceleration_angular: 0.1
    sigma_relative_pose_linear: 1.0
    sigma_relative_pose_angular: 1.0
    sigma_imu_angular_velocity: 0.05
    velocity_filter_enabled: true
    enforce_planar_motion: false
)###";

    // ---- Test A: filter ON -----------------------------------------------
    {
        mola::state_estimation_simple::StateEstimationSimple est;
        est.initialize(mrpt::containers::yaml::FromText(yaml_text));

        const auto cov = mrpt::math::CMatrixDouble66::Identity();

        // t=0: origin
        est.fuse_pose(
            mrpt::Clock::fromDouble(0.0),
            mrpt::poses::CPose3DPDFGaussian(mrpt::poses::CPose3D::Identity(), cov), "map");

        // t=1: x=2 -> raw vx=2.0, bootstrap
        est.fuse_pose(
            mrpt::Clock::fromDouble(1.0),
            mrpt::poses::CPose3DPDFGaussian(mrpt::poses::CPose3D(2.0, 0, 0), cov), "map");

        ASSERT_(est.get_last_twist().has_value());
        const double vx_after_t1 = est.get_last_twist()->vx;
        ASSERT_NEAR_(vx_after_t1, 2.0, 1e-6);

        // t=2: x=5 -> raw vx=3.0, spike -- filtered result must be strictly
        // between 2.0 and 3.0.
        est.fuse_pose(
            mrpt::Clock::fromDouble(2.0),
            mrpt::poses::CPose3DPDFGaussian(mrpt::poses::CPose3D(5.0, 0, 0), cov), "map");

        ASSERT_(est.get_last_twist().has_value());
        const double vx_after_spike = est.get_last_twist()->vx;
        ASSERT_(vx_after_spike > 2.0);
        ASSERT_(vx_after_spike < 3.0);
        // Expected ~2.502 -- check with generous tolerance.
        ASSERT_NEAR_(vx_after_spike, 2.502, 0.01);

        // t=3: x=7 -> raw vx=2.0 -- filter must start converging back below the
        // spike value.
        est.fuse_pose(
            mrpt::Clock::fromDouble(3.0),
            mrpt::poses::CPose3DPDFGaussian(mrpt::poses::CPose3D(7.0, 0, 0), cov), "map");

        ASSERT_(est.get_last_twist().has_value());
        const double vx_converging = est.get_last_twist()->vx;
        ASSERT_(vx_converging < vx_after_spike);
        ASSERT_(vx_converging > 2.0);
    }

    // ---- Test B: filter OFF (baseline -- raw finite-difference) ----------
    {
        const char*                                          yaml_no_filter = R"###(
params:
    max_time_to_use_velocity_model: 5.0
    sigma_random_walk_acceleration_linear: 0.1
    sigma_random_walk_acceleration_angular: 0.1
    sigma_relative_pose_linear: 1.0
    sigma_relative_pose_angular: 1.0
    sigma_imu_angular_velocity: 0.05
    velocity_filter_enabled: false
    enforce_planar_motion: false
)###";
        mola::state_estimation_simple::StateEstimationSimple est;
        est.initialize(mrpt::containers::yaml::FromText(yaml_no_filter));

        const auto cov = mrpt::math::CMatrixDouble66::Identity();

        est.fuse_pose(
            mrpt::Clock::fromDouble(0.0),
            mrpt::poses::CPose3DPDFGaussian(mrpt::poses::CPose3D::Identity(), cov), "map");
        est.fuse_pose(
            mrpt::Clock::fromDouble(1.0),
            mrpt::poses::CPose3DPDFGaussian(mrpt::poses::CPose3D(2.0, 0, 0), cov), "map");
        est.fuse_pose(
            mrpt::Clock::fromDouble(2.0),
            mrpt::poses::CPose3DPDFGaussian(mrpt::poses::CPose3D(5.0, 0, 0), cov), "map");

        // Without filter the spike is passed through unchanged.
        ASSERT_(est.get_last_twist().has_value());
        ASSERT_NEAR_(est.get_last_twist()->vx, 3.0, 1e-6);
    }

    std::cout << "OK\n";
}

// --------------------------------------------------------------------------
// Test 9: Multi-rate interleaved IMU + lagging LiDAR poses
// --------------------------------------------------------------------------
// Reproduces the real LIO timing: a high-rate IMU with near-real-time stamps,
// interleaved with lower-rate LiDAR poses whose (mid-scan, post-ICP) stamps lag
// the IMU stream. The poses encode a constant 1 m/s motion plus an alternating
// per-scan offset, so the raw finite-difference velocity oscillates 0.5<->1.5.
//
// With the filter OFF the oscillation passes straight through. With the filter
// ON and per-component clocks, the linear velocity is (a) actually updated --
// the lagging poses are NOT rejected as backwards-in-time against the
// IMU-advanced clock, which used to starve the linear velocity to zero -- and
// (b) smoothed toward the true 1 m/s.
//
// Returns the max |vx - 1.0| over the second half of the run.
double run_interleaved_linear_velocity(bool filter_enabled)
{
    const std::string yaml_text =
        "params:\n"
        "    max_time_to_use_velocity_model: 5.0\n"
        "    sigma_random_walk_acceleration_linear: 0.5\n"
        "    sigma_random_walk_acceleration_angular: 0.5\n"
        "    sigma_relative_pose_linear: 0.1\n"
        "    sigma_relative_pose_angular: 0.1\n"
        "    sigma_imu_angular_velocity: 0.05\n"
        "    velocity_filter_enabled: "s +
        (filter_enabled ? "true" : "false") +
        "\n"
        "    enforce_planar_motion: false\n";

    mola::state_estimation_simple::StateEstimationSimple est;
    est.initialize(mrpt::containers::yaml::FromText(yaml_text));

    const auto   cov    = mrpt::math::CMatrixDouble66::Identity();
    const double v_true = 1.0;  // [m/s] true forward speed
    const double dt     = 0.1;  // [s]   LiDAR period
    const double offset = 0.025;  // [m]   alternating pose noise -> +-0.5 m/s raw
    const int    N      = 40;

    double max_dev = 0.0;
    for (int k = 0; k <= N; k++)
    {
        const double t_pose = k * dt;

        // Fresh IMU sample slightly AHEAD of the pose stamp, so the pose is "in
        // the past" w.r.t. the IMU clock (the starvation trigger). IMU carries
        // angular velocity only.
        mrpt::obs::CObservationIMU imu;
        imu.timestamp = mrpt::Clock::fromDouble(t_pose + 0.5 * dt);
        imu.set(mrpt::obs::IMU_WX, 0.0);
        imu.set(mrpt::obs::IMU_WY, 0.0);
        imu.set(mrpt::obs::IMU_WZ, 0.0);
        est.fuse_imu(imu);

        // LiDAR pose (lagging stamp): constant 1 m/s + alternating offset.
        const double x = v_true * t_pose + ((k % 2 == 0) ? offset : -offset);
        est.fuse_pose(
            mrpt::Clock::fromDouble(t_pose),
            mrpt::poses::CPose3DPDFGaussian(mrpt::poses::CPose3D(x, 0, 0), cov), "map");

        // Assess after warm-up (second half of the run).
        if (k > N / 2)
        {
            const auto tw = est.get_last_twist();
            if (tw.has_value())
            {
                max_dev = std::max(max_dev, std::abs(tw->vx - v_true));
            }
        }
    }
    return max_dev;
}

void test_multirate_interleaved_velocity()
{
    std::cout << "[Test 9] Multi-rate interleaved IMU + lagging poses... ";

    const double dev_on  = run_interleaved_linear_velocity(true);
    const double dev_off = run_interleaved_linear_velocity(false);

    if (VERBOSE)
    {
        std::cout << "\n  max|vx-1| filter ON=" << dev_on << " OFF=" << dev_off << "\n";
    }

    // Filter ON: linear velocity tracks ~1 m/s (smoothed), and crucially is NOT
    // starved to ~0 despite the IMU stamps being ahead of the pose stamps.
    // (A regression to a single shared clock would drop the lagging pose updates
    //  and leave vx ~ 0, i.e. dev_on ~ 1.0, failing this assertion.)
    ASSERT_LT_(dev_on, 0.2);

    // Filter OFF: the raw alternating velocity (+-0.5 m/s) passes through, so the
    // filter is doing real work here.
    ASSERT_GT_(dev_off, 0.4);

    // And ON must be clearly better than OFF.
    ASSERT_LT_(dev_on, 0.5 * dev_off);

    std::cout << "OK\n";
}

// --------------------------------------------------------------------------
// GNSS / RTK fusion helpers + tests
// --------------------------------------------------------------------------
namespace
{
// Datum used across the GNSS tests (near the Sletvej site).
constexpr double kDatumLat = 56.108686;  // deg
constexpr double kDatumLon = 10.125739;  // deg
constexpr double kDatumAlt = 100.0;  // m

// Builds a config with GNSS fusion enabled and generous velocity params.
mrpt::containers::yaml gnss_config(bool fuse_z = false)
{
    auto cfg                                   = get_default_config();
    cfg["params"]["gnss_enabled"]              = true;
    cfg["params"]["gnss_max_horizontal_sigma"] = 0.20;
    cfg["params"]["gnss_min_sigma_floor_xy"]   = 0.10;
    cfg["params"]["gnss_min_sigma_floor_z"]    = 0.30;
    cfg["params"]["gnss_fuse_z"]               = fuse_z;
    return cfg;
}

mola::Georeferencing identity_georef()
{
    mola::Georeferencing g;
    g.geo_coord    = mrpt::topography::TGeodeticCoords(kDatumLat, kDatumLon, kDatumAlt);
    g.T_enu_to_map = mrpt::poses::CPose3DPDFGaussian();  // identity
    return g;
}

// Creates a CObservationGPS with a GGA datum and an ENU covariance.
mrpt::obs::CObservationGPS make_gps(
    double lat, double lon, double alt, double sigma_h, double sigma_v, double t)
{
    mrpt::obs::CObservationGPS gps;
    gps.timestamp = mrpt::Clock::fromDouble(t);

    mrpt::obs::gnss::Message_NMEA_GGA gga;
    gga.fields.latitude_degrees  = lat;
    gga.fields.longitude_degrees = lon;
    gga.fields.altitude_meters   = alt;
    gga.fields.fix_quality       = 4;  // NMEA: 4 = RTK-fixed
    gps.setMsg(gga);

    auto cov = mrpt::math::CMatrixDouble33();
    cov.setZero();
    cov(0, 0)          = mrpt::square(sigma_h);
    cov(1, 1)          = mrpt::square(sigma_h);
    cov(2, 2)          = mrpt::square(sigma_v);
    gps.covariance_enu = cov;
    return gps;
}

// Returns the map-frame point (identity geo-ref) expected for a lat/lon/alt.
mrpt::math::TPoint3D expected_enu(double lat, double lon, double alt)
{
    mrpt::math::TPoint3D enu;
    mrpt::topography::geodeticToENU_WGS84(
        mrpt::topography::TGeodeticCoords(lat, lon, alt), enu,
        mrpt::topography::TGeodeticCoords(kDatumLat, kDatumLon, kDatumAlt));
    return enu;
}

// Feeds two poses so that last_pose is set with the given (isotropic) variance.
void seed_anchor(
    mola::state_estimation_simple::StateEstimationSimple& est, const mrpt::poses::CPose3D& p,
    double var)
{
    auto cov = mrpt::math::CMatrixDouble66::Identity();
    cov *= var;
    est.fuse_pose(mrpt::Clock::fromDouble(0.0), mrpt::poses::CPose3DPDFGaussian(p, cov), "map");
    est.fuse_pose(mrpt::Clock::fromDouble(0.05), mrpt::poses::CPose3DPDFGaussian(p, cov), "map");
}
}  // namespace

// Test 10: RTK fix pulls the anchor toward the absolute GNSS map position.
void test_gnss_rtk_pulls_anchor()
{
    std::cout << "[Test 10] GNSS RTK pulls anchor... ";

    mola::state_estimation_simple::StateEstimationSimple est;
    est.initialize(gnss_config());
    est.set_geo_reference(identity_georef());

    // Uncertain anchor far from truth (large variance -> Kalman gain ~1).
    seed_anchor(est, mrpt::poses::CPose3D(50, 60, 0), 100.0);

    // GNSS ~30 m East / ~20 m North of the datum -> known ENU target.
    const double lat = kDatumLat + 0.00018;  // ~ +20 m North
    const double lon = kDatumLon + 0.00048;  // ~ +30 m East
    const auto   tgt = expected_enu(lat, lon, kDatumAlt);
    est.fuse_gnss(make_gps(lat, lon, kDatumAlt, 0.05, 0.10, 0.1));

    auto s = est.estimated_navstate(mrpt::Clock::fromDouble(0.05), "map");
    ASSERT_(s.has_value());
    // High gain -> anchor should be very close to the GNSS map point in XY.
    ASSERT_NEAR_(s->pose.mean.x(), tgt.x, 0.3);
    ASSERT_NEAR_(s->pose.mean.y(), tgt.y, 0.3);

    std::cout << "OK\n";
}

// Test 11: high-uncertainty (RTK-float) fixes are gated out; anchor unchanged.
void test_gnss_gated_out()
{
    std::cout << "[Test 11] GNSS gate rejects noisy fixes... ";

    mola::state_estimation_simple::StateEstimationSimple est;
    est.initialize(gnss_config());
    est.set_geo_reference(identity_georef());

    seed_anchor(est, mrpt::poses::CPose3D(5, 6, 0), 100.0);

    // sigma_h = 1.0 m > 0.20 gate -> must be ignored.
    est.fuse_gnss(make_gps(kDatumLat + 0.0005, kDatumLon + 0.0005, kDatumAlt, 1.0, 1.0, 0.1));

    auto s = est.estimated_navstate(mrpt::Clock::fromDouble(0.05), "map");
    ASSERT_(s.has_value());
    ASSERT_NEAR_(s->pose.mean.x(), 5.0, 1e-6);
    ASSERT_NEAR_(s->pose.mean.y(), 6.0, 1e-6);

    std::cout << "OK\n";
}

// Test 12: the covariance floor prevents a 2 cm RTK fix from collapsing the
// ICP prior. The corrected anchor XY variance must not fall below ~floor^2.
void test_gnss_covariance_floor()
{
    std::cout << "[Test 12] GNSS covariance floor honored... ";

    mola::state_estimation_simple::StateEstimationSimple est;
    // Shrink the additive relative-pose term so the prior sigma reflects the
    // floored anchor variance almost directly, isolating the floor effect.
    auto cfg                                    = gnss_config();
    cfg["params"]["sigma_relative_pose_linear"] = 0.001;
    est.initialize(cfg);
    est.set_geo_reference(identity_georef());

    seed_anchor(est, mrpt::poses::CPose3D(0, 0, 0), 100.0);

    // Very tight RTK (2 cm). Without a floor, the anchor variance would drop to
    // ~0.02^2 = 4e-4 (sigma 0.02); the 0.10 m floor keeps sigma near 0.10.
    est.fuse_gnss(make_gps(kDatumLat, kDatumLon, kDatumAlt, 0.02, 0.02, 0.1));

    // Query at the anchor stamp (dt=0): the prior XY variance is diagonal, so
    // 1/cov_inv(0,0) recovers it. With the floor it is ~0.01 (sigma 0.10);
    // without the floor it would be ~4e-4 (sigma 0.02).
    auto s = est.estimated_navstate(mrpt::Clock::fromDouble(0.05), "map");
    ASSERT_(s.has_value());
    const double prior_sigma_x = std::sqrt(1.0 / s->pose.cov_inv(0, 0));
    ASSERT_GT_(prior_sigma_x, 0.05);  // floor engaged (would be ~0.02 without it)
    ASSERT_LT_(prior_sigma_x, 0.20);  // but not wildly larger than the 0.10 floor

    std::cout << "OK\n";
}

// Test 13: the antenna lever arm is compensated using the anchor attitude.
void test_gnss_lever_arm()
{
    std::cout << "[Test 13] GNSS antenna lever-arm... ";

    mola::state_estimation_simple::StateEstimationSimple est;
    est.initialize(gnss_config());
    est.set_geo_reference(identity_georef());

    // Anchor yawed +90 deg, uncertain.
    seed_anchor(
        est, mrpt::poses::CPose3D::FromXYZYawPitchRoll(0, 0, 0, mrpt::DEG2RAD(90.0), 0, 0), 100.0);

    // Antenna is 1 m forward (+X) of the vehicle. With yaw=90, +X_body -> +Y_map,
    // so a fix AT the datum (ENU 0,0,0) implies vehicle at (0,-1,0).
    auto gps       = make_gps(kDatumLat, kDatumLon, kDatumAlt, 0.05, 0.10, 0.1);
    gps.sensorPose = mrpt::poses::CPose3D(1.0, 0, 0, 0, 0, 0);
    est.fuse_gnss(gps);

    auto s = est.estimated_navstate(mrpt::Clock::fromDouble(0.05), "map");
    ASSERT_(s.has_value());
    ASSERT_NEAR_(s->pose.mean.x(), 0.0, 0.2);
    ASSERT_NEAR_(s->pose.mean.y(), -1.0, 0.2);

    std::cout << "OK\n";
}

// Test 14: Z is not corrected unless gnss_fuse_z is enabled.
void test_gnss_z_gating()
{
    std::cout << "[Test 14] GNSS Z fusion opt-in... ";

    // (a) Z fusion OFF (default): anchor Z stays put despite a Z-offset fix.
    {
        mola::state_estimation_simple::StateEstimationSimple est;
        est.initialize(gnss_config(/*fuse_z=*/false));
        est.set_geo_reference(identity_georef());
        seed_anchor(est, mrpt::poses::CPose3D(0, 0, 7.0), 100.0);
        est.fuse_gnss(make_gps(kDatumLat, kDatumLon, kDatumAlt + 5.0, 0.05, 0.10, 0.1));
        auto s = est.estimated_navstate(mrpt::Clock::fromDouble(0.05), "map");
        ASSERT_(s.has_value());
        ASSERT_NEAR_(s->pose.mean.z(), 7.0, 1e-6);
    }
    // (b) Z fusion ON: anchor Z is pulled toward the datum altitude (ENU z ~ 0).
    {
        mola::state_estimation_simple::StateEstimationSimple est;
        est.initialize(gnss_config(/*fuse_z=*/true));
        est.set_geo_reference(identity_georef());
        seed_anchor(est, mrpt::poses::CPose3D(0, 0, 7.0), 100.0);
        est.fuse_gnss(make_gps(kDatumLat, kDatumLon, kDatumAlt, 0.05, 0.10, 0.1));
        auto s = est.estimated_navstate(mrpt::Clock::fromDouble(0.05), "map");
        ASSERT_(s.has_value());
        ASSERT_LT_(std::abs(s->pose.mean.z()), 1.0);  // pulled toward 0
    }

    std::cout << "OK\n";
}

// Test 15: with gnss_enabled=false the estimator ignores GNSS (legacy behavior),
// even if a geo-reference is set.
void test_gnss_disabled_ignores()
{
    std::cout << "[Test 15] GNSS disabled -> ignored... ";

    mola::state_estimation_simple::StateEstimationSimple est;
    est.initialize(get_default_config());  // gnss_enabled defaults to false
    est.set_geo_reference(identity_georef());
    seed_anchor(est, mrpt::poses::CPose3D(3, 4, 0), 100.0);
    est.fuse_gnss(make_gps(kDatumLat + 0.0005, kDatumLon + 0.0005, kDatumAlt, 0.02, 0.02, 0.1));
    auto s = est.estimated_navstate(mrpt::Clock::fromDouble(0.05), "map");
    ASSERT_(s.has_value());
    ASSERT_NEAR_(s->pose.mean.x(), 3.0, 1e-6);
    ASSERT_NEAR_(s->pose.mean.y(), 4.0, 1e-6);

    std::cout << "OK\n";
}

// Test 16: fixes reporting a non-positive (zero or negative) horizontal ENU
// variance are invalid and must be rejected, so they never fabricate a
// spuriously confident anchor correction.
void test_gnss_bad_covariance_rejected()
{
    std::cout << "[Test 16] GNSS non-positive covariance rejected... ";

    // (a) zero horizontal variance -> rejected.
    {
        mola::state_estimation_simple::StateEstimationSimple est;
        est.initialize(gnss_config());
        est.set_geo_reference(identity_georef());
        seed_anchor(est, mrpt::poses::CPose3D(7, 8, 0), 100.0);

        // sigma_h = 0 -> cov(0,0)=cov(1,1)=0 (invalid), inside the 0.20 m gate.
        est.fuse_gnss(make_gps(kDatumLat, kDatumLon, kDatumAlt, 0.0, 0.10, 0.1));

        auto s = est.estimated_navstate(mrpt::Clock::fromDouble(0.05), "map");
        ASSERT_(s.has_value());
        ASSERT_NEAR_(s->pose.mean.x(), 7.0, 1e-6);
        ASSERT_NEAR_(s->pose.mean.y(), 8.0, 1e-6);
    }

    // (b) negative variance (corrupted reading) -> rejected.
    {
        mola::state_estimation_simple::StateEstimationSimple est;
        est.initialize(gnss_config());
        est.set_geo_reference(identity_georef());
        seed_anchor(est, mrpt::poses::CPose3D(7, 8, 0), 100.0);

        auto gps           = make_gps(kDatumLat, kDatumLon, kDatumAlt, 0.05, 0.10, 0.1);
        auto cov           = *gps.covariance_enu;
        cov(1, 1)          = -1.0;  // corrupt north variance
        gps.covariance_enu = cov;
        est.fuse_gnss(gps);

        auto s = est.estimated_navstate(mrpt::Clock::fromDouble(0.05), "map");
        ASSERT_(s.has_value());
        ASSERT_NEAR_(s->pose.mean.x(), 7.0, 1e-6);
        ASSERT_NEAR_(s->pose.mean.y(), 8.0, 1e-6);
    }

    std::cout << "OK\n";
}

// Test 17: a large 3D antenna lever arm (including a vertical component) is
// fully compensated on all three axes when Z fusion is enabled.
void test_gnss_significant_3d_lever_arm()
{
    std::cout << "[Test 17] GNSS significant 3D lever-arm... ";

    // (a) Identity attitude: lever arm in map == lever arm in body, so the
    // vehicle sits at -lever relative to the antenna fix.
    {
        mola::state_estimation_simple::StateEstimationSimple est;
        est.initialize(gnss_config(/*fuse_z=*/true));
        est.set_geo_reference(identity_georef());
        seed_anchor(est, mrpt::poses::CPose3D(0, 0, 0), 100.0);

        // Antenna 2 m forward, 0.5 m left, 1.5 m up (a mast-mounted GNSS):
        auto gps       = make_gps(kDatumLat, kDatumLon, kDatumAlt, 0.05, 0.05, 0.1);
        gps.sensorPose = mrpt::poses::CPose3D(2.0, 0.5, 1.5, 0, 0, 0);
        est.fuse_gnss(gps);

        auto s = est.estimated_navstate(mrpt::Clock::fromDouble(0.05), "map");
        ASSERT_(s.has_value());
        // Antenna fix is at the datum (0,0,0) in map; vehicle = -lever_arm.
        ASSERT_NEAR_(s->pose.mean.x(), -2.0, 0.2);
        ASSERT_NEAR_(s->pose.mean.y(), -0.5, 0.2);
        ASSERT_NEAR_(s->pose.mean.z(), -1.5, 0.3);  // wider: Z uses the floor
    }

    // (b) Yaw=90 deg: +X_body -> +Y_map, +Y_body -> -X_map, Z unchanged. Same
    // 2/0.5/1.5 lever arm now maps to a different map-frame offset, checking the
    // attitude is actually applied to the lever arm.
    {
        mola::state_estimation_simple::StateEstimationSimple est;
        est.initialize(gnss_config(/*fuse_z=*/true));
        est.set_geo_reference(identity_georef());
        seed_anchor(
            est, mrpt::poses::CPose3D::FromXYZYawPitchRoll(0, 0, 0, mrpt::DEG2RAD(90.0), 0, 0),
            100.0);

        auto gps       = make_gps(kDatumLat, kDatumLon, kDatumAlt, 0.05, 0.05, 0.1);
        gps.sensorPose = mrpt::poses::CPose3D(2.0, 0.5, 1.5, 0, 0, 0);
        est.fuse_gnss(gps);

        auto s = est.estimated_navstate(mrpt::Clock::fromDouble(0.05), "map");
        ASSERT_(s.has_value());
        // lever_map = R(90)*[2,0.5,1.5] = [-0.5, 2, 1.5]; vehicle = -lever_map.
        ASSERT_NEAR_(s->pose.mean.x(), 0.5, 0.2);
        ASSERT_NEAR_(s->pose.mean.y(), -2.0, 0.2);
        ASSERT_NEAR_(s->pose.mean.z(), -1.5, 0.3);
    }

    std::cout << "OK\n";
}

// --------------------------------------------------------------------------
// Test: IMU arrival order must not change the estimate
// --------------------------------------------------------------------------
// The estimate returned for a given time must be a function of the measurement
// timestamps, never of the order in which the measurements were delivered, nor
// of how many later ones happened to arrive first. That is what makes a
// pipeline feeding this estimator from several concurrent sensor threads
// reproducible.
void test_imu_arrival_order_independence()
{
    std::cout << "[Test] IMU arrival-order independence... ";

    // Angular rate of each of the readings, all of them around Z:
    const std::vector<std::pair<double, double>> imuSamples = {
        {1.1, 1.0}, {1.2, 2.0}, {1.3, 3.0}, {1.4, 4.0}};

    const double queryTime = 1.25;  // in between the 2nd and the 3rd reading

    const auto makeImu = [](double t, double wz)
    {
        mrpt::obs::CObservationIMU imu;
        imu.timestamp = mrpt::Clock::fromDouble(t);
        imu.set(mrpt::obs::IMU_WX, 0.0);
        imu.set(mrpt::obs::IMU_WY, 0.0);
        imu.set(mrpt::obs::IMU_WZ, wz);
        imu.sensorPose = mrpt::poses::CPose3D::Identity();
        return imu;
    };

    // Feeds the given readings, in the given order, and queries at queryTime:
    const auto run = [&](const std::vector<std::pair<double, double>>& deliveryOrder)
    {
        mola::state_estimation_simple::StateEstimationSimple estimator;
        estimator.initialize(get_default_config());

        // Seed a pose (and hence a twist) at a constant 2 m/s along X:
        estimator.fuse_pose(
            mrpt::Clock::fromDouble(0.0),
            mrpt::poses::CPose3DPDFGaussian(
                mrpt::poses::CPose3D::Identity(), mrpt::math::CMatrixDouble66::Identity()),
            "map");
        estimator.fuse_pose(
            mrpt::Clock::fromDouble(1.0),
            mrpt::poses::CPose3DPDFGaussian(
                mrpt::poses::CPose3D(2.0, 0, 0), mrpt::math::CMatrixDouble66::Identity()),
            "map");

        for (const auto& [t, wz] : deliveryOrder)
        {
            estimator.fuse_imu(makeImu(t, wz));
        }

        auto st = estimator.estimated_navstate(mrpt::Clock::fromDouble(queryTime), "map");
        ASSERT_(st.has_value());
        return *st;
    };

    // (a) Only the readings older than the query time were delivered:
    const auto onlyPast = run({imuSamples[0], imuSamples[1]});

    // (b) The later readings were delivered too, before the query:
    const auto alsoFuture = run(imuSamples);

    // (c) Same set as (b), delivered in reverse order:
    auto reversed = imuSamples;
    std::reverse(reversed.begin(), reversed.end());
    const auto reversedArrival = run(reversed);

    const auto expectSameAs = [&](const mola::NavState& other, const char* what)
    {
        ASSERTMSG_(onlyPast.twist.wx == other.twist.wx, what);
        ASSERTMSG_(onlyPast.twist.wy == other.twist.wy, what);
        ASSERTMSG_(onlyPast.twist.wz == other.twist.wz, what);
        ASSERTMSG_(onlyPast.twist.vx == other.twist.vx, what);
        ASSERTMSG_(onlyPast.pose.mean == other.pose.mean, what);
    };

    expectSameAs(alsoFuture, "Readings newer than the query time changed the estimate");
    expectSameAs(reversedArrival, "The delivery order changed the estimate");

    // Two readings sharing a timestamp must both be fused, not one silently
    // dropped in favor of the other:
    auto withDuplicate = imuSamples;
    withDuplicate.push_back(imuSamples[1]);
    const auto duplicated = run(withDuplicate);
    ASSERTMSG_(
        duplicated.twist.wz != onlyPast.twist.wz,
        "A reading sharing a timestamp with another one was dropped");

    // Sanity: the estimate did track the readings it was supposed to use, and
    // only those. The filter approaches, but does not reach, the measurement.
    ASSERT_GT_(onlyPast.twist.wz, 1.0);
    ASSERT_LT_(onlyPast.twist.wz, 2.0);

    std::cout << "OK\n";
}

// --------------------------------------------------------------------------
// reset() must not discard buffered, not-yet-fused IMU readings
// --------------------------------------------------------------------------
// reset() forgets the estimated past: the pose and twist history. Readings that
// have been received but not yet fused are not part of that past, they describe
// instants the filter has not reached yet. Discarding them would make the
// estimate depend on whether a reading happened to be delivered just before or
// just after the reset, which in a live system is decided by thread scheduling
// rather than by the data.
void test_imu_survives_reset()
{
    std::cout << "[Test] IMU buffered across reset()... ";

    const std::vector<std::pair<double, double>> imuSamples = {
        {1.1, 1.0}, {1.2, 2.0}, {1.3, 3.0}, {1.4, 4.0}};

    const double queryTime = 1.25;  // in between the 2nd and the 3rd reading

    const auto makeImu = [](double t, double wz)
    {
        mrpt::obs::CObservationIMU imu;
        imu.timestamp = mrpt::Clock::fromDouble(t);
        imu.set(mrpt::obs::IMU_WX, 0.0);
        imu.set(mrpt::obs::IMU_WY, 0.0);
        imu.set(mrpt::obs::IMU_WZ, wz);
        imu.sensorPose = mrpt::poses::CPose3D::Identity();
        return imu;
    };

    // Same readings and same query either way; the only difference is whether
    // they were delivered before or after reset():
    const auto run = [&](bool deliverBeforeReset)
    {
        mola::state_estimation_simple::StateEstimationSimple estimator;
        estimator.initialize(get_default_config());

        const auto feedImu = [&]()
        {
            for (const auto& [t, wz] : imuSamples)
            {
                estimator.fuse_imu(makeImu(t, wz));
            }
        };

        if (deliverBeforeReset)
        {
            feedImu();
        }

        estimator.reset();

        if (!deliverBeforeReset)
        {
            feedImu();
        }

        // Seeded after the reset, so both arms share the same pose history:
        estimator.fuse_pose(
            mrpt::Clock::fromDouble(0.0),
            mrpt::poses::CPose3DPDFGaussian(
                mrpt::poses::CPose3D::Identity(), mrpt::math::CMatrixDouble66::Identity()),
            "map");
        estimator.fuse_pose(
            mrpt::Clock::fromDouble(1.0),
            mrpt::poses::CPose3DPDFGaussian(
                mrpt::poses::CPose3D(2.0, 0, 0), mrpt::math::CMatrixDouble66::Identity()),
            "map");

        auto st = estimator.estimated_navstate(mrpt::Clock::fromDouble(queryTime), "map");
        ASSERT_(st.has_value());
        return *st;
    };

    const auto deliveredBefore = run(true);
    const auto deliveredAfter  = run(false);

    ASSERTMSG_(
        deliveredBefore.twist.wz == deliveredAfter.twist.wz,
        "reset() discarded IMU readings that had been received but not yet fused");
    ASSERTMSG_(
        deliveredBefore.pose.mean == deliveredAfter.pose.mean,
        "reset() changed the extrapolated pose");

    // Sanity: the readings were actually used, so the check above is not
    // trivially comparing two untouched zeros.
    ASSERT_GT_(deliveredBefore.twist.wz, 1.0);
    ASSERT_LT_(deliveredBefore.twist.wz, 2.0);

    std::cout << "OK\n";
}

// --------------------------------------------------------------------------
// Test: initial_twist seed (MOLA_INITIAL_VX)
// --------------------------------------------------------------------------
// A dataset that starts already in motion (e.g. a highway-speed KITTI
// sequence) configures params.initial_twist so the very first ICP prior
// already assumes forward motion, instead of waiting for two ICP poses to
// derive a velocity. Regression covered here: initial_twist used to be parsed
// but never applied to state_.last_twist, and even when seeded, the very
// first fuse_pose() call unconditionally reset the twist to "unknown" (it has
// no per-source pose history yet), wiping the seed out before it could ever
// be used to extrapolate.
void test_initial_twist_seed()
{
    std::cout << "[Test] initial_twist seed (MOLA_INITIAL_VX)... ";

    const char* yaml_text = R"###(
params:
    max_time_to_use_velocity_model: 2.0
    sigma_random_walk_acceleration_linear: 1.0
    sigma_random_walk_acceleration_angular: 1.0
    sigma_relative_pose_linear: 0.1
    sigma_relative_pose_angular: 0.1
    sigma_imu_angular_velocity: 0.05
    enforce_planar_motion: false
    initial_twist: [5.0, 0.0, 0.0, 0.0, 0.0, 0.0]
)###";

    mola::state_estimation_simple::StateEstimationSimple est;
    est.initialize(mrpt::containers::yaml::FromText(yaml_text));

    // (a) Right after initialize(), the seed must be visible with no
    // observations fused at all.
    {
        auto tw = est.get_last_twist();
        ASSERT_(tw.has_value());
        ASSERT_NEAR_(tw->vx, 5.0, 1e-9);
    }

    // (b) The FIRST fuse_pose() call ever must not wipe out the seed: this
    // source has no prior pose of its own yet, which is exactly the branch
    // that used to unconditionally reset the twist.
    est.fuse_pose(
        mrpt::Clock::fromDouble(0.0),
        mrpt::poses::CPose3DPDFGaussian(
            mrpt::poses::CPose3D::Identity(), mrpt::math::CMatrixDouble66::Identity()),
        "map");
    {
        auto tw = est.get_last_twist();
        ASSERT_(tw.has_value());
        ASSERT_NEAR_(tw->vx, 5.0, 1e-9);
    }

    // (c) estimated_navstate() extrapolates using the seeded twist from the
    // single known pose: x = 0 + 5.0 * 0.5 = 2.5.
    {
        auto s = est.estimated_navstate(mrpt::Clock::fromDouble(0.5), "map");
        ASSERT_(s.has_value());
        ASSERT_NEAR_(s->pose.mean.x(), 2.5, 1e-3);
    }

    // (d) Once a real velocity measurement arrives (second ICP pose, true
    // speed 2.0 m/s), it is blended with the seed via their respective
    // covariances rather than overwritten outright. With the default seed
    // sigma (20 m/s, i.e. var=400) versus the measurement's var=0.01, the
    // seed carries almost no weight, so the blended result lands extremely
    // close to the raw measurement: K = 400/(400+0.01), vx = 5.0 + K*(2.0-5.0).
    est.fuse_pose(
        mrpt::Clock::fromDouble(1.0),
        mrpt::poses::CPose3DPDFGaussian(
            mrpt::poses::CPose3D(2.0, 0, 0), mrpt::math::CMatrixDouble66::Identity()),
        "map");
    {
        const double K        = 400.0 / (400.0 + 0.01);
        const double expected = 5.0 + K * (2.0 - 5.0);
        auto         tw       = est.get_last_twist();
        ASSERT_(tw.has_value());
        ASSERT_NEAR_(tw->vx, expected, 1e-6);
    }

    // (e) reset() must re-seed the initial twist (params are not cleared).
    est.reset();
    {
        auto tw = est.get_last_twist();
        ASSERT_(tw.has_value());
        ASSERT_NEAR_(tw->vx, 5.0, 1e-9);
    }

    std::cout << "OK\n";
}

// --------------------------------------------------------------------------
// Test: an unseeded component's first observation bootstraps, even after a
// sibling component has already been observed
// --------------------------------------------------------------------------
// Regression: update_vel_filter() used to decide "true bootstrap vs. blend
// with seed" from state_.last_twist.has_value(), which becomes true as soon
// as ANY component is observed. A component that was never configured via
// params.initial_twist and never observed would then wrongly take the
// "blend" path using the uninformative default P (1e4) as if it had been
// seeded, instead of bootstrapping outright from its own measurement.
void test_partial_observation_bootstraps_independently()
{
    std::cout << "[Test] Partial observation bootstraps each component independently... ";

    mola::state_estimation_simple::StateEstimationSimple est;
    est.initialize(get_default_config());  // no initial_twist configured

    // Only vx observed: bootstraps vx, and makes state_.last_twist non-empty.
    {
        mrpt::math::CMatrixDouble66 cov;
        cov.setZero();
        for (int i = 0; i < 6; i++)
        {
            cov(i, i) = 1e8;
        }
        cov(0, 0) = 0.01;
        est.fuse_twist(mrpt::Clock::fromDouble(0.0), mrpt::math::TTwist3D(5.0, 0, 0, 0, 0, 0), cov);
    }

    // Only wz observed for the first time, with a comparatively large (i.e.
    // imprecise) measurement noise. A correct bootstrap takes the measurement
    // outright (K=1); the buggy blend-with-default-P path would instead
    // average it down towards the previous (zero) value.
    {
        mrpt::math::CMatrixDouble66 cov;
        cov.setZero();
        for (int i = 0; i < 6; i++)
        {
            cov(i, i) = 1e8;
        }
        cov(5, 5) = 5000.0;
        est.fuse_twist(mrpt::Clock::fromDouble(1.0), mrpt::math::TTwist3D(0, 0, 0, 0, 0, 3.0), cov);
    }

    auto tw = est.get_last_twist();
    ASSERT_(tw.has_value());
    ASSERT_NEAR_(tw->vx, 5.0, 1e-6);
    ASSERT_NEAR_(tw->wz, 3.0, 1e-6);

    std::cout << "OK\n";
}

// --------------------------------------------------------------------------
// Test: real measurements fused before the very first fuse_pose() must survive
// --------------------------------------------------------------------------
// fuse_pose()'s "this source has no pose history yet" branch fires on the
// very first fuse_pose() call ever, regardless of whether a real velocity was
// already established by another path. It must only discard the twist when
// this source DID have a prior pose but the new one is unusable (backwards or
// stale dt) -- never merely because this is the first pose ever seen.
void test_real_measurement_survives_first_fuse_pose()
{
    std::cout << "[Test] Real measurement survives the first fuse_pose()... ";

    // (a) fuse_twist() before any fuse_pose() at all.
    {
        mola::state_estimation_simple::StateEstimationSimple est;
        est.initialize(get_default_config());

        auto twistCov = mrpt::math::CMatrixDouble66::Identity();
        twistCov *= 0.01;
        est.fuse_twist(
            mrpt::Clock::fromDouble(0.0), mrpt::math::TTwist3D(3.0, 0, 0, 0, 0, 0), twistCov);

        auto tw = est.get_last_twist();
        ASSERT_(tw.has_value());
        ASSERT_NEAR_(tw->vx, 3.0, 1e-6);

        // First-ever fuse_pose(): must not wipe out the fuse_twist() result.
        est.fuse_pose(
            mrpt::Clock::fromDouble(0.0),
            mrpt::poses::CPose3DPDFGaussian(
                mrpt::poses::CPose3D::Identity(), mrpt::math::CMatrixDouble66::Identity()),
            "map");

        tw = est.get_last_twist();
        ASSERT_(tw.has_value());
        ASSERT_NEAR_(tw->vx, 3.0, 1e-6);

        auto s = est.estimated_navstate(mrpt::Clock::fromDouble(0.5), "map");
        ASSERT_(s.has_value());
        ASSERT_NEAR_(s->pose.mean.x(), 1.5, 1e-3);
    }

    // (b) fuse_imu() buffered before any fuse_pose(): the buffered reading is
    // fused by fuse_pending_imu_up_to() at the TOP of this same, first-ever
    // fuse_pose() call, so the reset branch below it must not immediately
    // erase what was just fused.
    {
        mola::state_estimation_simple::StateEstimationSimple est;
        est.initialize(get_default_config());

        mrpt::obs::CObservationIMU imu;
        imu.timestamp = mrpt::Clock::fromDouble(0.0);
        imu.set(mrpt::obs::IMU_WX, 0.0);
        imu.set(mrpt::obs::IMU_WY, 0.0);
        imu.set(mrpt::obs::IMU_WZ, 2.0);
        imu.sensorPose = mrpt::poses::CPose3D::Identity();
        est.fuse_imu(imu);

        // Note: fuse_imu() only buffers, it does not fuse the reading itself
        // (that happens below, inside fuse_pose()); get_last_twist() is not
        // queried here because it would fuse the buffered reading on its own,
        // which is not the scenario under test.

        est.fuse_pose(
            mrpt::Clock::fromDouble(0.0),
            mrpt::poses::CPose3DPDFGaussian(
                mrpt::poses::CPose3D::Identity(), mrpt::math::CMatrixDouble66::Identity()),
            "map");

        auto tw = est.get_last_twist();
        ASSERT_(tw.has_value());
        ASSERT_NEAR_(tw->wz, 2.0, 1e-6);

        auto s = est.estimated_navstate(mrpt::Clock::fromDouble(1.0), "map");
        ASSERT_(s.has_value());
        const auto [y, p, r] = s->pose.mean.getYawPitchRoll();
        ASSERT_NEAR_(y, 2.0, 1e-3);
    }

    std::cout << "OK\n";
}

// --------------------------------------------------------------------------
// Test: invalid initial_twist_sigma_lin/ang are rejected
// --------------------------------------------------------------------------
// A zero, negative, or non-finite sigma would build a singular last_twist_cov
// in seedInitialTwistFromParams(), which would later throw out of
// inverse_LLt() in estimated_navstate(). Parameters::loadFrom() must reject
// it up front instead, at config-load time.
void test_initial_twist_invalid_sigma_rejected()
{
    std::cout << "[Test] Invalid initial_twist sigma rejected... ";

    const auto expect_throw = [](const std::string& sigma_lin_yaml)
    {
        const std::string yaml_text =
            "params:\n"
            "    max_time_to_use_velocity_model: 2.0\n"
            "    sigma_relative_pose_linear: 0.1\n"
            "    sigma_relative_pose_angular: 0.1\n"
            "    initial_twist: [5.0, 0.0, 0.0, 0.0, 0.0, 0.0]\n"
            "    initial_twist_sigma_lin: " +
            sigma_lin_yaml + "\n";

        mola::state_estimation_simple::StateEstimationSimple est;
        bool                                                 threw = false;
        try
        {
            est.initialize(mrpt::containers::yaml::FromText(yaml_text));
        }
        catch (const std::exception&)
        {
            threw = true;
        }
        ASSERT_(threw);
    };

    expect_throw("0.0");  // zero -> singular covariance
    expect_throw("-1.0");  // negative

    // A config with a sane sigma must NOT throw (sanity check on the helper).
    {
        mola::state_estimation_simple::StateEstimationSimple est;
        est.initialize(
            mrpt::containers::yaml::FromText("params:\n"
                                             "    max_time_to_use_velocity_model: 2.0\n"
                                             "    sigma_relative_pose_linear: 0.1\n"
                                             "    sigma_relative_pose_angular: 0.1\n"
                                             "    initial_twist: [5.0, 0.0, 0.0, 0.0, 0.0, 0.0]\n"
                                             "    initial_twist_sigma_lin: 20.0\n"));
        ASSERT_(est.get_last_twist().has_value());
    }

    std::cout << "OK\n";
}

// A change of the map frame must not disturb an odometry source, whose
// observations keep arriving in their own, untouched, reference frame.
void test_transform_frame_leaves_odometry_frame_alone()
{
    std::cout << "[Test] transform_frame() keeps odometry-frame sources... ";

    mola::state_estimation_simple::StateEstimationSimple est;
    est.initialize(get_default_config());

    const auto cov = mrpt::math::CMatrixDouble66::Identity();

    auto send_wheel_odom = [&](double t, double x)
    {
        auto obs         = mrpt::obs::CObservationRobotPose::Create();
        obs->timestamp   = mrpt::Clock::fromDouble(t);
        obs->sensorLabel = "wheel_odom";
        obs->pose        = mrpt::poses::CPose3DPDFGaussian(mrpt::poses::CPose3D(x, 0, 0), cov);
        est.onNewObservation(obs);
    };

    // Two static observations, so that a (zero) twist exists and the state is
    // queryable.
    for (const double t : {0.0, 0.5})
    {
        est.fuse_pose(
            mrpt::Clock::fromDouble(t),
            mrpt::poses::CPose3DPDFGaussian(mrpt::poses::CPose3D::Identity(), cov), "map");
        send_wheel_odom(t, 0.0);
    }

    // Change the map frame, then let odometry advance 1 m in its own frame.
    // The fused pose must move by exactly that 1 m as seen in the new map
    // frame, i.e. no extra offset leaks in from `b`.
    const auto b = mrpt::poses::CPose3D(1, 2, 3, 25.0_deg, 0.0_deg, 10.0_deg);
    ASSERT_(est.transform_frame(b));

    auto before = est.estimated_navstate(mrpt::Clock::fromDouble(0.5), "map");
    ASSERT_(before.has_value());

    send_wheel_odom(1.0, 1.0);

    auto after = est.estimated_navstate(mrpt::Clock::fromDouble(1.0), "map");
    ASSERT_(after.has_value());

    const auto delta = after->pose.mean - before->pose.mean;
    ASSERT_NEAR_(delta.x(), 1.0, 1e-6);
    ASSERT_NEAR_(delta.y(), 0.0, 1e-6);
    ASSERT_NEAR_(delta.z(), 0.0, 1e-6);

    std::cout << "OK\n";
}

// The ENU-to-map transform ends in the map frame, so a change of that frame
// must carry it along; otherwise later GNSS fixes land in the stale frame.
void test_transform_frame_updates_geo_reference()
{
    std::cout << "[Test] transform_frame() rebases the geo-reference... ";

    mola::state_estimation_simple::StateEstimationSimple est;
    est.initialize(gnss_config());
    est.set_geo_reference(identity_georef());

    const auto b = mrpt::poses::CPose3D(1, 2, 3, 30.0_deg, 0.0_deg, 0.0_deg);
    ASSERT_(est.transform_frame(b));

    const auto g = est.get_geo_reference();
    ASSERT_(g.has_value());
    // The datum is a property of the Earth and must be untouched.
    ASSERT_NEAR_(g->geo_coord.lat.decimal_value, kDatumLat, 1e-12);
    ASSERT_NEAR_(g->geo_coord.lon.decimal_value, kDatumLon, 1e-12);
    // T_enu_to_map was identity, so it must now be exactly `b`.
    ASSERT_NEAR_(g->T_enu_to_map.mean.x(), b.x(), 1e-9);
    ASSERT_NEAR_(g->T_enu_to_map.mean.y(), b.y(), 1e-9);
    ASSERT_NEAR_(g->T_enu_to_map.mean.z(), b.z(), 1e-9);
    ASSERT_NEAR_(g->T_enu_to_map.mean.yaw(), b.yaw(), 1e-9);

    // A GNSS fix at the datum must therefore be placed at the origin of the
    // NEW map frame, i.e. at `b`'s translation.
    seed_anchor(est, mrpt::poses::CPose3D(20, 20, 20), 100.0);
    est.fuse_gnss(make_gps(kDatumLat, kDatumLon, kDatumAlt, 0.05, 0.10, 0.1));

    auto s = est.estimated_navstate(mrpt::Clock::fromDouble(0.05), "map");
    ASSERT_(s.has_value());
    ASSERT_NEAR_(s->pose.mean.x(), b.x(), 0.3);
    ASSERT_NEAR_(s->pose.mean.y(), b.y(), 0.3);

    std::cout << "OK\n";
}

}  // namespace

// --------------------------------------------------------------------------
// Inertial propagation (imu_propagation): after the last pose, the estimate
// must follow the IMU (turning while accelerating), where the constant-twist
// model drifts, and must keep predicting past max_time_to_use_velocity_model.
// --------------------------------------------------------------------------
namespace
{
constexpr double PROP_V0     = 5.0;  // [m/s] initial forward speed (world x)
constexpr double PROP_ACC_Y  = 3.0;  // [m/s²] constant world-frame acceleration
constexpr double PROP_WZ     = 0.5;  // [rad/s] constant yaw rate
constexpr double PROP_T_LAST = 2.0;  // [s] last fused pose

mrpt::poses::CPose3D prop_gt_pose(double t)
{
    return mrpt::poses::CPose3D::FromXYZYawPitchRoll(
        PROP_V0 * t, 0.5 * PROP_ACC_Y * t * t, 0, PROP_WZ * t, 0, 0);
}

// Feeds poses at 10 Hz up to PROP_T_LAST and IMU readings at 200 Hz up to
// imuEnd; accelerometer readings only if withAcc, divided by accelUnit (e.g.
// 9.81 for a driver that reports them in units of g). With swapPairs, each
// pair of consecutive IMU readings is delivered newest first.
void prop_feed(
    mola::state_estimation_simple::StateEstimationSimple& est, double imuEnd, bool withAcc,
    double accelUnit = 1.0, bool swapPairs = false)
{
    for (int k = 0; 0.005 * k <= imuEnd + 1e-9; k++)
    {
        const int    i = swapPairs ? (k % 2 == 0 ? k + 1 : k - 1) : k;
        const double t = 0.005 * i;
        // Specific force = R^T (a_world - g), g = (0,0,-9.81):
        const auto f = prop_gt_pose(t).inverseRotateVector({0, PROP_ACC_Y, 9.81});

        mrpt::obs::CObservationIMU imu;
        imu.timestamp = mrpt::Clock::fromDouble(t);
        imu.set(mrpt::obs::IMU_WX, 0.0);
        imu.set(mrpt::obs::IMU_WY, 0.0);
        imu.set(mrpt::obs::IMU_WZ, PROP_WZ);
        if (withAcc)
        {
            imu.set(mrpt::obs::IMU_X_ACC, f.x / accelUnit);
            imu.set(mrpt::obs::IMU_Y_ACC, f.y / accelUnit);
            imu.set(mrpt::obs::IMU_Z_ACC, f.z / accelUnit);
        }
        est.fuse_imu(imu);

        if (i % 20 == 0 && t <= PROP_T_LAST + 1e-9)
        {
            mrpt::poses::CPose3DPDFGaussian p;
            p.mean = prop_gt_pose(t);
            p.cov.setDiagonal(1e-4);
            est.fuse_pose(mrpt::Clock::fromDouble(t), p, "map");
        }
    }
}

double prop_error(mola::state_estimation_simple::StateEstimationSimple& est, double t)
{
    const auto s = est.estimated_navstate(mrpt::Clock::fromDouble(t), "map");
    if (!s)
    {
        return -1;
    }
    return (s->pose.mean.asTPose().translation() - prop_gt_pose(t).asTPose().translation()).norm();
}
}  // namespace

void test_imu_propagation()
{
    std::cout << "[Test] IMU propagation... ";

    const std::string base = R"###(
params:
    max_time_to_use_velocity_model: 0.75
    sigma_random_walk_acceleration_linear: 1.0
    sigma_random_walk_acceleration_angular: 1.0
    sigma_relative_pose_linear: 0.01
    sigma_relative_pose_angular: 0.01
    sigma_imu_angular_velocity: 0.05
)###";

    mola::state_estimation_simple::StateEstimationSimple legacy;
    legacy.initialize(mrpt::containers::yaml::FromText(base));
    prop_feed(legacy, 3.5, true);

    mola::state_estimation_simple::StateEstimationSimple inertial;
    inertial.initialize(mrpt::containers::yaml::FromText(
        base + "    imu_propagation: true\n    imu_propagation_max_time: 2.0\n"));
    prop_feed(inertial, 3.5, true);

    const double eLegacy   = prop_error(legacy, PROP_T_LAST + 0.5);
    const double eInertial = prop_error(inertial, PROP_T_LAST + 0.5);
    if (VERBOSE)
    {
        std::cout << "\n  +0.5 s: constant twist " << eLegacy << " m, inertial " << eInertial
                  << " m\n";
    }
    ASSERT_GE_(eLegacy, 0.0);
    ASSERT_GE_(eInertial, 0.0);
    ASSERT_LT_(eInertial, 0.1);
    ASSERT_LT_(eInertial, 0.5 * eLegacy);

    // Beyond max_time_to_use_velocity_model: only the inertial one predicts.
    ASSERT_LT_(prop_error(legacy, PROP_T_LAST + 1.2), 0.0);
    const double eFar = prop_error(inertial, PROP_T_LAST + 1.2);
    ASSERT_GE_(eFar, 0.0);
    ASSERT_LT_(eFar, 0.3);

    // Beyond imu_propagation_max_time: nothing.
    ASSERT_LT_(prop_error(inertial, PROP_T_LAST + 2.1), 0.0);

    // Without accelerometer, or with IMU readings not covering the interval,
    // it falls back to the constant-twist model:
    mola::state_estimation_simple::StateEstimationSimple noAcc;
    noAcc.initialize(mrpt::containers::yaml::FromText(
        base + "    imu_propagation: true\n    imu_propagation_max_time: 2.0\n"));
    prop_feed(noAcc, 3.5, false);
    ASSERT_NEAR_(prop_error(noAcc, PROP_T_LAST + 0.5), eLegacy, 1e-6);
    ASSERT_LT_(prop_error(noAcc, PROP_T_LAST + 1.2), 0.0);

    mola::state_estimation_simple::StateEstimationSimple shortImu;
    shortImu.initialize(mrpt::containers::yaml::FromText(
        base + "    imu_propagation: true\n    imu_propagation_max_time: 2.0\n"));
    prop_feed(shortImu, PROP_T_LAST + 0.2, true);
    ASSERT_NEAR_(prop_error(shortImu, PROP_T_LAST + 0.5), eLegacy, 1e-6);

    std::cout << "OK\n";
}

// Accelerometer readings in units of g are detected and scaled: the
// propagation must then equal that with the same readings in m/s².
void test_imu_propagation_accel_in_g()
{
    std::cout << "[Test] IMU propagation, accelerometer in units of g... ";

    const std::string cfg = R"###(
params:
    max_time_to_use_velocity_model: 0.75
    sigma_random_walk_acceleration_linear: 1.0
    sigma_random_walk_acceleration_angular: 1.0
    sigma_relative_pose_linear: 0.01
    sigma_relative_pose_angular: 0.01
    sigma_imu_angular_velocity: 0.05
    imu_propagation: true
    imu_propagation_max_time: 2.0
    gravity_magnitude: 9.81
)###";

    mola::state_estimation_simple::StateEstimationSimple si;
    si.initialize(mrpt::containers::yaml::FromText(cfg));
    prop_feed(si, 3.5, true);

    mola::state_estimation_simple::StateEstimationSimple inG;
    inG.initialize(mrpt::containers::yaml::FromText(cfg));
    prop_feed(inG, 3.5, true, 9.81);

    const double eSi = prop_error(si, PROP_T_LAST + 0.5);
    const double eG  = prop_error(inG, PROP_T_LAST + 0.5);
    if (VERBOSE)
    {
        std::cout << "\n  +0.5 s: m/s^2 " << eSi << " m, units of g " << eG << " m\n";
    }
    ASSERT_GE_(eSi, 0.0);
    ASSERT_LT_(eSi, 0.1);
    ASSERT_LT_(eG, 0.1);
    ASSERT_NEAR_(eG, eSi, 1e-6);

    // The decision depends on the timestamps, not on the delivery order. (Other
    // parts of the estimator are not exactly order-independent around a pose,
    // so the bound is that of a correct decision: readings in units of g taken
    // as m/s² give about 0.09 m here.)
    mola::state_estimation_simple::StateEstimationSimple swapped;
    swapped.initialize(mrpt::containers::yaml::FromText(cfg));
    prop_feed(swapped, 3.5, true, 9.81, true);
    const double eSwapped = prop_error(swapped, PROP_T_LAST + 0.5);
    ASSERT_GE_(eSwapped, 0.0);
    ASSERT_LT_(eSwapped, 0.01);

    // A reset() keeps the decision and the (already scaled) IMU history: the
    // same input fused again after it matches that in m/s².
    si.reset();
    prop_feed(si, 3.5, true);
    inG.reset();
    prop_feed(inG, 3.5, true, 9.81);
    const double eSiReset = prop_error(si, PROP_T_LAST + 0.5);
    const double eGReset  = prop_error(inG, PROP_T_LAST + 0.5);
    ASSERT_GE_(eSiReset, 0.0);
    ASSERT_LT_(eSiReset, 0.1);
    ASSERT_GE_(eGReset, 0.0);
    ASSERT_NEAR_(eGReset, eSiReset, 1e-6);

    // Readings without information (zeros while a driver starts) do not count
    // in the decision: m/s² readings after them are taken as such, as without
    // the zeros.
    const auto feedZeros = [](mola::state_estimation_simple::StateEstimationSimple& est)
    {
        for (int i = 0; i < 80; i++)
        {
            mrpt::obs::CObservationIMU imu;
            imu.timestamp = mrpt::Clock::fromDouble(-0.4 + 0.005 * i);
            imu.set(mrpt::obs::IMU_WX, 0.0);
            imu.set(mrpt::obs::IMU_WY, 0.0);
            imu.set(mrpt::obs::IMU_WZ, 0.0);
            imu.set(mrpt::obs::IMU_X_ACC, 0.0);
            imu.set(mrpt::obs::IMU_Y_ACC, 0.0);
            imu.set(mrpt::obs::IMU_Z_ACC, 0.0);
            est.fuse_imu(imu);
        }
    };
    mola::state_estimation_simple::StateEstimationSimple zerosAuto;
    zerosAuto.initialize(mrpt::containers::yaml::FromText(cfg));
    feedZeros(zerosAuto);
    prop_feed(zerosAuto, 3.5, true);

    mola::state_estimation_simple::StateEstimationSimple noZeros;
    noZeros.initialize(mrpt::containers::yaml::FromText(cfg));
    prop_feed(noZeros, 3.5, true);

    const double eZeros = prop_error(zerosAuto, PROP_T_LAST + 0.5);
    ASSERT_GE_(eZeros, 0.0);
    ASSERT_LT_(eZeros, 0.1);
    ASSERT_NEAR_(eZeros, prop_error(noZeros, PROP_T_LAST + 0.5), 1e-6);

    // Units given explicitly: no detection, so propagation starts right away.
    mola::state_estimation_simple::StateEstimationSimple given;
    given.initialize(mrpt::containers::yaml::FromText(cfg + "    imu_accel_scale: 9.81\n"));
    prop_feed(given, 3.5, true, 9.81);
    const double eGiven = prop_error(given, PROP_T_LAST + 0.5);
    ASSERT_GE_(eGiven, 0.0);
    ASSERT_LT_(eGiven, 0.1);

    std::cout << "OK\n";
}

// The units decision must not depend on the delivery order of the readings in
// its span: with norms 1, 9 and 9 at 0, 0.4 and 0.6 s (mean above 3: m/s²),
// delivering the one at 0.6 s before the one at 0.4 s must not decide from
// the first reading alone. The decision is observed through the propagation
// at rest: taken as units of g, the readings of 9.81 m/s² that follow would
// make the propagated pose run away.
void test_imu_propagation_accel_units_delivery_order()
{
    std::cout << "[Test] IMU propagation, accelerometer units vs delivery order... ";

    const std::string cfg = R"###(
params:
    max_time_to_use_velocity_model: 0.75
    sigma_random_walk_acceleration_linear: 1.0
    sigma_random_walk_acceleration_angular: 1.0
    sigma_relative_pose_linear: 0.01
    sigma_relative_pose_angular: 0.01
    sigma_imu_angular_velocity: 0.05
    imu_propagation: true
    imu_propagation_max_time: 2.0
    gravity_magnitude: 9.81
)###";

    const auto imuAt = [](double t, double accZ)
    {
        mrpt::obs::CObservationIMU imu;
        imu.timestamp = mrpt::Clock::fromDouble(t);
        imu.set(mrpt::obs::IMU_WX, 0.0);
        imu.set(mrpt::obs::IMU_WY, 0.0);
        imu.set(mrpt::obs::IMU_WZ, 0.0);
        imu.set(mrpt::obs::IMU_X_ACC, 0.0);
        imu.set(mrpt::obs::IMU_Y_ACC, 0.0);
        imu.set(mrpt::obs::IMU_Z_ACC, accZ);
        return imu;
    };

    // Returns the propagated position error 0.3 s after the last pose, at rest.
    const auto run = [&](const std::vector<double>& firstStamps)
    {
        mola::state_estimation_simple::StateEstimationSimple est;
        est.initialize(mrpt::containers::yaml::FromText(cfg));
        for (const double t : firstStamps)
        {
            est.fuse_imu(imuAt(t, t == 0.0 ? 1.0 : 9.0));
        }
        for (int i = 0; 1.2 + 0.005 * i <= 3.0 + 1e-9; i++)
        {
            const double t = 1.2 + 0.005 * i;
            est.fuse_imu(imuAt(t, 9.81));
            if (i % 20 == 0 && t <= 2.5 + 1e-9)
            {
                mrpt::poses::CPose3DPDFGaussian p;
                p.cov.setDiagonal(1e-4);
                est.fuse_pose(mrpt::Clock::fromDouble(t), p, "map");
            }
        }
        const auto s = est.estimated_navstate(mrpt::Clock::fromDouble(2.8), "map");
        ASSERT_(s.has_value());
        return s->pose.mean.asTPose().translation().norm();
    };

    const double eInOrder   = run({0.0, 0.4, 0.6});
    const double eReordered = run({0.0, 0.6, 0.4});
    if (VERBOSE)
    {
        std::cout << "\n  in order " << eInOrder << " m, reordered " << eReordered << " m\n";
    }
    ASSERT_LT_(eInOrder, 0.05);
    ASSERT_LT_(eReordered, 0.05);

    std::cout << "OK\n";
}

// The twist queried at the stamp of the last fused pose must be the inertial
// velocity at that instant, as for any later query, and not the slower
// velocity filter of the constant-twist model.
void test_imu_propagation_twist_at_last_pose()
{
    std::cout << "[Test] IMU propagation, twist at the last pose stamp... ";

    mola::state_estimation_simple::StateEstimationSimple est;
    est.initialize(mrpt::containers::yaml::FromText(R"###(
params:
    max_time_to_use_velocity_model: 0.75
    sigma_random_walk_acceleration_linear: 1.0
    sigma_random_walk_acceleration_angular: 1.0
    sigma_relative_pose_linear: 0.5
    sigma_relative_pose_angular: 0.01
    sigma_imu_angular_velocity: 0.05
    imu_propagation: true
    imu_propagation_max_time: 2.0
)###"));
    prop_feed(est, 3.5, true);

    // Ground-truth velocity at PROP_T_LAST, in the vehicle frame:
    const auto v_gt =
        prop_gt_pose(PROP_T_LAST).inverseRotateVector({PROP_V0, PROP_ACC_Y * PROP_T_LAST, 0});

    const auto at = est.estimated_navstate(mrpt::Clock::fromDouble(PROP_T_LAST), "map");
    ASSERT_(at.has_value());
    const mrpt::math::TVector3D v_at(at->twist.vx, at->twist.vy, at->twist.vz);

    const auto after = est.estimated_navstate(mrpt::Clock::fromDouble(PROP_T_LAST + 0.005), "map");
    ASSERT_(after.has_value());
    const mrpt::math::TVector3D v_after(after->twist.vx, after->twist.vy, after->twist.vz);

    if (VERBOSE)
    {
        std::cout << "\n  v_gt=" << v_gt << " v_at=" << v_at << " v_after=" << v_after << "\n";
    }
    ASSERT_LT_((v_at - v_gt).norm(), 0.1);
    ASSERT_LT_((v_at - v_after).norm(), 0.05);

    // One clock tick before the stamp (time conversions may land there): must
    // not hang, and gives the same velocity.
    const auto before = est.estimated_navstate(
        mrpt::Clock::fromDouble(PROP_T_LAST) - mrpt::Clock::duration(1), "map");
    ASSERT_(before.has_value());
    const mrpt::math::TVector3D v_before(before->twist.vx, before->twist.vy, before->twist.vz);
    ASSERT_LT_((v_before - v_at).norm(), 1e-9);

    // Off the IMU grid, before the next reading (5 ms period): the inertial
    // velocity too, not the constant-twist one.
    const double tOff = PROP_T_LAST + 0.004;
    const auto   off  = est.estimated_navstate(mrpt::Clock::fromDouble(tOff), "map");
    ASSERT_(off.has_value());
    const mrpt::math::TVector3D v_off(off->twist.vx, off->twist.vy, off->twist.vz);
    const auto v_gt_off = prop_gt_pose(tOff).inverseRotateVector({PROP_V0, PROP_ACC_Y * tOff, 0});
    if (VERBOSE)
    {
        std::cout << "  v_off=" << v_off << " v_gt_off=" << v_gt_off << "\n";
    }
    ASSERT_LT_((v_off - v_gt_off).norm(), 0.1);

    std::cout << "OK\n";
}

// An accelerometer bias must be estimated from the poses, not integrated into
// the velocity: after 10 s of poses, a 1 s prediction stays within centimeters.
void test_imu_propagation_accel_bias()
{
    std::cout << "[Test] IMU propagation, accelerometer bias... ";

    constexpr double BIAS = 0.3;  // [m/s²], along the vehicle x axis
    constexpr double V0   = 4.0;  // [m/s]
    constexpr double TEND = 10.0;

    mola::state_estimation_simple::StateEstimationSimple est;
    est.initialize(mrpt::containers::yaml::FromText(R"###(
params:
    max_time_to_use_velocity_model: 0.75
    sigma_relative_pose_linear: 0.02
    sigma_relative_pose_angular: 0.01
    imu_propagation: true
    imu_propagation_max_time: 2.0
)###"));

    const auto gt = [](double t)
    { return mrpt::poses::CPose3D::FromXYZYawPitchRoll(V0 * t, 0, 0, 0, 0, 0); };

    for (int i = 0; 0.005 * i <= TEND + 1.5; i++)
    {
        const double               t = 0.005 * i;
        mrpt::obs::CObservationIMU imu;
        imu.timestamp = mrpt::Clock::fromDouble(t);
        imu.set(mrpt::obs::IMU_WX, 0.0);
        imu.set(mrpt::obs::IMU_WY, 0.0);
        imu.set(mrpt::obs::IMU_WZ, 0.0);
        imu.set(mrpt::obs::IMU_X_ACC, BIAS);
        imu.set(mrpt::obs::IMU_Y_ACC, 0.0);
        imu.set(mrpt::obs::IMU_Z_ACC, 9.81);
        est.fuse_imu(imu);

        if (i % 20 == 0 && t <= TEND + 1e-9)
        {
            mrpt::poses::CPose3DPDFGaussian p;
            p.mean = gt(t);
            p.cov.setDiagonal(1e-4);
            est.fuse_pose(mrpt::Clock::fromDouble(t), p, "map");
        }
    }

    const auto s = est.estimated_navstate(mrpt::Clock::fromDouble(TEND + 1.0), "map");
    ASSERT_(s.has_value());
    const double err =
        (s->pose.mean.asTPose().translation() - gt(TEND + 1.0).asTPose().translation()).norm();
    if (VERBOSE)
    {
        std::cout << "\n  +1.0 s error: " << err << " m (unestimated bias would give ~0.15 m)\n";
    }
    ASSERT_LT_(err, 0.05);
    std::cout << "OK\n";
}

// imu_propagation_sigma_position acts as sigma_relative_pose_linear would in the
// inertial predictions, and does not change those of the constant-twist model.
void test_imu_propagation_sigma_position()
{
    std::cout << "[Test] IMU propagation, noise of the motion between poses... ";

    struct Prediction
    {
        mrpt::math::TPoint3D position;
        double               sigmaX = 0;
    };
    const auto predict = [](double sigmaRelative, double sigmaPropagation, bool withAcc)
    {
        mola::state_estimation_simple::StateEstimationSimple est;
        est.initialize(mrpt::containers::yaml::FromText(
            "params:\n"
            "    max_time_to_use_velocity_model: 0.75\n"
            "    sigma_relative_pose_angular: 0.01\n"
            "    imu_propagation: true\n"
            "    sigma_relative_pose_linear: " +
            std::to_string(sigmaRelative) +
            "\n    imu_propagation_sigma_position: " + std::to_string(sigmaPropagation) + "\n"));
        prop_feed(est, PROP_T_LAST + 0.5, withAcc);
        const auto s = est.estimated_navstate(mrpt::Clock::fromDouble(PROP_T_LAST + 0.1), "map");
        ASSERT_(s.has_value());
        const auto cov = s->pose.cov_inv.inverse_LLt();
        return Prediction{s->pose.mean.translation(), std::sqrt(cov(0, 0))};
    };
    const auto same = [](const Prediction& a, const Prediction& b)
    { return (a.position - b.position).norm() < 1e-9 && std::abs(a.sigmaX - b.sigmaX) < 1e-9; };

    // With the accelerometer, it takes the place of the other one:
    ASSERT_(same(predict(0.5, 0.01, true), predict(0.01, 0, true)));
    ASSERT_(!same(predict(0.5, 0.01, true), predict(0.5, 0, true)));
    // Without it, nothing changes:
    ASSERT_(same(predict(0.5, 0.01, false), predict(0.5, 0, false)));

    std::cout << "OK\n";
}

// A 3D-odometry update moves the pose anchor to its own time, while the IMU
// velocity still refers to the last LiDAR pose: propagation must not be used
// from that anchor (it falls back to the constant-twist model), and must be
// used again after the next LiDAR pose.
void test_imu_propagation_after_3d_odometry()
{
    std::cout << "[Test] IMU propagation after 3D odometry... ";

    mola::state_estimation_simple::StateEstimationSimple est;
    est.initialize(mrpt::containers::yaml::FromText(R"###(
params:
    max_time_to_use_velocity_model: 0.75
    sigma_relative_pose_linear: 0.01
    sigma_relative_pose_angular: 0.01
    imu_propagation: true
    imu_propagation_max_time: 2.0
)###"));
    prop_feed(est, 3.5, true);

    // Inertial prediction: its rotation variance is the tiny gyro one.
    const auto rotVarAt = [&](double t)
    {
        const auto s = est.estimated_navstate(mrpt::Clock::fromDouble(t), "map");
        ASSERT_(s.has_value());
        return 1.0 / s->pose.cov_inv(3, 3);
    };
    const double inertialRotVar = rotVarAt(PROP_T_LAST + 0.3);

    auto odom         = mrpt::obs::CObservationRobotPose::Create();
    odom->timestamp   = mrpt::Clock::fromDouble(PROP_T_LAST + 0.1);
    odom->sensorLabel = "wheel_odom";
    odom->pose.mean   = prop_gt_pose(PROP_T_LAST + 0.1);
    odom->pose.cov.setDiagonal(1e-4);
    est.onNewObservation(odom);

    // After the odometry update: constant-twist model, much larger variance.
    ASSERT_GT_(rotVarAt(PROP_T_LAST + 0.3), 10 * inertialRotVar);

    std::cout << "OK\n";
}

// Prior covariance of a constant-velocity prediction: the twist uncertainty
// integrated over dt (dt^2 in variance), plus the unmodeled acceleration
// integrated twice (dt^4 in variance), both in position/angle units.
void test_prediction_covariance()
{
    std::cout << "[Test] constant-velocity prediction covariance... ";

    constexpr double SIGMA_V = 0.3;  // [m/s]
    constexpr double SIGMA_W = 0.2;  // [rad/s]
    constexpr double ACC_LIN = 2.0;  // [m/s^2]
    constexpr double ACC_ANG = 4.0;  // [rad/s^2]
    constexpr double FLOOR   = 1e-3;  // [m], [rad]

    const std::string yaml_text = R"###(
params:
    max_time_to_use_velocity_model: 2.0
    sigma_random_walk_acceleration_linear: )###" +
                                  std::to_string(ACC_LIN) + R"###(
    sigma_random_walk_acceleration_angular: )###" +
                                  std::to_string(ACC_ANG) + R"###(
    sigma_relative_pose_linear: )###" +
                                  std::to_string(FLOOR) + R"###(
    sigma_relative_pose_angular: )###" +
                                  std::to_string(FLOOR) + R"###(
    initial_twist: [5.0, 0.0, 0.0, 0.0, 0.0, 0.0]
    initial_twist_sigma_lin: )###" +
                                  std::to_string(SIGMA_V) + R"###(
    initial_twist_sigma_ang: )###" +
                                  std::to_string(SIGMA_W) + "\n";

    mola::state_estimation_simple::StateEstimationSimple est;
    est.initialize(mrpt::containers::yaml::FromText(yaml_text));

    // A heading other than zero: the (isotropic) velocity covariance must come
    // out the same once rotated into the map frame.
    constexpr double            POSE_VAR = 1e-8;
    mrpt::math::CMatrixDouble66 poseCov;
    poseCov.setDiagonal(POSE_VAR);
    est.fuse_pose(
        mrpt::Clock::fromDouble(0.0),
        mrpt::poses::CPose3DPDFGaussian(
            mrpt::poses::CPose3D::FromXYZYawPitchRoll(0, 0, 0, mrpt::DEG2RAD(60.0), 0, 0), poseCov),
        "map");

    for (const double dt : {0.5, 1.0})
    {
        const auto s = est.estimated_navstate(mrpt::Clock::fromDouble(dt), "map");
        ASSERT_(s.has_value());
        const mrpt::math::CMatrixDouble66 cov = s->pose.cov_inv.inverse_LLt();

        const double expLin = POSE_VAR + mrpt::square(SIGMA_V * dt) +
                              mrpt::square(0.5 * ACC_LIN * dt * dt) + mrpt::square(FLOOR);
        const double expAng = POSE_VAR + mrpt::square(SIGMA_W * dt) +
                              mrpt::square(0.5 * ACC_ANG * dt * dt) + mrpt::square(FLOOR);
        for (int i = 0; i < 3; i++)
        {
            ASSERT_NEAR_(cov(i, i), expLin, 1e-6 * expLin);
            ASSERT_NEAR_(cov(i + 3, i + 3), expAng, 1e-6 * expAng);
        }
    }

    std::cout << "OK\n";
}

#if defined(MOLA_KERNEL_NAVSTATE_FILTER_HAS_FUSE_POSE_DEFERRED)
// --------------------------------------------------------------------------
// fuse_pose_deferred(): identical estimates to fuse_pose(), with the
// covariances arriving late from another thread, and the caller never waits.
// --------------------------------------------------------------------------
void test_fuse_pose_deferred()
{
    std::cout << "[Test] fuse_pose_deferred... ";

    const char*                                          yaml_text = R"###(
params:
    max_time_to_use_velocity_model: 2.0
    sigma_random_walk_acceleration_linear: 1.0
    sigma_random_walk_acceleration_angular: 1.0
    sigma_relative_pose_linear: 0.5
    sigma_relative_pose_angular: 0.1
    velocity_filter_enabled: true
)###";
    mola::state_estimation_simple::StateEstimationSimple direct;
    mola::state_estimation_simple::StateEstimationSimple deferred;
    direct.initialize(mrpt::containers::yaml::FromText(yaml_text));
    deferred.initialize(mrpt::containers::yaml::FromText(yaml_text));

    constexpr size_t N       = 40;
    const double     dt      = 0.1;
    auto             mean_at = [&](size_t i)
    {
        const double t = dt * static_cast<double>(i);
        return mrpt::poses::CPose3D(t + (i == 25 ? 0.2 : 0.0), 0.1 * t, 0, 0.05 * t, 0, 0);
    };
    auto cov_at = [](size_t i)
    {
        mrpt::math::CMatrixDouble66 c;
        c.setDiagonal(i == 25 ? 1.0 : 1e-4 * (1.0 + 0.1 * static_cast<double>(i % 4)));
        return c;
    };
    auto imu_at = [](double t)
    {
        mrpt::obs::CObservationIMU imu;
        imu.timestamp = mrpt::Clock::fromDouble(t);
        imu.set(mrpt::obs::TIMUDataIndex::IMU_WX, 0.0);
        imu.set(mrpt::obs::TIMUDataIndex::IMU_WY, 0.0);
        imu.set(mrpt::obs::TIMUDataIndex::IMU_WZ, 0.05);
        return imu;
    };

    double maxCallMs = 0;
    for (size_t i = 0; i < N; i++)
    {
        const double t     = dt * static_cast<double>(i);
        const auto   stamp = mrpt::Clock::fromDouble(t);
        direct.fuse_pose(stamp, mrpt::poses::CPose3DPDFGaussian(mean_at(i), cov_at(i)), "map");

        // The covariance is produced 30 ms later by another thread, started
        // first so a call that waits fails the timing check instead of hanging:
        std::promise<mrpt::math::CMatrixDouble66> promise;
        const auto                                cov = promise.get_future().share();
        std::thread                               producer(
            [&promise, &cov_at, i]()
            {
                std::this_thread::sleep_for(std::chrono::milliseconds(30));
                promise.set_value(cov_at(i));
            });
        const auto t0 = std::chrono::steady_clock::now();
        deferred.fuse_pose_deferred(stamp, mean_at(i), cov, "map");
        // Buffered inputs never wait for it either:
        direct.fuse_imu(imu_at(t + 0.05));
        deferred.fuse_imu(imu_at(t + 0.05));
        maxCallMs = std::max(
            maxCallMs,
            std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0)
                .count());

        // The query fuses the deferred reading first, waiting if needed:
        const auto query = stamp + std::chrono::milliseconds(80);
        const auto qa    = direct.estimated_navstate(query, "map");
        const auto qb    = deferred.estimated_navstate(query, "map");
        producer.join();
        ASSERT_EQUAL_(qa.has_value(), qb.has_value());
        if (qa)
        {
            ASSERT_(qa->pose.mean == qb->pose.mean);
            for (int r = 0; r < 6; r++)
            {
                for (int c = 0; c < 6; c++)
                {
                    ASSERT_EQUAL_(qa->pose.cov_inv(r, c), qb->pose.cov_inv(r, c));
                }
            }
            ASSERT_EQUAL_(qa->twist.vx, qb->twist.vx);
            ASSERT_EQUAL_(qa->twist.wz, qb->twist.wz);
        }
    }
    ASSERT_LT_(maxCallMs, 20.0);
    std::cout << "OK (slowest non-waiting call " << maxCallMs << " ms)\n";
}

// A second fuse_pose_deferred() while the first covariance is still pending
// waits for it, so no reading is lost and the order is kept.
void test_fuse_pose_deferred_consecutive()
{
    std::cout << "[Test] fuse_pose_deferred, consecutive readings... ";

    const char*                                          yaml_text = R"###(
params:
    max_time_to_use_velocity_model: 2.0
    sigma_relative_pose_linear: 0.5
    sigma_relative_pose_angular: 0.1
    velocity_filter_enabled: true
)###";
    mola::state_estimation_simple::StateEstimationSimple direct;
    mola::state_estimation_simple::StateEstimationSimple deferred;
    direct.initialize(mrpt::containers::yaml::FromText(yaml_text));
    deferred.initialize(mrpt::containers::yaml::FromText(yaml_text));

    auto mean_at = [](size_t i)
    {
        const double t = 0.1 * static_cast<double>(i);
        return mrpt::poses::CPose3D(t, 0.1 * t, 0, 0.05 * t, 0, 0);
    };
    mrpt::math::CMatrixDouble66 cov;
    cov.setDiagonal(1e-4);

    constexpr size_t N = 20;
    for (size_t i = 0; i < N; i += 2)
    {
        const auto s0 = mrpt::Clock::fromDouble(0.1 * static_cast<double>(i));
        const auto s1 = mrpt::Clock::fromDouble(0.1 * static_cast<double>(i + 1));
        direct.fuse_pose(s0, mrpt::poses::CPose3DPDFGaussian(mean_at(i), cov), "map");
        direct.fuse_pose(s1, mrpt::poses::CPose3DPDFGaussian(mean_at(i + 1), cov), "map");

        std::promise<mrpt::math::CMatrixDouble66> p0;
        std::promise<mrpt::math::CMatrixDouble66> p1;
        p1.set_value(cov);
        std::atomic_bool firstReady{false};
        std::thread      producer(
            [&p0, &cov, &firstReady]()
            {
                std::this_thread::sleep_for(std::chrono::milliseconds(30));
                firstReady = true;
                p0.set_value(cov);
            });
        deferred.fuse_pose_deferred(s0, mean_at(i), p0.get_future().share(), "map");
        deferred.fuse_pose_deferred(s1, mean_at(i + 1), p1.get_future().share(), "map");
        const bool waited = firstReady.load();
        producer.join();
        ASSERT_(waited);

        const auto query = s1 + std::chrono::milliseconds(50);
        const auto qa    = direct.estimated_navstate(query, "map");
        const auto qb    = deferred.estimated_navstate(query, "map");
        ASSERT_EQUAL_(qa.has_value(), qb.has_value());
        if (qa)
        {
            ASSERT_(qa->pose.mean == qb->pose.mean);
            ASSERT_EQUAL_(qa->twist.vx, qb->twist.vx);
            ASSERT_EQUAL_(qa->twist.wz, qb->twist.wz);
        }
    }
    std::cout << "OK\n";
}
#endif

int main([[maybe_unused]] int argc, [[maybe_unused]] char** argv)
{
    try
    {
        test_pose_and_twist();
        test_odometry_fusion();
        test_pre_anchor_odometry_discarded();
        test_imu_angular_velocity();
        test_planar_motion();
        test_gnss_ignored();
        test_robot_pose_observation();
        test_icp_and_3d_odometry_fusion();
        test_velocity_kalman_filter();
        test_multirate_interleaved_velocity();
        test_imu_arrival_order_independence();
        test_imu_survives_reset();
        test_initial_twist_seed();
        test_partial_observation_bootstraps_independently();
        test_real_measurement_survives_first_fuse_pose();
        test_initial_twist_invalid_sigma_rejected();
        test_prediction_covariance();
        test_imu_propagation();
        test_imu_propagation_accel_in_g();
        test_imu_propagation_accel_units_delivery_order();
        test_imu_propagation_twist_at_last_pose();
        test_imu_propagation_accel_bias();
        test_imu_propagation_sigma_position();
        test_imu_propagation_after_3d_odometry();
#if defined(MOLA_KERNEL_NAVSTATE_FILTER_HAS_FUSE_POSE_DEFERRED)
        test_fuse_pose_deferred();
        test_fuse_pose_deferred_consecutive();
#endif
        test_gnss_rtk_pulls_anchor();
        test_gnss_gated_out();
        test_gnss_covariance_floor();
        test_gnss_lever_arm();
        test_gnss_z_gating();
        test_gnss_disabled_ignores();
        test_gnss_bad_covariance_rejected();
        test_gnss_significant_3d_lever_arm();
        test_transform_frame_leaves_odometry_frame_alone();
        test_transform_frame_updates_geo_reference();

        std::cout << "\nAll StateEstimationSimple tests passed!\n";
        return 0;
    }
    catch (const std::exception& e)
    {
        std::cerr << "\nERROR: " << e.what() << std::endl;
        return 1;
    }
}