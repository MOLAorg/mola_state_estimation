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
 * @file   test-finalized-trajectory.cpp
 * @brief  Unit tests for StateEstimationSmoother::estimated_trajectory()
 * @author Jose Luis Blanco Claraco
 * @date   Sep 19, 2026
 */

#include <mola_state_estimation_smoother/StateEstimationSmoother.h>
#include <mrpt/obs/CObservationIMU.h>
#include <mrpt/obs/CObservationOdometry.h>
#include <mrpt/poses/Lie/SO.h>
#include <mrpt/system/os.h>

#include <Eigen/Dense>  // required by mrpt's matrix accessors
#include <cmath>
#include <functional>
#include <iostream>
#include <map>
#include <optional>
#include <string>
#include <vector>

using namespace mrpt::literals;  // _deg

namespace
{
// Same configuration twice, differing only in the knob under test, so a
// difference between the two runs can only come from it.
std::string params_with(bool keepTrajectory)
{
    return std::string(R"###(
params:
    vehicle_frame_name: "base_link"
    reference_frame_name: "map"
    max_time_to_use_velocity_model: 2.0
    kinematic_model: KinematicModel::ConstantVelocity
    sliding_window_length: 1.0
    relative_pose_increment_sigma_lin: 0.02
    relative_pose_increment_sigma_ang: 0.005
    min_time_difference_to_create_new_frame: 0.01
    sigma_random_walk_acceleration_linear: 1.0
    sigma_random_walk_acceleration_angular: 1.0
    sigma_integrator_position: 0.10
    sigma_integrator_orientation: 0.10
    initial_twist_sigma_lin: 20
    initial_twist_sigma_ang: 3
    estimate_geo_reference: false
    keep_finalized_trajectory: )###") +
           (keepTrajectory ? "true" : "false") + "\n";
}

// A straight run along +x at 1 m/s, one pose every 100 ms.
constexpr double   SPEED   = 1.0;
constexpr double   DT      = 0.1;
constexpr unsigned N_POSES = 50;

// The first warmupSteps poses are each followed by a solve, matching a front
// end that queries per observation, so the window reaches its steady state
// before anything is batched. After that, batchSize poses are queued per
// solve instead, the way the async backend defers process_pending_gtsam_updates()
// to whatever arrived since it last woke up.
void feed(
    mola::state_estimation_smoother::StateEstimationSmoother& nav, unsigned batchSize = 1,
    unsigned warmupSteps = 0)
{
    const auto cov = mrpt::math::CMatrixDouble66(mrpt::math::CMatrixDouble66::Identity() * 1e-4);

    for (unsigned i = 0; i < N_POSES; i++)
    {
        const double t = i * DT;
        const auto   p =
            mrpt::poses::CPose3D::FromXYZYawPitchRoll(SPEED * t, 0, 0, 0.0_deg, 0.0_deg, 0.0_deg);
        nav.fuse_pose(mrpt::Clock::fromDouble(t), mrpt::poses::CPose3DPDFGaussian(p, cov), "odom");

        const bool doSolve =
            i < warmupSteps ? true : ((i - warmupSteps + 1) % batchSize == 0) || i + 1 == N_POSES;
        if (doSolve)
        {
            (void)nav.estimated_navstate(mrpt::Clock::fromDouble(t), "odom");
        }
    }
}
}  // namespace

// The accessor stays silent unless asked for, since in a live system nothing
// reads it and the container would grow with the run.
void test_disabled_by_default()
{
    mola::state_estimation_smoother::StateEstimationSmoother nav;
    nav.initialize(mrpt::containers::yaml::FromText(params_with(false)));
    feed(nav);

    const auto traj = nav.estimated_trajectory(
        mrpt::Clock::time_point::min(), mrpt::Clock::time_point::max(), "odom");
    ASSERT_(!traj.has_value());
}

// With the knob on, the poses of every pose keyframe are kept: those already
// marginalized out, at their final optimized value, plus the ones still inside
// the window.
void test_covers_the_whole_run()
{
    mola::state_estimation_smoother::StateEstimationSmoother nav;
    nav.initialize(mrpt::containers::yaml::FromText(params_with(true)));
    feed(nav);

    const auto traj = nav.estimated_trajectory(
        mrpt::Clock::time_point::min(), mrpt::Clock::time_point::max(), "odom");
    ASSERT_(traj.has_value());
    ASSERT_GT_(traj->size(), N_POSES / 2);

    // The window is 1 s against a 4.9 s run, so most keyframes must have left
    // it: without the recording at marginalization, only the tail would remain.
    ASSERT_GT_(traj->size() * DT, 2.0);

    double prevT = -1, prevX = -1;
    for (const auto& [t, p] : *traj)
    {
        const double tt = mrpt::Clock::toDouble(t);
        ASSERT_GT_(tt, prevT);  // strictly increasing stamps
        ASSERT_GE_(p.x, prevX);  // monotone along the direction of travel
        // The input is a straight line with 1 cm sigmas: the optimum cannot be
        // far from it in any direction.
        ASSERT_NEAR_(p.y, 0.0, 0.05);
        ASSERT_NEAR_(p.z, 0.0, 0.05);
        ASSERT_NEAR_(p.x, SPEED * tt, 0.05);
        prevT = tt;
        prevX = p.x;
    }
}

// Same as test_covers_the_whole_run, but after a warmup that lets the window
// (10 keyframes, sliding_window_length=1.0s, DT=0.1s) reach steady state,
// pairs of fuse_pose() calls are queued per solve instead of one -- the way
// the async backend batches whatever arrived since it last woke up. Each pair
// ages one already-solved, mature keyframe out of the window before the
// pair's own solve runs. Finalizing it right there, rather than after that
// solve's writeback, would record it at the value from one solve earlier,
// missing whatever the two new poses just contributed to it.
void test_covers_the_whole_run_without_intermediate_solves()
{
    mola::state_estimation_smoother::StateEstimationSmoother nav;
    nav.initialize(mrpt::containers::yaml::FromText(params_with(true)));
    feed(nav, /*batchSize=*/2, /*warmupSteps=*/20);

    const auto traj = nav.estimated_trajectory(
        mrpt::Clock::time_point::min(), mrpt::Clock::time_point::max(), "odom");
    ASSERT_(traj.has_value());
    ASSERT_GT_(traj->size(), N_POSES / 2);
    ASSERT_GT_(traj->size() * DT, 2.0);

    for (const auto& [t, p] : *traj)
    {
        const double tt = mrpt::Clock::toDouble(t);
        ASSERT_NEAR_(p.y, 0.0, 0.05);
        ASSERT_NEAR_(p.z, 0.0, 0.05);
        ASSERT_NEAR_(p.x, SPEED * tt, 0.05);
    }
}

// IMU readings between the poses create keyframes of their own (a reading
// usually arrives before the pose of its scan). Their attitude only comes from
// kinematics and gravity, so they are left out: every returned stamp must be a
// pose stamp.
void test_imu_keyframes_left_out()
{
    mola::state_estimation_smoother::StateEstimationSmoother nav;
    nav.initialize(mrpt::containers::yaml::FromText(
        params_with(true) +
        "    imu_min_sample_period: 0.0\n"
        "    imu_nearby_keyframe_stamp_tolerance: 0.01\n"
        "    imu_angular_velocity_sigma: 0.1\n"
        "    imu_normalized_gravity_alignment_sigma: 2.0\n"));

    const auto cov = mrpt::math::CMatrixDouble66(mrpt::math::CMatrixDouble66::Identity() * 1e-4);
    for (unsigned i = 0; i < N_POSES; i++)
    {
        const double t = i * DT;
        nav.fuse_pose(
            mrpt::Clock::fromDouble(t),
            mrpt::poses::CPose3DPDFGaussian(
                mrpt::poses::CPose3D::FromXYZYawPitchRoll(SPEED * t, 0, 0, 0, 0, 0), cov),
            "odom");

        mrpt::obs::CObservationIMU imu;
        imu.timestamp   = mrpt::Clock::fromDouble(t + 0.5 * DT);
        imu.sensorLabel = "imu";
        imu.set(mrpt::obs::IMU_X_ACC, 0.0);
        imu.set(mrpt::obs::IMU_Y_ACC, 0.0);
        imu.set(mrpt::obs::IMU_Z_ACC, 9.81);
        imu.set(mrpt::obs::IMU_WX, 0.0);
        imu.set(mrpt::obs::IMU_WY, 0.0);
        imu.set(mrpt::obs::IMU_WZ, 0.0);
        nav.fuse_imu(imu);

        (void)nav.estimated_navstate(mrpt::Clock::fromDouble(t), "odom");
    }

    // Exactly the pose keyframes, all of them:
    const auto traj = nav.estimated_trajectory(
        mrpt::Clock::time_point::min(), mrpt::Clock::time_point::max(), "odom");
    ASSERT_(traj.has_value());
    ASSERT_EQUAL_(traj->size(), N_POSES);
    unsigned i = 0;
    for (const auto& [t, p] : *traj)
    {
        ASSERT_NEAR_(mrpt::Clock::toDouble(t), i * DT, 1e-6);
        i++;
    }
}

// A pose arriving within min_time_difference_to_create_new_frame of an IMU
// keyframe reuses it: that keyframe holds the pose and is exported, at the
// stamp of the IMU reading that created it.
void test_reused_imu_keyframes_kept()
{
    mola::state_estimation_smoother::StateEstimationSmoother nav;
    nav.initialize(mrpt::containers::yaml::FromText(
        params_with(true) +
        "    imu_min_sample_period: 0.0\n"
        "    imu_nearby_keyframe_stamp_tolerance: 0.01\n"
        "    imu_angular_velocity_sigma: 0.1\n"
        "    imu_normalized_gravity_alignment_sigma: 2.0\n"));

    constexpr double T0     = 1.0;
    constexpr double IMU_DT = 0.005;
    const auto cov = mrpt::math::CMatrixDouble66(mrpt::math::CMatrixDouble66::Identity() * 1e-4);
    for (unsigned i = 0; i < N_POSES; i++)
    {
        const double t = T0 + i * DT;

        mrpt::obs::CObservationIMU imu;
        imu.timestamp   = mrpt::Clock::fromDouble(t - IMU_DT);
        imu.sensorLabel = "imu";
        imu.set(mrpt::obs::IMU_X_ACC, 0.0);
        imu.set(mrpt::obs::IMU_Y_ACC, 0.0);
        imu.set(mrpt::obs::IMU_Z_ACC, 9.81);
        imu.set(mrpt::obs::IMU_WX, 0.0);
        imu.set(mrpt::obs::IMU_WY, 0.0);
        imu.set(mrpt::obs::IMU_WZ, 0.0);
        nav.fuse_imu(imu);

        nav.fuse_pose(
            mrpt::Clock::fromDouble(t),
            mrpt::poses::CPose3DPDFGaussian(
                mrpt::poses::CPose3D::FromXYZYawPitchRoll(SPEED * (t - T0), 0, 0, 0, 0, 0), cov),
            "odom");

        (void)nav.estimated_navstate(mrpt::Clock::fromDouble(t), "odom");
    }

    // Every pose, at the stamp of the IMU keyframe it reused:
    const auto traj = nav.estimated_trajectory(
        mrpt::Clock::time_point::min(), mrpt::Clock::time_point::max(), "odom");
    ASSERT_(traj.has_value());
    ASSERT_EQUAL_(traj->size(), N_POSES);
    unsigned i = 0;
    for (const auto& [t, p] : *traj)
    {
        ASSERT_NEAR_(mrpt::Clock::toDouble(t), T0 + i * DT - IMU_DT, 1e-6);
        i++;
    }
}

// A reset() mid-run, as a front end does after a divergence, must not leave a
// gap: the keyframes still in the window are recorded as final, and the poses
// fused after it continue the trajectory.
void test_reset_keeps_the_window()
{
    mola::state_estimation_smoother::StateEstimationSmoother nav;
    nav.initialize(mrpt::containers::yaml::FromText(params_with(true)));

    const auto cov = mrpt::math::CMatrixDouble66(mrpt::math::CMatrixDouble66::Identity() * 1e-4);
    constexpr unsigned RESET_AT = N_POSES / 2;
    for (unsigned i = 0; i < N_POSES; i++)
    {
        if (i == RESET_AT)
        {
            nav.reset();
        }
        const double t = i * DT;
        const auto   p =
            mrpt::poses::CPose3D::FromXYZYawPitchRoll(SPEED * t, 0, 0, 0.0_deg, 0.0_deg, 0.0_deg);
        nav.fuse_pose(mrpt::Clock::fromDouble(t), mrpt::poses::CPose3DPDFGaussian(p, cov), "odom");
        (void)nav.estimated_navstate(mrpt::Clock::fromDouble(t), "odom");
    }

    const auto traj = nav.estimated_trajectory(
        mrpt::Clock::time_point::min(), mrpt::Clock::time_point::max(), "odom");
    ASSERT_(traj.has_value());

    // No hole around the reset: consecutive stamps are at most one input step
    // apart (1 s of window, 10 keyframes, would be missing otherwise).
    double prevT = -1;
    for (const auto& [t, p] : *traj)
    {
        const double tt = mrpt::Clock::toDouble(t);
        if (prevT >= 0)
        {
            ASSERT_LT_(tt - prevT, 1.5 * DT);
        }
        ASSERT_NEAR_(p.x, SPEED * tt, 0.05);
        prevT = tt;
    }
    // From the first pose to the last one:
    ASSERT_NEAR_(mrpt::Clock::toDouble(traj->begin()->first), 0.0, 1e-6);
    ASSERT_GT_(mrpt::Clock::toDouble(traj->rbegin()->first), (RESET_AT + 1) * DT);
}

// With the first pose linked to the {map} origin, a reset_motion() mid-run
// must not link the first keyframe after it there too: earlier poses (in {map}
// or in an odometry frame) already placed the vehicle elsewhere, and the
// estimate must stay with them. A full reset() starts from scratch instead: the
// first pose after it is linked to the origin again, as needed when the front
// end redefines its frame. So does a reset_motion() right after a frame change
// the estimator could not apply (frameChangeFirst), with or without the
// trajectory kept: kept frames would not match the poses fused next.
void test_reset_mid_run(
    bool keepFrames, const std::string& poseFrame, bool newSource = false, bool twice = false,
    bool frameChangeFirst = false)
{
    mola::state_estimation_smoother::StateEstimationSmoother nav;
    nav.initialize(mrpt::containers::yaml::FromText(
        params_with(!frameChangeFirst) + "    link_first_pose_to_reference_origin_sigma: 1e-6\n"));

    const auto cov = mrpt::math::CMatrixDouble66(mrpt::math::CMatrixDouble66::Identity() * 1e-4);
    constexpr unsigned RESET_AT = N_POSES / 2;
    for (unsigned i = 0; i < N_POSES; i++)
    {
        if (i == RESET_AT)
        {
            if (frameChangeFirst)
            {
                ASSERT_(!nav.transform_frame(mrpt::poses::CPose3D::Identity()));
            }
            if (keepFrames)
            {
                nav.reset_motion();
                if (twice)
                {
                    // No solve in between: what was kept is not trusted.
                    nav.reset_motion();
                }
            }
            else
            {
                nav.reset();
            }
        }
        const double t = i * DT;
        // In {map}, which the first pose defines, the vehicle moves along its x
        // axis. An odometry frame starts elsewhere, so it is rotated and offset
        // with respect to {map}:
        const auto inMap =
            mrpt::poses::CPose3D::FromXYZYawPitchRoll(SPEED * t, 0, 0, 0.0_deg, 0.0_deg, 0.0_deg);
        const auto odomStart =
            mrpt::poses::CPose3D::FromXYZYawPitchRoll(5.0, -3.0, 0.5, 30.0_deg, 2.0_deg, -1.5_deg);
        const auto p = poseFrame == "map" ? inMap : odomStart + inMap;
        // A source that only starts after the reset, ahead of the kept one, in
        // a frame of its own: it must not redefine {map}.
        if (newSource && i >= RESET_AT)
        {
            const auto otherStart = mrpt::poses::CPose3D::FromXYZYawPitchRoll(
                100.0, 50.0, 0.0, 90.0_deg, 0.0_deg, 0.0_deg);
            nav.fuse_pose(
                mrpt::Clock::fromDouble(t),
                mrpt::poses::CPose3DPDFGaussian(otherStart + inMap, cov), "other_odom");
        }
        nav.fuse_pose(
            mrpt::Clock::fromDouble(t), mrpt::poses::CPose3DPDFGaussian(p, cov), poseFrame);
        const auto ns = nav.estimated_navstate(mrpt::Clock::fromDouble(t), "map");
        if (i > RESET_AT + 1)
        {
            const double expectedX =
                keepFrames && !twice && !frameChangeFirst ? SPEED * t : SPEED * (t - RESET_AT * DT);
            ASSERT_(ns.has_value());
            ASSERT_NEAR_(ns->pose.mean.x(), expectedX, 0.05);
            ASSERT_NEAR_(ns->pose.mean.y(), 0.0, 0.05);
            ASSERT_NEAR_(ns->pose.mean.z(), 0.0, 0.05);
            ASSERT_NEAR_(ns->twist.vx, SPEED, 0.2);
        }
    }
}

// The trajectory served in an odometry frame must be the {map} one through a
// single transform (the latest one), and continuous across any reset: between
// consecutive keyframes it moves as the source did (published: the source's
// poses by stamp, in any one frame of its own), within the given bounds.
void assert_one_continuous_trajectory(
    mola::state_estimation_smoother::StateEstimationSmoother& nav, const std::string& odomFrame,
    const std::map<double, mrpt::poses::CPose3D>& published, double maxStepErr,
    double maxStepRotErr)
{
    const auto inOdom = nav.estimated_trajectory(
        mrpt::Clock::time_point::min(), mrpt::Clock::time_point::max(), odomFrame);
    const auto inMap = nav.estimated_trajectory(
        mrpt::Clock::time_point::min(), mrpt::Clock::time_point::max(), "map");
    ASSERT_(inOdom.has_value() && inMap.has_value());
    ASSERT_EQUAL_(inOdom->size(), inMap->size());

    const auto publishedAt = [&](double t)
    {
        const auto it = published.lower_bound(t - 1e-6);
        ASSERT_(it != published.end());
        ASSERT_NEAR_(it->first, t, 1e-6);
        return it->second;
    };

    std::optional<mrpt::poses::CPose3D> T_first;
    std::optional<double>               prevT;
    mrpt::poses::CPose3D                prevPose;
    for (auto itO = inOdom->begin(), itM = inMap->begin(); itO != inOdom->end(); ++itO, ++itM)
    {
        ASSERT_(itO->first == itM->first);
        const double tt = mrpt::Clock::toDouble(itO->first);
        const auto   p  = mrpt::poses::CPose3D(itO->second);
        // odom = T (+) map, with the same T for every keyframe:
        const auto T = p + (-mrpt::poses::CPose3D(itM->second));
        if (!T_first)
        {
            T_first = T;
        }
        const auto dT = T - *T_first;
        ASSERT_LT_(dT.translation().norm(), 1e-4);
        ASSERT_LT_(mrpt::poses::Lie::SO<3>::log(dT.getRotationMatrix()).norm(), 1e-4);

        if (prevT)
        {
            ASSERT_LT_(tt - *prevT, 1.5 * DT);
            const auto served = p - prevPose;
            const auto source = publishedAt(tt) - publishedAt(*prevT);
            const auto err    = served - source;
            ASSERT_LT_(err.translation().norm(), maxStepErr);
            ASSERT_LT_(mrpt::poses::Lie::SO<3>::log(err.getRotationMatrix()).norm(), maxStepRotErr);
        }
        prevT    = tt;
        prevPose = p;
    }
}

// A full reset mid-run defines {map} again at the first pose after it, so the
// odometry frame sits elsewhere in the new {map}. The keyframes finalized
// before the reset must still come out where the front end put them: in the
// odometry frame, the whole trajectory follows the poses fused, with no jump at
// the reset. A reset_motion() that falls back to a full reset (no solve since
// the previous one) is the same case. With a frame change first, as from a
// front end that re-levels its frame and then resets the estimator because it
// cannot apply the change itself, the earlier keyframes follow that change too,
// including those closed by an earlier reset when the frame changes twice.
//
// resetMotionCalls: 0 for reset(), otherwise that many reset_motion() calls.
// frameChanges: 0, 1 (before the only reset) or 2 (before each of two resets).
void test_full_reset_keeps_earlier_poses(unsigned resetMotionCalls, unsigned frameChanges)
{
    mola::state_estimation_smoother::StateEstimationSmoother nav;
    nav.initialize(mrpt::containers::yaml::FromText(
        params_with(true) + "    link_first_pose_to_reference_origin_sigma: 1e-6\n"));

    const auto cov = mrpt::math::CMatrixDouble66(mrpt::math::CMatrixDouble66::Identity() * 1e-4);
    const std::vector<unsigned> resetsAt = frameChanges == 2
                                               ? std::vector<unsigned>{N_POSES / 3, 2 * N_POSES / 3}
                                               : std::vector<unsigned>{N_POSES / 2};
    // The odometry frame starts away from {map}, which the first pose defines:
    const auto odomStart =
        mrpt::poses::CPose3D::FromXYZYawPitchRoll(5.0, -3.0, 0.5, 30.0_deg, 2.0_deg, -1.5_deg);
    // Corrections of the front end's frame: a tilt about its origin, then a
    // general one.
    const std::vector<mrpt::poses::CPose3D> changes = {
        mrpt::poses::CPose3D::FromXYZYawPitchRoll(0, 0, 0, 0.5_deg, 10.0_deg, 0.3_deg),
        mrpt::poses::CPose3D::FromXYZYawPitchRoll(0.5, -0.2, 0.1, -2.0_deg, -4.0_deg, 6.0_deg)};
    const auto inOdom = [&](double t)
    {
        return odomStart + mrpt::poses::CPose3D::FromXYZYawPitchRoll(
                               SPEED * t, 0, 0, 0.0_deg, 0.0_deg, 0.0_deg);
    };

    // The front end's frame changes so far, composed:
    auto   frame     = mrpt::poses::CPose3D::Identity();
    size_t nextReset = 0;
    for (unsigned i = 0; i < N_POSES; i++)
    {
        if (nextReset < resetsAt.size() && i == resetsAt[nextReset])
        {
            if (nextReset < frameChanges)
            {
                const auto& b = changes.at(nextReset);
                ASSERT_(!nav.transform_frame(b));
                frame = b + frame;
            }
            if (resetMotionCalls == 0)
            {
                nav.reset();
            }
            for (unsigned k = 0; k < resetMotionCalls; k++)
            {
                nav.reset_motion();
            }
            nextReset++;
        }
        const double t = i * DT;
        nav.fuse_pose(
            mrpt::Clock::fromDouble(t), mrpt::poses::CPose3DPDFGaussian(frame + inOdom(t), cov),
            "odom");
        (void)nav.estimated_navstate(mrpt::Clock::fromDouble(t), "odom");
    }

    const auto traj = nav.estimated_trajectory(
        mrpt::Clock::time_point::min(), mrpt::Clock::time_point::max(), "odom");
    ASSERT_(traj.has_value());
    ASSERT_GT_(traj->size(), N_POSES / 2);

    // The front end re-expresses its earlier poses with each frame change too,
    // so the whole trajectory is in the last frame:
    double prevT = -1;
    for (const auto& [t, p] : *traj)
    {
        const double tt = mrpt::Clock::toDouble(t);
        if (prevT >= 0)
        {
            ASSERT_LT_(tt - prevT, 1.5 * DT);
        }
        ASSERT_LT_(mrpt::poses::CPose3D(p).distanceTo(frame + inOdom(tt)), 0.05);
        prevT = tt;
    }
    ASSERT_NEAR_(mrpt::Clock::toDouble(traj->begin()->first), 0.0, 1e-6);
    ASSERT_GT_(mrpt::Clock::toDouble(traj->rbegin()->first), (resetsAt.back() + 1) * DT);

    // {map} is redefined at each reset, but the outputs in it and in the
    // odometry frame are one and the same trajectory:
    std::map<double, mrpt::poses::CPose3D> published;
    for (unsigned i = 0; i < N_POSES; i++)
    {
        published[i * DT] = inOdom(i * DT);
    }
    assert_one_continuous_trajectory(nav, "odom", published, 0.01, 0.2_deg);
}

// A pose source fused as increments whose attitude drifts, while an absolute
// source in {map} holds the vehicle on its true path: the odometry frame turns
// with respect to {map} along the run, so its transform at a full reset is not
// the latest one. The keyframes finalized before the reset must still form one
// trajectory with the later ones, in {map} and in the odometry frame, with no
// step at the reset, after a frame change or not. The drift is about two axes:
// half of it in pitch.
void test_drifting_odometry_frame(bool withReset, bool withFrameChange)
{
    mola::state_estimation_smoother::StateEstimationSmoother nav;
    nav.initialize(mrpt::containers::yaml::FromText(params_with(true)));

    constexpr unsigned N          = 100;
    constexpr unsigned RESET_AT   = N / 2;
    constexpr double   DRIFT_RATE = 3.0_deg;  // [rad/s]
    const auto mapCov = mrpt::math::CMatrixDouble66(mrpt::math::CMatrixDouble66::Identity() * 1e-6);
    const auto odomCov =
        mrpt::math::CMatrixDouble66(mrpt::math::CMatrixDouble66::Identity() * 1e-4);
    const auto change =
        mrpt::poses::CPose3D::FromXYZYawPitchRoll(0.5, -0.2, 0.1, -2.0_deg, -4.0_deg, 6.0_deg);

    // The front end's frame changes so far, and its dead-reckoned poses before
    // any of them, by stamp:
    auto                                   frame = mrpt::poses::CPose3D::Identity();
    auto                                   odom  = mrpt::poses::CPose3D::Identity();
    std::map<double, mrpt::poses::CPose3D> published;
    for (unsigned i = 0; i < N; i++)
    {
        const double t = i * DT;
        if (i > 0)
        {
            odom = odom + mrpt::poses::CPose3D::FromXYZYawPitchRoll(
                              SPEED * DT, 0, 0, DRIFT_RATE * DT, 0.5 * DRIFT_RATE * DT, 0);
        }
        if (withReset && i == RESET_AT)
        {
            if (withFrameChange)
            {
                ASSERT_(!nav.transform_frame(change));
                frame = change + frame;
            }
            nav.reset();
        }
        published[t]     = odom;
        const auto stamp = mrpt::Clock::fromDouble(t);
        const auto truth =
            mrpt::poses::CPose3D::FromXYZYawPitchRoll(SPEED * t, 0, 0, 0.0_deg, 0.0_deg, 0.0_deg);
        nav.fuse_pose(stamp, mrpt::poses::CPose3DPDFGaussian(truth, mapCov), "map");
        nav.fuse_pose(stamp, mrpt::poses::CPose3DPDFGaussian(frame + odom, odomCov), "odom");
        (void)nav.estimated_navstate(stamp, "odom");
    }
    ASSERT_EQUAL_(nav.solve_failures(), 0U);

    // The smoother follows the {map} source, which turns DRIFT_RATE * DT less
    // than the drifting source per step: a few millimeters at this speed, far
    // below the step the transform at the reset would leave against the latest.
    assert_one_continuous_trajectory(nav, "odom", published, 0.02, 1.0_deg);
}

// A wheel odometry labeled as the frame of a pose source is fused in a frame of
// its own. A full reset frees that name, and the wheel odometry takes it if it
// is the first to come back: the keyframes finalized before the reset must not
// be joined to the new ones through that name then, since it was another
// source's, with another origin.
void test_same_named_sources_full_reset()
{
    mola::state_estimation_smoother::StateEstimationSmoother nav;
    nav.initialize(mrpt::containers::yaml::FromText(params_with(true)));

    constexpr unsigned N           = 100;
    constexpr unsigned RESET_AT    = N / 2;
    constexpr unsigned WHEELS_ONLY = 10;  // steps after the reset
    const auto cov = mrpt::math::CMatrixDouble66(mrpt::math::CMatrixDouble66::Identity() * 1e-4);
    const auto wheelsOrigin = mrpt::poses::CPose2D(7.0, -3.0, 40.0_deg);

    std::map<double, mrpt::poses::CPose3D> published;
    for (unsigned i = 0; i < N; i++)
    {
        const double t        = i * DT;
        const auto   wheelsAt = [&](double tt)
        {
            mrpt::obs::CObservationOdometry o;
            o.timestamp   = mrpt::Clock::fromDouble(tt);
            o.sensorLabel = "wheels";
            o.odometry    = wheelsOrigin + mrpt::poses::CPose2D(SPEED * tt, 0, 0);
            return o;
        };
        if (i == RESET_AT)
        {
            nav.reset();
            // Fused as increments: an earlier reading, so the one at this stamp
            // already makes a keyframe.
            nav.fuse_odometry(wheelsAt(t - 0.5 * DT), "odom");
        }
        const auto stamp = mrpt::Clock::fromDouble(t);
        const auto p =
            mrpt::poses::CPose3D::FromXYZYawPitchRoll(SPEED * t, 0, 0, 0.0_deg, 0.0_deg, 0.0_deg);
        published[t] = p;
        if (i < RESET_AT || i >= RESET_AT + WHEELS_ONLY)
        {
            nav.fuse_pose(stamp, mrpt::poses::CPose3DPDFGaussian(p, cov), "odom");
        }
        nav.fuse_odometry(wheelsAt(t), "odom");
        (void)nav.estimated_navstate(stamp, "odom");
    }
    ASSERT_EQUAL_(nav.solve_failures(), 0U);

    assert_one_continuous_trajectory(nav, "odom", published, 0.02, 1.0_deg);
}

// A LiDAR-inertial configuration: IMU preintegration between the pose keyframes.
std::string lio_params()
{
    return R"###(
params:
    vehicle_frame_name: "base_link"
    reference_frame_name: "map"
    max_time_to_use_velocity_model: 2.0
    kinematic_model: KinematicModel::ConstantVelocity
    sliding_window_length: 1.0
    relative_pose_increment_sigma_ang: 1e-5
    min_time_difference_to_create_new_frame: 0.01
    estimate_geo_reference: false
    link_first_pose_to_reference_origin_sigma: 1e-6
    imu_attitude_sigma_deg: 0
    keep_finalized_trajectory: true
    imu_preintegration:
        enabled: true
)###";
}

// An offline run ends right after the front end fuses its last pose: no query
// follows it, so its keyframe is still unsolved when the smoothed trajectory is
// read. Runs at TAIL_SPEED along +x, one pose every DT (with IMU readings every
// 10 ms in between if withImu), solving after every pose, and also after the
// last one only if solveAfterLast.
constexpr double TAIL_SPEED = 5.0;  // [m/s]

mrpt::poses::CPose3DInterpolator run_and_read_trajectory(bool withImu, bool solveAfterLast)
{
    mola::state_estimation_smoother::StateEstimationSmoother nav;
    nav.initialize(mrpt::containers::yaml::FromText(withImu ? lio_params() : params_with(true)));

    const auto cov = mrpt::math::CMatrixDouble66(mrpt::math::CMatrixDouble66::Identity() * 1e-6);
    constexpr unsigned IMU_PER_POSE = 10;
    for (unsigned i = 0; i < N_POSES; i++)
    {
        const double t = i * DT;
        if (withImu && i > 0)
        {
            for (unsigned k = 1; k <= IMU_PER_POSE; k++)
            {
                // Constant velocity, level: the accelerometer reads gravity only.
                mrpt::obs::CObservationIMU imu;
                imu.timestamp   = mrpt::Clock::fromDouble(t - DT + k * DT / IMU_PER_POSE - 1e-4);
                imu.sensorLabel = "imu";
                imu.set(mrpt::obs::IMU_X_ACC, 0.0);
                imu.set(mrpt::obs::IMU_Y_ACC, 0.0);
                imu.set(mrpt::obs::IMU_Z_ACC, 9.81);
                imu.set(mrpt::obs::IMU_WX, 0.0);
                imu.set(mrpt::obs::IMU_WY, 0.0);
                imu.set(mrpt::obs::IMU_WZ, 0.0);
                nav.fuse_imu(imu);
            }
        }
        const auto p = mrpt::poses::CPose3D::FromXYZYawPitchRoll(TAIL_SPEED * t, 0, 0, 0, 0, 0);
        nav.fuse_pose(mrpt::Clock::fromDouble(t), mrpt::poses::CPose3DPDFGaussian(p, cov), "odom");
        if (i + 1 < N_POSES || solveAfterLast)
        {
            (void)nav.estimated_navstate(mrpt::Clock::fromDouble(t), "odom");
        }
    }
    ASSERT_EQUAL_(nav.solve_failures(), 0U);

    const auto traj = nav.estimated_trajectory(
        mrpt::Clock::time_point::min(), mrpt::Clock::time_point::max(), "odom");
    ASSERT_(traj.has_value());

    // Reading it again must not change it: nothing is pending any more.
    const auto again = nav.estimated_trajectory(
        mrpt::Clock::time_point::min(), mrpt::Clock::time_point::max(), "odom");
    ASSERT_(again.has_value());
    ASSERT_EQUAL_(again->size(), traj->size());
    for (auto it1 = traj->begin(), it2 = again->begin(); it1 != traj->end(); ++it1, ++it2)
    {
        ASSERT_(it1->first == it2->first);
        ASSERT_LT_(
            mrpt::poses::CPose3D(it1->second).distanceTo(mrpt::poses::CPose3D(it2->second)), 1e-9);
    }
    return *traj;
}

// The tail of the smoothed trajectory is the solved one: the last pose lies on
// the true path, and the run that never queried after its last pose gives the
// same trajectory, pose by pose, as one that did. Without solving what is
// pending, the last pose would repeat the previous one (TAIL_SPEED * DT behind).
void test_tail_solved_without_final_query(bool withImu)
{
    const auto flushed   = run_and_read_trajectory(withImu, /*solveAfterLast=*/false);
    const auto reference = run_and_read_trajectory(withImu, /*solveAfterLast=*/true);

    const double tLast = (N_POSES - 1) * DT;
    const auto   last  = flushed.rbegin();
    ASSERT_NEAR_(mrpt::Clock::toDouble(last->first), tLast, 1e-6);
    ASSERT_NEAR_(last->second.x, TAIL_SPEED * tLast, 0.02);
    ASSERT_NEAR_(last->second.y, 0.0, 0.02);
    ASSERT_NEAR_(last->second.z, 0.0, 0.02);

    ASSERT_EQUAL_(flushed.size(), reference.size());
    for (auto itF = flushed.begin(), itR = reference.begin(); itF != flushed.end(); ++itF, ++itR)
    {
        ASSERT_(itF->first == itR->first);
        const double d =
            mrpt::poses::CPose3D(itF->second).distanceTo(mrpt::poses::CPose3D(itR->second));
        ASSERT_LT_(d, 1e-6);
    }
}

// An unknown frame cannot be served, and must not be silently answered in the
// reference frame.
void test_unknown_frame()
{
    mola::state_estimation_smoother::StateEstimationSmoother nav;
    nav.initialize(mrpt::containers::yaml::FromText(params_with(true)));
    feed(nav);

    const auto traj = nav.estimated_trajectory(
        mrpt::Clock::time_point::min(), mrpt::Clock::time_point::max(), "no_such_frame");
    ASSERT_(!traj.has_value());
}

int main(int argc, char** argv)
{
    const std::map<std::string, std::function<void()>> tests = {
        {"disabled_by_default", &test_disabled_by_default},
        {"covers_the_whole_run", &test_covers_the_whole_run},
        {"covers_the_whole_run_without_intermediate_solves",
         &test_covers_the_whole_run_without_intermediate_solves},
        {"imu_keyframes_left_out", &test_imu_keyframes_left_out},
        {"reused_imu_keyframes_kept", &test_reused_imu_keyframes_kept},
        {"reset_keeps_the_window", &test_reset_keeps_the_window},
        {"reset_motion_keeps_frames", [] { test_reset_mid_run(true, "map"); }},
        {"reset_motion_keeps_frames_odom", [] { test_reset_mid_run(true, "odom"); }},
        {"reset_motion_keeps_frames_new_source", [] { test_reset_mid_run(true, "odom", true); }},
        {"reset_motion_twice_without_solve_is_full",
         [] { test_reset_mid_run(true, "odom", false, true); }},
        {"full_reset_redefines_frames", [] { test_reset_mid_run(false, "odom"); }},
        {"reset_motion_after_frame_change_is_full",
         [] { test_reset_mid_run(true, "odom", false, false, true); }},
        {"full_reset_keeps_earlier_poses", [] { test_full_reset_keeps_earlier_poses(0, 0); }},
        {"reset_motion_fallback_keeps_earlier_poses",
         [] { test_full_reset_keeps_earlier_poses(2, 0); }},
        {"frame_change_then_reset_keeps_earlier_poses",
         [] { test_full_reset_keeps_earlier_poses(0, 1); }},
        {"frame_change_then_reset_motion_keeps_earlier_poses",
         [] { test_full_reset_keeps_earlier_poses(1, 1); }},
        {"two_frame_changes_keep_earlier_poses", [] { test_full_reset_keeps_earlier_poses(0, 2); }},
        {"unknown_frame", &test_unknown_frame},
        {"drifting_odometry_frame", [] { test_drifting_odometry_frame(false, false); }},
        {"drifting_odometry_frame_full_reset", [] { test_drifting_odometry_frame(true, false); }},
        {"drifting_odometry_frame_change_then_reset",
         [] { test_drifting_odometry_frame(true, true); }},
        {"same_named_sources_full_reset", &test_same_named_sources_full_reset},
        {"tail_solved_without_final_query", [] { test_tail_solved_without_final_query(false); }},
        {"tail_solved_without_final_query_lio", [] { test_tail_solved_without_final_query(true); }},
    };

    bool anyFail = false;
    for (const auto& [name, f] : tests)
    {
        try
        {
            std::cout << "[ " << name << " ] Running..." << std::endl;
            f();
            std::cout << "[ " << name << " ] OK." << std::endl;
        }
        catch (const std::exception& e)
        {
            std::cout << "[ " << name << " ] ERROR: " << std::endl << e.what() << std::endl;
            anyFail = true;
        }
    }
    (void)argc;
    (void)argv;
    return anyFail ? 1 : 0;
}
