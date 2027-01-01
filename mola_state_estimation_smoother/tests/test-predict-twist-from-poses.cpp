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
 * @file   test-predict-twist-from-poses.cpp
 * @brief  predict_twist_from_poses: without a gyroscope, predictions follow a turn
 *         that has just started, also over a gap in the poses, and say how
 *         uncertain they are there.
 * @author Jose Luis Blanco Claraco
 * @date   Jan 1, 2027
 */

#include <mola_state_estimation_smoother/StateEstimationSmoother.h>
#include <mrpt/math/wrap2pi.h>
#include <mrpt/poses/CPose3D.h>
#include <mrpt/poses/CPose3DPDFGaussian.h>

#include <cmath>
#include <iostream>
#include <string>

#include "../src/Snapshot.h"

using namespace std::string_literals;

namespace
{
constexpr double POSE_DT    = 0.1;  // [s]
constexpr double SPEED      = 10.0;  // [m/s]
constexpr double TURN_RATE  = 0.5;  // [rad/s]
constexpr double TURN_TIME  = 4.0;  // [s], of each turn
constexpr double LAST_POSE  = 20.5;  // [s], 0.5 s after a turn starts
constexpr double GAP        = 0.4;  // [s]
const char*      ODOM_FRAME = "odom";

std::string params_yaml(bool twistFromPoses)
{
    return
        R"###(
params:
    vehicle_frame_name: "base_link"
    reference_frame_name: "map"
    link_first_pose_to_reference_origin_sigma: 1e-6
    kinematic_model: KinematicModel::ConstantVelocity
    sliding_window_length: 6.0
    relative_pose_increment_sigma_lin: 1e-4
    relative_pose_increment_sigma_ang: 1e-5
    sigma_integrator_position: 1.0
    sigma_integrator_orientation: 1.0
    max_time_to_use_velocity_model: 0.75
    estimate_geo_reference: false
    predict_twist_from_poses: )###" +
        (twistFromPoses ? "true"s : "false"s) + "\n";
}

/// A car that turns left and right, in turns.
mrpt::poses::CPose3D true_pose(double t)
{
    mrpt::poses::CPose3D p;
    const int            numSteps = static_cast<int>(std::lround(t / POSE_DT));
    for (int i = 0; i < numSteps; i++)
    {
        const int    turn   = static_cast<int>((i + 0.5) * POSE_DT / TURN_TIME);
        const double rate   = (turn % 2 == 0) ? TURN_RATE : -TURN_RATE;
        const double yaw    = rate * POSE_DT;
        const double radius = SPEED / rate;
        p                   = p + mrpt::poses::CPose3D(
                                      radius * std::sin(yaw), radius * (1 - std::cos(yaw)), 0, yaw, 0, 0);
    }
    return p;
}

struct Result
{
    double yawError  = 0;  // [rad]
    double yawSigma  = 0;  // [rad], one pose ahead
    double yawSigmaG = 0;  // [rad], after the gap
    double yawRate0  = 0;  // [rad/s], at the last pose itself
};

Result run(bool twistFromPoses)
{
    mola::state_estimation_smoother::StateEstimationSmoother nav;
    nav.initialize(mrpt::containers::yaml::FromText(params_yaml(twistFromPoses)));

    const int numPoses = static_cast<int>(std::lround(LAST_POSE / POSE_DT));
    for (int i = 0; i <= numPoses; i++)
    {
        const double                    t = i * POSE_DT;
        mrpt::poses::CPose3DPDFGaussian p;
        p.mean = true_pose(t);
        p.cov.setDiagonal(1e-6);
        nav.fuse_pose(mrpt::Clock::fromDouble(1.0 + t), p, ODOM_FRAME);
        (void)nav.estimated_navstate(mrpt::Clock::fromDouble(1.0 + t), ODOM_FRAME);
    }

    const auto next =
        nav.estimated_navstate(mrpt::Clock::fromDouble(1.0 + LAST_POSE + POSE_DT), ODOM_FRAME);
    const auto afterGap =
        nav.estimated_navstate(mrpt::Clock::fromDouble(1.0 + LAST_POSE + GAP), ODOM_FRAME);
    const auto atPose =
        nav.estimated_navstate(mrpt::Clock::fromDouble(1.0 + LAST_POSE), ODOM_FRAME);
    ASSERT_(atPose.has_value());
    ASSERT_(next.has_value());
    ASSERT_(afterGap.has_value());

    const auto sigmaYaw = [](const mola::NavState& s)
    {
        mrpt::poses::CPose3DPDFGaussian pdf;
        pdf.copyFrom(s.pose);
        return std::sqrt(pdf.cov(3, 3));
    };

    Result r;
    r.yawError = std::abs(
        mrpt::math::wrapToPi(afterGap->pose.mean.yaw() - true_pose(LAST_POSE + GAP).yaw()));
    r.yawSigma  = sigmaYaw(*next);
    r.yawSigmaG = sigmaYaw(*afterGap);
    r.yawRate0  = atPose->twist.wz;
    return r;
}
}  // namespace

/// The velocity and its errors always come from the same place.
void test_choice()
{
    using mola::state_estimation_smoother::UnaidedPrediction;

    const mrpt::math::TTwist3D graph(1, 0, 0, 0, 0, 0.1);
    const mrpt::math::TTwist3D poses(2, 0, 0, 0, 0, 0.2);

    UnaidedPrediction u;
    u.graphVarRate = {4, 4, 4, 1, 1, 1};

    // The poses may not be used:
    const auto a = u.choose(graph, poses);
    ASSERT_(a.twist == graph);
    ASSERT_(a.varRate == u.graphVarRate);

    // Better than the graph only for the linear velocity:
    u.posesVarRate = {1, 1, 1, 2, 2, 2};
    const auto b   = u.choose(graph, poses);
    ASSERT_EQUAL_(b.twist.vx, poses.vx);
    ASSERT_EQUAL_(b.twist.wz, graph.wz);
    ASSERT_((b.varRate == std::array<double, 6>{1, 1, 1, 1, 1, 1}));

    // Unknown, e.g. after a gap in the poses:
    const auto c = u.choose(graph, std::nullopt);
    ASSERT_(c.twist == graph);
    ASSERT_(c.varRate == u.graphVarRate);
}

int main()
{
    try
    {
        test_choice();

        const auto off = run(false);
        const auto on  = run(true);
        std::cout << "yaw error after a gap of " << GAP << " s: " << off.yawError << " rad, with "
                  << "predict_twist_from_poses " << on.yawError << " rad\n"
                  << "yaw sigma at the next pose and after the gap: " << on.yawSigma << ", "
                  << on.yawSigmaG << " rad\n";

        // The turn has lasted for several poses:
        ASSERT_LT_(on.yawError, 0.01);
        ASSERT_GT_(off.yawError, 3 * on.yawError);
        // The error over a gap grows faster than the gap:
        ASSERT_GT_(on.yawSigmaG, 1.5 * (GAP / POSE_DT) * on.yawSigma);

        // Only predictions take it, not the estimate at the pose itself:
        ASSERT_NEAR_(on.yawRate0, off.yawRate0, 1e-9);

        std::cout << "SUCCESS\n";
        return 0;
    }
    catch (const std::exception& e)
    {
        std::cerr << "FAILED: " << e.what() << "\n";
        return 1;
    }
}
