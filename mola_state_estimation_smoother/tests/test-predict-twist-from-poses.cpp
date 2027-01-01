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
#include <mrpt/poses/CPose3D.h>
#include <mrpt/poses/CPose3DPDFGaussian.h>

#include <cmath>
#include <iostream>
#include <string>

using namespace std::string_literals;

namespace
{
constexpr double POSE_DT    = 0.1;  // [s]
constexpr double SPEED      = 10.0;  // [m/s]
constexpr double TURN_RATE  = 0.5;  // [rad/s]
constexpr double TURN_START = 5.0;  // [s]
constexpr double LAST_POSE  = 5.5;  // [s]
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
    max_time_to_use_velocity_model: 0.75
    estimate_geo_reference: false
    predict_twist_from_poses: )###" +
        (twistFromPoses ? "true"s : "false"s) + "\n";
}

/// A car that goes straight, then turns at a constant rate.
mrpt::poses::CPose3D true_pose(double t)
{
    if (t <= TURN_START)
    {
        return mrpt::poses::CPose3D(SPEED * t, 0, 0, 0, 0, 0);
    }
    const double yaw    = TURN_RATE * (t - TURN_START);
    const double radius = SPEED / TURN_RATE;
    return mrpt::poses::CPose3D(
        SPEED * TURN_START + radius * std::sin(yaw), radius * (1 - std::cos(yaw)), 0, yaw, 0, 0);
}

struct Result
{
    double yawError  = 0;  // [rad]
    double yawSigma  = 0;  // [rad], one pose ahead
    double yawSigmaG = 0;  // [rad], after the gap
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
    ASSERT_(next.has_value());
    ASSERT_(afterGap.has_value());

    const auto sigmaYaw = [](const mola::NavState& s)
    {
        mrpt::poses::CPose3DPDFGaussian pdf;
        pdf.copyFrom(s.pose);
        return std::sqrt(pdf.cov(3, 3));
    };

    Result r;
    r.yawError  = std::abs(afterGap->pose.mean.yaw() - true_pose(LAST_POSE + GAP).yaw());
    r.yawSigma  = sigmaYaw(*next);
    r.yawSigmaG = sigmaYaw(*afterGap);
    return r;
}
}  // namespace

int main()
{
    try
    {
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

        std::cout << "SUCCESS\n";
        return 0;
    }
    catch (const std::exception& e)
    {
        std::cerr << "FAILED: " << e.what() << "\n";
        return 1;
    }
}
