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
 * @file   test-relative-pose-increment-tilt-yaw.cpp
 * @brief  Verifies relative_pose_increment_sigma_tilt: the increments of an
 *         odometry frame are loose about the two axes that are horizontal in
 *         the world and tight about the vertical one, whatever the attitude
 *         of the vehicle in {map} and of {map} in {enu}.
 * @author Jose Luis Blanco Claraco
 */

#include <mola_kernel/Georeferencing.h>
#include <mola_state_estimation_smoother/StateEstimationSmoother.h>
#include <mrpt/core/get_env.h>
#include <mrpt/math/CMatrixFixed.h>
#include <mrpt/poses/CPose3D.h>
#include <mrpt/poses/CPose3DPDFGaussian.h>

#include <algorithm>
#include <cmath>
#include <iostream>
#include <string>

#include "../src/tilt_yaw_covariance.h"

namespace
{
using mrpt::literals::operator""_deg;

const bool VERBOSE = mrpt::get_env<bool>("VERBOSE", false);

constexpr double POSE_DT        = 0.05;  // [s]  (20 Hz)
constexpr size_t NUM_INCREMENTS = 40;
constexpr double VELOCITY       = 0.5;  // [m/s], along the vehicle x axis
constexpr double SIGMA_YAW      = 1e-4;  // [rad]
constexpr double SIGMA_TILT     = 1e-2;  // [rad]

// --- The covariance itself ---

void test_covariance_axes()
{
    using mola::state_estimation_smoother::tilt_yaw_covariance;

    constexpr double VAR_TILT = 4.0;
    constexpr double VAR_YAW  = 1.0;

    // Level vehicle: its z axis is the vertical.
    {
        const Eigen::Matrix3d C =
            tilt_yaw_covariance(Eigen::Matrix3d::Identity(), VAR_TILT, VAR_YAW);
        ASSERT_NEAR_(C(0, 0), VAR_TILT, 1e-12);
        ASSERT_NEAR_(C(1, 1), VAR_TILT, 1e-12);
        ASSERT_NEAR_(C(2, 2), VAR_YAW, 1e-12);
    }

    // Heading turned 90 deg, then pitched 90 deg: the vehicle x axis is now the
    // vertical one, y and z are horizontal. With the rotation inverted, the
    // tight axis would be y; with no rotation at all, z.
    {
        const Eigen::Matrix3d R = mrpt::poses::CPose3D::FromYawPitchRoll(90.0_deg, 90.0_deg, 0.0)
                                      .getRotationMatrix()
                                      .asEigen();
        ASSERT_NEAR_(std::abs(R(2, 0)), 1.0, 1e-12);  // x is vertical

        const Eigen::Matrix3d C = tilt_yaw_covariance(R, VAR_TILT, VAR_YAW);
        ASSERT_NEAR_(C(0, 0), VAR_YAW, 1e-12);
        ASSERT_NEAR_(C(1, 1), VAR_TILT, 1e-12);
        ASSERT_NEAR_(C(2, 2), VAR_TILT, 1e-12);
    }

    // Any attitude: taken to the world axes, the covariance is diagonal, loose
    // in x and y and tight in z.
    {
        const Eigen::Matrix3d R =
            mrpt::poses::CPose3D::FromYawPitchRoll(40.0_deg, -25.0_deg, 70.0_deg)
                .getRotationMatrix()
                .asEigen();
        const Eigen::Matrix3d C        = tilt_yaw_covariance(R, VAR_TILT, VAR_YAW);
        const Eigen::Matrix3d Cworld   = R * C * R.transpose();
        const Eigen::Matrix3d expected = Eigen::Vector3d(VAR_TILT, VAR_TILT, VAR_YAW).asDiagonal();
        ASSERT_LT_((Cworld - expected).cwiseAbs().maxCoeff(), 1e-12);
    }
}

// --- Through the smoother ---

// The kinematic factors are made loose, so the reported uncertainty is that of
// the chain of increments: per axis, a random walk of the increment variance.
std::string params_yaml(double sigmaTilt)
{
    return R"###(
params:
    vehicle_frame_name: "base_link"
    reference_frame_name: "map"
    kinematic_model: KinematicModel::ConstantVelocity
    sliding_window_length: 10.0
    max_time_to_use_velocity_model: 2.0
    sigma_random_walk_acceleration_linear: 100.0
    sigma_random_walk_acceleration_angular: 100.0
    sigma_integrator_position: 100.0
    sigma_integrator_orientation: 100.0
    estimate_geo_reference: false
    relative_pose_increment_sigma_lin: 1e-3
    relative_pose_increment_sigma_ang: )###" +
           std::to_string(SIGMA_YAW) + R"###(
    relative_pose_increment_sigma_tilt: )###" +
           std::to_string(sigmaTilt) + "\n";
}

struct Sigmas
{
    double yaw   = 0;
    double pitch = 0;
    double roll  = 0;
};

/// The vehicle starts at `vehicleInMap`, known from one reading in {map}, and
/// then moves straight ahead, seen by one odometry source only. Returns the
/// reported sigmas of its attitude in {map} at the end.
Sigmas run(
    double sigmaTilt, const mrpt::poses::CPose3D& vehicleInMap,
    const mrpt::poses::CPose3D& enuToMap, bool solveBetweenReadings = true)
{
    mola::state_estimation_smoother::StateEstimationSmoother est;
    if (VERBOSE)
    {
        est.setMinLoggingLevel(mrpt::system::LVL_DEBUG);
    }
    est.initialize(mrpt::containers::yaml::FromText(params_yaml(sigmaTilt)));

    if (enuToMap != mrpt::poses::CPose3D::Identity())
    {
        mola::Georeferencing georef;
        georef.geo_coord.lat     = 36.8;
        georef.geo_coord.lon     = -2.4;
        georef.geo_coord.height  = 10.0;
        georef.T_enu_to_map.mean = enuToMap;
        georef.T_enu_to_map.cov.setZero();
        est.set_geo_reference(georef);
    }

    mrpt::poses::CPose3DPDFGaussian pdf;
    for (int k = 0; k < 6; k++)
    {
        pdf.cov(k, k) = mrpt::square(1e-4);
    }

    mrpt::Clock::time_point stamp = mrpt::Clock::fromDouble(0.0);
    pdf.mean                      = vehicleInMap;
    est.fuse_pose(stamp, pdf, "map");

    for (size_t i = 0; i <= NUM_INCREMENTS; i++)
    {
        const double t = POSE_DT * static_cast<double>(i);
        stamp          = mrpt::Clock::fromDouble(t);
        pdf.mean       = vehicleInMap + mrpt::poses::CPose3D::FromTranslation(VELOCITY * t, 0, 0);
        est.fuse_pose(stamp, pdf, "odom");

        // As a front end does between readings; in the default synchronous
        // mode this is also what runs the solver.
        if (solveBetweenReadings)
        {
            ASSERT_(est.estimated_navstate(stamp, "map").has_value());
        }
    }

    const auto nav = est.estimated_navstate(stamp, "map");
    ASSERT_(nav.has_value());
    mrpt::math::CMatrixDouble66 cov;
    nav->pose.getCovariance(cov);

    Sigmas s;
    s.yaw   = std::sqrt(cov(3, 3));
    s.pitch = std::sqrt(cov(4, 4));
    s.roll  = std::sqrt(cov(5, 5));
    std::cout << "  sigmas [rad]: yaw=" << s.yaw << " pitch=" << s.pitch << " roll=" << s.roll
              << "\n";
    return s;
}

/// The vehicle starts level, the solver runs once, and then every reading is
/// fused with no solver update in between: first it rolls onto its side in a
/// few steps, then it moves straight ahead. Returns the reported sigmas of
/// its attitude in {map} at the end.
Sigmas run_rolling_without_solves()
{
    constexpr size_t NUM_ROLL_STEPS = 3;

    mola::state_estimation_smoother::StateEstimationSmoother est;
    if (VERBOSE)
    {
        est.setMinLoggingLevel(mrpt::system::LVL_DEBUG);
    }
    est.initialize(mrpt::containers::yaml::FromText(params_yaml(SIGMA_TILT)));

    mrpt::poses::CPose3DPDFGaussian pdf;
    for (int k = 0; k < 6; k++)
    {
        pdf.cov(k, k) = mrpt::square(1e-4);
    }

    mrpt::Clock::time_point stamp = mrpt::Clock::fromDouble(0.0);
    est.fuse_pose(stamp, pdf, "map");
    est.fuse_pose(stamp, pdf, "odom");
    ASSERT_(est.estimated_navstate(stamp, "map").has_value());

    for (size_t i = 1; i <= NUM_ROLL_STEPS + NUM_INCREMENTS; i++)
    {
        const double t         = POSE_DT * static_cast<double>(i);
        const size_t rollSteps = std::min(i, NUM_ROLL_STEPS);
        const double roll      = 90.0_deg * static_cast<double>(rollSteps) / NUM_ROLL_STEPS;
        const double x         = VELOCITY * POSE_DT * static_cast<double>(i - rollSteps);
        stamp                  = mrpt::Clock::fromDouble(t);
        pdf.mean               = mrpt::poses::CPose3D::FromXYZYawPitchRoll(x, 0, 0, 0, 0, roll);
        est.fuse_pose(stamp, pdf, "odom");
    }

    // Several updates, for the solver to converge from the initial values of
    // the keyframes, which know nothing of the roll.
    for (int k = 0; k < 5; k++)
    {
        ASSERT_(est.estimated_navstate(stamp, "map").has_value());
    }
    const auto nav = est.estimated_navstate(stamp, "map");
    ASSERT_(nav.has_value());
    ASSERT_NEAR_(nav->pose.mean.roll(), 90.0_deg, 1.0_deg);
    mrpt::math::CMatrixDouble66 cov;
    nav->pose.getCovariance(cov);

    Sigmas s;
    s.yaw   = std::sqrt(cov(3, 3));
    s.pitch = std::sqrt(cov(4, 4));
    s.roll  = std::sqrt(cov(5, 5));
    std::cout << "  sigmas [rad]: yaw=" << s.yaw << " pitch=" << s.pitch << " roll=" << s.roll
              << "\n";
    return s;
}

void test_smoother_axes()
{
    const double n       = static_cast<double>(NUM_INCREMENTS);
    const double tight   = SIGMA_YAW * std::sqrt(n);
    const double loose   = SIGMA_TILT * std::sqrt(n);
    const auto   isTight = [&](double sigma) { return sigma < 3 * tight; };
    const auto   isLoose = [&](double sigma) { return sigma > 0.5 * loose && sigma < 1.5 * loose; };

    const auto identity = mrpt::poses::CPose3D::Identity();
    // Lying on its side after a 90 deg turn: the vehicle y axis is the vertical
    // one. Pitch is zero, so the reported yaw is the rotation about the
    // vertical of the frame it is given in.
    const auto onItsSide = mrpt::poses::CPose3D::FromYawPitchRoll(90.0_deg, 0.0, 90.0_deg);

    std::cout << "Option off, vehicle on its side:\n";
    {
        const Sigmas s = run(0.0, onItsSide, identity);
        ASSERT_(isTight(s.yaw));
        ASSERT_(isTight(s.pitch));
        ASSERT_(isTight(s.roll));
    }

    std::cout << "Level vehicle, level {map}:\n";
    {
        const Sigmas s = run(SIGMA_TILT, identity, identity);
        ASSERT_(isTight(s.yaw));
        ASSERT_(isLoose(s.pitch));
        ASSERT_(isLoose(s.roll));
    }

    // Neither the vehicle z axis (no rotation applied) nor its x axis
    // (rotation inverted) is the vertical here: both are horizontal, so either
    // mistake would leave the yaw loose.
    std::cout << "Vehicle on its side, level {map}:\n";
    {
        const Sigmas s = run(SIGMA_TILT, onItsSide, identity);
        ASSERT_(isTight(s.yaw));
        ASSERT_(isLoose(s.pitch));
        ASSERT_(isLoose(s.roll));
    }

    // Without a solver update before the factors are created there is no
    // attitude estimate yet: the yaw sigma applies to the three axes.
    std::cout << "Vehicle on its side, level {map}, no solver update in between:\n";
    {
        const Sigmas s = run(SIGMA_TILT, onItsSide, identity, false);
        ASSERT_(isTight(s.yaw));
        ASSERT_(isTight(s.pitch));
        ASSERT_(isTight(s.roll));
    }

    // Readings fused between two solver updates: the attitude of each new
    // keyframe must include the rotation of the ones still pending before it,
    // or the tight axis stays where it was at the last update (the vehicle z
    // axis, horizontal once on its side).
    std::cout << "Vehicle rolling onto its side, then straight, no solver update in between:\n";
    {
        const Sigmas s = run_rolling_without_solves();
        ASSERT_(isTight(s.yaw));
        ASSERT_(isLoose(s.pitch));
        ASSERT_(isLoose(s.roll));
    }

    // {map} itself on its side in {enu}, vehicle aligned with {map}: the
    // vertical is the y axis of {map}, i.e. the pitch of the vehicle in {map}.
    // With T_enu_to_map inverted it would be the x axis (roll).
    std::cout << "Vehicle aligned with a {map} on its side:\n";
    {
        const Sigmas s = run(SIGMA_TILT, identity, onItsSide);
        ASSERT_(isLoose(s.yaw));
        ASSERT_(isTight(s.pitch));
        ASSERT_(isLoose(s.roll));
    }
}

}  // namespace

int main([[maybe_unused]] int argc, [[maybe_unused]] char** argv)
{
    try
    {
        test_covariance_axes();
        test_smoother_axes();
        std::cout << "✅ SUCCESS\n";
        return 0;
    }
    catch (std::exception& e)
    {
        std::cerr << "❌ FAILED: " << e.what() << std::endl;
        return 1;
    }
}
