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
 * @file   test-imu-propagation-gap.cpp
 * @brief  Parameters::imu_propagation_max_time: when the front end's poses stop
 *         for longer than max_time_to_use_velocity_model while the IMU keeps
 *         streaming, the prediction in the front end's frame is still served,
 *         and its rotation follows the gyroscope through a turn made during the
 *         gap. Without readings over the gap, or past imu_propagation_max_time,
 *         there is no prediction, as before. Both prediction paths.
 */

#include <mola_state_estimation_smoother/StateEstimationSmoother.h>
#include <mrpt/core/bits_math.h>
#include <mrpt/math/wrap2pi.h>
#include <mrpt/obs/CObservationIMU.h>
#include <mrpt/poses/CPose3D.h>
#include <mrpt/poses/CPose3DPDFGaussian.h>

#include <chrono>
#include <cmath>
#include <iostream>
#include <optional>
#include <string>
#include <thread>

namespace
{
constexpr double T_POSE      = 0.1;  // front-end period [s]
constexpr double T_IMU       = 0.005;  // IMU period [s]
constexpr double SPEED       = 1.2;  // forward [m/s]
constexpr double T_GAP_START = 3.0;  // last pose before the gap [s]
constexpr double GAP         = 1.5;  // [s]
constexpr double TURN_RATE   = 0.5;  // yaw rate during the gap [rad/s]
constexpr char   ODOM[]      = "odom";

std::string make_config(bool asyncBackend)
{
    return std::string(R"###(
params:
    vehicle_frame_name: "base_link"
    reference_frame_name: "map"
    kinematic_model: KinematicModel::ConstantVelocity
    sliding_window_length: 3.0
    max_time_to_use_velocity_model: 0.75
    min_time_difference_to_create_new_frame: 0.05
    sigma_random_walk_acceleration_linear: 1.0
    sigma_random_walk_acceleration_angular: 1.0
    sigma_integrator_position: 0.10
    sigma_integrator_orientation: 0.10
    sigma_twist_from_consecutive_poses_linear: 1.0
    sigma_twist_from_consecutive_poses_angular: 1.0
    estimate_geo_reference: false
    imu_normalized_gravity_alignment_sigma: 0
    imu_angular_velocity_sigma: 0
    imu_propagation: true
    async_backend: )###") +
           (asyncBackend ? "true" : "false") + "\n";
}

void fuse_gyro(
    mola::state_estimation_smoother::StateEstimationSmoother& est, double t, double yawRate)
{
    mrpt::obs::CObservationIMU imu;
    imu.timestamp   = mrpt::Clock::fromDouble(t);
    imu.sensorLabel = "imu";
    imu.set(mrpt::obs::IMU_WX, 0.0);
    imu.set(mrpt::obs::IMU_WY, 0.0);
    imu.set(mrpt::obs::IMU_WZ, yawRate);
    est.fuse_imu(imu);
}

/** Walks straight along x with poses every T_POSE up to T_GAP_START, then no
 *  poses, while the gyroscope keeps streaming a turn at TURN_RATE for imuSpan
 *  seconds more (0: no readings after the last pose). Returns the prediction at
 *  queryDt after the last pose, in the front end's frame. */
std::optional<mola::NavState> predict_after_gap(bool asyncBackend, double imuSpan, double queryDt)
{
    mola::state_estimation_smoother::StateEstimationSmoother est;
    est.initialize(mrpt::containers::yaml::FromText(make_config(asyncBackend)));
    {
        auto cov = mrpt::math::CMatrixDouble66::Identity();
        cov *= 1e-6;
        est.fuse_pose(
            mrpt::Clock::fromDouble(0),
            mrpt::poses::CPose3DPDFGaussian(mrpt::poses::CPose3D::Identity(), cov),
            est.parameters().reference_frame_name);
    }

    double tImu = 0;
    for (double t = T_POSE; t <= T_GAP_START + 1e-9; t += T_POSE)
    {
        for (; tImu <= t + 1e-9; tImu += T_IMU)
        {
            fuse_gyro(est, tImu, 0.0);
        }
        mrpt::poses::CPose3DPDFGaussian odo;
        odo.mean = mrpt::poses::CPose3D(SPEED * t, 0, 0, 0, 0, 0);
        odo.cov.setIdentity();
        odo.cov *= mrpt::square(0.01);
        est.fuse_pose(mrpt::Clock::fromDouble(t), odo, ODOM);
        if (asyncBackend)
        {
            std::this_thread::sleep_for(std::chrono::milliseconds(5));
        }
    }
    for (; tImu <= T_GAP_START + imuSpan + 1e-9; tImu += T_IMU)
    {
        fuse_gyro(est, tImu, TURN_RATE);
    }

    const auto tq = mrpt::Clock::fromDouble(T_GAP_START + queryDt);
    if (!asyncBackend)
    {
        return est.estimated_navstate(tq, ODOM);
    }
    // The asynchronous predictor answers once the backend has published a
    // snapshot that includes the last pose; give it time, then ask:
    std::optional<mola::NavState> ret;
    for (int iter = 0; iter < 400 && !ret; iter++)
    {
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
        ret = est.estimated_navstate(tq, ODOM);
    }
    return ret;
}

void test_gap(bool asyncBackend)
{
    // The IMU keeps streaming through a 1.5 s gap: the prediction is served,
    // and its heading follows the gyroscope, not the (straight) twist before.
    const auto st = predict_after_gap(asyncBackend, GAP, GAP);
    ASSERT_(st.has_value());
    const double yawExpected = TURN_RATE * GAP;
    const double yawErr      = std::abs(mrpt::math::wrapToPi(st->pose.mean.yaw() - yawExpected));
    std::cout << "[" << (asyncBackend ? "async" : "sync") << "] predicted yaw after the gap "
              << mrpt::RAD2DEG(st->pose.mean.yaw()) << " deg, gyroscope "
              << mrpt::RAD2DEG(yawExpected) << " deg\n";
    ASSERT_LT_(yawErr, mrpt::DEG2RAD(1.0));
    // Translation: still the constant twist from the last pose, forward.
    ASSERT_NEAR_(st->pose.mean.x(), SPEED * (T_GAP_START + GAP), 0.35);

    // No readings over the gap: max_time_to_use_velocity_model still applies.
    ASSERT_(!predict_after_gap(asyncBackend, 0.0, GAP).has_value());
    // Within it, a prediction as before:
    ASSERT_(predict_after_gap(asyncBackend, 0.0, 0.5).has_value());
    // Readings over the whole interval, but past imu_propagation_max_time
    // (3 s by default): none either.
    ASSERT_(!predict_after_gap(asyncBackend, 3.5, 3.5).has_value());
}
}  // namespace

int main()
{
    try
    {
        test_gap(false);
        test_gap(true);
        std::cout << "Test passed." << std::endl;
        return 0;
    }
    catch (const std::exception& e)
    {
        std::cerr << e.what() << std::endl;
        return 1;
    }
}
