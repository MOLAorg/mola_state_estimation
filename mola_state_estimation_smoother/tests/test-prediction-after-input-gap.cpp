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
 * @file   test-prediction-after-input-gap.cpp
 * @brief  After a gap in every input longer than max_time_to_use_velocity_model,
 *         the velocity of the window is fitted across a span no data observed.
 *         The prediction from the first reading after it must state that
 *         uncertainty, which grows with the gap, instead of the tight one taken
 *         from past prediction errors: it must cover the platform stopping
 *         during the gap. Without a gap, or with another input streaming over
 *         it, the prediction is as tight as before. Both prediction paths.
 */

#include <mola_state_estimation_smoother/StateEstimationSmoother.h>
#include <mrpt/core/exceptions.h>
#include <mrpt/core/get_env.h>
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
const bool VERBOSE = mrpt::get_env<bool>("VERBOSE", false);

constexpr double T_POSE      = 0.1;  // front-end period [s]
constexpr double T_IMU       = 0.01;  // IMU period [s]
constexpr double SPEED       = 1.2;  // forward, before the gap [m/s]
constexpr double T_GAP_START = 8.0;  // last pose before the gap [s]
constexpr double GAP         = 1.5;  // [s]
constexpr double STOP_AFTER  = 0.1;  // distance covered over the gap, if it stops [m]
constexpr char   ODOM[]      = "odom";

std::string make_config(bool asyncBackend)
{
    return std::string(R"###(
params:
    vehicle_frame_name: "base_link"
    reference_frame_name: "map"
    kinematic_model: KinematicModel::ConstantVelocity
    sliding_window_length: 6.0
    max_time_to_use_velocity_model: 0.75
    min_time_difference_to_create_new_frame: 0.05
    estimate_geo_reference: false
    imu_normalized_gravity_alignment_sigma: 0
    imu_angular_velocity_sigma: 0
    predict_covariance_from_residuals: true
    predict_residual_time_const: 1.0
    async_backend: )###") +
           (asyncBackend ? "true" : "false") + "\n";
}

enum class Motion
{
    NoGap,  //!< poses all along, constant speed
    GapMoving,  //!< no input over the gap, constant speed through it
    GapStopping,  //!< no input over the gap, stops during it
    GapImuStreaming  //!< no poses over the gap, but the IMU streams over it
};

struct Prediction
{
    double errX   = 0;  //!< predicted minus true x [m]
    double sigmaX = 0;  //!< stated sigma of x [m]
};

/** Walks along x with poses every T_POSE until T_GAP_START, then nothing for
 *  `gap` seconds (except the IMU, if streaming) and poses again for T_AFTER.
 *  Returns the prediction one period after the pose at `tAnchor`, from that
 *  pose. */
std::optional<Prediction> run(bool asyncBackend, Motion motion, double gap, double tAnchor)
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

    const bool   hasGap  = motion != Motion::NoGap;
    const double tGapEnd = T_GAP_START + (hasGap ? gap : 0.0);
    const auto   trueX   = [&](double t)
    {
        if (motion != Motion::GapStopping || t <= T_GAP_START)
        {
            return SPEED * t;
        }
        return SPEED * T_GAP_START + STOP_AFTER;
    };
    const bool imuStreams = motion == Motion::GapImuStreaming;

    double tImu = T_IMU;
    for (double t = T_POSE; t <= tAnchor + 1e-9; t += T_POSE)
    {
        const bool inGap = hasGap && t > T_GAP_START + 1e-9 && t < tGapEnd - 1e-9;
        if (imuStreams)
        {
            for (; tImu <= t + 1e-9; tImu += T_IMU)
            {
                mrpt::obs::CObservationIMU imu;
                imu.timestamp   = mrpt::Clock::fromDouble(tImu);
                imu.sensorLabel = "imu";
                imu.set(mrpt::obs::IMU_WX, 0.0);
                imu.set(mrpt::obs::IMU_WY, 0.0);
                imu.set(mrpt::obs::IMU_WZ, 0.0);
                est.fuse_imu(imu);
            }
        }
        if (inGap)
        {
            continue;
        }
        // As a front end does: ask for the prediction, then fuse the pose.
        [[maybe_unused]] const auto pred = est.estimated_navstate(mrpt::Clock::fromDouble(t), ODOM);

        mrpt::poses::CPose3DPDFGaussian odo;
        odo.mean = mrpt::poses::CPose3D(trueX(t), 0, 0, 0, 0, 0);
        odo.cov.setIdentity();
        odo.cov *= mrpt::square(0.01);
        est.fuse_pose(mrpt::Clock::fromDouble(t), odo, ODOM);
        if (asyncBackend)
        {
            std::this_thread::sleep_for(std::chrono::milliseconds(2));
        }
    }

    const double                  tq = tAnchor + T_POSE;
    std::optional<mola::NavState> st;
    if (!asyncBackend)
    {
        st = est.estimated_navstate(mrpt::Clock::fromDouble(tq), ODOM);
    }
    else
    {
        // Wait for a snapshot that includes the last pose:
        std::this_thread::sleep_for(std::chrono::milliseconds(300));
        for (int iter = 0; iter < 400 && !st; iter++)
        {
            st = est.estimated_navstate(mrpt::Clock::fromDouble(tq), ODOM);
            std::this_thread::sleep_for(std::chrono::milliseconds(5));
        }
    }
    if (!st)
    {
        return std::nullopt;
    }
    const auto cov = st->pose.cov_inv.inverse_LLt();
    Prediction p;
    p.errX   = st->pose.mean.x() - trueX(tq);
    p.sigmaX = std::sqrt(cov(0, 0));
    return p;
}

Prediction must_run(bool asyncBackend, Motion motion, double gap, double tAnchor, const char* name)
{
    const auto p = run(asyncBackend, motion, gap, tAnchor);
    ASSERT_(p.has_value());
    if (VERBOSE)
    {
        std::cout << "[" << (asyncBackend ? "async" : "sync") << "] " << name
                  << ": error x=" << p->errX << " m, sigma x=" << p->sigmaX << " m\n";
    }
    return *p;
}

void test_prediction_after_gap(bool asyncBackend)
{
    const double tFirst = T_GAP_START + GAP;

    // Reference without any gap: tight, and right.
    const auto ref = must_run(asyncBackend, Motion::NoGap, 0.0, tFirst, "no gap");
    ASSERT_LT_(std::abs(ref.errX), 0.02);

    for (const double gap : {GAP, 2 * GAP})
    {
        // First pose after the gap, the prediction's anchor:
        const double tGapEnd = T_GAP_START + gap;

        // The platform stops during the gap: the prediction is off, and its
        // stated uncertainty must cover that.
        const auto stop =
            must_run(asyncBackend, Motion::GapStopping, gap, tGapEnd, "stops in the gap");
        ASSERT_LT_(std::abs(stop.errX), 3.0 * stop.sigmaX);

        // It keeps moving: the prediction is loose too, since nothing observed
        // the velocity over the gap.
        const auto mov =
            must_run(asyncBackend, Motion::GapMoving, gap, tGapEnd, "moves in the gap");
        ASSERT_LT_(std::abs(mov.errX), 3.0 * mov.sigmaX);
        ASSERT_GT_(mov.sigmaX, 3.0 * ref.sigmaX);
    }

    // Another input over the gap: not a gap in every input, as tight as without it.
    const auto imu =
        must_run(asyncBackend, Motion::GapImuStreaming, GAP, tFirst, "IMU over the gap");
    ASSERT_LT_(imu.sigmaX, 2.0 * ref.sigmaX);

    // Once the gap leaves the sliding window, as tight as without it.
    const auto late =
        must_run(asyncBackend, Motion::GapMoving, GAP, tFirst + 6.5, "gap out of the window");
    ASSERT_LT_(late.sigmaX, 2.0 * ref.sigmaX);
}
}  // namespace

int main()
{
    try
    {
        test_prediction_after_gap(false);
        test_prediction_after_gap(true);
        std::cout << "Test passed." << std::endl;
        return 0;
    }
    catch (const std::exception& e)
    {
        std::cerr << e.what() << std::endl;
        return 1;
    }
}
