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
 * @file   test-accelerometer-propagation.cpp
 * @brief  accelerometer_propagation: the translation of a prediction follows an
 *         acceleration between front-end poses, falls back to the constant
 *         velocity whenever the readings cannot be used, and does so up to
 *         accelerometer_propagation_min_time after the last pose
 * @author Jose Luis Blanco Claraco
 */

#include <mola_state_estimation_smoother/StateEstimationSmoother.h>
#include <mrpt/core/get_env.h>
#include <mrpt/obs/CObservationIMU.h>
#include <mrpt/poses/CPose3D.h>
#include <mrpt/poses/CPose3DPDFGaussian.h>

#include <chrono>
#include <cmath>
#include <functional>
#include <iostream>
#include <map>
#include <optional>
#include <string>
#include <thread>

using mrpt::poses::CPose3D;

namespace
{
const bool VERBOSE = mrpt::get_env<bool>("VERBOSE", false);

constexpr double T_POSE   = 0.1;  // front-end period [s]
constexpr double T_IMU    = 0.005;  // IMU period [s]
constexpr double DURATION = 5.0;  // [s]
constexpr double SETTLING = 2.0;  // predictions before this are not checked [s]
constexpr double GRAVITY  = 9.80665;  // [m/s^2]

/// Position (x, y) and yaw, with their derivatives.
struct Motion
{
    std::function<double(double)> x;
    std::function<double(double)> y;
    std::function<double(double)> yaw;
};

/// Braking and accelerating along a straight line.
Motion straight()
{
    const double A = 0.15;
    const double w = 2 * M_PI * 1.0;
    return {
        [=](double t) { return 1.5 * t + A * std::sin(w * t); }, [](double) { return 0.0; },
        [](double) { return 0.3; }};
}

/// The same acceleration all the time.
Motion constant_acceleration()
{
    return {
        [](double t) { return 0.5 * 2.0 * t * t; }, [](double) { return 0.0; },
        [](double) { return 0.0; }};
}

/// A constant velocity in the world, while the vehicle swings in yaw.
Motion swinging()
{
    const double A = mrpt::DEG2RAD(25.0);
    const double w = 2 * M_PI * 1.0;
    return {
        [](double t) { return 1.5 * t; }, [](double) { return 0.0; },
        [=](double t) { return A * std::sin(w * t); }};
}

CPose3D pose_at(const Motion& m, double t) { return CPose3D(m.x(t), m.y(t), 0, m.yaw(t), 0, 0); }

const CPose3D IMU_POSE(0.3, -0.1, 0.2, mrpt::DEG2RAD(90.0), 0, mrpt::DEG2RAD(180.0));

mrpt::obs::CObservationIMU imu_at(const Motion& m, double t)
{
    const double h = 1e-3;

    // The acceleration of the point where the IMU is, from its positions:
    const auto pos = [&](double q) { return (pose_at(m, q) + IMU_POSE).translation(); };
    const auto a   = (pos(t + h) - pos(t) * 2.0 + pos(t - h)) * (1.0 / (h * h));

    const auto inSensor = [&](const mrpt::math::TVector3D& v)
    { return (pose_at(m, t) + IMU_POSE).inverseRotateVector(v); };
    const auto f = inSensor({a.x, a.y, a.z + GRAVITY});
    const auto w = inSensor({0, 0, (m.yaw(t + h) - m.yaw(t - h)) / (2 * h)});

    mrpt::obs::CObservationIMU imu;
    imu.timestamp   = mrpt::Clock::fromDouble(t);
    imu.sensorLabel = "imu";
    imu.sensorPose  = IMU_POSE;
    imu.set(mrpt::obs::IMU_X_ACC, f.x);
    imu.set(mrpt::obs::IMU_Y_ACC, f.y);
    imu.set(mrpt::obs::IMU_Z_ACC, f.z);
    imu.set(mrpt::obs::IMU_WX, w.x);
    imu.set(mrpt::obs::IMU_WY, w.y);
    imu.set(mrpt::obs::IMU_WZ, w.z);
    return imu;
}

/// minTime: accelerometer_propagation_min_time, or its default if not given.
std::string make_config(bool enabled, bool async, std::optional<double> minTime)
{
    return std::string(R"###(
params:
    vehicle_frame_name: "base_link"
    reference_frame_name: "map"
    link_first_pose_to_reference_origin_sigma: 1e-6
    kinematic_model: KinematicModel::ConstantVelocity
    sliding_window_length: 3.0
    max_time_to_use_velocity_model: 0.75
    min_time_difference_to_create_new_frame: 0.01
    imu_min_sample_period: 0.1
    sigma_random_walk_acceleration_linear: 5.0
    sigma_random_walk_acceleration_angular: 10.0
    sigma_integrator_position: 1.0
    sigma_integrator_orientation: 1.0
    sigma_twist_from_consecutive_poses_linear: 1.0
    sigma_twist_from_consecutive_poses_angular: 1.0
    estimate_geo_reference: false
    imu_preintegration:
      enabled: true
    async_backend: )###") +
           (async ? "true" : "false") +
           "\n    accelerometer_propagation: " + (enabled ? "true" : "false") + "\n" +
           (minTime ? "    accelerometer_propagation_min_time: " + std::to_string(*minTime) + "\n"
                    : std::string());
}

struct Options
{
    bool async = false;
    /// How late the IMU arrives [s]: readings newer than this before a query
    /// have not been received when it is made.
    double imuDelay = 0;
    /// Changes or drops (returning false) a reading.
    std::function<bool(mrpt::obs::CObservationIMU&)> filter;
};

/// The position error [m] of each prediction, by its number of periods, with the
/// accelerometer (if enabled) acting at once after each pose.
std::map<int, double> prediction_errors(const Motion& m, bool enabled, const Options& o = {})
{
    mola::state_estimation_smoother::StateEstimationSmoother est;
    est.initialize(mrpt::containers::yaml::FromText(make_config(enabled, o.async, 0.0)));

    std::map<int, double> errors;
    int                   nextImu = 0;
    for (int i = 0; i * T_POSE <= DURATION; i++)
    {
        const double t = i * T_POSE;
        for (; nextImu * T_IMU <= t - o.imuDelay + 1e-9; nextImu++)
        {
            auto imu = imu_at(m, nextImu * T_IMU);
            if (!o.filter || o.filter(imu))
            {
                est.fuse_imu(imu);
            }
        }
        const auto stamp = mrpt::Clock::fromDouble(t);
        if (t > SETTLING)
        {
            const auto st = est.estimated_navstate(stamp, "odom");
            ASSERT_(st.has_value());
            errors[i] = (st->pose.mean.translation() - pose_at(m, t).translation()).norm();
        }
        mrpt::poses::CPose3DPDFGaussian pose;
        pose.mean = pose_at(m, t);
        pose.cov.setDiagonal(1e-6);
        est.fuse_pose(stamp, pose, "odom");
        if (o.async)
        {
            // Let the backend solve, as it does between the scans of a real run:
            std::this_thread::sleep_for(std::chrono::milliseconds(40));
        }
    }
    return errors;
}

double mean_of(const std::map<int, double>& e)
{
    double sum = 0;
    for (const auto& [_, v] : e)
    {
        sum += v;
    }
    return sum / static_cast<double>(e.size());
}

void test_motion(const std::string& name, const Motion& m, const Options& o, double maxRatio)
{
    const double with    = mean_of(prediction_errors(m, true, o));
    const double without = mean_of(prediction_errors(m, false, o));
    if (VERBOSE)
    {
        std::cout << "[" << name << "] mean prediction error: with the accelerometer " << 1e3 * with
                  << " mm, without " << 1e3 * without << " mm\n";
    }
    ASSERT_GT_(without, 2e-3);
    ASSERT_LT_(with, maxRatio * without);
}

/// The predictions of the intervals in `affected` are those of the constant
/// velocity, and only those.
void test_fallback(
    const std::string& name, const Options& o, const std::function<bool(int)>& affected)
{
    const auto m       = straight();
    const auto with    = prediction_errors(m, true, o);
    const auto without = prediction_errors(m, false, o);
    ASSERT_EQUAL_(with.size(), without.size());
    for (const auto& [i, e] : without)
    {
        const bool same = std::abs(with.at(i) - e) < 1e-9;
        if (same != affected(i))
        {
            THROW_EXCEPTION_FMT("[%s] unexpected prediction at interval %i", name.c_str(), i);
        }
    }
}

/// Poses that stop while the IMU goes on: the position predicted `dt` [s] after
/// the last one, with the default accelerometer_propagation_min_time.
mrpt::math::TPoint3D predict_in_gap(bool enabled, bool async, double dt)
{
    const auto m = constant_acceleration();

    mola::state_estimation_smoother::StateEstimationSmoother est;
    est.initialize(mrpt::containers::yaml::FromText(make_config(enabled, async, std::nullopt)));

    const int imuPerPose = static_cast<int>(std::lround(T_POSE / T_IMU));
    for (int i = 0; i * T_IMU <= SETTLING + dt + 1e-9; i++)
    {
        const double t = i * T_IMU;
        est.fuse_imu(imu_at(m, t));
        if (i % imuPerPose != 0)
        {
            continue;
        }
        if (t <= SETTLING + 1e-9)
        {
            mrpt::poses::CPose3DPDFGaussian pose;
            pose.mean = pose_at(m, t);
            pose.cov.setDiagonal(1e-6);
            est.fuse_pose(mrpt::Clock::fromDouble(t), pose, "odom");
        }
        if (async)
        {
            // Let the backend solve, as in prediction_errors():
            std::this_thread::sleep_for(std::chrono::milliseconds(40));
        }
    }
    if (async)
    {
        // Until the published solution has the last pose, which it then gives as is:
        const auto last  = pose_at(m, SETTLING).translation();
        bool       ready = false;
        for (int iter = 0; iter < 2000 && !ready; iter++)
        {
            std::this_thread::sleep_for(std::chrono::milliseconds(5));
            const auto st = est.estimated_navstate(mrpt::Clock::fromDouble(SETTLING), "odom");
            ready         = st && (st->pose.mean.translation() - last).norm() < 1e-4;
        }
        ASSERT_(ready);
    }
    const auto st = est.estimated_navstate(mrpt::Clock::fromDouble(SETTLING + dt), "odom");
    ASSERT_(st.has_value());
    return st->pose.mean.translation();
}

void test_min_time(bool async)
{
    const double minTime =
        mola::state_estimation_smoother::Parameters().accelerometer_propagation_min_time;
    ASSERT_GT_(minTime, 0.5);

    // An error [m] that only a prediction that follows the acceleration is under:
    constexpr double FOLLOWS = 0.02;

    for (const double dt : {minTime - 0.01, minTime + 0.01})
    {
        const auto   real         = pose_at(constant_acceleration(), SETTLING + dt).translation();
        const auto   with         = predict_in_gap(true, async, dt);
        const auto   without      = predict_in_gap(false, async, dt);
        const double errorWith    = (with - real).norm();
        const double errorWithout = (without - real).norm();
        if (VERBOSE)
        {
            std::cout << "[gap of " << dt << " s, " << (async ? "async" : "sync")
                      << "] prediction error: with the accelerometer " << errorWith
                      << " m, without " << errorWithout << " m\n";
        }
        ASSERT_GT_(errorWithout, FOLLOWS);
        if (dt < minTime)
        {
            ASSERT_GT_(errorWith, FOLLOWS);
            if (!async)
            {
                ASSERT_EQUAL_(errorWith, errorWithout);
            }
        }
        else
        {
            ASSERT_LT_(errorWith, FOLLOWS);
        }
    }
}

}  // namespace

int main()
{
    try
    {
        test_motion("constant acceleration", constant_acceleration(), {}, 0.2);
        test_motion("straight", straight(), {}, 0.2);
        test_motion("swinging", swinging(), {}, 0.2);

        // Real-time serving, and an IMU that arrives late: its newest reading is
        // held for a short while.
        Options async;
        async.async = true;
        test_motion("asynchronous", straight(), async, 0.5);
        Options late;
        late.imuDelay = 0.02;
        test_motion("IMU 20 ms late", straight(), late, 0.5);

        const auto period_of = [](const mrpt::obs::CObservationIMU& imu)
        { return mrpt::Clock::toDouble(imu.timestamp) / T_POSE; };

        // Later than the gap that is bridged:
        Options tooLate;
        tooLate.imuDelay = 0.06;
        test_fallback("IMU 60 ms late", tooLate, [](int) { return true; });

        // Readings missing during one interval, from poses 30 to 31:
        Options hole;
        hole.filter = [&](const mrpt::obs::CObservationIMU& imu)
        { return period_of(imu) < 30.2 || period_of(imu) > 30.8; };
        test_fallback("missing readings", hole, [](int i) { return i == 31; });

        // One broken reading in it does not count:
        Options spike;
        spike.filter = [&](mrpt::obs::CObservationIMU& imu)
        {
            if (std::abs(period_of(imu) - 30.5) < 0.01)
            {
                imu.set(mrpt::obs::IMU_X_ACC, 1000.0);
            }
            return true;
        };
        ASSERT_LT_(prediction_errors(straight(), true, spike).at(31), 2e-3);

        // Only after a gap in the poses:
        test_min_time(false);
        test_min_time(true);

        // No IMU at all, and one without accelerometer:
        Options none;
        none.filter = [](const mrpt::obs::CObservationIMU&) { return false; };
        test_fallback("no IMU", none, [](int) { return true; });
        Options gyroOnly;
        gyroOnly.filter = [](mrpt::obs::CObservationIMU& imu)
        {
            mrpt::obs::CObservationIMU g;
            g.timestamp   = imu.timestamp;
            g.sensorLabel = imu.sensorLabel;
            g.sensorPose  = imu.sensorPose;
            for (const auto k : {mrpt::obs::IMU_WX, mrpt::obs::IMU_WY, mrpt::obs::IMU_WZ})
            {
                g.set(k, imu.get(k));
            }
            imu = g;
            return true;
        };
        test_fallback("no accelerometer", gyroOnly, [](int) { return true; });

        std::cout << "Test successful." << std::endl;
        return 0;
    }
    catch (const std::exception& e)
    {
        std::cerr << "Test failed with exception:\n" << e.what() << "\n";
        return 1;
    }
}
