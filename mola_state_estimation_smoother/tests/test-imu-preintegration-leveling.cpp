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
 * @file   test-imu-preintegration-leveling.cpp
 * @brief  IMU preintegration with a tilted {map}: T_enu_to_map is leveled from
 *         the accelerometer, also if its readings start after the first solve.
 * @author Jose Luis Blanco Claraco
 * @date   Nov 8, 2026
 */

#include <mola_state_estimation_smoother/StateEstimationSmoother.h>
#include <mrpt/obs/CObservationIMU.h>
#include <mrpt/obs/CObservationOdometry.h>
#include <mrpt/poses/CPose3D.h>
#include <mrpt/poses/CPose3DPDFGaussian.h>

#include <Eigen/Dense>  // required by mrpt's matrix accessors
#include <algorithm>
#include <cmath>
#include <functional>
#include <iostream>
#include <map>
#include <string>
#include <string_view>
#include <vector>

namespace
{
std::string params(bool pinFirstPose)
{
    return std::string(R"###(
params:
    vehicle_frame_name: "base_link"
    reference_frame_name: "map"
    max_time_to_use_velocity_model: 2.0
    kinematic_model: KinematicModel::ConstantVelocity
    sliding_window_length: 2.0
    relative_pose_increment_sigma_lin: 0.02
    relative_pose_increment_sigma_ang: 1e-5
    min_time_difference_to_create_new_frame: 0.001
    estimate_geo_reference: false
    imu_preintegration:
        enabled: true
)###") + (pinFirstPose ? "    link_first_pose_to_reference_origin_sigma: 1e-6\n" : "");
}

// A vehicle standing still for 5 s with the given attitude in ENU: an
// odometry source reports it at the origin of its frame (which, with the
// first pose pinned, is also {map}), and an IMU on the vehicle reads gravity.
// With `wheels`, the source is a planar wheel odometry and nothing pins the
// first pose: its frame defines {map}. The IMU has no readings before the
// firstImuK-th instant, and they arrive imuLagK instants late. Returns the largest distance from
// the origin and the largest speed of the estimate over the run.
std::pair<double, double> run_static(
    const mrpt::poses::CPose3D& vehicleInEnu, bool resetFirst, unsigned firstPoseK, bool wheels,
    unsigned firstImuK, unsigned imuLagK, unsigned readingsPerPose)
{
    mola::state_estimation_smoother::StateEstimationSmoother nav;
    nav.initialize(mrpt::containers::yaml::FromText(params(!wheels)));

    const auto cov = mrpt::math::CMatrixDouble66(mrpt::math::CMatrixDouble66::Identity() * 1e-6);
    const auto g_body =
        vehicleInEnu.inverseRotateVector(mrpt::math::TVector3D(0, 0, 9.81));  // reads "up"

    constexpr double IMU_DT   = 0.01;
    constexpr double DURATION = 5.0;

    double   maxDist  = 0;
    double   maxSpeed = 0;
    unsigned solves   = 0;
    for (unsigned k = 0; k * IMU_DT < DURATION; k++)
    {
        const double t   = 1.0 + k * IMU_DT;
        const auto   now = mrpt::Clock::fromDouble(t);

        mrpt::obs::CObservationIMU imu;
        imu.timestamp   = mrpt::Clock::fromDouble(t - imuLagK * IMU_DT);
        imu.sensorLabel = "imu";
        imu.set(mrpt::obs::IMU_X_ACC, g_body.x);
        imu.set(mrpt::obs::IMU_Y_ACC, g_body.y);
        imu.set(mrpt::obs::IMU_Z_ACC, g_body.z);
        imu.set(mrpt::obs::IMU_WX, 0.0);
        imu.set(mrpt::obs::IMU_WY, 0.0);
        imu.set(mrpt::obs::IMU_WZ, 0.0);
        if (k >= firstImuK + imuLagK)
        {
            nav.fuse_imu(imu);
        }

        // A front end that levels itself from the IMU averages it first, then
        // resets the estimator and sends its first pose right away:
        if (resetFirst && k == 100)
        {
            nav.reset();
        }
        if (k < firstPoseK || (k - firstPoseK) % readingsPerPose != 0)
        {
            continue;
        }
        if (wheels)
        {
            mrpt::obs::CObservationOdometry odom;
            odom.timestamp = now;
            odom.odometry  = mrpt::poses::CPose2D(0, 0, 0);
            nav.fuse_odometry(odom, "wheels_odom");
        }
        else
        {
            nav.fuse_pose(
                now, mrpt::poses::CPose3DPDFGaussian(mrpt::poses::CPose3D(), cov), "odom");
        }
        const auto ns = nav.estimated_navstate(now, "map");
        if (!ns)
        {
            continue;
        }
        solves++;
        maxDist        = std::max(maxDist, ns->pose.mean.translation().norm());
        const auto& tw = ns->twist;
        maxSpeed = std::max(maxSpeed, std::sqrt(tw.vx * tw.vx + tw.vy * tw.vy + tw.vz * tw.vz));
    }
    ASSERT_GT_(solves, 10U);
    // IMU readings ahead of the first pose must not leave the graph ill-conditioned:
    ASSERT_EQUAL_(nav.solve_failures(), 0U);
    return {maxDist, maxSpeed};
}

// With the gravity of the preintegration factors as wrong as the attitude of
// {map}, a vehicle at rest would be estimated as falling.
void check(
    double yawDeg, double pitchDeg, double rollDeg, bool resetFirst = false,
    unsigned firstPoseK = 5, bool wheels = false, unsigned firstImuK = 0, unsigned imuLagK = 0,
    unsigned readingsPerPose = 10)
{
    const auto vehicle = mrpt::poses::CPose3D::FromXYZYawPitchRoll(
        0, 0, 0, mrpt::DEG2RAD(yawDeg), mrpt::DEG2RAD(pitchDeg), mrpt::DEG2RAD(rollDeg));
    const auto [dist, speed] =
        run_static(vehicle, resetFirst, firstPoseK, wheels, firstImuK, imuLagK, readingsPerPose);
    std::cout << "  max distance " << dist << " m, max speed " << speed << " m/s\n";
    ASSERT_LT_(dist, 0.05);
    ASSERT_LT_(speed, 0.05);
}

// A tilted vehicle levels {map} at rest, then accelerates along its x axis and
// is reset while accelerating. Returns the tilt of {map} reported by each
// leveling of T_enu_to_map [deg].
std::vector<double> run_reset_while_accelerating(bool keepFrames)
{
    mola::state_estimation_smoother::StateEstimationSmoother nav;
    std::vector<double>                                      tilts;
    nav.logRegisterCallback(
        [&tilts](std::string_view msg, auto&&...)
        {
            const std::string m(msg);
            const auto        p = m.find("tilted ");
            if (m.find("T_enu_to_map leveled") != std::string::npos && p != std::string::npos)
            {
                tilts.push_back(std::stod(m.substr(p + 7)));
            }
        });
    nav.initialize(mrpt::containers::yaml::FromText(params(true)));
    const auto cov = mrpt::math::CMatrixDouble66(mrpt::math::CMatrixDouble66::Identity() * 1e-6);
    // Rolled, so an acceleration along x changes the magnitude of the tilt read
    // from the accelerometer (the only thing the log reports):
    const auto attitude = mrpt::poses::CPose3D::FromXYZYawPitchRoll(
        0, 0, 0, mrpt::DEG2RAD(30.0), 0.0, mrpt::DEG2RAD(20.0));
    const auto g_body = attitude.inverseRotateVector(mrpt::math::TVector3D(0, 0, 9.81));

    constexpr double   IMU_DT          = 0.01;
    constexpr unsigned READINGS_PER_KF = 10;
    constexpr double   T_START         = 2.0;  // [s] starts accelerating
    constexpr double   ACC             = 3.0;  // [m/s^2] along the vehicle x axis
    constexpr double   T_RESET         = 3.0;  // [s]
    constexpr double   DURATION        = 5.0;

    for (unsigned k = 0; k * IMU_DT <= DURATION; k++)
    {
        const double t   = 1.0 + k * IMU_DT;
        const double tr  = k * IMU_DT;  // time since the start
        const double acc = tr >= T_START ? ACC : 0.0;
        const double dt  = std::max(0.0, tr - T_START);

        mrpt::obs::CObservationIMU imu;
        imu.timestamp   = mrpt::Clock::fromDouble(t);
        imu.sensorLabel = "imu";
        imu.set(mrpt::obs::IMU_X_ACC, g_body.x + acc);
        imu.set(mrpt::obs::IMU_Y_ACC, g_body.y);
        imu.set(mrpt::obs::IMU_Z_ACC, g_body.z);
        imu.set(mrpt::obs::IMU_WX, 0.0);
        imu.set(mrpt::obs::IMU_WY, 0.0);
        imu.set(mrpt::obs::IMU_WZ, 0.0);
        nav.fuse_imu(imu);

        if (std::abs(tr - T_RESET) < IMU_DT / 2)
        {
            if (keepFrames)
            {
                nav.reset_motion();
            }
            else
            {
                nav.reset();
            }
        }
        if (k % READINGS_PER_KF != 0)
        {
            continue;
        }
        // The odometry frame is level, as for a front end that levels itself:
        const auto p    = attitude.rotateVector(mrpt::math::TVector3D(0.5 * ACC * dt * dt, 0, 0));
        auto       pose = attitude;
        pose.x(p.x);
        pose.y(p.y);
        pose.z(p.z);
        nav.fuse_pose(imu.timestamp, mrpt::poses::CPose3DPDFGaussian(pose, cov), "odom");
        (void)nav.estimated_navstate(imu.timestamp, "map");
    }
    ASSERT_EQUAL_(nav.solve_failures(), 0U);
    return tilts;
}
}  // namespace

// A reset that keeps the frames reuses the leveling done at rest; leveling
// again would read the acceleration as gravity.
void test_reset_motion_while_accelerating()
{
    const auto keep = run_reset_while_accelerating(true);
    const auto full = run_reset_while_accelerating(false);
    ASSERT_GE_(keep.size(), 2U);
    ASSERT_GE_(full.size(), 2U);
    std::cout << "  tilt of {map}: at rest " << keep.front() << " deg; after reset_motion() "
              << keep.back() << " deg, after reset() " << full.back() << " deg\n";
    ASSERT_NEAR_(keep.back(), keep.front(), 0.2);
    // Not a requirement, a check that this test can tell the two apart:
    ASSERT_GT_(std::abs(full.back() - full.front()), 2.0);
}

// The vehicle lay on its side before a reset, and is level after it: the older
// readings, still in the buffer, must not level {map} once the new ones arrive.
void test_readings_before_a_reset()
{
    mola::state_estimation_smoother::StateEstimationSmoother nav;

    bool restarted = false;
    nav.logRegisterCallback(
        [&restarted](std::string_view msg, auto&&...)
        { restarted |= std::string(msg).find("starting the graph again") != std::string::npos; });
    nav.initialize(mrpt::containers::yaml::FromText(params(true)));
    const auto cov = mrpt::math::CMatrixDouble66(mrpt::math::CMatrixDouble66::Identity() * 1e-6);

    const auto fuseImu = [&nav](double t, double accY, double accZ)
    {
        mrpt::obs::CObservationIMU imu;
        imu.timestamp   = mrpt::Clock::fromDouble(t);
        imu.sensorLabel = "imu";
        imu.set(mrpt::obs::IMU_X_ACC, 0.0);
        imu.set(mrpt::obs::IMU_Y_ACC, accY);
        imu.set(mrpt::obs::IMU_Z_ACC, accZ);
        imu.set(mrpt::obs::IMU_WX, 0.0);
        imu.set(mrpt::obs::IMU_WY, 0.0);
        imu.set(mrpt::obs::IMU_WZ, 0.0);
        nav.fuse_imu(imu);
    };

    for (int k = 0; k < 50; k++)
    {
        fuseImu(1.0 + 0.01 * k, 9.81, 0);
    }
    nav.reset();
    for (int k = 0; k < 100; k++)
    {
        const double t = 2.7 + 0.01 * k;
        if (k >= 5)
        {
            fuseImu(t, 0, 9.81);
        }
        if (k % 10 == 0)
        {
            const auto stamp = mrpt::Clock::fromDouble(t);
            nav.fuse_pose(
                stamp, mrpt::poses::CPose3DPDFGaussian(mrpt::poses::CPose3D(), cov), "odom");
            (void)nav.estimated_navstate(stamp, "map");
        }
    }
    ASSERT_(!restarted);
}

void test_level() { check(0, 0, 0); }
void test_tilted() { check(40, 0, 30); }
void test_nearly_upside_down() { check(0, 0, 150); }
void test_upside_down() { check(0, 180, 0); }
// The first pose on the keyframe of the first IMU reading: nothing else observes
// T_enu_to_map in the first solve.
void test_upside_down_first_pose_with_imu() { check(0, 0, 179, false, 0); }
void test_upside_down_after_reset() { check(0, 0, 179, true, 101); }
// The first readings of the IMU come after a few poses, already solved:
void test_level_late_imu() { check(0, 0, 0, false, 0, false, 25); }
void test_upside_down_late_imu() { check(0, 0, 179, false, 0, false, 25); }
void test_on_its_side_late_imu() { check(0, 0, 90, false, 0, false, 5); }
// ... and all of them arrive later than the poses:
void test_upside_down_lagging_imu() { check(0, 0, 179, false, 0, false, 25, 20); }
// ... each one at the time of a pose:
void test_upside_down_lagging_imu_fast_poses() { check(0, 0, 179, false, 0, false, 25, 20, 1); }
// A planar wheel odometry defining {map} (nothing pins the first pose):
void test_nearly_upside_down_wheel_odometry() { check(0, 0, 150, false, 5, true); }

int main(int argc, char** argv)
{
    const std::map<std::string, std::function<void()>> tests = {
        {"level", &test_level},
        {"tilted", &test_tilted},
        {"nearly_upside_down", &test_nearly_upside_down},
        {"upside_down", &test_upside_down},
        {"upside_down_after_reset", &test_upside_down_after_reset},
        {"upside_down_first_pose_with_imu", &test_upside_down_first_pose_with_imu},
        {"level_late_imu", &test_level_late_imu},
        {"upside_down_late_imu", &test_upside_down_late_imu},
        {"on_its_side_late_imu", &test_on_its_side_late_imu},
        {"upside_down_lagging_imu", &test_upside_down_lagging_imu},
        {"upside_down_lagging_imu_fast_poses", &test_upside_down_lagging_imu_fast_poses},
        {"nearly_upside_down_wheel_odometry", &test_nearly_upside_down_wheel_odometry},
        {"reset_motion_while_accelerating", &test_reset_motion_while_accelerating},
        {"readings_before_a_reset", &test_readings_before_a_reset},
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
            std::cerr << "[ " << name << " ] FAILED: " << e.what() << std::endl;
            anyFail = true;
        }
    }
    (void)argc;
    (void)argv;
    return anyFail ? 1 : 0;
}
