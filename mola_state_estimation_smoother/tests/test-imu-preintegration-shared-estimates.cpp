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
 * @file   test-imu-preintegration-shared-estimates.cpp
 * @brief  The estimates of IMU preintegration offered to other modules: the
 *         gravity direction in {map} and in an odometry frame
 *         (estimated_gravity_up()), and the IMU biases as an ImuBiasSource
 *         (imu_bias_from_preintegration), with their gates.
 * @author Jose Luis Blanco Claraco
 * @date   Dec 3, 2026
 */

#include <mola_state_estimation_smoother/StateEstimationSmoother.h>
#include <mrpt/obs/CObservationIMU.h>
#include <mrpt/poses/CPose3D.h>
#include <mrpt/poses/CPose3DPDFGaussian.h>

#include <Eigen/Dense>  // required by mrpt's matrix accessors
#include <cmath>
#include <iostream>
#include <optional>
#include <string>

namespace
{
const char* PARAMS = R"###(
params:
    vehicle_frame_name: "base_link"
    reference_frame_name: "map"
    max_time_to_use_velocity_model: 2.0
    kinematic_model: KinematicModel::ConstantVelocity
    sliding_window_length: 2.0
    relative_pose_increment_sigma_ang: 1e-5
    min_time_difference_to_create_new_frame: 0.01
    estimate_geo_reference: false
    link_first_pose_to_reference_origin_sigma: 1e-6
    imu_attitude_sigma_deg: 0
    imu_bias_from_preintegration: true
    imu_bias_from_preintegration_min_time: 3.0
    imu_preintegration:
        enabled: true
)###";

double angle_deg(const mrpt::math::TVector3D& a, const mrpt::math::TVector3D& b)
{
    const double c = (a.x * b.x + a.y * b.y + a.z * b.z) / (a.norm() * b.norm());
    return mrpt::RAD2DEG(std::acos(std::clamp(c, -1.0, 1.0)));
}

// A tilted vehicle at rest, with a gyroscope bias. A front end reports it in
// its own odometry frame at a constant pose that is not the identity, so
// {odom} differs from {map} (the first pose is pinned to the {map} origin).
void test_shared_estimates()
{
    mola::state_estimation_smoother::StateEstimationSmoother nav;
    nav.initialize(mrpt::containers::yaml::FromText(PARAMS));

    const auto vehicleInEnu = mrpt::poses::CPose3D::FromXYZYawPitchRoll(
        0, 0, 0, mrpt::DEG2RAD(30.0), mrpt::DEG2RAD(5.0), mrpt::DEG2RAD(-3.0));
    const auto poseInOdom = mrpt::poses::CPose3D::FromXYZYawPitchRoll(
        1.0, 2.0, 0.5, mrpt::DEG2RAD(90.0), mrpt::DEG2RAD(10.0), 0.0);
    const mrpt::math::TVector3D gyroBias(0.004, -0.003, 0.008);  // [rad/s]

    // At rest the accelerometer reads "up", in the vehicle frame:
    const auto upVehicle = vehicleInEnu.inverseRotateVector(mrpt::math::TVector3D(0, 0, 1));
    // {map} is the first vehicle pose; {odom} is such that the vehicle is at
    // poseInOdom in it, so a vector v in {map} is R_odom_vehicle * v in {odom}.
    const auto& upMapExpected  = upVehicle;
    const auto  upOdomExpected = poseInOdom.rotateVector(upVehicle);

    const auto cov = mrpt::math::CMatrixDouble66(mrpt::math::CMatrixDouble66::Identity() * 1e-6);

    constexpr double   IMU_DT          = 0.01;
    constexpr unsigned READINGS_PER_KF = 10;
    constexpr double   DURATION        = 8.0;
    constexpr double   T0              = 1.0;

    bool sawNotMeasured = false;
    for (unsigned k = 0; k * IMU_DT < DURATION; k++)
    {
        const double t = T0 + k * IMU_DT;

        mrpt::obs::CObservationIMU imu;
        imu.timestamp   = mrpt::Clock::fromDouble(t);
        imu.sensorLabel = "imu";
        imu.set(mrpt::obs::IMU_X_ACC, 9.81 * upVehicle.x);
        imu.set(mrpt::obs::IMU_Y_ACC, 9.81 * upVehicle.y);
        imu.set(mrpt::obs::IMU_Z_ACC, 9.81 * upVehicle.z);
        imu.set(mrpt::obs::IMU_WX, gyroBias.x);
        imu.set(mrpt::obs::IMU_WY, gyroBias.y);
        imu.set(mrpt::obs::IMU_WZ, gyroBias.z);

#if defined(MOLA_KERNEL_NAVSTATE_FILTER_HAS_GRAVITY_UP)
        if (k == 0)
        {
            // Nothing solved yet:
            ASSERT_(!nav.estimated_gravity_up("map").has_value());
        }
#endif
        nav.fuse_imu(imu);

        if (k % READINGS_PER_KF != 0)
        {
            continue;
        }
        nav.fuse_pose(imu.timestamp, mrpt::poses::CPose3DPDFGaussian(poseInOdom, cov), "odom");
        (void)nav.estimated_navstate(imu.timestamp, "map");

#if defined(MOLA_SMOOTHER_HAS_IMU_BIAS_SOURCE)
        // Offered as a prior (not applied by consumers) until the gate passes:
        if (const auto b = nav.imu_bias("imu"); b && !b->last_update)
        {
            sawNotMeasured = true;
            ASSERT_LT_(t - T0, 3.0 + 0.5);
        }
#endif
    }
    ASSERT_EQUAL_(nav.solve_failures(), 0U);

#if defined(MOLA_KERNEL_NAVSTATE_FILTER_HAS_GRAVITY_UP)
    const auto upMap  = nav.estimated_gravity_up("map");
    const auto upOdom = nav.estimated_gravity_up("odom");
    ASSERT_(upMap.has_value());
    ASSERT_(upOdom.has_value());
    ASSERT_(!nav.estimated_gravity_up("unknown_frame").has_value());

    const double errMap  = angle_deg(upMap->up, upMapExpected);
    const double errOdom = angle_deg(upOdom->up, upOdomExpected);
    std::cout << "  up in {map}:  " << upMap->up.asString() << " (error " << errMap
              << " deg, sigma " << mrpt::RAD2DEG(upMap->sigma) << " deg)\n";
    std::cout << "  up in {odom}: " << upOdom->up.asString() << " (error " << errOdom << " deg)\n";
    ASSERT_LT_(errMap, 0.2);
    ASSERT_LT_(errOdom, 0.2);
    ASSERT_GT_(upMap->sigma, 0.0);
    ASSERT_LT_(mrpt::RAD2DEG(upMap->sigma), 1.0);
#else
    (void)upMapExpected;
    (void)upOdomExpected;
#endif

#if defined(MOLA_SMOOTHER_HAS_IMU_BIAS_SOURCE)
    ASSERT_(sawNotMeasured);
    const auto labels = nav.imu_bias_sensor_labels();
    ASSERT_EQUAL_(labels.size(), 1U);
    ASSERT_EQUAL_(labels.front(), std::string("imu"));
    const auto b = nav.imu_bias("imu");
    ASSERT_(b.has_value());
    ASSERT_(b->last_update.has_value());
    std::cout << "  gyro bias: " << b->gyro.asString() << " rad/s, acc bias: " << b->acc.asString()
              << "\n";
    ASSERT_NEAR_(b->gyro.x, gyroBias.x, 2e-4);
    ASSERT_NEAR_(b->gyro.y, gyroBias.y, 2e-4);
    ASSERT_NEAR_(b->gyro.z, gyroBias.z, 2e-4);
    ASSERT_LT_(b->acc.norm(), 0.05);
    // Propagated to a later time, its uncertainty grows:
    const auto later = nav.imu_bias("imu", b->timestamp + std::chrono::seconds(10));
    ASSERT_(later.has_value());
    ASSERT_GT_(later->gyro_cov(0, 0), b->gyro_cov(0, 0));
    ASSERT_(!nav.imu_bias("other_imu").has_value());

    // A reset starts the biases again from their priors:
    nav.reset();
    ASSERT_(!nav.imu_bias("imu").has_value());
#else
    (void)sawNotMeasured;
#endif
}
}  // namespace

int main([[maybe_unused]] int argc, [[maybe_unused]] char** argv)
{
    try
    {
        std::cout << "[ shared_estimates ] Running..." << std::endl;
        test_shared_estimates();
        std::cout << "[ shared_estimates ] OK." << std::endl;
        return 0;
    }
    catch (const std::exception& e)
    {
        std::cerr << "[ shared_estimates ] FAILED: " << e.what() << std::endl;
        return 1;
    }
}
