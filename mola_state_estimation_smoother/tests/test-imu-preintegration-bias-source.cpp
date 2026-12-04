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
 * @file   test-imu-preintegration-bias-source.cpp
 * @brief  The IMU biases estimated by preintegration, offered to other modules
 *         as an ImuBiasSource (imu_bias_from_preintegration): the prior until
 *         the minimum time, the measured values after it, their propagation in
 *         time, and the reset.
 * @author Jose Luis Blanco Claraco
 * @date   Dec 3, 2026
 */

#include <mola_state_estimation_smoother/StateEstimationSmoother.h>
#include <mrpt/obs/CObservationIMU.h>
#include <mrpt/poses/CPose3D.h>
#include <mrpt/poses/CPose3DPDFGaussian.h>

#include <Eigen/Dense>  // required by mrpt's matrix accessors
#include <iostream>
#include <string>

namespace
{
// imu_bias_from_preintegration is on by default:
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
    imu_bias_from_preintegration_min_time: 3.0
    imu_preintegration:
        enabled: true
)###";

// A tilted vehicle at rest, with a gyroscope bias, reported by a front end in
// its own odometry frame.
void test_bias_source()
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
        std::cout << "[ bias_source ] Running..." << std::endl;
        test_bias_source();
        std::cout << "[ bias_source ] OK." << std::endl;
        return 0;
    }
    catch (const std::exception& e)
    {
        std::cerr << "[ bias_source ] FAILED: " << e.what() << std::endl;
        return 1;
    }
}
