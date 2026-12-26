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
 * @file   test-estimated-twist.cpp
 * @brief  estimated_twist() against the twist of estimated_navstate()
 * @author Jose Luis Blanco Claraco
 * @date   Dec 26, 2026
 */

#include <mola_state_estimation_smoother/StateEstimationSmoother.h>
#include <mrpt/core/exceptions.h>
#include <mrpt/math/TTwist3D.h>
#include <mrpt/poses/CPose3D.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <iostream>
#include <optional>
#include <string>
#include <thread>

#if defined(MOLA_KERNEL_NAVSTATE_FILTER_HAS_ESTIMATED_TWIST)
namespace
{
using mola::state_estimation_smoother::StateEstimationSmoother;

constexpr double      T    = 0.1;  // time between poses [s]
constexpr const char* ODOM = "odom";

std::string make_config(bool asyncBackend, bool filterEnabled)
{
    return std::string(R"###(
params:
    vehicle_frame_name: "base_link"
    reference_frame_name: "map"
    max_time_to_use_velocity_model: 2.0
    kinematic_model: KinematicModel::ConstantVelocity
    sliding_window_length: 3.0
    min_time_difference_to_create_new_frame: 0.05
    sigma_random_walk_acceleration_linear: 1.0
    sigma_random_walk_acceleration_angular: 10.0
    sigma_integrator_position: 0.10
    sigma_integrator_orientation: 0.10
    sigma_twist_from_consecutive_poses_linear: 1.0
    sigma_twist_from_consecutive_poses_angular: 1.0
    estimate_geo_reference: false
    predict_twist_filter_time_const: 0.3
)###") +
           "    async_backend: " + (asyncBackend ? "true" : "false") +
           "\n    predict_twist_filter_enabled: " + (filterEnabled ? "true" : "false") + "\n";
}

mrpt::Clock::time_point stamp(double t) { return mrpt::Clock::fromDouble(1000.0 + t); }

void fuse_pose_at(StateEstimationSmoother& est, double t)
{
    mrpt::poses::CPose3DPDFGaussian p;
    p.mean = mrpt::poses::CPose3D(t + 0.1 * std::sin(3 * t), 0.2 * t * t, 0, 0.1 * t, 0, 0);
    p.cov.setDiagonal(1e-4);
    est.fuse_pose(stamp(t), p, ODOM);
}

void check_same_twist(StateEstimationSmoother& est, double t, const std::string& frame)
{
    // The new method first, so it is the one that has to solve what is pending:
    const auto twist = est.estimated_twist(stamp(t), frame);
    const auto state = est.estimated_navstate(stamp(t), frame);
    ASSERT_EQUAL_(twist.has_value(), state.has_value());
    if (!twist)
    {
        return;
    }
    for (size_t i = 0; i < 6; i++)
    {
        ASSERT_EQUAL_((*twist)[i], state->twist[i]);
    }
}

void test_same_twist(bool filterEnabled)
{
    StateEstimationSmoother est;
    est.initialize(mrpt::containers::yaml::FromText(make_config(false, filterEnabled)));

    // Nothing fused yet:
    ASSERT_(!est.estimated_twist(stamp(0), ODOM).has_value());

    double maxSpeed = 0;
    for (int k = 0; k < 40; k++)
    {
        const double t = T * k;
        fuse_pose_at(est, t);

        // At the last pose, between poses, and ahead of them. The last one is too
        // far to predict:
        for (const double dt : {0.0, -0.4 * T, 0.5 * T, 3.0 * T, 5.0})
        {
            check_same_twist(est, t + dt, ODOM);
            check_same_twist(est, t + dt, est.parameters().reference_frame_name);
        }
        ASSERT_(!est.estimated_twist(stamp(t + 5.0), ODOM).has_value());

        const auto twist = est.estimated_twist(stamp(t), ODOM);
        ASSERT_(twist.has_value());
        maxSpeed = std::max(maxSpeed, twist->vx);
    }
    ASSERT_GT_(maxSpeed, 0.5);

    // The twist does not depend on the frame, which may be unknown:
    const auto now = stamp(T * 39);
    ASSERT_(!est.estimated_navstate(now, "unknown_frame").has_value());
    const auto twist = est.estimated_twist(now, "unknown_frame");
    ASSERT_(twist.has_value());
    ASSERT_EQUAL_(twist->vx, est.estimated_navstate(now, ODOM)->twist.vx);
}

// Queries of the twist must leave the estimator as it was: two of them, one asked
// for the twist and the other for the state, give the same estimates.
void test_estimates_do_not_depend_on_the_query()
{
    StateEstimationSmoother a;
    StateEstimationSmoother b;
    a.initialize(mrpt::containers::yaml::FromText(make_config(false, true)));
    b.initialize(mrpt::containers::yaml::FromText(make_config(false, true)));

    for (int k = 0; k < 40; k++)
    {
        const double t = T * k;
        fuse_pose_at(a, t);
        fuse_pose_at(b, t);
        const auto twist = a.estimated_twist(stamp(t), ODOM);
        const auto state = b.estimated_navstate(stamp(t), ODOM);
        ASSERT_(twist.has_value() && state.has_value());

        const auto sa = a.estimated_navstate(stamp(t + T), ODOM);
        const auto sb = b.estimated_navstate(stamp(t + T), ODOM);
        ASSERT_(sa.has_value() && sb.has_value());
        ASSERT_(sa->pose.mean == sb->pose.mean);
        for (int r = 0; r < 6; r++)
        {
            ASSERT_EQUAL_(sa->twist[r], sb->twist[r]);
            for (int c = 0; c < 6; c++)
            {
                ASSERT_EQUAL_(sa->pose.cov_inv(r, c), sb->pose.cov_inv(r, c));
                ASSERT_EQUAL_(sa->twist_inv_cov(r, c), sb->twist_inv_cov(r, c));
            }
        }
    }
}

// A reading of the velocity alone is not solved until there is a pose: no
// initial guess may be given in the meantime.
void test_nothing_before_the_first_solve()
{
    StateEstimationSmoother est;
    est.initialize(mrpt::containers::yaml::FromText(make_config(false, false)));

    mrpt::math::TTwist3D twist;
    twist.vx = 1.0;
    mrpt::math::CMatrixDouble66 cov;
    cov.setDiagonal(1e-4);
    est.fuse_twist(stamp(0), twist, cov);
    ASSERT_(!est.estimated_navstate(stamp(0), est.parameters().reference_frame_name).has_value());
    ASSERT_(!est.estimated_twist(stamp(0), est.parameters().reference_frame_name).has_value());

    fuse_pose_at(est, T);
    const auto solved = est.estimated_twist(stamp(0), ODOM);
    ASSERT_(solved.has_value());
    ASSERT_NEAR_(solved->vx, 1.0, 0.1);
    check_same_twist(est, 0, ODOM);
}

void test_async_backend()
{
    StateEstimationSmoother est;
    est.initialize(mrpt::containers::yaml::FromText(make_config(true, true)));
    for (int k = 0; k < 20; k++)
    {
        fuse_pose_at(est, T * k);
    }
    std::optional<mrpt::math::TTwist3D> twist;
    for (int tries = 0; tries < 500 && !twist; tries++)
    {
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
        twist = est.estimated_twist(stamp(T * 19), ODOM);
    }
    ASSERT_(twist.has_value());
}
}  // namespace
#endif

int main()
{
    try
    {
#if defined(MOLA_KERNEL_NAVSTATE_FILTER_HAS_ESTIMATED_TWIST)
        test_same_twist(false);
        test_same_twist(true);
        test_estimates_do_not_depend_on_the_query();
        test_nothing_before_the_first_solve();
        test_async_backend();
        std::cout << "Test successful." << std::endl;
#else
        std::cout << "Skipped: this mola_kernel has no estimated_twist()." << std::endl;
#endif
        return 0;
    }
    catch (const std::exception& e)
    {
        std::cerr << "Test failed with exception:\n" << e.what() << "\n";
        return 1;
    }
}
