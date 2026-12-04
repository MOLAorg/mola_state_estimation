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
 * @file   test-prediction-split-dump.cpp
 * @brief  The optional prediction covariance split dump writes one row per
 *         frame-local prediction, with the synchronous and the asynchronous
 *         backends, and its carried-anchor and increment parts add up to the
 *         total.
 * @author Jose Luis Blanco Claraco
 */

#include <mola_state_estimation_smoother/StateEstimationSmoother.h>
#include <mrpt/core/exceptions.h>
#include <mrpt/core/get_env.h>
#include <mrpt/poses/CPose3D.h>
#include <unistd.h>

#include <chrono>
#include <cmath>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <map>
#include <sstream>
#include <string>
#include <thread>
#include <vector>

namespace
{
const bool VERBOSE = mrpt::get_env<bool>("VERBOSE", false);

constexpr double      T         = 0.1;  // scan period [s]
constexpr double      V         = 2.0;  // forward speed [m/s]
constexpr size_t      NUM_STEPS = 30;
constexpr const char* ODOM      = "odom";

constexpr auto CONFIG = R"###(
params:
    vehicle_frame_name: "base_link"
    reference_frame_name: "map"
    max_time_to_use_velocity_model: 2.0
    kinematic_model: KinematicModel::ConstantVelocity
    sliding_window_length: 3.0
    relative_pose_increment_sigma_lin: 0.02
    relative_pose_increment_sigma_ang: 0.005
    min_time_difference_to_create_new_frame: 0.05
    sigma_random_walk_acceleration_linear: 1.0
    sigma_random_walk_acceleration_angular: 10.0
    sigma_integrator_position: 0.10
    sigma_integrator_orientation: 0.10
    sigma_twist_from_consecutive_poses_linear: 1.0
    sigma_twist_from_consecutive_poses_angular: 1.0
    estimate_geo_reference: false
    async_backend: ASYNC
    predict_twist_filter_enabled: true
    predict_twist_filter_time_const: 0.3
    predict_covariance_from_residuals: true
    predict_residual_time_const: 10.0
)###";

std::vector<std::string> split_csv(const std::string& line)
{
    std::vector<std::string> out;
    std::stringstream        ss(line);
    std::string              field;
    while (std::getline(ss, field, ','))
    {
        out.push_back(field);
    }
    return out;
}

// Feeds a constant-velocity odometry source, asking for the frame-local
// prediction before each reading as a front end does. Returns how many
// predictions were served.
size_t run(const bool asyncBackend)
{
    mola::state_estimation_smoother::StateEstimationSmoother est;
    {
        std::string cfgText = CONFIG;
        cfgText.replace(cfgText.find("ASYNC"), 5, asyncBackend ? "true" : "false");
        est.initialize(mrpt::containers::yaml::FromText(cfgText));
    }
    {
        auto cov = mrpt::math::CMatrixDouble66::Identity();
        cov *= 1e-6;
        est.fuse_pose(
            mrpt::Clock::fromDouble(0),
            mrpt::poses::CPose3DPDFGaussian(mrpt::poses::CPose3D::Identity(), cov),
            est.parameters().reference_frame_name);
    }

    size_t predictions = 0;
    for (size_t i = 0; i < NUM_STEPS; i++)
    {
        const double t = T * static_cast<double>(i);
        if (i > 0 && est.estimated_navstate(mrpt::Clock::fromDouble(t), ODOM).has_value())
        {
            predictions++;
        }
        mrpt::poses::CPose3DPDFGaussian odo;
        odo.mean = mrpt::poses::CPose3D::FromXYZYawPitchRoll(V * t, 0, 0, 0, 0, 0);
        odo.cov.setDiagonal(mrpt::square(0.02));
        est.fuse_pose(mrpt::Clock::fromDouble(t), odo, ODOM);
        if (asyncBackend)
        {
            // Let the backend publish snapshots now and then:
            std::this_thread::sleep_for(std::chrono::milliseconds(10));
        }
    }
    if (asyncBackend)
    {
        // Wait until the predictor serves a frame-local prediction:
        const auto tq = mrpt::Clock::fromDouble(T * static_cast<double>(NUM_STEPS));
        for (int iter = 0; iter < 800; iter++)
        {
            if (est.estimated_navstate(tq, ODOM).has_value())
            {
                predictions++;
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(5));
        }
    }
    return predictions;
}

void test_prediction_split_dump()
{
    const auto dumpFile =
        (std::filesystem::temp_directory_path() / "mola-test-prediction-split-%p.csv").string();
    // Read once, at the first prediction:
    ::setenv("MOLA_NAVSTATE_PRED_SPLIT_DUMP", dumpFile.c_str(), 1);

    const size_t syncPredictions  = run(false);
    const size_t asyncPredictions = run(true);

    std::string path = dumpFile;
    path.replace(path.find("%p"), 2, std::to_string(::getpid()));
    std::ifstream f(path);
    ASSERTMSG_(f.is_open(), "the dump file was not created: " + path);

    std::string headerLine;
    std::getline(f, headerLine);
    const auto                    header = split_csv(headerLine);
    std::map<std::string, size_t> col;
    for (size_t i = 0; i < header.size(); i++)
    {
        col[header[i]] = i;
    }
    ASSERT_EQUAL_(header.at(0), std::string("tim"));
    ASSERT_EQUAL_(header.at(1), std::string("frame"));
    ASSERT_EQUAL_(header.size(), 11U + 4U * 21U);

    size_t      syncRows  = 0;
    size_t      asyncRows = 0;
    std::string line;
    while (std::getline(f, line))
    {
        const auto v = split_csv(line);
        ASSERT_EQUAL_(v.size(), header.size());
        ASSERT_EQUAL_(v.at(1), std::string("\"odom\""));
        // Diagonal entries: carried anchor part + increment part = total.
        for (int i = 0; i < 6; i++)
        {
            const std::string ij = std::to_string(i) + std::to_string(i);
            const double      a  = std::stod(v.at(col.at("transported_" + ij)));
            const double      b  = std::stod(v.at(col.at("increment_" + ij)));
            const double      c  = std::stod(v.at(col.at("total_" + ij)));
            ASSERT_NEAR_(a + b, c, 1e-9 * std::abs(c) + 1e-15);
        }
        // The asynchronous predictor does not know the residual count:
        if (std::stol(v.at(col.at("res_count"))) < 0)
        {
            asyncRows++;
        }
        else
        {
            syncRows++;
        }
    }
    std::filesystem::remove(path);

    if (VERBOSE)
    {
        std::cout << "sync: predictions=" << syncPredictions << " rows=" << syncRows
                  << "; async: predictions=" << asyncPredictions << " rows=" << asyncRows << "\n";
    }
    ASSERT_GT_(syncRows, 0U);
    ASSERT_EQUAL_(syncRows, syncPredictions);
    ASSERT_GT_(asyncRows, 0U);
    ASSERT_LE_(asyncRows, asyncPredictions);
}

}  // namespace

int main([[maybe_unused]] int argc, [[maybe_unused]] char** argv)
{
    try
    {
        test_prediction_split_dump();
        std::cout << "Test successful." << std::endl;
        return 0;
    }
    catch (const std::exception& e)
    {
        std::cerr << e.what() << std::endl;
        return 1;
    }
}
