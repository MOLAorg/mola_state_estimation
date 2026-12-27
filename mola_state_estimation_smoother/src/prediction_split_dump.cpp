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
 * @file   prediction_split_dump.cpp
 * @brief  Optional dump of the covariance split of frame-local predictions.
 * @author Jose Luis Blanco Claraco
 */

#include "prediction_split_dump.h"

#include <mrpt/core/format.h>
#include <mrpt/core/get_env.h>
#include <unistd.h>

#include <fstream>
#include <memory>
#include <mutex>

#include "extrapolation.h"

namespace mola::state_estimation_smoother
{
namespace
{
std::ofstream* dump_stream()
{
    static std::unique_ptr<std::ofstream> s_stream = []() -> std::unique_ptr<std::ofstream>
    {
        std::string path = mrpt::get_env<std::string>("MOLA_NAVSTATE_PRED_SPLIT_DUMP");
        if (path.empty())
        {
            return nullptr;
        }
        // "%p" becomes the process id, so concurrent runs can share one setting:
        if (const auto pos = path.find("%p"); pos != std::string::npos)
        {
            path.replace(pos, 2, std::to_string(::getpid()));
        }
        auto st = std::make_unique<std::ofstream>(path, std::ios::out | std::ios::trunc);
        if (!st->is_open())
        {
            return nullptr;
        }
        // Enough digits for the parts to add up to the total in the file too:
        st->precision(12);
        // Covariances in [x y z yaw pitch roll], upper triangle row by row.
        (*st) << "tim,frame,dt,from_residuals,res_count,vr_vx,vr_vy,vr_vz,vr_wx,vr_wy,vr_wz";
        for (const char* m : {"anchor", "transported", "increment", "total"})
        {
            for (int i = 0; i < 6; i++)
            {
                for (int j = i; j < 6; j++)
                {
                    (*st) << "," << m << "_" << i << j;
                }
            }
        }
        (*st) << "\n";
        return st;
    }();
    return s_stream.get();
}
}  // namespace

bool prediction_split_dump_enabled() { return dump_stream() != nullptr; }

void prediction_split_dump(
    const Parameters& params, const mrpt::Clock::time_point& timestamp, const std::string& frameId,
    const mrpt::poses::CPose3DPDFGaussian& anchor, const mrpt::math::TTwist3D& twist,
    const mrpt::math::CMatrixDouble66& incrementTwistCov, const bool fromResiduals,
    const long residualCount, const std::array<double, 6>& varRate, const double dt,
    const std::optional<Eigen::Matrix3d>& gyroRotation,
    const std::optional<Eigen::Vector3d>& imuTranslation,
    const mrpt::math::CMatrixDouble66&    totalCov)
{
    std::ofstream* st = dump_stream();
    if (!st)
    {
        return;
    }

    // The same extrapolation as the prediction, with one input covariance
    // zeroed at a time (the residual rates already include the random walk):
    const auto transported = extrapolate_pose_pdf(
        params, anchor, twist, mrpt::math::CMatrixDouble66::Zero(), dt, false, gyroRotation,
        imuTranslation);
    const mrpt::poses::CPose3DPDFGaussian zeroCovAnchor(
        anchor.mean, mrpt::math::CMatrixDouble66::Zero());
    const auto increment = extrapolate_pose_pdf(
        params, zeroCovAnchor, twist, incrementTwistCov, dt, !fromResiduals, gyroRotation,
        imuTranslation);

    // The frame, quoted (CSV) with any inner quote doubled:
    std::string frameField = "\"";
    for (const char c : frameId)
    {
        frameField += c;
        if (c == '"')
        {
            frameField += '"';
        }
    }
    frameField += '"';

    // Callers may run concurrently (the asynchronous predictor holds no lock):
    static std::mutex           s_dumpMutex;
    std::lock_guard<std::mutex> lck(s_dumpMutex);

    (*st) << mrpt::format("%.6f", mrpt::Clock::toDouble(timestamp)) << "," << frameField << ","
          << dt << "," << (fromResiduals ? 1 : 0) << "," << residualCount;
    for (const double v : varRate)
    {
        (*st) << "," << v;
    }
    for (const auto* m : {&anchor.cov, &transported.cov, &increment.cov, &totalCov})
    {
        for (int i = 0; i < 6; i++)
        {
            for (int j = i; j < 6; j++)
            {
                (*st) << "," << (*m)(i, j);
            }
        }
    }
    (*st) << "\n";
    st->flush();
}

}  // namespace mola::state_estimation_smoother
