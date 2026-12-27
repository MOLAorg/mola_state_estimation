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
 * @file   prediction_split_dump.h
 * @brief  Optional dump of the covariance split of frame-local predictions.
 * @author Jose Luis Blanco Claraco
 */
#pragma once

#include <mola_state_estimation_smoother/Parameters.h>
#include <mrpt/core/Clock.h>
#include <mrpt/math/CMatrixFixed.h>
#include <mrpt/math/TTwist3D.h>
#include <mrpt/poses/CPose3DPDFGaussian.h>

#include <Eigen/Core>
#include <array>
#include <optional>
#include <string>

namespace mola::state_estimation_smoother
{
/** Debug instrumentation, enabled by MOLA_NAVSTATE_PRED_SPLIT_DUMP=<file> ("%p" in
 *  it is replaced by the process id). Returns whether the dump is enabled. */
bool prediction_split_dump_enabled();

/** Writes one row for a frame-local prediction (the one served in an odometry
 *  source's own frame): its covariance split into the anchor's covariance carried
 *  through the extrapolation (for a LiDAR odometry source, its registration
 *  covariance) and the covariance of the extrapolated increment. The same
 *  extrapolation is evaluated twice, with one of its two input covariances zeroed
 *  at a time; both enter linearly, so the parts add up to `totalCov`, the total
 *  before the optional flat floor. `residualCount` < 0 means not known. Columns
 *  are documented in the header line of the file. */
void prediction_split_dump(
    const Parameters& params, const mrpt::Clock::time_point& timestamp, const std::string& frameId,
    const mrpt::poses::CPose3DPDFGaussian& anchor, const mrpt::math::TTwist3D& twist,
    const mrpt::math::CMatrixDouble66& incrementTwistCov, bool fromResiduals, long residualCount,
    const std::array<double, 6>& varRate, double dt,
    const std::optional<Eigen::Matrix3d>& gyroRotation,
    const std::optional<Eigen::Vector3d>& imuTranslation,
    const mrpt::math::CMatrixDouble66&    totalCov);

}  // namespace mola::state_estimation_smoother
