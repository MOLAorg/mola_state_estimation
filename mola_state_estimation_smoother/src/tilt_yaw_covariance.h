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
 * @file   tilt_yaw_covariance.h
 * @brief  Rotational covariance with separate tilt and yaw variances.
 * @author Jose Luis Blanco Claraco
 */
#pragma once

#include <Eigen/Dense>

namespace mola::state_estimation_smoother
{
/** Covariance of a small rotation given in the tangent space of a body frame
 *  (i.e. a right perturbation of its attitude), with variance `varYaw` about
 *  the vertical and `varTilt` about the two horizontal axes.
 *
 *  `R_world_body` is the attitude of the body in a gravity-aligned frame (+z
 *  up). The vertical seen from the body is `R_world_body^T * z`, i.e. the
 *  third row of the matrix, so the covariance is
 *  `varTilt * I + (varYaw - varTilt) * up * up^T`.
 */
inline Eigen::Matrix3d tilt_yaw_covariance(
    const Eigen::Matrix3d& R_world_body, double varTilt, double varYaw)
{
    const Eigen::Vector3d up = R_world_body.row(2).transpose();
    return varTilt * Eigen::Matrix3d::Identity() + (varYaw - varTilt) * up * up.transpose();
}

}  // namespace mola::state_estimation_smoother
