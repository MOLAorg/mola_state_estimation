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
 * @file   mrpt_gtsam_compat.h
 * @brief  SE(3) pose covariance conversions between MRPT and GTSAM, exact to
 *         first order (aliases of the mrpt::gtsam_wrappers ones).
 * @author Jose Luis Blanco Claraco
 * @date   Nov 2026
 */
#pragma once

#include <mrpt/poses/gtsam_wrappers.h>

namespace mola::gtsam_compat
{
using mrpt::gtsam_wrappers::to_gtsam_se3_cov6;
using mrpt::gtsam_wrappers::to_mrpt_se3_pdf;
}  // namespace mola::gtsam_compat
