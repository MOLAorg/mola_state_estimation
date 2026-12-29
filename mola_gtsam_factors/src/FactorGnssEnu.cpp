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

#include <gtsam/slam/expressions.h>
#include <mola_gtsam_factors/FactorGnssEnu.h>

namespace mola::factors
{

FactorGnssEnu::FactorGnssEnu() = default;

gtsam::Expression<gtsam::Point3> FactorGnssEnu::expression(
    const std::array<gtsam::Key, NARY_EXPRESSION_SIZE>& keys) const
{
    const gtsam::Pose3_ Pi(keys[0]);

    return {gtsam::transformFrom(Pi, gtsam::Point3_(sensorOnVehicle_))};
}

}  // namespace mola::factors