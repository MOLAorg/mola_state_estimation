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
 * @file   Snapshot.h
 * @brief  Immutable read-model of the smoother's latest solution.
 * @author Jose Luis Blanco Claraco
 */
#pragma once

#include <mola_kernel/Georeferencing.h>
#include <mola_kernel/interfaces/NavStateFilter.h>  // NavState
#include <mrpt/containers/bimap.h>
#include <mrpt/core/Clock.h>
#include <mrpt/math/TTwist3D.h>
#include <mrpt/poses/CPose3DPDFGaussian.h>

#include <Eigen/Dense>
#include <array>
#include <cstdint>
#include <map>
#include <optional>
#include <string>

namespace mola::state_estimation_smoother
{
/** How to predict, without a gyroscope, the next pose of an odometry source.
 *  By default, with the twist of the newest keyframe. With
 *  Parameters::predict_twist_from_poses, with that one or with the one of the last
 *  poses of the source, whichever has been closer, apart for the linear and the
 *  angular velocities. */
struct UnaidedPrediction
{
    /// Running prediction errors with the twist of the newest keyframe, see
    /// twist_cov_from_residuals()
    std::array<double, 6> graphVarRate{};
    /// The same with the twist of the poses, if it may be used
    std::optional<std::array<double, 6>> posesVarRate;
    /// Mean time between the poses [s], or 0 not to let the errors grow over gaps
    double meanDt = 0;

    /// A velocity and its errors
    struct Velocity
    {
        mrpt::math::TTwist3D  twist;
        std::array<double, 6> varRate{};
    };

    /// posesTwist: empty if unknown, e.g. after a gap
    [[nodiscard]] Velocity choose(
        const mrpt::math::TTwist3D&                graphTwist,
        const std::optional<mrpt::math::TTwist3D>& posesTwist) const
    {
        Velocity ret{graphTwist, graphVarRate};
        if (!posesTwist || !posesVarRate)
        {
            return ret;
        }
        const auto sum3 = [](const std::array<double, 6>& v, size_t i0)
        { return v[i0] + v[i0 + 1] + v[i0 + 2]; };

        for (const size_t i0 : {0, 3})  // linear, angular
        {
            if (sum3(*posesVarRate, i0) >= sum3(graphVarRate, i0))
            {
                continue;
            }
            for (size_t i = i0; i < i0 + 3; i++)
            {
                ret.twist[static_cast<int>(i)] = (*posesTwist)[static_cast<int>(i)];
                ret.varRate[i]                 = (*posesVarRate)[i];
            }
        }
        return ret;
    }
};

/** Attitude and velocity of the vehicle at an instant, as solved. */
struct MotionState
{
    double          t = 0;  //!< [s]
    Eigen::Matrix3d R_enu_vehicle;  //!< z up
    Eigen::Vector3d velocity;  //!< [m/s], in the vehicle frame
};

/** An immutable snapshot of everything the read side of the smoother needs,
 *  produced once per backend solve and published atomically as a
 *  std::shared_ptr<const Snapshot>.
 *
 *  In synchronous mode it is built at the end of each
 *  process_pending_gtsam_updates() so the getters can read a consistent set of
 *  values; in async mode it is what the FastPredictor and the lock-free getters
 *  read while the backend thread holds stateMutex_ for the next solve.
 */
struct Snapshot
{
    using odometry_frameid_t = uint8_t;

    /// False until the first successful solve, and again after a reset(): a
    /// consumer must treat an invalid snapshot as "not ready", never as stale
    /// certainty.
    bool valid = false;

    /// Newest keyframe stamp and its optimized state (in the reference {map}
    /// frame). This is the anchor the fast predictor extrapolates from.
    mrpt::Clock::time_point anchorStamp;
    NavState                anchor;

    /// Low-pass-filtered twist used instead of anchor.twist to extrapolate, if
    /// that filter is enabled. A query at anchorStamp itself is not an
    /// extrapolation and gets anchor.twist.
    std::optional<mrpt::math::TTwist3D> predictTwist;

    /// Latest estimated T_map_to_odom_i, keyed by numeric odometry frame id,
    /// plus the name<->id mapping so a query by frame name can be resolved.
    /// The covariance is only filled in for sources without a raw pose yet
    /// (the only case FastPredictor reads it); the mean is always valid.
    std::map<odometry_frameid_t, mrpt::poses::CPose3DPDFGaussian> frameTransforms;
    mrpt::containers::bimap<std::string, odometry_frameid_t>      frameNames;

    /// Each odometry source's own last raw pose in its own {odom_i} frame. The
    /// frame-local prediction anchors on this to stay immune to {map}
    /// corrections (see AGENTS.md / estimated_navstate()).
    struct RawSourcePose
    {
        mrpt::Clock::time_point         stamp;
        mrpt::poses::CPose3DPDFGaussian pose;  //!< in {odom_i}
        std::optional<MotionState>      motion;  //!< for accelerometer_propagation only
        /// See update_twist_from_poses()
        std::optional<mrpt::math::TTwist3D> twist;
    };
    std::map<odometry_frameid_t, RawSourcePose> lastRawPoseBySource;

    /// Sources with enough prediction errors: their mean squared error per unit
    /// time squared (see State::prediction_residuals).
    std::map<odometry_frameid_t, std::array<double, 6>> predictionVarRate;
    /// The same sources, for the predictions that no gyroscope covers.
    std::map<odometry_frameid_t, UnaidedPrediction> unaidedPrediction;

    /// See State::last_input_gap_end.
    std::optional<mrpt::Clock::time_point> lastInputGapEnd;

    /// Current georeference (fixed or estimated), if any.
    std::optional<mola::Georeferencing> geoReference;

    /// The geo-reference served by get_geo_reference(): like geoReference, but
    /// with the latest T_enu_to_map estimate even while not "converged". Used
    /// to serve poses in the ENU frame.
    std::optional<mola::Georeferencing> currentGeoReference;

    /// Whether localization has converged (mode-aware, mirrors
    /// has_converged_localization()).
    bool localizationConverged = false;

    /// Whether some source has observed the position of {map} in the solved
    /// estimate (GNSS, or a pose in {map}). Until then, with a fixed
    /// geo-reference, it is only the position of the first odometry frame.
    bool mapPositionObserved = false;
};

}  // namespace mola::state_estimation_smoother
