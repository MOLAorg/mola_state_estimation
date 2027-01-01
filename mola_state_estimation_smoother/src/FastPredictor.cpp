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
 * @file   FastPredictor.cpp
 * @brief  Lock-free, sub-ms pose predictor anchored on the latest backend
 *         snapshot.
 * @author Jose Luis Blanco Claraco
 */

#include "FastPredictor.h"

#include <mrpt/core/bits_math.h>  // mrpt::square
#include <mrpt/poses/CPose3DPDFGaussian.h>
#include <mrpt/poses/CPose3DPDFGaussianInf.h>
#include <mrpt/system/datetime.h>  // timeDifference

#include <cmath>

#include "extrapolation.h"
#include "prediction_split_dump.h"

namespace mola::state_estimation_smoother
{

void FastPredictor::set_snapshot(std::shared_ptr<const Snapshot> snap)
{
    std::lock_guard<std::mutex> lck(mtx_);
    snapshot_ = std::move(snap);
}

std::shared_ptr<const Snapshot> FastPredictor::snapshot() const
{
    std::lock_guard<std::mutex> lck(mtx_);
    return snapshot_;
}

void FastPredictor::note_observation_stamp(const mrpt::Clock::time_point& obsStamp)
{
    std::lock_guard<std::mutex> lck(mtx_);
    // Keep the freshest observation stamp (inputs are usually monotonic), so a
    // late arrival never drags the published stamp backwards.
    if (!lastObsStamp_ || mrpt::system::timeDifference(*lastObsStamp_, obsStamp) > 0)
    {
        lastObsStamp_     = obsStamp;
        lastObsWallclock_ = mrpt::Clock::now();
    }
}

void FastPredictor::forget_raw_pose(
    const std::string& frame_id, const mrpt::Clock::time_point& stamp)
{
    std::lock_guard<std::mutex> lck(mtx_);

    const auto it = newestRawPose_.find(frame_id);
    if (it != newestRawPose_.end() && it->second.stamp == stamp)
    {
        newestRawPose_.erase(it);
    }
}

void FastPredictor::note_raw_pose(
    const std::string& frame_id, const mrpt::Clock::time_point& stamp,
    const mrpt::poses::CPose3D& pose, const Parameters& params)
{
    std::lock_guard<std::mutex> lck(mtx_);

    const auto it = newestRawPose_.find(frame_id);
    if (it == newestRawPose_.end())
    {
        newestRawPose_[frame_id] = {stamp, pose, std::nullopt};
        return;
    }
    auto& last = it->second;
    if (mrpt::system::timeDifference(last.stamp, stamp) <= 0)
    {
        return;
    }
    update_twist_from_poses(params, last.stamp, last.pose, stamp, pose, last.twist);
    last.stamp = stamp;
    last.pose  = pose;
}

std::optional<mrpt::Clock::time_point> FastPredictor::get_current_extrapolated_stamp() const
{
    std::lock_guard<std::mutex> lck(mtx_);
    if (!lastObsStamp_)
    {
        return std::nullopt;
    }
    return mrpt::Clock::fromDouble(
        (mrpt::Clock::nowDouble() - mrpt::Clock::toDouble(lastObsWallclock_)) +
        mrpt::Clock::toDouble(*lastObsStamp_));
}

void FastPredictor::clear()
{
    std::lock_guard<std::mutex> lck(mtx_);
    snapshot_.reset();
    newestRawPose_.clear();
    lastObsStamp_.reset();
}

std::optional<NavState> FastPredictor::predict(
    const mrpt::Clock::time_point& t_query, const std::string& frame_id, const Parameters& params,
    mrpt::Clock::time_point* anchorStampOut) const
{
    std::shared_ptr<const Snapshot> snap;
    std::optional<StampedPose>      newestRaw;
    {
        std::lock_guard<std::mutex> lck(mtx_);
        snap = snapshot_;
        if (const auto it = newestRawPose_.find(frame_id); it != newestRawPose_.end())
        {
            newestRaw = it->second;
        }
    }
    if (!snap || !snap->valid)
    {
        return std::nullopt;
    }
    if (anchorStampOut)
    {
        *anchorStampOut = snap->anchorStamp;
    }

    // dt from the anchor (newest solved keyframe) to the requested time.
    const double dt = mrpt::system::timeDifference(snap->anchorStamp, t_query);
    // The gyroscope rotation over it, read once: it decides the limit and
    // rotates the extrapolations from the anchor.
    const auto gyroRAnchor = gyro_rotation_for_prediction(
        params, gyro_.get(), mrpt::Clock::toDouble(snap->anchorStamp),
        mrpt::Clock::toDouble(t_query));
    if (std::abs(dt) > prediction_max_time(params, gyroRAnchor.has_value()))
    {
        return std::nullopt;
    }

    // Start from the anchor state and grow the twist uncertainty by the
    // random-walk model over the extrapolation interval (mirrors the
    // synchronous estimated_navstate()).
    NavState ret = snap->anchor;

    // The filtered twist is for extrapolating; at the anchor's own stamp, the
    // anchor's twist is the estimate.
    if (snap->predictTwist.has_value() && std::abs(dt) > SAME_STAMP_TOLERANCE)
    {
        ret.twist = *snap->predictTwist;
    }

    // The covariance propagation below (matrix inversions, information-form
    // conversions and Gaussian pose composition) can throw on a non
    // positive-definite covariance; estimated_navstate() delegates here directly
    // in async mode, so absorb it and report "not ready yet" instead of letting
    // it terminate the caller's thread.
    try
    {
        // Anchor twist covariance (before random-walk growth), reused as the
        // current-velocity uncertainty of the pose increment below.
        const mrpt::math::CMatrixDouble66 anchorTwistCov = snap->anchor.twist_inv_cov.inverse_LLt();
        {
            auto twist_cov = anchorTwistCov;
            for (int i = 0; i < 3; i++)
            {
                twist_cov(0 + i, 0 + i) +=
                    mrpt::square(params.sigma_random_walk_acceleration_linear * dt);
                twist_cov(3 + i, 3 + i) +=
                    mrpt::square(params.sigma_random_walk_acceleration_angular * dt);
            }
            ret.twist_inv_cov = twist_cov.inverse_LLt();
        }

        // Reference ({map}) frame: extrapolate the anchor pose forward,
        // propagating covariance.
        if (frame_id == params.reference_frame_name)
        {
            mrpt::poses::CPose3DPDFGaussian anchorPose;
            anchorPose.copyFrom(ret.pose);
            const auto& gyroR  = gyroRAnchor;
            auto        mapPdf = extrapolate_pose_pdf(
                       params, anchorPose, ret.twist, anchorTwistCov, dt, true, gyroR);
            apply_pose_sigma_floor(params, mapPdf);
            ret.pose.copyFrom(mapPdf);
            return ret;
        }

        // ENU frame: the {map} prediction through the current T_enu_to_map.
        if (frame_id == params.enu_frame_name)
        {
            if (!snap->currentGeoReference ||
                (!params.estimate_geo_reference && !snap->mapPositionObserved))
            {
                return std::nullopt;  // not geo-referenced (yet)
            }
            mrpt::poses::CPose3DPDFGaussian anchorPose;
            anchorPose.copyFrom(ret.pose);
            const auto& gyroR  = gyroRAnchor;
            const auto  mapPdf = extrapolate_pose_pdf(
                 params, anchorPose, ret.twist, anchorTwistCov, dt, true, gyroR);
            auto enuPdf = snap->currentGeoReference->T_enu_to_map + mapPdf;
            apply_pose_sigma_floor(params, enuPdf);
            ret.pose.copyFrom(enuPdf);
            return ret;
        }

        // Odometry frame {odom_i}: resolve its numeric id.
        const auto& str2id = snap->frameNames.getDirectMap();
        const auto  itName = str2id.find(frame_id);
        if (itName == str2id.end())
        {
            return std::nullopt;
        }
        const auto requestedFrameIdx = itName->second;

        // Frame-local prediction: anchor on the source's OWN last raw pose in
        // {odom_i} and extrapolate by the body-twist increment, so the prediction
        // stays immune to {map} corrections (geo-ref / loop closure / per-solve
        // jitter). Falls back to the global conversion before the first raw pose.
        const auto itRaw = snap->lastRawPoseBySource.find(requestedFrameIdx);
        if (itRaw == snap->lastRawPoseBySource.end())
        {
            const auto itFrame = snap->frameTransforms.find(requestedFrameIdx);
            if (itFrame == snap->frameTransforms.end())
            {
                return std::nullopt;
            }
            mrpt::poses::CPose3DPDFGaussian anchorPose;
            anchorPose.copyFrom(ret.pose);
            const auto& gyroR   = gyroRAnchor;
            const auto  mapPred = extrapolate_pose_pdf(
                 params, anchorPose, ret.twist, anchorTwistCov, dt, true, gyroR);
            // Transform the {map}-frame prediction into {odom_i}: pred (-) T_frame_wrt_map.
            // The floor goes on AFTER the conversion, for the same reason as in
            // the synchronous path: it is a statement about the frame the caller
            // asked for.
            auto framePdf = mapPred - itFrame->second;
            apply_pose_sigma_floor(params, framePdf);
            ret.pose.copyFrom(framePdf);
            return ret;
        }

        auto rawAnchor = itRaw->second;
        // The gyroscope rotation since that pose, read once for the limit and the
        // extrapolation.
        const auto gyroR = gyro_rotation_for_prediction(
            params, gyro_.get(), mrpt::Clock::toDouble(rawAnchor.stamp),
            mrpt::Clock::toDouble(t_query));
        // Without it, start from the newest pose of the source, also if the
        // backend has not solved with it yet (with the covariance of the last one
        // it knows: only the increments matter in that frame).
        UnaidedPrediction unaided;
        if (const auto it = snap->unaidedPrediction.find(itRaw->first);
            it != snap->unaidedPrediction.end())
        {
            unaided = it->second;
        }
        if (params.predict_twist_from_poses && !gyroR && newestRaw &&
            mrpt::system::timeDifference(rawAnchor.stamp, newestRaw->stamp) >= 0 &&
            mrpt::system::timeDifference(newestRaw->stamp, t_query) >= 0)
        {
            rawAnchor.stamp     = newestRaw->stamp;
            rawAnchor.pose.mean = newestRaw->pose;
            rawAnchor.motion.reset();
            rawAnchor.twist = newestRaw->twist;
        }
        const double dtPred = mrpt::system::timeDifference(rawAnchor.stamp, t_query);
        // At the pose itself, the velocity is that of the graph:
        const auto velocity = unaided.choose(
            ret.twist, dtPred > SAME_STAMP_TOLERANCE ? rawAnchor.twist : std::nullopt);
        if (!gyroR)
        {
            ret.twist = velocity.twist;
        }
        if (std::abs(dtPred) > prediction_max_time(params, gyroR.has_value()))
        {
            return std::nullopt;
        }
        const auto imuTranslation = imu_translation_for_prediction(
            params, gyroR ? gyro_.get() : nullptr, rawAnchor.motion,
            mrpt::Clock::toDouble(rawAnchor.stamp), mrpt::Clock::toDouble(t_query));
        mrpt::poses::CPose3DPDFGaussian rawPdf;
        const auto                      itRes = snap->predictionVarRate.find(itRaw->first);
        const bool                      fromResiduals =
            params.predict_covariance_from_residuals && itRes != snap->predictionVarRate.end();
        std::array<double, 6> varRate{};
        if (itRes != snap->predictionVarRate.end())
        {
            varRate =
                gyroR ? itRes->second : var_rate_over_gap(velocity.varRate, dtPred, unaided.meanDt);
        }
        if (fromResiduals)
        {
            rawPdf = extrapolate_pose_pdf(
                params, rawAnchor.pose, ret.twist,
                prediction_twist_cov_from_residuals(
                    params, varRate, anchorTwistCov, snap->lastInputGapEnd, rawAnchor.stamp),
                dtPred, false /* no random walk: in the residuals already */, gyroR,
                imuTranslation);
        }
        else
        {
            rawPdf = extrapolate_pose_pdf(
                params, rawAnchor.pose, ret.twist, anchorTwistCov, dtPred, true, gyroR,
                imuTranslation);
        }
        if (prediction_split_dump_enabled())
        {
            // Same snapshot and inputs as the prediction; the snapshot keeps the
            // residual rates but not their count.
            prediction_split_dump(
                params, t_query, frame_id, rawAnchor.pose, ret.twist,
                fromResiduals
                    ? prediction_twist_cov_from_residuals(
                          params, varRate, anchorTwistCov, snap->lastInputGapEnd, rawAnchor.stamp)
                    : anchorTwistCov,
                fromResiduals, -1, varRate, dtPred, gyroR, imuTranslation, rawPdf.cov);
        }
        apply_pose_sigma_floor(params, rawPdf);
        ret.pose.copyFrom(rawPdf);

        return ret;
    }
    catch (const std::exception&)
    {
        // Under-constrained covariance: report "not ready yet".
        return std::nullopt;
    }
}

}  // namespace mola::state_estimation_smoother
