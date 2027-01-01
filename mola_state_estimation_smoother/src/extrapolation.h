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
 * @file   extrapolation.h
 * @brief  Kinematic short-term extrapolation shared by the backend smoother and
 *         the fast predictor, so both integrate a body twist identically.
 * @author Jose Luis Blanco Claraco
 */
#pragma once

#include <mola_state_estimation_smoother/Parameters.h>
#include <mrpt/core/bits_math.h>  // mrpt::square
#include <mrpt/math/CMatrixFixed.h>
#include <mrpt/math/CVectorFixed.h>
#include <mrpt/math/TTwist3D.h>
#include <mrpt/poses/CPose3D.h>
#include <mrpt/poses/CPose3DPDFGaussian.h>
#include <mrpt/poses/Lie/SE.h>
#include <mrpt/system/datetime.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <optional>

#include "GyroHistory.h"
#include "Snapshot.h"

namespace mola::state_estimation_smoother
{
/** Integrates a constant body-frame twist over `dt` seconds, returning the
 *  relative pose increment T_i_to_j (right-composed onto an anchor: T_j = T_i
 *  (+) delta). Branches on the configured kinematic model so the short-term
 *  extrapolation matches the motion model used to build the inter-keyframe
 *  factors: full SE(3) exp of the 6D body twist for ConstantVelocity; the planar
 *  arc from forward velocity v=vx and yaw rate w=wz for Tricycle, mirroring
 *  mola::factors::FactorTricycleKinematic exactly.
 */
inline mrpt::poses::CPose3D body_twist_delta(
    const Parameters& params, const mrpt::math::TTwist3D& twist, double dt)
{
    switch (params.kinematic_model)
    {
        case KinematicModel::Tricycle:
        {
            constexpr double w_threshold = 1e-4;  // [rad/s], as FactorTricycleKinematic
            const double     v           = twist.vx;
            const double     w           = twist.wz;
            if (std::abs(w) < w_threshold)
            {
                return mrpt::poses::CPose3D(v * dt, .0, .0, .0, .0, .0);
            }
            const double R     = v / w;
            const double theta = w * dt;
            const double dx    = R * std::sin(theta);
            const double dy    = R * (1.0 - std::cos(theta));
            // CPose3D(x, y, z, yaw, pitch, roll); the arc rotates about +z (yaw).
            return mrpt::poses::CPose3D(dx, dy, .0, theta, .0, .0);
        }
        case KinematicModel::ConstantVelocity:
        default:
        {
            mrpt::math::CVectorFixed<double, 6> twistDt;
            twistDt[0] = twist.vx;
            twistDt[1] = twist.vy;
            twistDt[2] = twist.vz;
            twistDt[3] = twist.wx;
            twistDt[4] = twist.wy;
            twistDt[5] = twist.wz;
            twistDt *= dt;
            return mrpt::poses::CPose3D(mrpt::poses::Lie::SE<3>::exp(twistDt));
        }
    }
}

/** Velocity of an odometry source from its own consecutive poses: updates `twist`
 *  (empty: unknown yet) with the constant twist between two of them, low-pass
 *  filtered as that of the newest keyframe. */
inline void update_twist_from_poses(
    const Parameters& params, const mrpt::Clock::time_point& prevStamp,
    const mrpt::poses::CPose3D& prevPose, const mrpt::Clock::time_point& stamp,
    const mrpt::poses::CPose3D& pose, std::optional<mrpt::math::TTwist3D>& twist)
{
    const double dt = mrpt::system::timeDifference(prevStamp, stamp);
    if (dt <= 1e-3 || dt > params.max_time_to_use_velocity_model)
    {
        twist.reset();
        return;
    }
    const auto   v   = mrpt::poses::Lie::SE<3>::log(pose - prevPose);
    const double tau = std::max(1e-3, params.predict_twist_filter_time_const);
    const double alpha =
        (twist && params.predict_twist_filter_enabled) ? 1.0 - std::exp(-dt / tau) : 1.0;
    if (!twist)
    {
        twist.emplace();
    }
    for (int i = 0; i < 6; i++)
    {
        (*twist)[i] += alpha * (v[i] / dt - (*twist)[i]);
    }
}

/** Covariance-aware short-term pose extrapolation: returns the pose PDF of
 *  `anchorPose` (+) Exp(twist*dt) with first-order uncertainty propagation.
 *
 *  Two sources of uncertainty are combined:
 *   - the anchor pose covariance, transported through the composition (handled
 *     exactly by MRPT's CPose3DPDFGaussian::operator+, i.e. the Adjoint term);
 *   - the body-frame increment covariance: the current-velocity uncertainty
 *     `twistCov` carried over the interval (dt^2 * twistCov), plus an
 *     acceleration process-noise term (~ 0.5*a*dt^2 position/attitude drift).
 *
 *  The increment covariance is first built in the body tangent [vx vy vz wx wy
 *  wz] (the ordering of NavState::twist_inv_cov) and then mapped to the
 *  increment's CPose3DPDFGaussian ordering [x y z yaw pitch roll] with
 *  J = d(pose)/d(tangent). To first order at a small increment J reduces to a
 *  coordinate relabeling: identity on translation, and the body angular rates
 *  map to the Euler rates as yaw<-wz, pitch<-wy, roll<-wx. The residual
 *  Jacobian curvature is the higher-order term neglected in this sub-second
 *  regime; swap in the exact SE(3) exp Jacobian if the rotation channel ever
 *  needs it.
 */
inline mrpt::poses::CPose3DPDFGaussian extrapolate_pose_pdf(
    const Parameters& params, const mrpt::poses::CPose3DPDFGaussian& anchorPose,
    const mrpt::math::TTwist3D& twist, const mrpt::math::CMatrixDouble66& twistCov, double dt,
    bool addRandomWalk = true, const std::optional<Eigen::Matrix3d>& gyroRotation = std::nullopt,
    const std::optional<Eigen::Vector3d>& imuTranslation = std::nullopt)
{
    mrpt::poses::CPose3DPDFGaussian deltaPdf;
    deltaPdf.mean = body_twist_delta(params, twist, dt);
    if (gyroRotation)
    {
        // The measured rotation replaces the one of the constant twist:
        deltaPdf.mean.setRotationMatrix(mrpt::math::CMatrixDouble33(*gyroRotation));
    }
    if (imuTranslation)
    {
        // Likewise for the translation:
        deltaPdf.mean.x(imuTranslation->x());
        deltaPdf.mean.y(imuTranslation->y());
        deltaPdf.mean.z(imuTranslation->z());
    }

    mrpt::math::CMatrixDouble66 incrCov = twistCov;
    incrCov *= mrpt::square(dt);

    const double halfDt2 = 0.5 * dt * dt;
    for (int i = 0; i < 3 && addRandomWalk; i++)
    {
        incrCov(i, i) += mrpt::square(params.sigma_random_walk_acceleration_linear * halfDt2);
        incrCov(3 + i, 3 + i) +=
            mrpt::square(params.sigma_random_walk_acceleration_angular * halfDt2);
    }

    // Relabel from the body tangent [vx vy vz wx wy wz] to the pose-covariance
    // ordering [x y z yaw pitch roll] (yaw<-wz, pitch<-wy, roll<-wx). This is a
    // permutation of the angular block, exact at first order.
    constexpr std::array<int, 6> tangentOfPoseParam = {0, 1, 2, 5, 4, 3};
    for (int i = 0; i < 6; i++)
    {
        for (int j = 0; j < 6; j++)
        {
            deltaPdf.cov(i, j) = incrCov(tangentOfPoseParam[i], tangentOfPoseParam[j]);
        }
    }

    return anchorPose + deltaPdf;
}

/** Parameters::imu_propagation: the rotation measured by the gyroscope between
 *  a prediction anchor at t0 and the query at t1 [s], or nothing (disabled, no
 *  history, a backwards extrapolation, or readings not covering the interval).
 *  Only the predicted pose uses it: the returned twist stays the anchor's
 *  (filtered) one, since its consumers want a smooth velocity estimate, not the
 *  raw rate over one interval. With enforce_planar_motion, only its yaw. */
inline std::optional<Eigen::Matrix3d> gyro_rotation_for_prediction(
    const Parameters& params, const GyroHistory* gyro, double t0, double t1)
{
    if (!params.imu_propagation || !gyro)
    {
        return std::nullopt;
    }
    auto R = gyro->rotation_between(t0, t1);
    if (R && params.enforce_planar_motion)
    {
        const double yaw = std::atan2((*R)(1, 0), (*R)(0, 0));
        R                = Eigen::AngleAxisd(yaw, Eigen::Vector3d::UnitZ()).toRotationMatrix();
    }
    return R;
}

/** Parameters::accelerometer_propagation: the translation measured by the IMU
 *  between a prediction anchor at t0 and the query at t1 [s], in the vehicle
 *  frame at t0, or nothing (disabled, not over accelerometer_propagation_min_time,
 *  no motion state, or readings not covering the interval). `state` is that of the
 *  keyframe closest to the anchor: it is carried to t0 with the same readings. */
inline std::optional<Eigen::Vector3d> imu_translation_for_prediction(
    const Parameters& params, const GyroHistory* imu, const std::optional<MotionState>& state,
    double t0, double t1)
{
    if (!params.accelerometer_propagation || !imu || !state ||
        t1 - t0 <= params.accelerometer_propagation_min_time)
    {
        return std::nullopt;
    }
    const auto d = imu->increment_between(t0, t1);
    if (!d)
    {
        return std::nullopt;
    }
    const Eigen::Vector3d g(0, 0, -params.imu_preintegration.gravity);
    Eigen::Matrix3d       R = state->R_enu_vehicle;
    Eigen::Vector3d       v = R * state->velocity;
    if (state->t != t0)
    {
        const auto c = imu->increment_between(std::min(state->t, t0), std::max(state->t, t0));
        if (!c)
        {
            return std::nullopt;
        }
        if (state->t < t0)
        {
            v += g * (t0 - state->t) + R * c->v;
            R = R * c->R;
        }
        else
        {
            R = R * c->R.transpose();
            v -= g * (state->t - t0) + R * c->v;
        }
    }
    const double dt = t1 - t0;
    return Eigen::Vector3d(R.transpose() * (v * dt + 0.5 * g * dt * dt) + d->p);
}

/** The longest |dt| [s] a prediction may extrapolate from its anchor:
 *  max_time_to_use_velocity_model, or imu_propagation_max_time if larger when
 *  the gyroscope readings cover the interval (gyroCovers: the rotation from
 *  gyro_rotation_for_prediction() over it, which the prediction then uses). */
inline double prediction_max_time(const Parameters& params, bool gyroCovers)
{
    return gyroCovers
               ? std::max(params.max_time_to_use_velocity_model, params.imu_propagation_max_time)
               : params.max_time_to_use_velocity_model;
}

/// Prediction errors an odometry source must have accumulated before they set
/// the covariance of predictions in its frame.
constexpr size_t MIN_PREDICTION_RESIDUALS = 10;

/// A query this close [s] to a keyframe's stamp is at that keyframe, not an
/// extrapolation from it.
constexpr double SAME_STAMP_TOLERANCE = 1e-6;

/// Floor of the running prediction-error rate [(m/s)^2 or (rad/s)^2] under the
/// cap on new errors, so a rate that starts at exactly zero can still grow.
constexpr double MIN_PREDICTION_VAR_RATE = 1e-6;

/** Twist covariance (diagonal, twist order) of a prediction in an odometry
 *  source's own frame, from the running mean of its squared prediction errors
 *  per unit time squared. Already includes the effect of accelerations, so the
 *  random-walk term of extrapolate_pose_pdf() must not be added on top. */
inline mrpt::math::CMatrixDouble66 twist_cov_from_residuals(const std::array<double, 6>& varRate)
{
    mrpt::math::CMatrixDouble66 cov;
    cov.setZero();
    for (int i = 0; i < 6; i++)
    {
        cov(i, i) = varRate[static_cast<size_t>(i)];
    }
    return cov;
}

/** The running prediction errors of a source (see twist_cov_from_residuals()),
 *  for a prediction that no gyroscope covers, `dt` seconds ahead: under an
 *  acceleration, the error of a constant twist grows with the time, e.g. after
 *  missing scans. `meanDt` is the time between poses of those errors (0: unknown,
 *  nothing changes). */
inline std::array<double, 6> var_rate_over_gap(
    std::array<double, 6> varRate, const double dt, const double meanDt)
{
    if (meanDt > 0 && dt > meanDt)
    {
        for (auto& v : varRate)
        {
            v *= mrpt::square(dt / meanDt);
        }
    }
    return varRate;
}

/** See UnaidedPrediction. The two first arguments are the running prediction
 *  errors with the twist of the newest keyframe and with that of the poses. */
inline UnaidedPrediction unaided_prediction(
    const std::array<double, 6>& graphTwistVar, const std::array<double, 6>& posesTwistVar,
    const double meanDt, const Parameters& params)
{
    return params.predict_twist_from_poses ? UnaidedPrediction(graphTwistVar, posesTwistVar, meanDt)
                                           : UnaidedPrediction(graphTwistVar);
}

/** Twist covariance of a frame-local prediction from the source's prediction
 *  errors (see twist_cov_from_residuals()). Past errors understate it while the
 *  sliding window holds a gap in every input longer than
 *  max_time_to_use_velocity_model, since no data observed the velocity over the
 *  gap: until the gap leaves the window, each twist variance is raised to the
 *  graph's own marginal one for the anchor. */
inline mrpt::math::CMatrixDouble66 prediction_twist_cov_from_residuals(
    const Parameters& p, const std::array<double, 6>& varRate,
    const mrpt::math::CMatrixDouble66&            anchorTwistCov,
    const std::optional<mrpt::Clock::time_point>& lastInputGapEnd,
    const mrpt::Clock::time_point&                anchorStamp)
{
    auto cov = twist_cov_from_residuals(varRate);
    if (lastInputGapEnd.has_value() &&
        mrpt::system::timeDifference(*lastInputGapEnd, anchorStamp) <= p.sliding_window_length)
    {
        for (int i = 0; i < 6; i++)
        {
            cov(i, i) = std::max(cov(i, i), anchorTwistCov(i, i));
        }
    }
    return cov;
}

/** Adds the flat, dt-independent floor of sigma_relative_pose_{linear,angular}
 *  to a pose PDF's covariance, in place. A no-op when both are 0, which is the
 *  shipped default.
 *
 *  Call this as the LAST step of every path that returns a pose to a caller,
 *  i.e. AFTER any frame conversion. The floor is a statement about the pose the
 *  caller asked for, and SE(3) composition mixes the angular block into the
 *  translation one through the lever arm -- so a floor applied before a frame
 *  change is not a floor in the frame that comes out of it.
 *
 *  Isotropic within each block, so it does not depend on whether the consumer
 *  reads the rotation entries in Euler or Lie-tangent order: adding the same
 *  variance to all three commutes with any permutation of them.
 */
inline void apply_pose_sigma_floor(const Parameters& params, mrpt::poses::CPose3DPDFGaussian& pdf)
{
    if (params.sigma_relative_pose_linear > 0)
    {
        const double var = mrpt::square(params.sigma_relative_pose_linear);
        for (int i = 0; i < 3; i++)
        {
            pdf.cov(i, i) += var;
        }
    }
    if (params.sigma_relative_pose_angular > 0)
    {
        const double var = mrpt::square(params.sigma_relative_pose_angular);
        for (int i = 3; i < 6; i++)
        {
            pdf.cov(i, i) += var;
        }
    }
}

}  // namespace mola::state_estimation_smoother
