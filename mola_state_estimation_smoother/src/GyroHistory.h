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
 * @file   GyroHistory.h
 * @brief  Recent gyroscope readings, to predict the attitude change since a
 *         prediction anchor (Parameters::imu_propagation).
 * @author Jose Luis Blanco Claraco
 */
#pragma once

#include <Eigen/Dense>
#include <cmath>
#include <deque>
#include <mutex>
#include <optional>
#include <regex>
#include <string>
#include <utility>

namespace mola::state_estimation_smoother
{
/** What the readings of an IMU integrate to over an interval, in the vehicle
 *  frame at its start. The velocity and position increments are those of the
 *  specific force, i.e. without gravity nor the initial velocity. */
struct ImuIncrement
{
    Eigen::Matrix3d R = Eigen::Matrix3d::Identity();
    Eigen::Vector3d v = Eigen::Vector3d::Zero();
    Eigen::Vector3d p = Eigen::Vector3d::Zero();
};

/** Recent readings of one IMU, in the vehicle frame: the angular velocity and,
 *  if there is an accelerometer, the specific force.
 *
 *  A prediction extrapolates its anchor pose (a solved keyframe, or a front
 *  end's last raw pose) to the query time. The rotation part of that increment
 *  is the integral of these readings, minus the gyroscope bias estimate, where
 *  they cover the interval; a constant angular velocity cannot follow a turn
 *  that reverses within it (e.g. a hand-held sensor swinging).
 *
 *  Thread-safe: written by fuse_imu() as readings arrive (before the async
 *  backend sees them) and read by both prediction paths.
 */
class GyroHistory
{
   public:
    /// Largest gap [s] between readings (or between a reading and an end of
    /// the interval) that the integration bridges.
    static constexpr double MAX_GAP = 0.05;

    /// A specific force over this [m/s^2], or not finite, is a broken sample, not
    /// a shock.
    static constexpr double MAX_SPECIFIC_FORCE = 50 * 9.81;

    explicit GyroHistory(double keepSeconds) : keepSeconds_(keepSeconds) {}

    /// How long [s] readings are kept, counted back from the newest one.
    void set_keep_seconds(double keepSeconds)
    {
        std::lock_guard<std::mutex> lck(mtx_);
        keepSeconds_ = keepSeconds;
    }

    /// Only readings whose sensor label matches this are used (default: any).
    void set_label_regex(const std::string& re)
    {
        std::lock_guard<std::mutex> lck(mtx_);
        labelRe_.emplace(re);
    }

    /** Adds one reading (time [s], angular velocity [rad/s] and, if known,
     *  specific force [sensor units], both in the vehicle frame). Only the
     *  first matching label seen is used; readings not newer than the last one,
     *  or whose angular velocity is not finite, are ignored (the latter leave a
     *  gap, bridged up to MAX_GAP like any other). */
    void add(
        const std::string& label, double t, const Eigen::Vector3d& w,
        const std::optional<Eigen::Vector3d>& f = std::nullopt)
    {
        std::lock_guard<std::mutex> lck(mtx_);
        if (!w.allFinite() || !std::isfinite(t) ||
            (labelRe_ && !std::regex_match(label, *labelRe_)))
        {
            return;
        }
        if (label_.empty())
        {
            label_ = label;
        }
        if (label != label_ || (!readings_.empty() && t <= readings_.back().t))
        {
            return;
        }
        readings_.push_back({t, w, f});
        while (!readings_.empty() && readings_.front().t < t - keepSeconds_)
        {
            readings_.pop_front();
        }
    }

    /// The sensor label in use (empty before the first matching reading).
    [[nodiscard]] std::string label() const
    {
        std::lock_guard<std::mutex> lck(mtx_);
        return label_;
    }

    /// Sets the gyroscope bias [rad/s] (vehicle frame) subtracted from the readings.
    void set_bias(const Eigen::Vector3d& b)
    {
        std::lock_guard<std::mutex> lck(mtx_);
        bias_ = b;
    }

    /// Sets the accelerometer bias [m/s^2] and position [m], both in the vehicle
    /// frame, and the units of its readings [m/s^2]. Zero units: not known, and
    /// increment_between() gives nothing.
    void set_accelerometer(
        const Eigen::Vector3d& bias, const Eigen::Vector3d& position, double units)
    {
        std::lock_guard<std::mutex> lck(mtx_);
        accBias_     = bias;
        accPosition_ = position;
        accUnits_    = units;
    }

    /// Forgets the readings and the biases.
    void clear()
    {
        std::lock_guard<std::mutex> lck(mtx_);
        readings_.clear();
        label_.clear();
        bias_.setZero();
        accUnits_ = 0;
    }

    /** The vehicle rotation from t0 to t1 [s] (R_{t0,t1}, in the frame at t0),
     *  or nothing if t1 <= t0 or the readings do not cover the interval. A
     *  reading inside the interval holds from the previous one's stamp (or t0)
     *  to its own. After the last reading inside, or over an interval with
     *  none inside, the newest reading not after that point holds up to t1: a
     *  reading stamped after t1 is never used, so the result does not depend
     *  on whether it has been received yet. */
    [[nodiscard]] std::optional<Eigen::Matrix3d> rotation_between(double t0, double t1) const
    {
        std::lock_guard<std::mutex> lck(mtx_);

        Eigen::Matrix3d R  = Eigen::Matrix3d::Identity();
        const bool      ok = for_each_step_locked(
                 t0, t1,
                 [&](const Reading& r, double dt)
                 {
                R = R * rotation_locked(r, dt);
                return true;
            });
        return ok ? std::optional<Eigen::Matrix3d>(R) : std::nullopt;
    }

    /** As rotation_between(), with the velocity and position increments of the
     *  vehicle. Nothing, too, if a reading has no specific force, if the first one
     *  is broken, or several in a row are for over MAX_GAP, or before
     *  set_accelerometer(). */
    [[nodiscard]] std::optional<ImuIncrement> increment_between(double t0, double t1) const
    {
        std::lock_guard<std::mutex> lck(mtx_);

        // Of the point where the sensor is, first:
        ImuIncrement                   d;
        std::optional<Eigen::Vector3d> f;
        double                         brokenTime = 0;
        std::optional<Eigen::Vector3d> w0;
        Eigen::Vector3d                w1;
        const bool                     ok = for_each_step_locked(
                                t0, t1,
                                [&](const Reading& r, double dt)
                                {
                if (!r.f || accUnits_ <= 0)
                {
                    return false;
                }
                if (r.f->allFinite() && accUnits_ * r.f->norm() <= MAX_SPECIFIC_FORCE)
                {
                    f          = r.f;
                    brokenTime = 0;
                }
                else
                {
                    brokenTime += dt;  // the last good one holds, for a while
                }
                if (!f || brokenTime > MAX_GAP)
                {
                    return false;
                }
                w1 = r.w - bias_;
                if (!w0)
                {
                    w0 = w1;
                }
                const Eigen::Vector3d a =
                    d.R * rotation_locked(r, 0.5 * dt) * (accUnits_ * *f - accBias_);
                d.p += d.v * dt + 0.5 * a * dt * dt;
                d.v += a * dt;
                d.R = d.R * rotation_locked(r, dt);
                return true;
            });
        if (!ok)
        {
            return std::nullopt;
        }
        // Then, of the vehicle origin, which moves around that point:
        const Eigen::Vector3d v0 = w0->cross(accPosition_);
        d.p += v0 * (t1 - t0) - (d.R * accPosition_ - accPosition_);
        d.v += v0 - d.R * w1.cross(accPosition_);
        return d;
    }

   private:
    struct Reading
    {
        double                         t = 0;  //!< [s]
        Eigen::Vector3d                w;
        std::optional<Eigen::Vector3d> f;
    };

    /// The rotation of a reading held for dt [s].
    [[nodiscard]] Eigen::Matrix3d rotation_locked(const Reading& r, double dt) const
    {
        const Eigen::Vector3d phi   = (r.w - bias_) * dt;
        const double          angle = phi.norm();
        if (angle <= 0)
        {
            return Eigen::Matrix3d::Identity();
        }
        return Eigen::AngleAxisd(angle, phi / angle).toRotationMatrix();
    }

    /** Calls step(reading, dt) for each reading over [t0, t1], held as said in
     *  rotation_between(). \return false if t1 <= t0, if the readings do not
     *  cover the interval, or as soon as step() does. */
    template <class STEP>
    [[nodiscard]] bool for_each_step_locked(double t0, double t1, const STEP& step) const
    {
        if (t1 <= t0)
        {
            return false;
        }

        // First reading after t0, and the end of the ones not after t1:
        auto itBegin = readings_.begin();
        while (itBegin != readings_.end() && itBegin->t <= t0)
        {
            ++itBegin;
        }
        auto itEnd = itBegin;
        while (itEnd != readings_.end() && itEnd->t <= t1)
        {
            ++itEnd;
        }

        if (itBegin == itEnd)
        {
            // No reading inside the interval: hold the newest one before it.
            return itBegin != readings_.begin() && t1 - std::prev(itBegin)->t <= MAX_GAP &&
                   step(*std::prev(itBegin), t1 - t0);
        }
        if (itBegin->t - t0 > MAX_GAP || t1 - std::prev(itEnd)->t > MAX_GAP)
        {
            return false;
        }
        double tPrev = t0;
        for (auto it = itBegin; it != itEnd; ++it)
        {
            if (it->t - tPrev > MAX_GAP || !step(*it, it->t - tPrev))
            {
                return false;
            }
            tPrev = it->t;
        }
        return t1 <= tPrev || step(*std::prev(itEnd), t1 - tPrev);
    }

    double                    keepSeconds_;
    mutable std::mutex        mtx_;
    std::optional<std::regex> labelRe_;
    std::string               label_;
    std::deque<Reading>       readings_;  //!< oldest first
    Eigen::Vector3d           bias_        = Eigen::Vector3d::Zero();
    Eigen::Vector3d           accBias_     = Eigen::Vector3d::Zero();
    Eigen::Vector3d           accPosition_ = Eigen::Vector3d::Zero();
    double                    accUnits_    = 0;  //!< [m/s^2]
};

}  // namespace mola::state_estimation_smoother
