/*               _
 _ __ ___   ___ | | __ _
| '_ ` _ \ / _ \| |/ _` | Modular Optimization framework for
| | | | | | (_) | | (_| | Localization and mApping (MOLA)
|_| |_| |_|\___/|_|\__,_| https://github.com/MOLAorg/mola

 Copyright (C) 2018-2026 Jose Luis Blanco, University of Almeria,
                         and individual contributors.
 SPDX-License-Identifier: GPL-3.0
 See LICENSE for full license information.
*/

/**
 * @file   test-gnss-after-imu-gap.cpp
 * @brief  A gap in the IMU leaves the velocity after it unobserved until new
 *         poses arrive. A GNSS fix a few ms away from the first of them must
 *         not set that velocity: predictions after the gap must stay as good
 *         as without GNSS. GNSS must still be used where it is needed: with no
 *         pose source, once the pose source is lost, or if the IMU never comes
 *         back.
 * @author Jose Luis Blanco Claraco
 */

#include <mola_state_estimation_smoother/StateEstimationSmoother.h>
#include <mrpt/core/get_env.h>
#include <mrpt/math/CQuaternion.h>
#include <mrpt/obs/CObservationGPS.h>
#include <mrpt/obs/CObservationIMU.h>
#include <mrpt/poses/CPose3D.h>
#include <mrpt/poses/CPose3DPDFGaussian.h>
#include <mrpt/topography/conversions.h>

#include <algorithm>
#include <cmath>
#include <deque>
#include <iostream>
#include <limits>
#include <string>

namespace
{
const bool VERBOSE = mrpt::get_env<bool>("VERBOSE", false);

constexpr double IMU_PERIOD      = 0.01;  // [s]
constexpr double POSE_PERIOD     = 0.1;  // [s]
constexpr double POSE_LATENCY    = 0.3;  // of the registration of a scan [s]
constexpr double GNSS_PERIOD     = 1.0;  // [s]
constexpr double GNSS_LATENCY    = 0.12;  // [s]
constexpr double GNSS_AFTER_SCAN = 0.012;  // stamp of a fix since that of a scan [s]
constexpr double POSE_SIGMA      = 0.02;  // [m]
constexpr double GNSS_SIGMA      = 0.03;  // [m]
constexpr double HEADING_DEG     = 30.0;  // azimuth of {map}
constexpr double G               = 9.81;  // [m/s^2]
constexpr double NEVER           = 1e6;  // [s]
constexpr double T_END           = 28.0;  // [s]

// The gap starts here, and (by default) ends 15 ms before a fix:
constexpr double GAP_START = 19.45;  // [s]
constexpr double GAP_END   = 19.985;  // [s]
// Disagreement between GNSS and the poses from there on, e.g. odometry drift:
constexpr double GNSS_OFFSET = 0.45;  // [m]

const char* navStateParams = R"###(
params:
    vehicle_frame_name: "base_link"
    reference_frame_name: "map"
    kinematic_model: KinematicModel::ConstantVelocity
    sliding_window_length: 6.0
    min_time_difference_to_create_new_frame: 0.01
    max_time_to_use_velocity_model: 0.75
    async_backend: false
    gnss_min_sigma_floor_xy: 0.10
    gnss_min_sigma_floor_z: 0.30
    imu_min_sample_period: 0.1
    imu_attitude_azimuth_offset_deg: -90
    imu_preintegration:
        enabled: true
)###";

struct Scenario
{
    std::string poseFrame    = "map";  //!< empty: no pose source
    double      imuPeriod    = IMU_PERIOD;
    double      imuGapStart  = GAP_START;
    double      imuGapEnd    = GAP_END;
    double      imuGapEvery  = NEVER;  //!< the gap comes again with this period [s]
    double      poseGapStart = GAP_START;
    double      poseGapEnd   = GAP_END;
    double      gnssOffset   = GNSS_OFFSET;
    double      speed        = 1.0;  //!< [m/s]
    double      stopTime     = NEVER;  //!< the vehicle stands still from then on
    double      checkFrom    = NEVER;  //!< for Result::maxError
};

struct Result
{
    /// Of the predictions for the poses after the gap, right before each one [m]
    double maxPredictionError = 0;
    /// Of the current position, since Scenario::checkFrom [m]
    double maxError      = 0;
    size_t fixesAfterGap = 0;  //!< delivered since GAP_START
    size_t fusedAfterGap = 0;  //!< of them, those fused
};

const mrpt::topography::TGeodeticCoords DATUM(36.8281, -2.4074, 50.0);
const auto T_ENU_TO_MAP = mrpt::poses::CPose3D::FromYawPitchRoll(mrpt::DEG2RAD(HEADING_DEG), 0, 0);

mrpt::obs::CObservationGPS gnssFix(const mrpt::math::TPoint3D& enu, double t)
{
    mrpt::math::TPoint3D geocentric;
    mrpt::topography::ENUToGeocentric(
        enu, DATUM, geocentric, mrpt::topography::TEllipsoid::Ellipsoid_WGS84());
    mrpt::topography::TGeodeticCoords geo;
    mrpt::topography::geocentricToGeodetic(geocentric, geo);

    mrpt::obs::gnss::Message_NMEA_GGA gga;
    gga.fields.latitude_degrees  = geo.lat.decimal_value;
    gga.fields.longitude_degrees = geo.lon.decimal_value;
    gga.fields.altitude_meters   = geo.height;
    gga.fields.fix_quality       = 4;

    mrpt::obs::CObservationGPS obs;
    obs.sensorLabel = "gps";
    obs.timestamp   = mrpt::Clock::fromDouble(t);
    obs.setMsg(gga);
    auto& cov = obs.covariance_enu.emplace();
    cov.setDiagonal(std::vector<double>(
        {mrpt::square(GNSS_SIGMA), mrpt::square(GNSS_SIGMA), mrpt::square(2 * GNSS_SIGMA)}));
    return obs;
}

mrpt::obs::CObservationIMU imuReading(double t, bool withAttitude)
{
    mrpt::obs::CObservationIMU imu;
    imu.timestamp   = mrpt::Clock::fromDouble(t);
    imu.sensorLabel = "imu";
    imu.set(mrpt::obs::IMU_X_ACC, 0.0);
    imu.set(mrpt::obs::IMU_Y_ACC, 0.0);
    imu.set(mrpt::obs::IMU_Z_ACC, G);
    imu.set(mrpt::obs::IMU_WX, 0.0);
    imu.set(mrpt::obs::IMU_WY, 0.0);
    imu.set(mrpt::obs::IMU_WZ, 0.0);
    if (withAttitude)
    {
        mrpt::math::CQuaternionDouble q;
        T_ENU_TO_MAP.getAsQuaternion(q);
        imu.set(mrpt::obs::IMU_ORI_QUAT_W, q.r());
        imu.set(mrpt::obs::IMU_ORI_QUAT_X, q.x());
        imu.set(mrpt::obs::IMU_ORI_QUAT_Y, q.y());
        imu.set(mrpt::obs::IMU_ORI_QUAT_Z, q.z());
    }
    return imu;
}

/** Drives straight ahead at a constant speed. Fixes and poses are delivered
 *  some time after their stamps, the latter right after asking for the
 *  prediction at that stamp, as a LiDAR odometry does. */
Result run(const Scenario& s, const std::string& name)
{
    const bool hasPoses = !s.poseFrame.empty();

    mola::state_estimation_smoother::StateEstimationSmoother est;
    est.setMinLoggingLevel(VERBOSE ? mrpt::system::LVL_DEBUG : mrpt::system::LVL_WARN);
    est.initialize(mrpt::containers::yaml::FromText(
        std::string(navStateParams) +
        "    estimate_geo_reference: " + (hasPoses ? "true\n" : "false\n")));

    const auto trueMapPose = [&s](double t)
    { return mrpt::poses::CPose3D::FromTranslation(s.speed * std::min(t, s.stopTime), 0, 0); };

    if (!hasPoses)
    {
        // The azimuth of {map} would not be observable:
        mola::Georeferencing geo;
        geo.geo_coord         = DATUM;
        geo.T_enu_to_map.mean = T_ENU_TO_MAP;
        geo.T_enu_to_map.cov.setIdentity();
        geo.T_enu_to_map.cov *= 1e-6;
        est.set_geo_reference(geo);
    }

    const auto errorAt = [&](double t)
    {
        const auto ns =
            est.estimated_navstate(mrpt::Clock::fromDouble(t), hasPoses ? s.poseFrame : "map");
        return ns ? (ns->pose.mean.translation() - trueMapPose(t).translation()).norm()
                  : std::numeric_limits<double>::infinity();
    };

    Result             ret;
    size_t             fusedBefore = 0;
    std::deque<double> scans;  // stamps of the poses not delivered yet
    std::deque<double> fixes;  // and of the fixes

    const auto isTimeFor = [](size_t i, double period)
    { return i % static_cast<size_t>(period / IMU_PERIOD + 0.5) == 0; };

    for (size_t i = 0; IMU_PERIOD * static_cast<double>(i) <= T_END; i++)
    {
        const double t = IMU_PERIOD * static_cast<double>(i);

        const double sinceGap =
            t < s.imuGapStart ? -1.0 : std::fmod(t - s.imuGapStart, s.imuGapEvery);
        const bool inGap = sinceGap >= 0 && sinceGap <= s.imuGapEnd - s.imuGapStart;
        if (isTimeFor(i, s.imuPeriod) && !inGap)
        {
            est.fuse_imu(imuReading(t, !hasPoses));
        }
        if (isTimeFor(i, GNSS_PERIOD))
        {
            fixes.push_back(t + GNSS_AFTER_SCAN);
        }
        if (hasPoses && isTimeFor(i, POSE_PERIOD) && (t < s.poseGapStart || t > s.poseGapEnd))
        {
            scans.push_back(t);
        }

        if (!fixes.empty() && fixes.front() + GNSS_LATENCY <= t)
        {
            const double tFix = fixes.front();
            fixes.pop_front();
            const bool afterGap = tFix > GAP_START;
            if (afterGap)
            {
                ret.fixesAfterGap++;
            }
            const auto antenna = trueMapPose(tFix).translation() +
                                 mrpt::math::TPoint3D(0, afterGap ? s.gnssOffset : 0.0, 0);
            est.fuse_gnss(gnssFix(T_ENU_TO_MAP.composePoint(antenna), tFix));
            if (!afterGap)
            {
                fusedBefore = est.gnss_gate_stats().accepted;
            }
        }
        if (!scans.empty() && scans.front() + POSE_LATENCY <= t)
        {
            const double tScan = scans.front();
            scans.pop_front();
            const double err = errorAt(tScan);
            if (tScan > GAP_START)
            {
                ret.maxPredictionError = std::max(ret.maxPredictionError, err);
                if (VERBOSE)
                {
                    std::cout << name << ": t=" << tScan << " prediction error " << err << " m\n";
                }
            }
            mrpt::poses::CPose3DPDFGaussian pdf;
            pdf.mean = trueMapPose(tScan);
            pdf.cov.setIdentity();
            pdf.cov *= mrpt::square(POSE_SIGMA);
            est.fuse_pose(mrpt::Clock::fromDouble(tScan), pdf, s.poseFrame);
        }
        // Someone always wants to know where the vehicle is:
        if (isTimeFor(i, POSE_PERIOD))
        {
            const double err = errorAt(t);
            if (VERBOSE && t > GAP_START)
            {
                std::cout << name << ": t=" << t << " error now " << err << " m\n";
            }
            if (t >= s.checkFrom)
            {
                ret.maxError = std::max(ret.maxError, err);
            }
        }
    }

    ret.fusedAfterGap = est.gnss_gate_stats().accepted - fusedBefore;
    std::cout << name << ": max prediction error " << ret.maxPredictionError << " m, max error "
              << ret.maxError << " m, fixes fused " << ret.fusedAfterGap << " of "
              << ret.fixesAfterGap << std::endl;
    return ret;
}

void test_predictions_after_gap()
{
    const auto check = [](const Scenario& s, const std::string& name)
    {
        const auto r = run(s, name);
        ASSERT_LT_(r.maxPredictionError, 0.1);
        // Fixes may have to wait, but none is lost:
        ASSERT_EQUAL_(r.fusedAfterGap, r.fixesAfterGap);
    };
    Scenario s;
    check(s, "Gap");
    s.poseFrame = "odom";
    check(s, "Gap, poses in an odometry frame");
    s            = Scenario();
    s.poseGapEnd = s.poseGapStart;
    check(s, "Gap in the IMU only");
    s.imuGapEvery = 1.0;
    check(s, "Gap in the IMU only, every second");
}

void test_gnss_where_it_is_needed()
{
    // The vehicle stops during the gap, so only GNSS can tell where it is:
    Scenario s;
    s.gnssOffset = 0;
    s.stopTime   = GAP_START;
    {
        // No poses at all: the first fix after the gap is used at once.
        s.poseFrame  = "";
        s.checkFrom  = GAP_END + 0.2;
        const auto r = run(s, "No pose source");
        ASSERT_LT_(r.maxError, 1.0);
    }
    {
        // The poses never come back: fixes wait for them, but not forever, and are
        // not rejected then for being far from the prediction.
        s.poseFrame  = "map";
        s.poseGapEnd = NEVER;
        s.speed      = 10.0;
        s.checkFrom  = GAP_END + 2.5;
        const auto r = run(s, "Poses lost");
        ASSERT_LT_(r.maxError, 1.0);
        ASSERT_EQUAL_(r.fusedAfterGap, r.fixesAfterGap);
    }
    // Without a gap after which to wait for the velocity, nothing waits:
    s           = Scenario();
    s.imuGapEnd = NEVER;
    {
        const auto r = run(s, "IMU lost");
        ASSERT_EQUAL_(r.fusedAfterGap, r.fixesAfterGap);
    }
    s           = Scenario();
    s.imuPeriod = 0.2;
    {
        const auto r = run(s, "Slow IMU");
        ASSERT_EQUAL_(r.fusedAfterGap, r.fixesAfterGap);
    }
}
}  // namespace

int main()
{
    try
    {
        test_predictions_after_gap();
        test_gnss_where_it_is_needed();
        std::cout << "Test passed." << std::endl;
        return 0;
    }
    catch (const std::exception& e)
    {
        std::cerr << e.what() << std::endl;
        return 1;
    }
}
