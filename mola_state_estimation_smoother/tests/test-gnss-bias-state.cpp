/*               _
 _ __ ___   ___ | | __ _
| '_ ` _ \ / _ \| |/ _` | Modular Optimization framework for
| | | | | | (_) | | (_| | Localization and mApping (MOLA)
|_| |_| |_|\___/|_|\__,_| https://github.com/MOLAorg/mola

 Copyright (C) 2018-2026 Jose Luis Blanco, University of Almeria,
                         and individual contributors.
 SPDX-License-Identifier: GPL-3.0
 See LICENSE for full license information.
 Closed-source licenses available upon request, for this package
 alone or in combination with the complete SLAM system.
*/

/**
 * @file   test-gnss-bias-state.cpp
 * @brief  GNSS receiver bias states (Parameters::gnss_bias_sigma_xy): a low-cost
 *         receiver with a constant offset, alone and with a precise receiver that is
 *         only available for a while.
 * @author Jose Luis Blanco Claraco
 * @date   Nov 19, 2026
 */

#include <mola_state_estimation_smoother/StateEstimationSmoother.h>
#include <mrpt/core/exceptions.h>
#include <mrpt/core/format.h>
#include <mrpt/core/get_env.h>
#include <mrpt/math/wrap2pi.h>
#include <mrpt/obs/CObservationGPS.h>
#include <mrpt/obs/CObservationIMU.h>
#include <mrpt/poses/CPose3D.h>
#include <mrpt/poses/CPose3DPDFGaussian.h>
#include <mrpt/random/RandomGenerators.h>
#include <mrpt/topography/conversions.h>

#include <algorithm>
#include <cmath>
#include <iostream>
#include <map>
#include <optional>
#include <string>
#include <vector>

namespace
{
const bool VERBOSE = mrpt::get_env<bool>("VERBOSE", false);

using mola::state_estimation_smoother::StateEstimationSmoother;

constexpr double IMU_PERIOD  = 0.01;  // [s]
constexpr double POSE_PERIOD = 0.1;  // [s]
constexpr double GNSS_PERIOD = 1.0;  // [s]
constexpr double DURATION    = 90.0;  // [s]

// The low-cost receiver: a constant offset plus white noise, reporting the
// sigma of the white part only.
const mrpt::math::TPoint3D LOWCOST_BIAS(1.5, -1.0, 0.0);  // [m]
constexpr double           LOWCOST_SIGMA = 0.2;  // [m]
constexpr double           RTK_SIGMA     = 0.03;  // [m]

const mrpt::topography::TGeodeticCoords ORIGIN(36.8281, -2.4074, 130.0);

const auto LOWCOST_ANTENNA = mrpt::poses::CPose3D::FromXYZYawPitchRoll(0.1, -0.2, 0.8, 0, 0, 0);
const auto RTK_ANTENNA     = mrpt::poses::CPose3D::FromXYZYawPitchRoll(0, 0.2, 0.9, 0, 0, 0);

const std::string BASE_PARAMS = R"###(
params:
    vehicle_frame_name: "base_link"
    reference_frame_name: "map"
    kinematic_model: KinematicModel::ConstantVelocity
    sliding_window_length: 4.0
    relative_pose_increment_sigma_lin: 0.01
    relative_pose_increment_sigma_ang: 0.001
    max_time_to_use_velocity_model: 2.0
    sigma_random_walk_acceleration_linear: 1.0
    sigma_random_walk_acceleration_angular: 1.0
    sigma_integrator_position: 0.10
    sigma_integrator_orientation: 0.10
    estimate_geo_reference: true
    convergence_max_position_sigma: 5.0
    convergence_max_orientation_sigma_deg: 5.0
    async_backend: false
)###";

struct Scenario
{
    std::string name;
    double      biasSigmaXY   = 0;  //!< gnss_bias_sigma_xy [m]
    double      rtkUntil      = -1;  //!< the precise receiver delivers fixes until then [s]
    double      odomScale     = 1.0;  //!< odometry distance scale (e.g. lost encoder counts)
    double      restartSigmas = 3.0;  //!< gnss_bias_restart_sigmas
    bool        lowCostBiased = true;  //!< the low-cost receiver has its constant offset
    std::string labels        = "lowcost";  //!< gnss_bias_labels_re
    double      reportedSigma = LOWCOST_SIGMA;  //!< sigma the low-cost receiver reports [m]
    double      whiteSigma    = 0;  //!< gnss_bias_white_sigma_xy [m]
    double      outlierOffset = 0;  //!< East offset of every 10th low-cost fix after 40 s [m]
    double      outageFrom = -1, outageTo = -1;  //!< low-cost receiver outage [s]
    double      gnssFrom = 0;  //!< no GNSS at all before this time [s]
    double      speed    = 3.0;  //!< of the vehicle [m/s]
    double      biasTau  = 300.0;  //!< gnss_bias_time_constant [s]
    /// Added to the low-cost bias, growing linearly from zero when the vehicle starts
    /// moving (t=2 s) for biasRampTime [s]
    mrpt::math::TPoint3D biasRamp{};
    double               biasRampTime = 1.0;
    std::string          kernel{};  //!< gnss_robust_kernel (empty: the default)
    unsigned int         updateSteps = 0;  //!< additional_isam2_update_steps (0: the default)
    std::vector<double>  resetAt{};  //!< reset_motion() at these times [s]
    std::vector<double>  resetAfterFixAt{};  //!< same, right after a low-cost fix [s]
};

struct Result
{
    double                                                           finalHorizErr = 0;  // [m]
    double                                                           maxHorizErr   = 0;  // [m]
    double                                                           finalSigmaXY  = 0;  // [m]
    double                                                           lastEstimateT = -1;  // [s]
    std::map<std::string, StateEstimationSmoother::GnssBiasEstimate> biases;
    StateEstimationSmoother::GnssGateStats                           stats;

    /// Largest horizontal position sigma of the geo-reference (T_enu_to_map), and
    /// of the published vehicle position in ENU (-1: none) [m]
    double georefSigmaXY = 0;
    double enuSigmaXY    = -1;

    /// When get_geo_reference() first gave one (its azimuth just observable) [s], and
    /// the error and sigma of its azimuth then [deg]
    double firstGeorefT     = -1;
    double firstYawErrDeg   = 0;
    double firstYawSigmaDeg = 0;
};

/// Azimuth of the ground truth vehicle at t=0, that is, of T_enu_to_map [deg]
constexpr double GT_YAW0_DEG = 60.0;

/// Ground truth vehicle pose in ENU (around ORIGIN): a wide circle at `speed` [m/s]
mrpt::poses::CPose3D gtEnuAt(double t, double speed)
{
    const double yaw0 = mrpt::DEG2RAD(GT_YAW0_DEG);
    const double tm   = std::max(0.0, t - 2.0);
    const double w    = 0.03;  // [rad/s]
    const double r    = speed / w;
    const double dx   = r * std::sin(w * tm);
    const double dy   = r * (1.0 - std::cos(w * tm));
    return mrpt::poses::CPose3D::FromXYZYawPitchRoll(
        std::cos(yaw0) * dx - std::sin(yaw0) * dy, std::sin(yaw0) * dx + std::cos(yaw0) * dy, 0,
        yaw0 + w * tm, 0, 0);
}

mrpt::topography::TGeodeticCoords toGeodetic(const mrpt::math::TPoint3D& enu)
{
    mrpt::math::TPoint3D geocentric;
    mrpt::topography::ENUToGeocentric(
        enu, ORIGIN, geocentric, mrpt::topography::TEllipsoid::Ellipsoid_WGS84());
    mrpt::topography::TGeodeticCoords geo;
    mrpt::topography::geocentricToGeodetic(geocentric, geo);
    return geo;
}

mrpt::obs::CObservationGPS makeFix(
    const std::string& label, const mrpt::poses::CPose3D& antenna, const mrpt::math::TPoint3D& enu,
    double t, double sigma, int quality)
{
    const auto                        geo = toGeodetic(enu);
    mrpt::obs::gnss::Message_NMEA_GGA gga;
    gga.fields.latitude_degrees  = geo.lat.decimal_value;
    gga.fields.longitude_degrees = geo.lon.decimal_value;
    gga.fields.altitude_meters   = geo.height;
    gga.fields.fix_quality       = static_cast<uint8_t>(quality);

    mrpt::obs::CObservationGPS obs;
    obs.sensorLabel = label;
    obs.sensorPose  = antenna;
    obs.timestamp   = mrpt::Clock::fromDouble(t);
    obs.setMsg(gga);
    obs.covariance_enu.emplace().setDiagonal(
        std::vector<double>({mrpt::square(sigma), mrpt::square(sigma), mrpt::square(2 * sigma)}));
    return obs;
}

Result run(const Scenario& sc)
{
    std::cout << "--- " << sc.name << "\n";

    auto& rng = mrpt::random::getRandomGenerator();
    rng.randomize(1234);

    StateEstimationSmoother est;
    est.setMinLoggingLevel(VERBOSE ? mrpt::system::LVL_DEBUG : mrpt::system::LVL_ERROR);
    std::string params = BASE_PARAMS;
    params += mrpt::format(
        "    gnss_bias_sigma_xy: %f\n"
        "    gnss_bias_time_constant: %f\n"
        "    gnss_bias_labels_re: \"%s\"\n"
        "    gnss_bias_restart_sigmas: %f\n"
        "    gnss_bias_white_sigma_xy: %f\n",
        sc.biasSigmaXY, sc.biasTau, sc.labels.c_str(), sc.restartSigmas, sc.whiteSigma);
    if (!sc.kernel.empty())
    {
        params += "    gnss_robust_kernel: " + sc.kernel + "\n";
    }
    if (sc.updateSteps > 0)
    {
        params += mrpt::format("    additional_isam2_update_steps: %u\n", sc.updateSteps);
    }
    est.initialize(mrpt::containers::yaml::FromText(params));

    std::optional<mrpt::math::CMatrixDouble33> publishedEnuPosCov;
#if defined(MOLA_KERNEL_LOCALIZATION_UPDATE_HAS_ENU_POSITION_COV)
    est.subscribeToLocalizationUpdates(
        [&publishedEnuPosCov](const mola::LocalizationSourceBase::LocalizationUpdate& l)
        {
            if (l.child_frame == "base_link")
            {
                publishedEnuPosCov = l.enu_position_cov;
            }
        });
#endif

    const size_t nPoseSteps = static_cast<size_t>(std::lround(POSE_PERIOD / IMU_PERIOD));
    const size_t nGnssSteps = static_cast<size_t>(std::lround(GNSS_PERIOD / IMU_PERIOD));

    mrpt::poses::CPose3D odom;
    mrpt::poses::CPose3D prevGt = gtEnuAt(0, sc.speed);
    Result               res;

    for (size_t i = 0; IMU_PERIOD * static_cast<double>(i) <= DURATION; i++)
    {
        const double t     = IMU_PERIOD * static_cast<double>(i);
        const auto   stamp = mrpt::Clock::fromDouble(t);

        for (const double tr : sc.resetAt)
        {
            if (std::abs(t - tr) < 0.5 * IMU_PERIOD)
            {
                est.reset_motion();
            }
        }

        mrpt::obs::CObservationIMU imu;
        imu.timestamp   = stamp;
        imu.sensorLabel = "imu";
        imu.set(mrpt::obs::IMU_X_ACC, rng.drawGaussian1D(0, 0.05));
        imu.set(mrpt::obs::IMU_Y_ACC, rng.drawGaussian1D(0, 0.05));
        imu.set(mrpt::obs::IMU_Z_ACC, 9.81 + rng.drawGaussian1D(0, 0.05));
        est.fuse_imu(imu);

        const auto noisy = [&](const mrpt::math::TPoint3D& p, double sigma)
        {
            return mrpt::math::TPoint3D(
                p.x + rng.drawGaussian1D(0, sigma), p.y + rng.drawGaussian1D(0, sigma),
                p.z + rng.drawGaussian1D(0, 2 * sigma));
        };
        const bool gnssOn = t >= sc.gnssFrom;
        if (i % nGnssSteps == 0 && gnssOn && !(t >= sc.outageFrom && t < sc.outageTo))
        {
            auto p = (gtEnuAt(t, sc.speed) + LOWCOST_ANTENNA).translation();
            if (sc.lowCostBiased)
            {
                p = p + LOWCOST_BIAS;
            }
            p = p + sc.biasRamp * std::clamp((t - 2.0) / sc.biasRampTime, 0.0, 1.0);
            if (sc.outlierOffset != 0 && t >= 40.0 && std::lround(t) % 10 == 0)
            {
                p.x += sc.outlierOffset;
            }
            est.fuse_gnss(makeFix(
                "lowcost", LOWCOST_ANTENNA, noisy(p, LOWCOST_SIGMA), t, sc.reportedSigma, 1));
            for (const double tr : sc.resetAfterFixAt)
            {
                if (std::abs(t - tr) < 0.5 * IMU_PERIOD)
                {
                    est.reset_motion();
                }
            }
        }
        if (i % nGnssSteps == nGnssSteps / 2 && gnssOn && t < sc.rtkUntil)
        {
            const auto p = (gtEnuAt(t, sc.speed) + RTK_ANTENNA).translation();
            est.fuse_gnss(makeFix("rtk", RTK_ANTENNA, noisy(p, RTK_SIGMA), t, RTK_SIGMA, 4));
        }

        if (i % nPoseSteps != 0)
        {
            continue;
        }
        const auto gt  = gtEnuAt(t, sc.speed);
        const auto inc = gt - prevGt;
        prevGt         = gt;
        odom           = odom + mrpt::poses::CPose3D::FromXYZYawPitchRoll(
                                    inc.x() * sc.odomScale, inc.y() * sc.odomScale, inc.z() * sc.odomScale,
                                    inc.yaw(), inc.pitch(), inc.roll());

        mrpt::poses::CPose3DPDFGaussian pdf;
        pdf.mean = odom + mrpt::poses::CPose3D::FromXYZYawPitchRoll(
                              rng.drawGaussian1D(0, 0.002), rng.drawGaussian1D(0, 0.002), 0,
                              rng.drawGaussian1D(0, 0.0005), 0, 0);
        pdf.cov.setIdentity();
        pdf.cov *= mrpt::square(0.002);
        est.fuse_pose(stamp, pdf, "odom");

        const auto ns = est.estimated_navstate(stamp, "enu");
        const auto g  = est.get_geo_reference();
        if (g && res.firstGeorefT < 0)
        {
            res.firstGeorefT   = t;
            res.firstYawErrDeg = mrpt::RAD2DEG(
                mrpt::math::wrapToPi(g->T_enu_to_map.mean.yaw() - mrpt::DEG2RAD(GT_YAW0_DEG)));
            res.firstYawSigmaDeg = mrpt::RAD2DEG(std::sqrt(g->T_enu_to_map.cov(3, 3)));
        }
        if (!ns || !g)
        {
            continue;
        }
        mrpt::math::TPoint3D gtInDatum;
        mrpt::topography::geodeticToENU_WGS84(
            toGeodetic(gt.translation()), gtInDatum, g->geo_coord);
        mrpt::poses::CPose3DPDFGaussian pose;
        pose.copyFrom(ns->pose);
        const auto d      = pose.mean.translation() - gtInDatum;
        res.finalHorizErr = std::hypot(d.x, d.y);
        if (t > 30.0)
        {
            res.maxHorizErr = std::max(res.maxHorizErr, res.finalHorizErr);
        }
        res.finalSigmaXY  = std::sqrt(std::max(pose.cov(0, 0), pose.cov(1, 1)));
        res.lastEstimateT = t;
    }
    est.spinOnce();
    if (publishedEnuPosCov)
    {
        const auto& C  = *publishedEnuPosCov;
        res.enuSigmaXY = std::sqrt(std::max(C(0, 0), C(1, 1)));
    }
    if (const auto g = est.get_geo_reference(); g)
    {
        const auto& C     = g->T_enu_to_map.cov;
        res.georefSigmaXY = std::sqrt(std::max(C(0, 0), C(1, 1)));
    }
    res.biases = est.estimated_gnss_biases();
    res.stats  = est.gnss_gate_stats();
    ASSERT_EQUAL_(est.solve_failures(), 0U);
    // The final metrics must come from an estimate at the end of the run:
    ASSERT_GT_(res.lastEstimateT, DURATION - 1.5 * POSE_PERIOD);

    std::cout << mrpt::format(
        "    final horizontal error %.3f m (max %.3f m after 30 s), reported sigma %.3f m "
        "(geo-reference %.3f m, published ENU %.3f m), GNSS accepted %zu rejected %zu, bias "
        "restarts %zu\n"
        "    first geo-reference at t=%.1f s, azimuth error %.2f deg (sigma %.2f deg)\n",
        res.finalHorizErr, res.maxHorizErr, res.finalSigmaXY, res.georefSigmaXY, res.enuSigmaXY,
        res.stats.accepted, res.stats.rejected, res.stats.bias_restarts, res.firstGeorefT,
        res.firstYawErrDeg, res.firstYawSigmaDeg);
    for (const auto& [label, b] : res.biases)
    {
        std::cout << mrpt::format(
            "    bias '%s': (%.3f, %.3f, %.3f) m, sigmas (%.3f, %.3f) m\n", label.c_str(), b.mean.x,
            b.mean.y, b.mean.z, std::sqrt(b.cov(0, 0)), std::sqrt(b.cov(1, 1)));
    }
    return res;
}

Result run_with(Scenario sc, const std::string& name, double biasSigmaXY)
{
    sc.name        = name;
    sc.biasSigmaXY = biasSigmaXY;
    return run(sc);
}

// Off by default, and enabling it takes both a sigma and the receiver labels: no
// bias variables otherwise, and the offset that all fixes share stays in the
// estimate.
void test_off_by_default()
{
    const auto off = run({"low-cost receiver alone, no bias state", 0.0, -1});
    ASSERT_(off.biases.empty());
    ASSERT_GT_(off.finalHorizErr, 1.0);

    Scenario sc{"bias sigma set, no labels", 2.0, -1};
    sc.labels         = "";
    const auto noLbls = run(sc);
    ASSERT_(noLbls.biases.empty());
}

// A constant offset is not observable with one receiver: the bias keeps an
// uncertainty near its prior instead of collapsing, and the estimate stays within it.
// Nor is the position of the geo-reference, nor that of the vehicle in ENU: their
// sigmas cannot go much below the bias sigma (only by what the bias changes over
// the run, little with a time constant longer than it).
void test_unobservable_alone()
{
    constexpr double biasSigma = 2.0;
    const auto       r         = run({"low-cost receiver alone, bias state", biasSigma, -1});
    ASSERT_EQUAL_(r.biases.size(), 1U);
    const auto& b = r.biases.begin()->second;
    ASSERT_GT_(std::sqrt(std::min(b.cov(0, 0), b.cov(1, 1))), 0.8 * biasSigma);
    ASSERT_LT_(r.finalHorizErr, 3.0);
    ASSERT_GT_(r.georefSigmaXY, 0.8 * biasSigma);
#if defined(MOLA_KERNEL_LOCALIZATION_UPDATE_HAS_ENU_POSITION_COV)
    ASSERT_GT_(r.enuSigmaXY, 0.8 * biasSigma);
#endif
}

// With a precise receiver for a while, the bias becomes observable, and the
// low-cost receiver alone keeps the estimate close to it afterwards.
void test_observable_with_rtk()
{
    const double rtkUntil = 30.0;
    const auto   off      = run({"low-cost + RTK for 30 s, no bias state", 0.0, rtkUntil});
    const auto   on       = run({"low-cost + RTK for 30 s, bias state", 2.0, rtkUntil});

    ASSERT_EQUAL_(on.biases.size(), 1U);
    ASSERT_EQUAL_(on.biases.count("lowcost"), 1U);
    // The azimuth baseline has both ends from the same receiver (the RTK one here,
    // the first to complete it): from a low-cost to an RTK fix, their offset bends it.
    ASSERT_LT_(std::abs(on.firstYawErrDeg), 3.0 * on.firstYawSigmaDeg);
    const auto& b = on.biases.at("lowcost");
    ASSERT_LT_(std::hypot(b.mean.x - LOWCOST_BIAS.x, b.mean.y - LOWCOST_BIAS.y), 0.3);
    ASSERT_LT_(on.finalHorizErr, 0.5);
    ASSERT_GT_(off.finalHorizErr, 1.0);
}

// A receiver reporting its total error (here 3 m) makes a short reference (10 s of
// RTK) tell little about its bias: the white sigma override lets the reference
// determine it.
void test_white_sigma_override()
{
    Scenario sc{"low-cost reporting 3 m + RTK for 10 s, bias state", 2.0, 10.0};
    sc.reportedSigma    = 3.0;
    const auto reported = run(sc);
    sc.name             = "same, white sigma 0.2 m";
    sc.whiteSigma       = 0.2;
    const auto white    = run(sc);

    const auto& bw = white.biases.at("lowcost");
    const auto& br = reported.biases.at("lowcost");
    ASSERT_LT_(std::hypot(bw.mean.x - LOWCOST_BIAS.x, bw.mean.y - LOWCOST_BIAS.y), 0.4);
    ASSERT_LT_(std::sqrt(bw.cov(0, 0)), 0.8 * std::sqrt(br.cov(0, 0)));
}

// The gate still rejects outliers of a receiver with a bias state: its fixes pin
// the sum of position and bias, whatever the uncertainty of each one.
void test_gate_rejects_outliers()
{
    Scenario sc{"low-cost alone, +6 m outliers, no bias state", 0.0, -1};
    sc.outlierOffset = 6.0;
    const auto off   = run(sc);
    const auto on    = run_with(sc, "low-cost alone, +6 m outliers, bias state", 2.0);

    ASSERT_GE_(on.stats.rejected_innovation, 4U);
    ASSERT_LT_(on.maxHorizErr, off.maxHorizErr + 0.5);
}

// A low-cost outage longer than the window: the chain tail survives, and so does
// what it learned from the reference.
void test_outage_longer_than_window()
{
    Scenario sc{"low-cost + RTK for 30 s, low-cost outage 35-60 s, bias state", 2.0, 30.0};
    sc.outageFrom = 35.0;
    sc.outageTo   = 60.0;
    const auto  r = run(sc);
    const auto& b = r.biases.at("lowcost");
    ASSERT_LT_(std::hypot(b.mean.x - LOWCOST_BIAS.x, b.mean.y - LOWCOST_BIAS.y), 0.5);
    ASSERT_LT_(r.finalHorizErr, 0.7);
}

// The first fixes come when the vehicle is already far from where it started:
// no worse than without a bias state, and the bias does not take the azimuth
// error of the first baseline times that distance.
void test_first_fixes_far_from_origin()
{
    Scenario sc{"low-cost alone from 40 s, no bias state", 0.0, -1};
    sc.gnssFrom    = 40.0;
    const auto off = run(sc);
    const auto on  = run_with(sc, "low-cost alone from 40 s, bias state", 2.0);
    ASSERT_LT_(on.finalHorizErr, off.finalHorizErr + 1.0);
    const auto& b = on.biases.at("lowcost");
    ASSERT_LT_(std::hypot(b.mean.x, b.mean.y), 1.0);

    // Neither with one iSAM2 update per solve (the one that takes the azimuth of the
    // baseline still iterates), nor with a redescending kernel:
    sc.updateSteps = 1;
    const auto one =
        run_with(sc, "low-cost alone from 40 s, bias state, one update per solve", 2.0);
    ASSERT_LT_(one.maxHorizErr, off.maxHorizErr + 1.0);
    sc.updateSteps = 0;
    sc.kernel      = "geman_mcclure";
    const auto gm = run_with(sc, "low-cost alone from 40 s, bias state, geman_mcclure kernel", 2.0);
    ASSERT_LT_(gm.maxHorizErr, off.maxHorizErr + 1.0);
}

// Odometry that under-reports the distance (as with lost encoder counts): the bias
// chain absorbs the drift (about drift rate * tau), unless it restarts once the
// bias is implausible for the receiver. With restarts it is also better than
// without a bias state.
void test_restart_on_odometry_drift()
{
    Scenario sc{"drifting odometry, no bias state", 0.0, -1};
    sc.odomScale           = 0.8;
    sc.lowCostBiased       = false;
    const auto off         = run(sc);
    sc.restartSigmas       = 0;
    const auto noRestart   = run_with(sc, "drifting odometry, bias state, no restarts", 2.0);
    sc.restartSigmas       = 3.0;
    const auto withRestart = run_with(sc, "drifting odometry, bias state, restarts", 2.0);

    ASSERT_EQUAL_(noRestart.stats.bias_restarts, 0U);
    ASSERT_GT_(withRestart.stats.bias_restarts, 0U);
    ASSERT_LT_(withRestart.maxHorizErr, 0.75 * noRestart.maxHorizErr);
    ASSERT_LT_(withRestart.maxHorizErr, 0.75 * off.maxHorizErr);
}

// A baseline bent by the offset between two receivers stays in the azimuth for good
// with a redescending kernel, which then rejects the fixes that would correct it.
void test_azimuth_baseline_redescending_kernel()
{
    Scenario sc{"low-cost + RTK for 30 s, bias state, geman_mcclure kernel", 2.0, 30.0};
    sc.kernel    = "geman_mcclure";
    const auto r = run(sc);
    ASSERT_LT_(std::abs(r.firstYawErrDeg), 3.0 * r.firstYawSigmaDeg);
    ASSERT_LT_(r.finalHorizErr, 0.5);
}

// A slow vehicle, and a receiver bias that may change fast (20 s time constant) and
// does, by 3 m across the initial heading in its first 6 s of motion: that change
// counts in the sigma of the azimuth baseline (and so in its minimum length), so
// the first azimuth is within its reported uncertainty.
void test_azimuth_baseline_bias_change()
{
    Scenario sc{"slow vehicle, low-cost alone, its bias shifting 3 m, bias state", 2.0, -1};
    sc.speed        = 0.5;
    sc.biasTau      = 20.0;
    sc.biasRamp     = mrpt::math::TPoint3D(-2.6, 1.5, 0);  // across the 60 deg heading
    sc.biasRampTime = 6.0;
    const auto r    = run(sc);
    ASSERT_GT_(r.firstGeorefT, 0.0);
    ASSERT_LT_(std::abs(r.firstYawErrDeg), 3.0 * r.firstYawSigmaDeg);
}

// reset_motion() keeps a converged geo-reference, whose marginal already holds the
// zero-mean bias prior: the restarted bias chain does not count it again, so the
// sigmas stay near the bias sigma whatever the number of resets.
void test_resets_keep_bias_uncertainty()
{
    constexpr double biasSigma = 2.0;
    Scenario sc{"low-cost alone, bias state, reset_motion() at 50, 65, 80 s", biasSigma, -1};
    sc.resetAt   = {50.0, 65.0, 80.0};
    const auto r = run(sc);
    ASSERT_LT_(r.finalHorizErr, 3.0);
    ASSERT_GT_(r.georefSigmaXY, 0.8 * biasSigma);
#if defined(MOLA_KERNEL_LOCALIZATION_UPDATE_HAS_ENU_POSITION_COV)
    ASSERT_GT_(r.enuSigmaXY, 0.8 * biasSigma);
#endif

    // Also with a reset between the first fix after a reset and its solve:
    Scenario sc2{
        "low-cost alone, bias state, reset_motion() at 50.5 s and after the next fix", biasSigma,
        -1};
    sc2.resetAt         = {50.5};
    sc2.resetAfterFixAt = {51.0};
    const auto r2       = run(sc2);
    ASSERT_LT_(r2.finalHorizErr, 3.0);
    ASSERT_GT_(r2.georefSigmaXY, 0.8 * biasSigma);
}

}  // namespace

int main()
{
    try
    {
        test_off_by_default();
        test_unobservable_alone();
        test_observable_with_rtk();
        test_white_sigma_override();
        test_gate_rejects_outliers();
        test_outage_longer_than_window();
        test_first_fixes_far_from_origin();
        test_restart_on_odometry_drift();
        test_azimuth_baseline_redescending_kernel();
        test_azimuth_baseline_bias_change();
        test_resets_keep_bias_uncertainty();
        std::cout << "All tests passed.\n";
        return 0;
    }
    catch (const std::exception& e)
    {
        std::cerr << "Test failed: " << e.what() << "\n";
        return 1;
    }
}
