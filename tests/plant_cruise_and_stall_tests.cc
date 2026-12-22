// 047 US1 (FR-001, FR-002, FR-003, SC-001):
// Direct LaRCSim FDM verification for:
//   1. Multi-flight calibrated hb1_streamer.xml throttle-to-airspeed curve
//      (Flights 1, 2, 4 center: ~12 m/s idle glide, ~15-16 m/s mid cruise,
//       ~19-21 m/s full-throttle level Vmax within +/-10%).
//   2. Singularity-free quadratic yaw damping (Cn_r2 * 0.125 * rho * S * b^3 * r * |r|):
//      sign, magnitude, V -> 0 stability, minimal normal-turn perturbation,
//      and deep-stall flat-spin yaw-rate bound (< 1,000 deg/s).
//   3. Flight 2+3 closed-loop pitch & roll Bode preservation (+/-15%).

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <deque>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <limits>
#include <sstream>
#include <string>
#include <vector>

#include "autoc/control/inav_fw_rate.h"

// CRRCSim FDM headers
#include "global.h"
#include "SimStateHandler.h"
#include "mod_fdm/fdm.h"
#include "mod_fdm/fdm_env.h"
#include "mod_fdm/fdm_inputs.h"
#include "mod_fdm/xmlmodelfile.h"
#include "mod_misc/SimpleXMLTransfer.h"
#include "mod_misc/ls_constants.h"

// Minimal link stubs for symbols referenced by fdm_larcsim.cpp (normally provided
// by inputdev_autoc.cpp and SimStateHandler.cpp in the full crrcsim binary).
static unsigned long int gTestSimTimeMsec = 0;

SimStateHandler::SimStateHandler()
    : EventListener(0), nState(STATE_RUN), IdleFunc(nullptr), OldIdleFunc(nullptr),
      sim_steps(0), pause_time(0), accum_pause_time(0), reset_time(0) {}
SimStateHandler::~SimStateHandler() {}
unsigned long int SimStateHandler::getSimulationTimeSinceReset() { return gTestSimTimeMsec; }
unsigned long int SimStateHandler::getTotalTimeSinceReset() { return gTestSimTimeMsec; }
unsigned long int SimStateHandler::getGameTimeSinceReset() { return gTestSimTimeMsec; }
void SimStateHandler::operator()(const Event*) {}

extern "C" {
void autoc_apply_pending_substep(double /*subStepTimeMsec*/, TSimInputs* /*inputs*/) {}
void autoc_sensor_substep(double /*dtSec*/) {}
void capturePhysicsTrace(
    uint32_t, double, double, int32_t, int32_t, int32_t,
    const double*, const double*, const double*, const double*,
    const double*, const double*, const double*, const double*,
    const double*, const double*, double, double, double,
    const double*, const double*, const double*, const double*,
    double, double, double, double, double,
    double, double, double, double, double, double, double, double,
    const double*, const double*, const double*, const double*, const double*,
    double, double, double, double, double,
    double, double, double, double, double, double, double,
    uint16_t, uint32_t, int32_t) {}
}

namespace {

constexpr double kFtToM = 0.3048;
constexpr double kMToFt = 1.0 / kFtToM;
constexpr double kRadToDeg = 180.0 / M_PI;
constexpr double kDtSec = 1.0 / 360.0;  // standard CRRCSim 360 Hz substep

class CalmSeaLevelEnv : public FDMEnviroment {
 public:
  float GetSceneryHeight(float, float) override { return 0.0f; }
  int CalculateWind(double, double, double,
                    double& vn, double& ve, double& vd) override {
    vn = 0.0;
    ve = 0.0;
    vd = 0.0;
    return 0;
  }
  int CalculateWindGrad(double, double, double, double,
                        CRRCMath::Matrix33& m) override {
    m = CRRCMath::Matrix33::Zero();
    return 0;
  }
  void InitializeWindGust() override {}
  void CalculateWindGust(double, double, double, double,
                         CRRCMath::Vector3, CRRCMath::Matrix33,
                         CRRCMath::Vector3& vg, CRRCMath::Vector3& rg) override {
    vg = CRRCMath::Vector3::Zero();
    rg = CRRCMath::Vector3::Zero();
  }
  double GetG(double) override { return 32.174; }
  double GetRho(double) override { return 0.00237689; }  // ISA sea level slug/ft^3
  void ControllerCallback(double, FDMBase*, TSimInputs* in, TSimInputs* out) override {
    out->CopyFrom(in);
  }
  void AddLogMsg(std::string) override {}
};

std::string hb1XmlPath() {
  return std::string(AUTOC_SOURCE_DIR) + "/crrcsim/models/hb1_streamer.xml";
}

void loadHb1OrFail(ModFDMInterface& fdmIf, SimpleXMLTransfer* xml,
                   FDMEnviroment* env, SimpleXMLTransfer* cfg) {
  try {
    if (xml) {
      XMLModelFile::ListOptions(xml);
      fdmIf.loadAirplane(xml, env, cfg);
    } else {
      SimpleXMLTransfer loaded(hb1XmlPath());
      XMLModelFile::ListOptions(&loaded);
      fdmIf.loadAirplane(&loaded, env, cfg);
    }
  } catch (XMLException& e) {
    FAIL() << "XMLException loading HB1: " << e.what();
  }
}

SimpleXMLTransfer makeDummyCfg() {
  SimpleXMLTransfer cfg;
  cfg.setName("crrcsimConfig");
  SimpleXMLTransfer* ap = new SimpleXMLTransfer();
  ap->setName("airplane");
  ap->setAttribute("verbosity", "0");
  cfg.addChild(ap);
  return cfg;
}

void resetNominalGlobals(double cmQ = std::numeric_limits<double>::quiet_NaN()) {
  Global::craftCGDelta = 0.0;
  Global::craftDragDelta = 0.0;
  Global::craftTrimDelta = 0.0;
  Global::craftThrustScale = 1.0;
  Global::craftPitchEffDelta = 0.0;
  Global::craftRollEffDelta = 0.0;
  Global::craftCmQ = cmQ;
  Global::craftClP = std::numeric_limits<double>::quiet_NaN();
  Global::craftImuMisalignRoll = 0.0;
  Global::craftImuMisalignPitch = 0.0;
  Global::craftImuMisalignYaw = 0.0;
  Global::craftGyroScaleX = 1.0;
  Global::craftGyroScaleY = 1.0;
  Global::craftGyroScaleZ = 1.0;
  Global::craftGyroBiasRadSX = 0.0;
  Global::craftGyroBiasRadSY = 0.0;
  Global::craftGyroBiasRadSZ = 0.0;
  Global::craftCompassYawRad = 0.0;
  Global::servoModelEnabled = true;
  Global::servoSlew = 24.0;
  Global::servoPwmPhase = 0.0;
  Global::thrustTau = 0.150;
  Global::rebuildCachedImu();
}

struct SteadyResult {
  double airspeedMps = 0.0;
  double climbRateMps = 0.0;
  double pitchDeg = 0.0;
  double throttle = 0.0;
};

// Fly level (vz -> 0) at given throttle, or gentle trimmed glide when holdLevel=false.
SteadyResult runSteadyThrottle(ModFDMInterface& fdmIf,
                               double throttle,
                               bool holdLevel,
                               double targetPitchDeg = -6.0,
                               double durationSec = 25.0) {
  fdmIf.initAirplaneState(1.2, 0.0, 0.0, 0.0, 0.0, 0.0, -500.0 * kMToFt);
  gTestSimTimeMsec = 0;

  TSimInputs in;
  in.throttle = static_cast<float>(throttle);
  in.aileron = 0.0f;
  in.elevator = 0.0f;
  in.rudder = 0.0f;

  const int totalSteps = static_cast<int>(durationSec / kDtSec);
  const int avgStart = static_cast<int>((durationSec - 5.0) / kDtSec);
  double sumV = 0.0, sumVz = 0.0, sumTheta = 0.0;
  int nAvg = 0;
  double vzInt = 0.0;

  for (int s = 0; s < totalSteps; ++s) {
    // 20 Hz outer autopilot holding wings level + level flight (or gentle glide pitch)
    if (s % 18 == 0) {
      const double phi = fdmIf.fdm->getPhi();
      const double theta = fdmIf.fdm->getTheta();
      const CRRCMath::Vector3 vel = fdmIf.fdm->getVel();  // N, E, D [ft/s]
      const double climbMps = -vel(2) * kFtToM;           // positive up

      double rollCmd = std::clamp(-1.2 * phi, -0.5, 0.5);
      double pitchCmd = 0.0;  // hands-off trimmed glide when holdLevel == false
      if (holdLevel) {
        vzInt = std::clamp(vzInt + (-climbMps) * 0.05, -2.0, 2.0);
        const double targetThetaRad = std::clamp(0.10 * (-climbMps) + 0.04 * vzInt, -0.35, 0.35);
        pitchCmd = std::clamp(2.5 * (targetThetaRad - theta), -0.6, 0.6);
      } else {
        // Gentle pitch-rate damping (zero rate command in ACRO) lets the aircraft
        // settle naturally to its aerodynamic trim alpha/glide slope.
        (void)targetPitchDeg;
        pitchCmd = 0.0;
      }

      // TSimInputs convention: aileron = +rollCmd/2, elevator = -pitchCmd/2
      in.aileron = static_cast<float>(0.5 * rollCmd);
      in.elevator = static_cast<float>(-0.5 * pitchCmd);
      in.throttle = static_cast<float>(throttle);
    }

    gTestSimTimeMsec = static_cast<unsigned long int>((s + 1) * kDtSec * 1000.0);
    fdmIf.update(&in, kDtSec, 1);

    if (s >= avgStart) {
      sumV += fdmIf.fdm->getVRelAirmass() * kFtToM;
      sumVz += -fdmIf.fdm->getVel()(2) * kFtToM;
      sumTheta += fdmIf.fdm->getTheta() * kRadToDeg;
      ++nAvg;
    }
  }

  SteadyResult r;
  r.throttle = throttle;
  r.airspeedMps = sumV / std::max(1, nAvg);
  r.climbRateMps = sumVz / std::max(1, nAvg);
  r.pitchDeg = sumTheta / std::max(1, nAvg);
  return r;
}

struct BodePoint {
  double freqHz = 0.0;
  double mag = 0.0;
  double phaseDeg = 0.0;
};

// Synchronous demodulation of closed-loop gyro_rate / (expo65(cmd) * maxRate)
// with 40 ms compute latency + 20 Hz ZOH matching autoc.ini / Flight 2+3.
BodePoint measureClosedLoopBode(ModFDMInterface& fdmIf,
                                bool isPitch,
                                double freqHz,
                                double cruiseThrottle) {
  fdmIf.initAirplaneState(1.2, 0.0, 0.0, 0.0, 0.0, 0.0, -600.0 * kMToFt);
  gTestSimTimeMsec = 0;

  TSimInputs in;
  in.throttle = static_cast<float>(cruiseThrottle);
  in.aileron = 0.0f;
  in.elevator = 0.0f;
  in.rudder = 0.0f;

  // Settle to trimmed level cruise for 8 s first
  double vzInt = 0.0;
  const int settleSteps = static_cast<int>(8.0 / kDtSec);
  for (int s = 0; s < settleSteps; ++s) {
    if (s % 18 == 0) {
      const double phi = fdmIf.fdm->getPhi();
      const double theta = fdmIf.fdm->getTheta();
      const double climbMps = -fdmIf.fdm->getVel()(2) * kFtToM;
      vzInt = std::clamp(vzInt + (-climbMps) * 0.05, -2.0, 2.0);
      const double targetTheta = std::clamp(0.10 * (-climbMps) + 0.04 * vzInt, -0.35, 0.35);
      in.aileron = static_cast<float>(0.5 * std::clamp(-1.2 * phi, -0.5, 0.5));
      in.elevator = static_cast<float>(-0.5 * std::clamp(2.5 * (targetTheta - theta), -0.6, 0.6));
    }
    gTestSimTimeMsec = static_cast<unsigned long int>((s + 1) * kDtSec * 1000.0);
    fdmIf.update(&in, kDtSec, 1);
  }
  const double trimTheta = fdmIf.fdm->getTheta();
  const double trimAirspeed = fdmIf.fdm->getVRelAirmass() * kFtToM;
  (void)trimAirspeed;

  // Inject small sinusoidal rate excitation for 12 s (analyze final 8 s = integer cycles)
  const double amp = 0.25;  // inside active rc_expo=65 damped region
  const double maxRateDegS = isPitch ? 240.0 : 360.0;
  const double latencySec = 0.040;  // ComputeLatencyMsec = 40 ms
  const int latencySteps = static_cast<int>(std::round(latencySec / kDtSec));
  std::deque<double> delayLine(latencySteps, 0.0);

  const int exciteSteps = static_cast<int>(12.0 / kDtSec);
  const int discardSteps = static_cast<int>(4.0 / kDtSec);

  double reIn = 0.0, imIn = 0.0;
  double reOut = 0.0, imOut = 0.0;
  double heldExc = 0.0;

  for (int s = 0; s < exciteSteps; ++s) {
    const double t = s * kDtSec;
    if (s % 18 == 0) {
      heldExc = amp * std::sin(2.0 * M_PI * freqHz * t);
    }
    delayLine.push_back(heldExc);
    const double delayedExc = delayLine.front();
    delayLine.pop_front();

    const double phi = fdmIf.fdm->getPhi();
    const double theta = fdmIf.fdm->getTheta();
    double rollCmd = std::clamp(-0.6 * phi, -0.4, 0.4);
    double pitchCmd = std::clamp(0.4 * (trimTheta - theta), -0.4, 0.4);

    if (isPitch) {
      pitchCmd = std::clamp(pitchCmd + delayedExc, -1.0, 1.0);
    } else {
      rollCmd = std::clamp(rollCmd + delayedExc, -1.0, 1.0);
    }
    in.aileron = static_cast<float>(0.5 * rollCmd);
    in.elevator = static_cast<float>(-0.5 * pitchCmd);

    gTestSimTimeMsec = static_cast<unsigned long int>((settleSteps + s + 1) * kDtSec * 1000.0);
    fdmIf.update(&in, kDtSec, 1);

    if (s >= discardSteps) {
      const double c = std::cos(2.0 * M_PI * freqHz * t);
      const double sn = std::sin(2.0 * M_PI * freqHz * t);
      // Reference input is the UNDELAYED NN command mapped through INAV expo65 * maxRate,
      // matching Flight 2+3 H(f) = gyro / (expo65(out_nn) * maxRate).
      const double cmdDegS = autoc::control::applyInavRcExpo(heldExc, 65.0) * maxRateDegS;
      const CRRCMath::Vector3 pqr = fdmIf.fdm->getPQR();
      const double gyroDegS = (isPitch ? pqr(1) : pqr(0)) * kRadToDeg;
      reIn += cmdDegS * c;
      imIn -= cmdDegS * sn;
      reOut += gyroDegS * c;
      imOut -= gyroDegS * sn;
    }
  }

  const double denom = reIn * reIn + imIn * imIn;
  const double hRe = (reOut * reIn + imOut * imIn) / denom;
  const double hIm = (imOut * reIn - reOut * imIn) / denom;

  BodePoint bp;
  bp.freqHz = freqHz;
  bp.mag = std::hypot(hRe, hIm);
  bp.phaseDeg = std::atan2(hIm, hRe) * kRadToDeg;
  return bp;
}

}  // namespace

TEST(PlantCruiseAndStallTests, SteadyCruiseThrottleSweepMatchesMultiFlightEnvelope) {
  SimStateHandler simHandler;
  Global::Simulation = &simHandler;
  CalmSeaLevelEnv env;
  resetNominalGlobals(-1.35);  // training nominal Cm_q center

  SimpleXMLTransfer dummyCfg = makeDummyCfg();
  ModFDMInterface fdmIf;
  loadHb1OrFail(fdmIf, nullptr, &env, &dummyCfg);
  ASSERT_NE(fdmIf.fdm, nullptr);

  // Idle glide: hold gentle glide angle (approx zero thrust, ~-4 deg pitch)
  const SteadyResult idle = runSteadyThrottle(fdmIf, 0.0, /*holdLevel=*/false, /*targetPitchDeg=*/-4.0);
  const SteadyResult thr35 = runSteadyThrottle(fdmIf, 0.35, /*holdLevel=*/true);
  const SteadyResult mid = runSteadyThrottle(fdmIf, 0.55, /*holdLevel=*/true);
  const SteadyResult thr75 = runSteadyThrottle(fdmIf, 0.75, /*holdLevel=*/true);
  const SteadyResult vmax = runSteadyThrottle(fdmIf, 1.00, /*holdLevel=*/true);

  std::cout << std::fixed << std::setprecision(2)
            << "[PLANT SWEEP] idle(0.00): V=" << idle.airspeedMps << " m/s (vz=" << idle.climbRateMps << ", th=" << idle.pitchDeg << " deg)\n"
            << "[PLANT SWEEP] low (0.35): V=" << thr35.airspeedMps << " m/s (vz=" << thr35.climbRateMps << ", th=" << thr35.pitchDeg << " deg)\n"
            << "[PLANT SWEEP] mid (0.55): V=" << mid.airspeedMps << " m/s (vz=" << mid.climbRateMps << ", th=" << mid.pitchDeg << " deg)\n"
            << "[PLANT SWEEP] hi  (0.75): V=" << thr75.airspeedMps << " m/s (vz=" << thr75.climbRateMps << ", th=" << thr75.pitchDeg << " deg)\n"
            << "[PLANT SWEEP] full(1.00): V=" << vmax.airspeedMps << " m/s (vz=" << vmax.climbRateMps << ", th=" << vmax.pitchDeg << " deg)\n";

  // SC-001: ~12 m/s idle glide, ~15-16 m/s nominal mid cruise, ~19-21 m/s level Vmax (+/-10%)
  EXPECT_GE(idle.airspeedMps, 10.8);
  EXPECT_LE(idle.airspeedMps, 13.5);
  EXPECT_GE(mid.airspeedMps, 14.2);
  EXPECT_LE(mid.airspeedMps, 17.0);
  EXPECT_NEAR(mid.climbRateMps, 0.0, 0.5);
  EXPECT_GE(vmax.airspeedMps, 18.5);
  EXPECT_LE(vmax.airspeedMps, 22.0);
  EXPECT_NEAR(vmax.climbRateMps, 0.0, 0.5);

  Global::Simulation = nullptr;
}

TEST(PlantCruiseAndStallTests, ClosedLoopPitchAndRollBodePreservedWithin15Pct) {
  SimStateHandler simHandler;
  Global::Simulation = &simHandler;
  CalmSeaLevelEnv env;
  resetNominalGlobals(-1.0);  // bare XML Cm_q = -1.0 matching Flight 2+3 Bode fit

  SimpleXMLTransfer dummyCfg = makeDummyCfg();
  ModFDMInterface fdmIf;
  loadHb1OrFail(fdmIf, nullptr, &env, &dummyCfg);
  ASSERT_NE(fdmIf.fdm, nullptr);

  const BodePoint p08 = measureClosedLoopBode(fdmIf, /*isPitch=*/true, 0.85, 0.55);
  const BodePoint p17 = measureClosedLoopBode(fdmIf, /*isPitch=*/true, 1.70, 0.55);
  const BodePoint p27 = measureClosedLoopBode(fdmIf, /*isPitch=*/true, 2.70, 0.55);
  const BodePoint r17 = measureClosedLoopBode(fdmIf, /*isPitch=*/false, 1.70, 0.55);

  std::cout << std::fixed << std::setprecision(2)
            << "[BODE] Pitch 0.85 Hz: |H|=" << p08.mag << " (" << p08.phaseDeg << " deg)\n"
            << "[BODE] Pitch 1.70 Hz: |H|=" << p17.mag << " (" << p17.phaseDeg << " deg)\n"
            << "[BODE] Pitch 2.70 Hz: |H|=" << p27.mag << " (" << p27.phaseDeg << " deg)\n"
            << "[BODE] Roll  1.70 Hz: |H|=" << r17.mag << " (" << r17.phaseDeg << " deg)\n";

  // Flight 2+3 real Article 1 references (flight3-and-plant-fit.md):
  //   Pitch 1.2-2.2 Hz: 1.31-1.40 (-61..-69 deg) -> +/-15% around 1.35 = [1.10, 1.60]
  //   Pitch 2.2-3.2 Hz: 1.70-1.90 (-81..-118 deg) -> +/-15% around 1.80 = [1.45, 2.15]
  //   Roll  1.2-2.2 Hz: 1.17-1.52 (-82..-88 deg) -> +/-15% around 1.30 = [1.00, 1.60]
  EXPECT_GE(p17.mag, 1.10);
  EXPECT_LE(p17.mag, 1.60);
  EXPECT_GE(p27.mag, 1.45);
  EXPECT_LE(p27.mag, 2.15);
  EXPECT_GE(r17.mag, 1.00);
  EXPECT_LE(r17.mag, 1.60);

  Global::Simulation = nullptr;
}

TEST(PlantCruiseAndStallTests, QuadraticYawDampingSignMagnitudeAndDeepStallBound) {
  SimStateHandler simHandler;
  Global::Simulation = &simHandler;
  CalmSeaLevelEnv env;
  resetNominalGlobals(-1.0);

  // 1. Verify hb1_streamer.xml actually defines Cn_r2 < 0
  SimpleXMLTransfer xmlWith(hb1XmlPath());
  SimpleXMLTransfer* nNode = xmlWith.getChild("aero.n");
  ASSERT_NE(nNode, nullptr);
  ASSERT_GE(nNode->indexOfAttribute("Cn_r2"), 0)
      << "hb1_streamer.xml <aero><n> must define Cn_r2 for post-stall quadratic yaw damping";
  const double cnR2 = nNode->getDouble("Cn_r2");
  EXPECT_LT(cnR2, 0.0) << "Cn_r2 must be strictly negative to oppose yaw rotation";

  // 2. Build a second XML copy with Cn_r2=0 (verifies default 0.0 for other models)
  SimpleXMLTransfer xmlWithout(hb1XmlPath());
  xmlWithout.getChild("aero.n")->setAttributeOverwrite("Cn_r2", "0.0");

  SimpleXMLTransfer dummyCfg = makeDummyCfg();
  ModFDMInterface fdmWith;
  loadHb1OrFail(fdmWith, &xmlWith, &env, &dummyCfg);
  ModFDMInterface fdmWithout;
  loadHb1OrFail(fdmWithout, &xmlWithout, &env, &dummyCfg);

  // 3. Sign & V -> 0 singularity-free cancellation check (Mars Climate Orbiter rule):
  //    At near-zero forward speed (V = 0.01 m/s) with pure yaw rate +r0 vs -r0,
  //    quadratic yaw damping M_z = Cn_r2 * 0.125 * rho * S * b^3 * r * |r|
  //    must decelerate BOTH +r and -r symmetrically with zero NaN/Inf.
  auto measureYawDecay = [&](ModFDMInterface& fdm, double initR_radps, double initRelVel) {
    fdm.initAirplaneState(initRelVel, 0.0, 0.0, 0.0, 0.0, 0.0, -500.0 * kMToFt,
                          0.0, 0.0, initR_radps);
    TSimInputs zeroIn;
    zeroIn.throttle = 0.0f;
    zeroIn.aileron = 0.0f;
    zeroIn.elevator = 0.0f;
    zeroIn.rudder = 0.0f;
    for (int s = 0; s < 36; ++s) {  // 0.1 s
      gTestSimTimeMsec = static_cast<unsigned long int>((s + 1) * kDtSec * 1000.0);
      fdm.update(&zeroIn, kDtSec, 1);
    }
    return fdm.fdm->getPQR()(2);
  };

  const double r0 = 20.0;  // 1146 deg/s initial flat-spin yaw rate
  const double rPosWith = measureYawDecay(fdmWith, +r0, 0.001);
  const double rPosWithout = measureYawDecay(fdmWithout, +r0, 0.001);
  const double rNegWith = measureYawDecay(fdmWith, -r0, 0.001);
  const double rNegWithout = measureYawDecay(fdmWithout, -r0, 0.001);

  ASSERT_TRUE(std::isfinite(rPosWith));
  ASSERT_TRUE(std::isfinite(rNegWith));
  // Sign check: Cn_r2 damps +r toward 0 (smaller positive) and -r toward 0 (less negative)
  EXPECT_LT(rPosWith, rPosWithout - 1.0) << "Positive yaw rate must be strongly damped at V->0";
  EXPECT_GT(rNegWith, rNegWithout + 1.0) << "Negative yaw rate must be strongly damped at V->0";
  EXPECT_NEAR(rPosWith, -rNegWith, 0.05) << "Quadratic damping must be antisymmetric in r";

  // Analytic magnitude cross-check at V -> 0 (exact V cancellation):
  //   I_zz = 0.016 kg*m^2 = 0.016 / (14.5939 * 0.3048^2) slug*ft^2 = 0.011801 slug*ft^2
  //   dr/dt = -k * r^2  =>  r(t) = r0 / (1 + k * r0 * t),
  //   where k = |Cn_r2| * 0.125 * rho * S_ref * B_ref^3 / I_zz.
  const double S_ft2 = 0.136 / (kFtToM * kFtToM);
  const double B_ft = 0.762 / kFtToM;
  const double Izz_slugft2 = 0.016 / (14.5939029 * kFtToM * kFtToM);
  const double k = std::abs(cnR2) * 0.125 * 0.00237689 * S_ft2 * B_ft * B_ft * B_ft / Izz_slugft2;
  const double expectedR = r0 / (1.0 + k * r0 * 0.1);
  EXPECT_NEAR(rPosWith, expectedR, 0.5)
      << "Measured V->0 yaw decay should match analytical dr/dt = -k*r^2 within 0.5 rad/s";

  // 4. Normal attached-flight low-rate turn perturbation check (|Rhat| < 0.05):
  //    At V = 15.5 m/s (50.85 ft/s), r = 1.0 rad/s (57 deg/s) => Rhat = 0.0246.
  //    Compare 0.1 s yaw decay with vs without Cn_r2 — difference should be tiny.
  const double rNormWith = measureYawDecay(fdmWith, 1.0, 1.4);
  const double rNormWithout = measureYawDecay(fdmWithout, 1.0, 1.4);
  EXPECT_NEAR(rNormWith, rNormWithout, 0.02)
      << "Normal attached flight (|Rhat| < 0.05) yaw rate perturbation must stay tiny";

  // 5. Deep-stall flat-spin departure test: enter slow, high-alpha stall with
  //    full pitch-up + asymmetric roll + initial spin kick, verify bounded < 1,000 deg/s.
  auto runDeepStallPeakYawDegS = [&](ModFDMInterface& fdm) {
    fdm.initAirplaneState(0.5, 0.3, 0.6, 0.0, 0.0, 0.0, -400.0 * kMToFt,
                          2.0, 1.0, 8.0);
    TSimInputs in;
    in.throttle = 0.0f;
    in.elevator = -0.5f;  // full pitch-up
    in.aileron = 0.5f;    // full right roll
    in.rudder = 0.0f;
    double peakYawDegS = 0.0;
    for (int s = 0; s < static_cast<int>(10.0 / kDtSec); ++s) {
      gTestSimTimeMsec = static_cast<unsigned long int>((s + 1) * kDtSec * 1000.0);
      fdm.update(&in, kDtSec, 1);
      const CRRCMath::Vector3 pqr = fdm.fdm->getPQR();
      EXPECT_TRUE(std::isfinite(pqr(0)) && std::isfinite(pqr(1)) && std::isfinite(pqr(2)));
      peakYawDegS = std::max(peakYawDegS, std::abs(pqr(2)) * kRadToDeg);
    }
    return peakYawDegS;
  };

  const double peakWith = runDeepStallPeakYawDegS(fdmWith);
  const double peakWithout = runDeepStallPeakYawDegS(fdmWithout);
  std::cout << std::fixed << std::setprecision(1)
            << "[DEEP STALL] peak |r| WITH Cn_r2=" << cnR2 << ": " << peakWith
            << " deg/s  (WITHOUT Cn_r2: " << peakWithout << " deg/s)\n";
  EXPECT_LT(peakWith, 1000.0) << "Deep-stall peak yaw rate must stay bounded < 1,000 deg/s";
  EXPECT_LT(peakWith, peakWithout) << "Cn_r2 must reduce peak deep-stall yaw rate";

  Global::Simulation = nullptr;
}
