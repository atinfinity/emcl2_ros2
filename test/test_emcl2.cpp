// Copyright 2026 emcl2_ros2 developers
// SPDX-FileCopyrightText: 2026 emcl2_ros2 developers
// SPDX-License-Identifier: LGPL-3.0-or-later
//
// This program is free software: you can redistribute it and/or modify
// it under the terms of the GNU Lesser General Public License as published by
// the Free Software Foundation, either version 3 of the License, or
// (at your option) any later version.
//
// This program is distributed in the hope that it will be useful,
// but WITHOUT ANY WARRANTY; without even the implied warranty of
// MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
// GNU Lesser General Public License for more details.
//
// You should have received a copy of the GNU Lesser General Public License
// along with this program.  If not, see <https://www.gnu.org/licenses/>.

#include <gtest/gtest.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <map>
#include <memory>
#include <set>
#include <stdexcept>
#include <vector>

#include <nav_msgs/msg/occupancy_grid.hpp>

#include "emcl2/ExpResetMcl2.hpp"
#include "emcl2/LikelihoodFieldMap.hpp"
#include "emcl2/OdomModel.hpp"
#include "emcl2/Particle.hpp"
#include "emcl2/Pose.hpp"
#include "emcl2/Scan.hpp"

namespace
{

nav_msgs::msg::OccupancyGrid makeMap(int width, int height, double resolution)
{
  nav_msgs::msg::OccupancyGrid map;
  map.info.width = width;
  map.info.height = height;
  map.info.resolution = resolution;
  map.info.origin.position.x = 0.0;
  map.info.origin.position.y = 0.0;
  map.info.origin.orientation.w = 1.0;
  map.data.assign(width * height, 0);
  return map;
}

emcl2::Scan makeScan(void)
{
  emcl2::Scan scan;
  scan.range_min_ = 0.1;
  scan.range_max_ = 10.0;
  scan.scan_increment_ = 1;
  return scan;
}

std::shared_ptr<emcl2::ExpResetMcl2> makePf(int num, const emcl2::Pose & init_pose)
{
  auto map = std::make_shared<emcl2::LikelihoodFieldMap>(makeMap(10, 10, 0.1), 0.2);
  auto om = std::make_shared<emcl2::OdomModel>(0.1, 0.1, 0.1, 0.1);
  return std::make_shared<emcl2::ExpResetMcl2>(
    init_pose, num, makeScan(), om, map, 0.5, 0.1, 0.2, 0.1, 0.1, false, true);
}

// A vertical wall 0.1 m thick at x = 1.0 [m] on a 5 m x 5 m map.
std::shared_ptr<emcl2::LikelihoodFieldMap> makeWallGrid(void)
{
  auto grid = makeMap(100, 100, 0.05);
  for (int y = 0; y < 100; y++) {
    grid.data[y * 100 + 20] = 100;
    grid.data[y * 100 + 21] = 100;
  }
  return std::make_shared<emcl2::LikelihoodFieldMap>(grid, 0.2);
}

// 42 beams over 0.41 rad, all passing through the wall of makeWallGrid()
// when seen from (0.5, 2.0, 0.0).
emcl2::Scan makeScanThroughWall(int scan_increment)
{
  emcl2::Scan scan = makeScan();
  scan.scan_increment_ = scan_increment;
  scan.angle_min_ = -0.2;
  scan.angle_increment_ = 0.01;
  scan.ranges_.assign(42, 3.0);
  for (size_t i = 0; i < scan.ranges_.size(); i++) {
    scan.directions_16bit_.push_back(
      emcl2::Pose::get16bitRepresentation(scan.angle_min_ + i * scan.angle_increment_));
  }
  return scan;
}

}  // namespace

TEST(ScanTest, validRejectsBadRanges)
{
  emcl2::Scan scan = makeScan();

  EXPECT_TRUE(scan.valid(1.0));
  EXPECT_TRUE(scan.valid(0.1));
  EXPECT_TRUE(scan.valid(10.0));
  EXPECT_FALSE(scan.valid(0.05));
  EXPECT_FALSE(scan.valid(11.0));
  EXPECT_FALSE(scan.valid(NAN));
  EXPECT_FALSE(scan.valid(INFINITY));
  EXPECT_FALSE(scan.valid(-INFINITY));
}

TEST(ScanTest, countValidBeams)
{
  emcl2::Scan scan = makeScan();
  scan.ranges_ = {1.0, NAN, 2.0, 20.0, 3.0, 0.05};

  EXPECT_EQ(scan.countValidBeams(), 3);

  scan.scan_increment_ = 2;  // checks indices 0, 2, 4 -> all valid
  EXPECT_EQ(scan.countValidBeams(), 3);
}

TEST(PoseTest, defaultConstructorInitializesMembers)
{
  emcl2::Pose p;
  EXPECT_EQ(p.x_, 0.0);
  EXPECT_EQ(p.y_, 0.0);
  EXPECT_EQ(p.t_, 0.0);
}

TEST(PoseTest, get16bitRepresentation)
{
  EXPECT_EQ(emcl2::Pose::get16bitRepresentation(0.0), 0);
  EXPECT_EQ(emcl2::Pose::get16bitRepresentation(M_PI / 2), 1 << 14);
  EXPECT_EQ(emcl2::Pose::get16bitRepresentation(M_PI), 1 << 15);
  EXPECT_EQ(emcl2::Pose::get16bitRepresentation(-M_PI), 1 << 15);
  EXPECT_EQ(emcl2::Pose::get16bitRepresentation(2 * M_PI), 0);
}

TEST(PoseTest, subtractionNormalizesAngle)
{
  emcl2::Pose a(1.0, 2.0, 3.0);
  emcl2::Pose b(0.5, 0.5, -3.0);
  emcl2::Pose d = a - b;

  EXPECT_DOUBLE_EQ(d.x_, 0.5);
  EXPECT_DOUBLE_EQ(d.y_, 1.5);
  EXPECT_NEAR(d.t_, 6.0 - 2 * M_PI, 1e-9);
}

TEST(LikelihoodFieldMapTest, likelihoodFieldAroundWall)
{
  auto grid = makeMap(10, 10, 0.1);
  grid.data[5 + 5 * 10] = 100;  // wall at cell (5, 5)
  emcl2::LikelihoodFieldMap map(grid, 0.2);

  EXPECT_EQ(map.likelihood(0.55, 0.55), 255);   // on the wall
  EXPECT_EQ(map.likelihood(0.55, 0.65), 127);   // one cell away
  EXPECT_EQ(map.likelihood(0.55, 0.75), 0);     // two cells away (weight 0)
  EXPECT_EQ(map.likelihood(-0.5, -0.5), 0);     // out of the map
  EXPECT_EQ(map.likelihood(5.0, 5.0), 0);       // out of the map
  EXPECT_EQ(map.likelihood(-0.01, 0.55), 0);    // just below origin must not alias into cell 0
  EXPECT_EQ(map.likelihood(0.55, -0.01), 0);    // same for y
}

TEST(LikelihoodFieldMapTest, zeroLikelihoodRangeDoesNotProduceNan)
{
  auto grid = makeMap(10, 10, 0.1);
  grid.data[5 + 5 * 10] = 100;
  emcl2::LikelihoodFieldMap map(grid, 0.0);

  EXPECT_EQ(map.likelihood(0.55, 0.55), 255);
}

TEST(LikelihoodFieldMapTest, drawFreePosesStaysInsideMap)
{
  emcl2::LikelihoodFieldMap map(makeMap(10, 10, 0.1), 0.2);

  std::vector<emcl2::Pose> poses;
  map.drawFreePoses(20, poses);

  ASSERT_EQ(poses.size(), 20u);
  for (const auto & p : poses) {
    EXPECT_GE(p.x_, 0.0);
    EXPECT_LE(p.x_, 1.0);
    EXPECT_GE(p.y_, 0.0);
    EXPECT_LE(p.y_, 1.0);
    EXPECT_GE(p.t_, -M_PI);
    EXPECT_LE(p.t_, M_PI);
  }
}

TEST(MclTest, invalidParticleNumberThrows)
{
  EXPECT_THROW(makePf(0, emcl2::Pose(0.0, 0.0, 0.0)), std::invalid_argument);
  EXPECT_THROW(makePf(-1, emcl2::Pose(0.0, 0.0, 0.0)), std::invalid_argument);
}

TEST(MclTest, meanPoseOfIdenticalParticles)
{
  auto pf = makePf(10, emcl2::Pose(0.3, 0.4, 0.5));

  double x, y, t, xd, yd, td, xy, yt, tx;
  pf->meanPose(x, y, t, xd, yd, td, xy, yt, tx);

  EXPECT_DOUBLE_EQ(x, 0.3);
  EXPECT_DOUBLE_EQ(y, 0.4);
  EXPECT_DOUBLE_EQ(t, 0.5);
  EXPECT_NEAR(xd, 0.0, 1e-12);
  EXPECT_NEAR(yd, 0.0, 1e-12);
  EXPECT_NEAR(td, 0.0, 1e-12);
}

TEST(MclTest, meanPoseWithSingleParticleHasNoNan)
{
  auto pf = makePf(1, emcl2::Pose(0.3, 0.4, 0.5));

  double x, y, t, xd, yd, td, xy, yt, tx;
  pf->meanPose(x, y, t, xd, yd, td, xy, yt, tx);

  EXPECT_FALSE(std::isnan(xd));
  EXPECT_FALSE(std::isnan(yd));
  EXPECT_FALSE(std::isnan(td));
  EXPECT_FALSE(std::isnan(xy));
  EXPECT_FALSE(std::isnan(yt));
  EXPECT_FALSE(std::isnan(tx));
}

TEST(MclTest, meanPoseHandlesAngleWraparound)
{
  auto pf = makePf(2, emcl2::Pose(0.0, 0.0, 0.0));
  pf->particles_[0].p_.t_ = M_PI - 0.05;
  pf->particles_[1].p_.t_ = -M_PI + 0.05;

  double x, y, t, xd, yd, td, xy, yt, tx;
  pf->meanPose(x, y, t, xd, yd, td, xy, yt, tx);

  EXPECT_NEAR(std::fabs(t), M_PI, 0.06);
}

TEST(MclTest, initializeResetsParticles)
{
  auto pf = makePf(10, emcl2::Pose(0.3, 0.4, 0.5));
  pf->initialize(0.7, 0.8, -0.5);

  for (const auto & p : pf->particles_) {
    EXPECT_DOUBLE_EQ(p.p_.x_, 0.7);
    EXPECT_DOUBLE_EQ(p.p_.y_, 0.8);
    EXPECT_DOUBLE_EQ(p.p_.t_, -0.5);
    EXPECT_DOUBLE_EQ(p.w_, 0.1);
  }
}

namespace
{
// Sample mean and covariance of (x, y, yaw). yaw is taken relative to ref_yaw
// (wrapped to [-pi, pi]) so a mean near +-pi needs no circular statistics.
void sampleStats(
  const std::vector<emcl2::Particle> & ps, double ref_yaw, std::array<double, 3> & mean,
  std::array<double, 9> & cov)
{
  mean = {0, 0, 0};
  cov = {0, 0, 0, 0, 0, 0, 0, 0, 0};
  auto v = [&](const emcl2::Particle & p) {
      return std::array<double, 3>{p.p_.x_, p.p_.y_, std::remainder(p.p_.t_ - ref_yaw, 2 * M_PI)};
    };
  for (const auto & p : ps) {
    auto a = v(p);
    for (int i = 0; i < 3; i++) {
      mean[i] += a[i] / ps.size();
    }
  }
  for (const auto & p : ps) {
    auto a = v(p);
    for (int i = 0; i < 3; i++) {
      for (int j = 0; j < 3; j++) {
        cov[3 * i + j] += (a[i] - mean[i]) * (a[j] - mean[j]) / (ps.size() - 1);
      }
    }
  }
}

void expectSampledFrom(double mx, double my, double mt, const std::array<double, 9> & cov)
{
  const int n = 20000;
  auto pf = makePf(n, emcl2::Pose(0, 0, 0));
  ASSERT_TRUE(pf->initialize(mx, my, mt, cov));

  for (const auto & p : pf->particles_) {
    EXPECT_GE(p.p_.t_, -M_PI);
    EXPECT_LE(p.p_.t_, M_PI);
    EXPECT_DOUBLE_EQ(p.w_, 1.0 / n);
  }

  std::array<double, 3> mean;
  std::array<double, 9> sc;
  sampleStats(pf->particles_, mt, mean, sc);
  EXPECT_NEAR(mean[0], mx, 0.02);
  EXPECT_NEAR(mean[1], my, 0.02);
  EXPECT_NEAR(mean[2], 0.0, 0.02);
  for (int i = 0; i < 3; i++) {
    for (int j = 0; j < 3; j++) {
      // 10 % of the true value; for off-diagonals, 10 % of sqrt(var_i * var_j)
      const double tol = 0.1 * std::sqrt(cov[4 * i] * cov[4 * j]);
      EXPECT_NEAR(sc[3 * i + j], cov[3 * i + j], tol) << i << "," << j;
    }
  }
}
}  // namespace

TEST(MclTest, initializeWithCovarianceSamplesGaussian)
{
  // std devs 0.5 m, 0.4 m, 0.3 rad; correlations xy 0.6, xt 0.3, yt -0.4
  const double sx = 0.5, sy = 0.4, st = 0.3;
  const std::array<double, 9> cov = {
    sx * sx, 0.6 * sx * sy, 0.3 * sx * st,
    0.6 * sx * sy, sy * sy, -0.4 * sy * st,
    0.3 * sx * st, -0.4 * sy * st, st * st};
  expectSampledFrom(0.3, -0.2, 0.5, cov);
}

TEST(MclTest, initializeWithCovarianceWrapsYawNearPi)
{
  const double sx = 0.5, sy = 0.4, st = 0.3;
  const std::array<double, 9> cov = {
    sx * sx, 0.6 * sx * sy, 0.0,
    0.6 * sx * sy, sy * sy, 0.0,
    0.0, 0.0, st * st};
  expectSampledFrom(0.0, 0.0, M_PI - 0.05, cov);
  expectSampledFrom(0.0, 0.0, -M_PI + 0.05, cov);
}

TEST(MclTest, initializeWithInvalidCovarianceKeepsParticles)
{
  const double nan = std::nan("");
  const double inf = std::numeric_limits<double>::infinity();
  const std::array<double, 9> bad[] = {
    {nan, 0, 0, 0, 1, 0, 0, 0, 1},
    {1, 0, 0, 0, 1, 0, 0, 0, inf},
    {1, 0.5, 0, 0.1, 1, 0, 0, 0, 1},  // asymmetric
    {1, 2, 0, 2, 1, 0, 0, 0, 1},      // eigenvalue -1
    {-1, 0, 0, 0, 1, 0, 0, 0, 1},     // negative variance
  };
  for (const auto & c : bad) {
    auto pf = makePf(10, emcl2::Pose(0.3, 0.4, 0.5));
    pf->particles_[3].p_ = emcl2::Pose(1.0, 2.0, 3.0);
    pf->particles_[3].w_ = 0.5;
    EXPECT_FALSE(pf->initialize(0.7, 0.8, -0.5, c));
    for (size_t i = 0; i < pf->particles_.size(); i++) {
      const auto & p = pf->particles_[i];
      EXPECT_DOUBLE_EQ(p.p_.x_, i == 3 ? 1.0 : 0.3);
      EXPECT_DOUBLE_EQ(p.p_.y_, i == 3 ? 2.0 : 0.4);
      EXPECT_DOUBLE_EQ(p.p_.t_, i == 3 ? 3.0 : 0.5);
      EXPECT_DOUBLE_EQ(p.w_, i == 3 ? 0.5 : 0.1);
    }
  }
}

TEST(MclTest, initializeWithZeroCovarianceMatchesPlainInitialize)
{
  auto pf = makePf(10, emcl2::Pose(0.3, 0.4, 0.5));
  EXPECT_TRUE(pf->initialize(0.7, 0.8, -0.5, std::array<double, 9>{}));
  for (const auto & p : pf->particles_) {
    EXPECT_DOUBLE_EQ(p.p_.x_, 0.7);
    EXPECT_DOUBLE_EQ(p.p_.y_, 0.8);
    EXPECT_DOUBLE_EQ(p.p_.t_, -0.5);
    EXPECT_DOUBLE_EQ(p.w_, 0.1);
  }
}

TEST(MclTest, initializeAcceptsSemiDefiniteCovariance)
{
  // yaw variance 0: only x and y spread
  auto pf = makePf(1000, emcl2::Pose(0, 0, 0));
  EXPECT_TRUE(pf->initialize(0.0, 0.0, 0.4, {0.04, 0.01, 0, 0.01, 0.04, 0, 0, 0, 0}));
  bool spread = false;
  for (const auto & p : pf->particles_) {
    EXPECT_DOUBLE_EQ(p.p_.t_, 0.4);
    spread = spread || p.p_.x_ != 0.0;
  }
  EXPECT_TRUE(spread);
  // a zero pivot with a non-zero off-diagonal is not semi-definite
  EXPECT_FALSE(pf->initialize(0.0, 0.0, 0.0, {0, 0.1, 0, 0.1, 1, 0, 0, 0, 1}));
}

// The MemoryLifecycleTest cases exercise construction, copy and destruction
// paths intensively. They act as functional tests in a normal build and as
// leak checks when built with -DENABLE_SANITIZER=ON (AddressSanitizer with
// LeakSanitizer).

namespace
{
class ResamplingExposedPf : public emcl2::ExpResetMcl2
{
public:
  using emcl2::ExpResetMcl2::ExpResetMcl2;
  using emcl2::ExpResetMcl2::resampling;
};

// Particles spread in front of the wall at x = 1.0 [m] so that the likelihoods differ.
std::shared_ptr<emcl2::ExpResetMcl2> makeSpreadPf(int n, bool reset_weight, double k)
{
  auto om = std::make_shared<emcl2::OdomModel>(0.1, 0.1, 0.1, 0.1);
  // No expansion reset: the weights only change through the likelihood and resampling.
  auto pf = std::make_shared<emcl2::ExpResetMcl2>(
    emcl2::Pose(0.5, 2.0, 0.0), n, makeScan(), om, makeWallGrid(), 0.0, 0.05, 0.2, 0.5, 0.1,
    false, false);
  pf->setResetWeightAfterResampling(reset_weight);
  pf->setLikelihoodExponent(k);
  for (int i = 0; i < n; i++) {
    pf->particles_[i].p_.x_ = 0.3 + 0.015 * i;
  }
  auto msg = std::make_shared<sensor_msgs::msg::LaserScan>();
  msg->angle_min = -0.2;
  msg->angle_max = 0.2;
  msg->angle_increment = 0.01;
  msg->ranges.assign(41, 0.5);
  pf->setScan(msg);
  return pf;
}

double maxWeightDeviation(const emcl2::ExpResetMcl2 & pf)
{
  double dev = 0.0;
  for (const auto & p : pf.particles_) {
    dev = std::max(dev, std::abs(p.w_ - 1.0 / pf.particles_.size()));
  }
  return dev;
}
}  // namespace

TEST(MclTest, resamplingResetsWeightsToUniform)
{
  const int n = 20;
  auto map = std::make_shared<emcl2::LikelihoodFieldMap>(makeMap(10, 10, 0.1), 0.2);
  auto om = std::make_shared<emcl2::OdomModel>(0.1, 0.1, 0.1, 0.1);
  ResamplingExposedPf pf(
    emcl2::Pose(0.5, 0.5, 0.0), n, makeScan(), om, map, 0.5, 0.1, 0.2, 0.1, 0.1, false, true);
  pf.setResetWeightAfterResampling(true);
  for (int i = 0; i < n; i++) {
    pf.particles_[i].w_ = (i + 1.0) * 2.0 / (n * (n + 1.0));
  }

  pf.resampling();

  for (const auto & p : pf.particles_) {
    EXPECT_DOUBLE_EQ(p.w_, 1.0 / n);
  }
}

TEST(MclTest, resamplingKeepsWeightsByDefault)
{
  const int n = 20;
  auto map = std::make_shared<emcl2::LikelihoodFieldMap>(makeMap(10, 10, 0.1), 0.2);
  auto om = std::make_shared<emcl2::OdomModel>(0.1, 0.1, 0.1, 0.1);
  ResamplingExposedPf pf(
    emcl2::Pose(0.5, 0.5, 0.0), n, makeScan(), om, map, 0.5, 0.1, 0.2, 0.1, 0.1, false, true);
  for (int i = 0; i < n; i++) {
    pf.particles_[i].w_ = (i + 1.0) * 2.0 / (n * (n + 1.0));
  }

  pf.resampling();

  EXPECT_GT(maxWeightDeviation(pf), 1e-3);
}

TEST(MclTest, sensorUpdateLeavesUniformWeightsAfterResampling)
{
  const int n = 20;
  auto pf = makeSpreadPf(n, true, 1.0);

  pf->sensorUpdate(0.0, 0.0, 0.0, false);

  for (const auto & p : pf->particles_) {
    EXPECT_NEAR(p.w_, 1.0 / n, 1e-12);
  }
}

TEST(MclTest, sensorUpdateKeepsNonUniformWeightsByDefault)
{
  const int n = 20;
  auto pf = makeSpreadPf(n, false, 1.0);

  pf->sensorUpdate(0.0, 0.0, 0.0, false);

  EXPECT_GT(maxWeightDeviation(*pf), 1e-3);
}

TEST(MclTest, largeLikelihoodExponentStillResamples)
{
  const int n = 20;
  auto base = makeSpreadPf(n, true, 1.0);
  // Large enough that the raw L^k overflows to inf without the L_max normalization.
  auto sharp = makeSpreadPf(n, true, 100.0);

  base->sensorUpdate(0.0, 0.0, 0.0, false);
  sharp->sensorUpdate(0.0, 0.0, 0.0, false);

  // Falling into resetWeight() would leave every particle where it was (all x distinct).
  auto distinct = [](const emcl2::ExpResetMcl2 & pf) {
      std::set<double> xs;
      for (const auto & p : pf.particles_) {
        xs.insert(p.p_.x_);
      }
      return xs.size();
    };
  EXPECT_LT(distinct(*sharp), static_cast<size_t>(n));
  EXPECT_LE(distinct(*sharp), distinct(*base));
  EXPECT_LT(maxWeightDeviation(*sharp), 1e-12);

  // Without the weight reset the weights left by sensorUpdate stay visible.
  auto kept = makeSpreadPf(n, false, 100.0);
  kept->sensorUpdate(0.0, 0.0, 0.0, false);
  for (const auto & p : kept->particles_) {
    EXPECT_TRUE(std::isfinite(p.w_));
  }
}

namespace
{
class ExponentExposedPf : public emcl2::ExpResetMcl2
{
public:
  using emcl2::ExpResetMcl2::ExpResetMcl2;
  double exponent() const {return likelihood_exponent_;}
};
}  // namespace

TEST(MclTest, nonPositiveOrNanLikelihoodExponentFallsBackToOne)
{
  auto om = std::make_shared<emcl2::OdomModel>(0.1, 0.1, 0.1, 0.1);
  ExponentExposedPf pf(
    emcl2::Pose(0.5, 2.0, 0.0), 5, makeScan(), om, makeWallGrid(), 0.0, 0.05, 0.2, 0.5, 0.1,
    false, false);
  for (double k : {0.0, -2.0, std::numeric_limits<double>::quiet_NaN()}) {
    pf.setLikelihoodExponent(3.0);
    ASSERT_EQ(pf.exponent(), 3.0);
    pf.setLikelihoodExponent(k);
    EXPECT_EQ(pf.exponent(), 1.0);
  }
}

namespace
{
class GlobalModePf : public emcl2::ExpResetMcl2
{
public:
  using emcl2::ExpResetMcl2::ExpResetMcl2;
  double effectiveK() const {return effectiveLikelihoodExponent();}
  double spread() const {return positionSpread();}
  void updateState() {updateGlobalLocalizationState();}
};

std::shared_ptr<GlobalModePf> makeGlobalModePf(int n, double k, double stddev)
{
  auto om = std::make_shared<emcl2::OdomModel>(0.1, 0.1, 0.1, 0.1);
  auto pf = std::make_shared<GlobalModePf>(
    emcl2::Pose(0.5, 2.0, 0.0), n, makeScan(), om, makeWallGrid(), 0.0, 0.05, 0.2, 0.5, 0.1,
    false, false);
  pf->setLikelihoodExponent(k);
  pf->setGlobalLocalizationConvergedStddev(stddev);
  return pf;
}

void gatherParticles(GlobalModePf & pf, double x, double y)
{
  for (auto & p : pf.particles_) {
    p.p_.x_ = x;
    p.p_.y_ = y;
  }
}
}  // namespace

TEST(MclTest, globalModeUsesExponentOneAfterSimpleReset)
{
  auto pf = makeGlobalModePf(50, 6.0, 0.01);
  EXPECT_DOUBLE_EQ(pf->effectiveK(), 6.0);
  pf->simpleReset();
  EXPECT_TRUE(pf->isGlobalLocalizing());
  EXPECT_DOUBLE_EQ(pf->effectiveK(), 1.0);
}

TEST(MclTest, globalModeEndsWhenPositionSpreadIsBelowThreshold)
{
  auto pf = makeGlobalModePf(50, 6.0, 0.3);
  pf->simpleReset();
  ASSERT_GT(pf->spread(), 0.3);
  pf->updateState();
  EXPECT_TRUE(pf->isGlobalLocalizing());
  EXPECT_DOUBLE_EQ(pf->effectiveK(), 1.0);

  gatherParticles(*pf, 0.5, 0.5);
  EXPECT_NEAR(pf->spread(), 0.0, 1e-9);
  pf->updateState();
  EXPECT_FALSE(pf->isGlobalLocalizing());
  EXPECT_DOUBLE_EQ(pf->effectiveK(), 6.0);
}

TEST(MclTest, positionSpreadIsRootOfSummedVariances)
{
  auto pf = makeGlobalModePf(2, 1.0, 0.3);
  pf->particles_[0].p_.x_ = 0.0;
  pf->particles_[0].p_.y_ = 0.0;
  pf->particles_[1].p_.x_ = 0.6;
  pf->particles_[1].p_.y_ = 0.8;
  // var_x = 0.09, var_y = 0.16
  EXPECT_NEAR(pf->spread(), 0.5, 1e-12);
}

TEST(MclTest, initializeLeavesGlobalMode)
{
  auto pf = makeGlobalModePf(50, 6.0, 0.3);
  pf->simpleReset();
  ASSERT_TRUE(pf->isGlobalLocalizing());
  pf->initialize(0.5, 0.5, 0.0);
  EXPECT_FALSE(pf->isGlobalLocalizing());
  EXPECT_DOUBLE_EQ(pf->effectiveK(), 6.0);

  pf->simpleReset();
  ASSERT_TRUE(pf->isGlobalLocalizing());
  EXPECT_TRUE(pf->initialize(0.5, 0.5, 0.0, {0.01, 0, 0, 0, 0.01, 0, 0, 0, 0.01}));
  EXPECT_FALSE(pf->isGlobalLocalizing());
}

TEST(MclTest, nonPositiveThresholdNeverEntersGlobalMode)
{
  for (double stddev : {0.0, -1.0}) {
    auto pf = makeGlobalModePf(50, 6.0, stddev);
    pf->simpleReset();
    EXPECT_FALSE(pf->isGlobalLocalizing());
    EXPECT_DOUBLE_EQ(pf->effectiveK(), 6.0);
  }
}

TEST(MclTest, sensorUpdateLeavesGlobalModeOnlyAfterConvergence)
{
  const int n = 50;
  auto pf = makeGlobalModePf(n, 6.0, 0.01);
  auto msg = std::make_shared<sensor_msgs::msg::LaserScan>();
  msg->angle_min = -0.2;
  msg->angle_max = 0.2;
  msg->angle_increment = 0.01;
  msg->ranges.assign(41, 0.5);
  pf->setScan(msg);

  pf->simpleReset();
  pf->sensorUpdate(0.0, 0.0, 0.0, false);
  EXPECT_TRUE(pf->isGlobalLocalizing());

  gatherParticles(*pf, 0.5, 2.0);
  pf->clearProcessedScan();
  pf->sensorUpdate(0.0, 0.0, 0.0, false);
  EXPECT_FALSE(pf->isGlobalLocalizing());
}

namespace
{
// Particles spread in front of the wall as in makeSpreadPf(); returns weight by x after one scan.
std::map<double, double> weightsAfterScan(GlobalModePf & pf)
{
  const int n = static_cast<int>(pf.particles_.size());
  for (int i = 0; i < n; i++) {
    pf.particles_[i].p_.x_ = 0.3 + 0.01 * i;
    pf.particles_[i].p_.y_ = 2.0;
    pf.particles_[i].p_.t_ = 0.0;
  }
  auto msg = std::make_shared<sensor_msgs::msg::LaserScan>();
  msg->angle_min = -0.2;
  msg->angle_max = 0.2;
  msg->angle_increment = 0.01;
  msg->ranges.assign(41, 0.5);
  pf.setScan(msg);
  pf.sensorUpdate(0.0, 0.0, 0.0, false);
  std::map<double, double> w;
  for (const auto & p : pf.particles_) {
    w[p.p_.x_] = p.w_;
  }
  return w;
}
}  // namespace

TEST(MclTest, sensorUpdateWeightsWithExponentOneWhileGlobalLocalizing)
{
  const int n = 40;
  // Reference: k = 1 outside the global mode.
  auto ref = makeGlobalModePf(n, 1.0, 0.01);
  ASSERT_FALSE(ref->isGlobalLocalizing());
  auto ref_w = weightsAfterScan(*ref);

  // Global mode with a configured k = 6 must weigh like k = 1.
  auto global = makeGlobalModePf(n, 6.0, 0.01);
  global->simpleReset();
  ASSERT_TRUE(global->isGlobalLocalizing());
  auto global_w = weightsAfterScan(*global);

  // Outside the global mode the same k = 6 weighs differently.
  auto sharp = makeGlobalModePf(n, 6.0, 0.01);
  ASSERT_FALSE(sharp->isGlobalLocalizing());
  auto sharp_w = weightsAfterScan(*sharp);

  // Resampling picks different survivors, but each survivor's weight is fixed by its x.
  std::vector<double> common;
  for (const auto & kv : global_w) {
    if (ref_w.count(kv.first) && sharp_w.count(kv.first)) {
      common.push_back(kv.first);
    }
  }
  ASSERT_GE(common.size(), 2u);
  const double x0 = common.front();
  bool informative = false;
  for (double x : common) {
    const double r_ref = ref_w[x] / ref_w[x0];
    const double r_global = global_w[x] / global_w[x0];
    const double r_sharp = sharp_w[x] / sharp_w[x0];
    EXPECT_NEAR(r_global, r_ref, 1e-9 * std::max(1.0, r_ref)) << "x " << x;
    if (std::abs(r_sharp - r_ref) > 1e-3 * r_ref) {
      informative = true;
    }
  }
  EXPECT_TRUE(informative);
}

TEST(MemoryLifecycleTest, likelihoodFieldMapConstructDestroyLoop)
{
  auto grid = makeMap(100, 100, 0.05);
  for (int x = 0; x < 100; x++) {
    grid.data[x] = 100;  // wall along the bottom row
  }

  for (int i = 0; i < 100; i++) {
    emcl2::LikelihoodFieldMap map(grid, 0.2);
    EXPECT_EQ(map.likelihood(0.025, 0.025), 255);
  }
}

TEST(MemoryLifecycleTest, likelihoodFieldMapCopyIsSafe)
{
  auto grid = makeMap(10, 10, 0.1);
  grid.data[5 + 5 * 10] = 100;
  emcl2::LikelihoodFieldMap original(grid, 0.2);

  emcl2::LikelihoodFieldMap copy(original);
  emcl2::LikelihoodFieldMap assigned(makeMap(10, 10, 0.1), 0.2);
  assigned = original;

  EXPECT_EQ(copy.likelihood(0.55, 0.55), 255);
  EXPECT_EQ(assigned.likelihood(0.55, 0.55), 255);
}

TEST(MemoryLifecycleTest, particleFilterLifecycleLoop)
{
  for (int i = 0; i < 20; i++) {
    auto pf = makePf(50, emcl2::Pose(0.3, 0.4, 0.5));
    // exercise the map replacement path used when a map is re-received
    pf->setMap(std::make_shared<emcl2::LikelihoodFieldMap>(makeMap(10, 10, 0.1), 0.2));
    pf->motionUpdate(0.1 * i, 0.0, 0.0);
    pf->motionUpdate(0.1 * i + 0.05, 0.02, 0.1);
    pf->initialize(0.5, 0.5, 0.0);
    pf->simpleReset();
  }
}

TEST(MclTest, simpleResetScattersParticlesInsideMap)
{
  auto pf = makePf(10, emcl2::Pose(0.3, 0.4, 0.5));
  pf->simpleReset();

  for (const auto & p : pf->particles_) {
    EXPECT_GE(p.p_.x_, 0.0);
    EXPECT_LE(p.p_.x_, 1.0);
    EXPECT_GE(p.p_.y_, 0.0);
    EXPECT_LE(p.p_.y_, 1.0);
    EXPECT_DOUBLE_EQ(p.w_, 0.1);
  }
}

TEST(ParticleTest, wallConflictUsesTheActualAngularSpanAtEachStride)
{
  auto pf = makePf(1, emcl2::Pose(0.5, 2.0, 0.0));  // fills the shared sin/cos tables
  auto map = makeWallGrid();
  for (int stride : {1, 4}) {
    auto scan = makeScanThroughWall(stride);
    emcl2::Particle p(0.5, 2.0, 0.0, 1.0);
    // random scan order: repeat to visit both
    for (int n = 0; n < 16; n++) {
      EXPECT_TRUE(p.wallConflict(map.get(), scan, 0.3, false)) << "stride " << stride;
      EXPECT_FALSE(p.wallConflict(map.get(), scan, 0.45, false)) << "stride " << stride;
    }
  }
}

TEST(ParticleTest, invalidSampleBreaksAContinuousWallConflict)
{
  auto pf = makePf(1, emcl2::Pose(0.5, 2.0, 0.0));  // fills the shared sin/cos tables
  auto map = makeWallGrid();
  for (int stride : {1, 4}) {
    auto scan = makeScanThroughWall(stride);
    scan.ranges_[20] = NAN;
    emcl2::Particle p(0.5, 2.0, 0.0, 1.0);
    for (int n = 0; n < 16; n++) {
      EXPECT_FALSE(p.wallConflict(map.get(), scan, 0.3, false)) << "stride " << stride;
    }
  }
}

TEST(ParticleTest, bothScanOrdersSampleTheSameBeams)
{
  auto pf = makePf(1, emcl2::Pose(0.5, 2.0, 0.0));  // fills the shared sin/cos tables
  auto map = makeWallGrid();
  auto scan = makeScanThroughWall(4);
  scan.ranges_[21] = 0.3;  // valid but short of the wall; not a sampled index
  emcl2::Particle p(0.5, 2.0, 0.0, 1.0);
  for (int n = 0; n < 64; n++) {
    EXPECT_TRUE(p.wallConflict(map.get(), scan, 0.3, false));
  }
}

namespace
{
// Every scan fires the expansion reset: all particles stand at (0.5, 2.0) and see the
// wall of makeWallGrid() 0.5 m behind where the scan says it is.
std::shared_ptr<emcl2::ExpResetMcl2> makeEscalationPf(int n, int escalation_count)
{
  auto om = std::make_shared<emcl2::OdomModel>(0.1, 0.1, 0.1, 0.1);
  auto pf = std::make_shared<emcl2::ExpResetMcl2>(
    emcl2::Pose(0.5, 2.0, 0.0), n, makeScan(), om, makeWallGrid(), 0.5, 0.0, 0.0, 0.1, 0.1,
    false, true);
  pf->setExpansionResetEscalationCount(escalation_count);
  return pf;
}

// Puts every particle back at the start pose and feeds one scan through the wall.
void firingScan(emcl2::ExpResetMcl2 & pf)
{
  for (auto & p : pf.particles_) {
    p.p_ = emcl2::Pose(0.5, 2.0, 0.0);
  }
  auto msg = std::make_shared<sensor_msgs::msg::LaserScan>();
  msg->angle_min = -0.2;
  msg->angle_max = 0.2;
  msg->angle_increment = 0.01;
  msg->ranges.assign(41, 3.0);
  pf.setScan(msg);
  pf.sensorUpdate(0.0, 0.0, 0.0, false);
}

// A scan that matches the wall, so the expansion reset does not fire.
void quietScan(emcl2::ExpResetMcl2 & pf)
{
  for (auto & p : pf.particles_) {
    p.p_ = emcl2::Pose(0.5, 2.0, 0.0);
  }
  auto msg = std::make_shared<sensor_msgs::msg::LaserScan>();
  msg->angle_min = -0.2;
  msg->angle_max = 0.2;
  msg->angle_increment = 0.01;
  msg->ranges.assign(41, 0.5);
  pf.setScan(msg);
  pf.sensorUpdate(0.0, 0.0, 0.0, false);
}
}  // namespace

TEST(EscalationTest, injectsTenPercentOnlyFromTheNthConsecutiveReset)
{
  const int n = 200;
  const int count = 5;
  auto pf = makeEscalationPf(n, count);
  for (int i = 1; i < count; i++) {
    firingScan(*pf);
    EXPECT_EQ(pf->consecutiveExpansionResets(), i);
    EXPECT_EQ(pf->lastInjectedParticles(), 0) << "scan " << i;
  }
  firingScan(*pf);
  EXPECT_EQ(pf->lastInjectedParticles(), n / 10);
  EXPECT_FALSE(pf->isGlobalLocalizing());
  // The injection continues on every following firing scan.
  firingScan(*pf);
  EXPECT_EQ(pf->lastInjectedParticles(), n / 10);
}

TEST(EscalationTest, aQuietScanResetsTheStreak)
{
  const int count = 4;
  auto pf = makeEscalationPf(100, count);
  for (int i = 0; i < count - 1; i++) {
    firingScan(*pf);
  }
  quietScan(*pf);
  EXPECT_EQ(pf->consecutiveExpansionResets(), 0);
  for (int i = 0; i < count - 1; i++) {
    firingScan(*pf);
    EXPECT_EQ(pf->lastInjectedParticles(), 0);
  }
  firingScan(*pf);
  EXPECT_GT(pf->lastInjectedParticles(), 0);
  quietScan(*pf);
  EXPECT_EQ(pf->lastInjectedParticles(), 0);
  firingScan(*pf);
  EXPECT_EQ(pf->lastInjectedParticles(), 0);
}

TEST(EscalationTest, zeroDisablesTheEscalation)
{
  auto pf = makeEscalationPf(100, 0);
  for (int i = 0; i < 30; i++) {
    firingScan(*pf);
    EXPECT_EQ(pf->lastInjectedParticles(), 0);
    EXPECT_EQ(pf->consecutiveExpansionResets(), 0);
  }
}

TEST(EscalationTest, negativeCountDisablesTheEscalation)
{
  auto pf = makeEscalationPf(100, 3);
  pf->setExpansionResetEscalationCount(-2);
  for (int i = 0; i < 10; i++) {
    firingScan(*pf);
    EXPECT_EQ(pf->lastInjectedParticles(), 0);
  }
}

TEST(EscalationTest, doesNotCountWhileGlobalLocalizing)
{
  auto pf = makeEscalationPf(100, 2);
  pf->setGlobalLocalizationConvergedStddev(1e9);  // converges only after this very scan
  pf->simpleReset();
  ASSERT_TRUE(pf->isGlobalLocalizing());
  firingScan(*pf);
  EXPECT_EQ(pf->consecutiveExpansionResets(), 0);
  EXPECT_EQ(pf->lastInjectedParticles(), 0);
  // Converged now: counting starts from zero.
  ASSERT_FALSE(pf->isGlobalLocalizing());
  firingScan(*pf);
  EXPECT_EQ(pf->consecutiveExpansionResets(), 1);
  EXPECT_EQ(pf->lastInjectedParticles(), 0);
  firingScan(*pf);
  EXPECT_GT(pf->lastInjectedParticles(), 0);
}

namespace
{
class InjectExposedPf : public emcl2::ExpResetMcl2
{
public:
  using emcl2::ExpResetMcl2::ExpResetMcl2;
  void inject() {injectUniformParticles();}
};

std::shared_ptr<InjectExposedPf> makeInjectPf(int n, int escalation_count)
{
  auto om = std::make_shared<emcl2::OdomModel>(0.1, 0.1, 0.1, 0.1);
  auto pf = std::make_shared<InjectExposedPf>(
    emcl2::Pose(0.5, 2.0, 0.0), n, makeScan(), om, makeWallGrid(), 0.5, 0.0, 0.0, 0.1, 0.1,
    false, true);
  pf->setExpansionResetEscalationCount(escalation_count);
  return pf;
}

void startEscalation(emcl2::ExpResetMcl2 & pf, int count)
{
  for (int i = 0; i < count; i++) {
    firingScan(pf);
  }
  ASSERT_EQ(pf.consecutiveExpansionResets(), count);
  ASSERT_GT(pf.lastInjectedParticles(), 0);
}
}  // namespace

TEST(EscalationTest, injectionMovesOnlyEvenlySpacedParticlesToFreeSpace)
{
  const int n = 100;
  auto pf = makeInjectPf(n, 1);
  const emcl2::Pose start(0.5, 2.0, 0.0);
  pf->inject();
  const int m = n / 10;
  ASSERT_EQ(pf->lastInjectedParticles(), m);
  int moved = 0;
  for (int i = 0; i < n; i++) {
    const auto & p = pf->particles_[i];
    const bool is_start = p.p_.x_ == start.x_ && p.p_.y_ == start.y_;
    if (i % (n / m) == 0) {
      EXPECT_FALSE(is_start) << "index " << i;
      // The wall occupies x in [1.0, 1.1) of the 5 m x 5 m map.
      EXPECT_FALSE(p.p_.x_ >= 1.0 && p.p_.x_ < 1.1) << "index " << i;
      EXPECT_GE(p.p_.x_, 0.0);
      EXPECT_LT(p.p_.x_, 5.0);
      EXPECT_GE(p.p_.y_, 0.0);
      EXPECT_LT(p.p_.y_, 5.0);
      moved++;
    } else {
      EXPECT_TRUE(is_start) << "index " << i;
    }
  }
  EXPECT_EQ(moved, m);
}

TEST(EscalationTest, initializeRestartsTheCounting)
{
  const int count = 3;
  auto pf = makeEscalationPf(100, count);
  startEscalation(*pf, count);
  pf->initialize(0.5, 2.0, 0.0);
  EXPECT_EQ(pf->consecutiveExpansionResets(), 0);
  firingScan(*pf);
  EXPECT_EQ(pf->consecutiveExpansionResets(), 1);
  EXPECT_EQ(pf->lastInjectedParticles(), 0);
}

TEST(EscalationTest, initializeWithCovarianceRestartsTheCounting)
{
  const int count = 3;
  auto pf = makeEscalationPf(100, count);
  startEscalation(*pf, count);
  const std::array<double, 9> cov = {0.01, 0, 0, 0, 0.01, 0, 0, 0, 0.01};
  ASSERT_TRUE(pf->initialize(0.5, 2.0, 0.0, cov));
  EXPECT_EQ(pf->consecutiveExpansionResets(), 0);
  firingScan(*pf);
  EXPECT_EQ(pf->lastInjectedParticles(), 0);
}

TEST(EscalationTest, failedInitializeKeepsTheCounting)
{
  const int count = 3;
  auto pf = makeEscalationPf(100, count);
  startEscalation(*pf, count);
  const std::array<double, 9> bad = {-1, 0, 0, 0, 1, 0, 0, 0, 1};
  ASSERT_FALSE(pf->initialize(0.5, 2.0, 0.0, bad));
  EXPECT_EQ(pf->consecutiveExpansionResets(), count);
}

TEST(EscalationTest, simpleResetRestartsTheCountingEvenWithoutGlobalMode)
{
  const int count = 3;
  auto pf = makeEscalationPf(100, count);
  pf->setGlobalLocalizationConvergedStddev(0.0);  // global mode never starts
  startEscalation(*pf, count);
  pf->simpleReset();
  ASSERT_FALSE(pf->isGlobalLocalizing());
  EXPECT_EQ(pf->consecutiveExpansionResets(), 0);
  firingScan(*pf);
  EXPECT_EQ(pf->consecutiveExpansionResets(), 1);
  EXPECT_EQ(pf->lastInjectedParticles(), 0);
}

namespace
{
class TemperingExposedPf : public emcl2::ExpResetMcl2
{
public:
  using emcl2::ExpResetMcl2::ExpResetMcl2;
  double k() const {return effectiveLikelihoodExponent();}
};

std::shared_ptr<TemperingExposedPf> makeTemperingPf(int n, int escalation_count)
{
  auto om = std::make_shared<emcl2::OdomModel>(0.1, 0.1, 0.1, 0.1);
  auto pf = std::make_shared<TemperingExposedPf>(
    emcl2::Pose(0.5, 2.0, 0.0), n, makeScan(), om, makeWallGrid(), 0.5, 0.0, 0.0, 0.1, 0.1,
    false, true);
  pf->setExpansionResetEscalationCount(escalation_count);
  pf->setLikelihoodExponent(6.0);
  return pf;
}

// A scan that matches the wall, with the particles spread 2 m along the wall.
void spreadQuietScan(emcl2::ExpResetMcl2 & pf)
{
  for (size_t i = 0; i < pf.particles_.size(); i++) {
    pf.particles_[i].p_ = emcl2::Pose(0.5, i % 2 ? 1.0 : 3.0, 0.0);
  }
  auto msg = std::make_shared<sensor_msgs::msg::LaserScan>();
  msg->angle_min = -0.2;
  msg->angle_max = 0.2;
  msg->angle_increment = 0.01;
  msg->ranges.assign(41, 0.5);
  pf.setScan(msg);
  pf.sensorUpdate(0.0, 0.0, 0.0, false);
}
}  // namespace

TEST(EscalationTest, temperingStartsOneScanBeforeTheInjection)
{
  const int count = 4;
  auto pf = makeTemperingPf(100, count);
  for (int i = 1; i < count - 1; i++) {
    firingScan(*pf);
    EXPECT_FALSE(pf->isEscalationTempering()) << "scan " << i;
    EXPECT_EQ(pf->k(), 6.0);
  }
  firingScan(*pf);  // reset N-1: the next reset injects
  EXPECT_EQ(pf->lastInjectedParticles(), 0);
  EXPECT_TRUE(pf->isEscalationTempering());
  EXPECT_EQ(pf->k(), 1.0);  // k of the first injecting scan
  firingScan(*pf);
  EXPECT_GT(pf->lastInjectedParticles(), 0);
  EXPECT_TRUE(pf->isEscalationTempering());
}

TEST(EscalationTest, temperingEndsOnlyWhenInjectionStoppedAndSpreadIsSmall)
{
  const int count = 3;
  auto pf = makeTemperingPf(100, count);
  for (int i = 0; i < count; i++) {
    firingScan(*pf);
  }
  ASSERT_TRUE(pf->isEscalationTempering());
  // The injection stopped, but the particles are still spread out.
  spreadQuietScan(*pf);
  EXPECT_EQ(pf->lastInjectedParticles(), 0);
  EXPECT_TRUE(pf->isEscalationTempering());
  EXPECT_EQ(pf->k(), 1.0);
  // Converged and not injecting.
  quietScan(*pf);
  EXPECT_FALSE(pf->isEscalationTempering());
  EXPECT_EQ(pf->k(), 6.0);
}

TEST(EscalationTest, temperingStaysWhileInjecting)
{
  const int count = 3;
  auto pf = makeTemperingPf(100, count);
  for (int i = 1; i <= count + 3; i++) {
    firingScan(*pf);  // particles are at one point, but the injection goes on
    EXPECT_EQ(pf->isEscalationTempering(), i >= count - 1) << "scan " << i;
  }
}

TEST(EscalationTest, temperingNeedsTheGlobalConvergedThreshold)
{
  const int count = 3;
  auto pf = makeTemperingPf(100, count);
  pf->setGlobalLocalizationConvergedStddev(0.0);
  for (int i = 0; i < count + 2; i++) {
    firingScan(*pf);
    EXPECT_FALSE(pf->isEscalationTempering());
    EXPECT_EQ(pf->k(), 6.0);
  }
  EXPECT_GT(pf->lastInjectedParticles(), 0);
}

TEST(EscalationTest, temperingNeverStartsWithoutEscalation)
{
  auto pf = makeTemperingPf(100, 0);
  for (int i = 0; i < 20; i++) {
    firingScan(*pf);
    EXPECT_FALSE(pf->isEscalationTempering());
  }
}

TEST(EscalationTest, initializeAndSimpleResetEndTempering)
{
  const int count = 3;
  auto pf = makeTemperingPf(100, count);
  for (int i = 0; i < count; i++) {
    firingScan(*pf);
  }
  ASSERT_TRUE(pf->isEscalationTempering());
  pf->initialize(0.5, 2.0, 0.0);
  EXPECT_FALSE(pf->isEscalationTempering());
  for (int i = 0; i < count; i++) {
    firingScan(*pf);
  }
  ASSERT_TRUE(pf->isEscalationTempering());
  pf->setGlobalLocalizationConvergedStddev(0.0);
  pf->simpleReset();
  EXPECT_FALSE(pf->isEscalationTempering());
}
