// Copyright 2022 Ryuichi Ueda ryuichiueda@gmail.com
// SPDX-FileCopyrightText: 2022 Ryuichi Ueda ryuichiueda@gmail.com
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

#ifndef EMCL2__MCL_HPP_
#define EMCL2__MCL_HPP_

#include <array>
#include <memory>
#include <random>
#include <sstream>
#include <vector>

#include <nav_msgs/msg/occupancy_grid.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>

#include "emcl2/LikelihoodFieldMap.hpp"
#include "emcl2/OdomModel.hpp"
#include "emcl2/Particle.hpp"

namespace emcl2
{
class Mcl
{
public:
  Mcl(
    const Pose & p, int num, const Scan & scan,
    const std::shared_ptr<OdomModel> & odom_model,
    const std::shared_ptr<LikelihoodFieldMap> & map);
  virtual ~Mcl();

  std::vector<Particle> particles_;
  double alpha_;

  virtual void sensorUpdate(double lidar_x, double lidar_y, double lidar_t, bool inv) = 0;
  void motionUpdate(double x, double y, double t);

  void initialize(double x, double y, double t);
  // Sample the particles from N(mean, cov). cov is the row-major 3x3 covariance
  // of (x [m], y [m], yaw [rad]) given as VARIANCES (not standard deviations).
  // An all-zero cov places every particle at the mean without drawing random
  // numbers. Returns false and leaves the particles untouched if cov is not a
  // finite, symmetric, positive semi-definite matrix.
  bool initialize(double x, double y, double t, const std::array<double, 9> & cov);
  // Lower-triangular Cholesky factor L (cov = L L^T). Accepts positive
  // semi-definite input (zero pivots give zero columns). Returns false when
  // cov is non-finite, asymmetric or has a negative eigenvalue.
  static bool covarianceToCholesky(const std::array<double, 9> & cov, std::array<double, 9> & L);

  void setScan(const sensor_msgs::msg::LaserScan::ConstSharedPtr msg);
  void setMap(const std::shared_ptr<LikelihoodFieldMap> & map);
  void meanPose(
    double & x_mean, double & y_mean, double & t_mean, double & x_var, double & y_var,
    double & t_var, double & xy_cov, double & yt_cov, double & tx_cov);

  // When true, meanPose() reports the pose of the largest spatial cluster of
  // particles (the dominant mode) instead of the mean over all particles. Under
  // a multi-modal belief the plain mean falls between the modes -- a pose that
  // matches none of them -- while the cluster estimate returns one real mode.
  void setEstimateLargestCluster(bool v) {estimate_largest_cluster_ = v;}

  // When true, a beam that crosses a mapped obstacle but still ends on one is not
  // treated as wall penetration -- it is explained by a real wall behind a
  // stale/phantom obstacle in the map. This suppresses spurious expansion resets
  // when the map is out of date, while genuine conflicts (beam ending in open
  // space) are still detected.
  void setPhantomRobustness(bool v) {phantom_robust_ = v;}

  // When true, every particle weight is reset to 1/N right after resampling, so
  // the posterior is carried by the particle density only (not counted twice by
  // density and weight).
  void setResetWeightAfterResampling(bool v) {reset_weight_after_resampling_ = v;}

  // Each particle weight is multiplied by (L_i / L_max)^k in the sensor update.
  // k = 1 keeps the plain likelihood. Non-positive values fall back to 1.
  void setLikelihoodExponent(double k);

  // Global localization mode. simpleReset() enters it; it ends at the first
  // update in which the spread of the particle positions falls below this
  // threshold [m]. While it is on, effectiveLikelihoodExponent() is 1 instead
  // of likelihood_exponent_, so a sharp exponent cannot lock onto a wrong mode
  // while the particles are still scattered over the whole map. A value <= 0
  // disables the mode.
  void setGlobalLocalizationConvergedStddev(double v) {global_converged_stddev_ = v;}
  bool isGlobalLocalizing(void) const {return global_localizing_;}
  // True from the scan before an expansion reset escalation starts injecting
  // uniform particles until they have converged again. While it is on,
  // effectiveLikelihoodExponent() is 1, like during global localization.
  bool isEscalationTempering(void) const {return escalation_tempering_;}

  void simpleReset(void);
  void clearProcessedScan(void) {processed_seq_ = -1;}

  static double cos_[(1 << 16)];
  static double sin_[(1 << 16)];

protected:
  std::unique_ptr<Pose> last_odom_;
  std::unique_ptr<Pose> prev_odom_;

  Scan scan_;
  int processed_seq_;

  std::mt19937 rng_ {std::random_device{}()};

  // Called after initialize() or simpleReset() replaced the whole particle set.
  virtual void onParticlesReplaced(void) {}

  double normalizeAngle(double t);
  void resampling(void);
  double normalizeBelief(void);
  void resetWeight(void);

  bool estimate_largest_cluster_ = false;
  bool phantom_robust_ = false;
  bool reset_weight_after_resampling_ = false;
  double likelihood_exponent_ = 1.0;
  bool global_localizing_ = false;
  bool escalation_tempering_ = false;
  double global_converged_stddev_ = 0.3;
  // k used by the sensor update: 1 in the global localization mode or while
  // escalation_tempering_ is on, otherwise likelihood_exponent_.
  double effectiveLikelihoodExponent(void) const;
  // sqrt(var_x + var_y) over all particles (unweighted).
  double positionSpread(void) const;
  // Leaves the global localization mode once positionSpread() is below the threshold.
  void updateGlobalLocalizationState(void);
  // Collect the particles belonging to the densest spatial cluster.
  void largestClusterParticles(std::vector<const Particle *> & out);

  std::shared_ptr<OdomModel> odom_model_;
  std::shared_ptr<LikelihoodFieldMap> map_;
};

}  // namespace emcl2

#endif  // EMCL2__MCL_HPP_
