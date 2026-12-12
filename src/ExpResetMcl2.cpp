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

#include "emcl2/ExpResetMcl2.hpp"

#include <algorithm>
#include <cmath>
#include <iostream>
#include <random>
#include <vector>

#include <rclcpp/rclcpp.hpp>

namespace emcl2
{
ExpResetMcl2::ExpResetMcl2(
  const Pose & p, int num, const Scan & scan, const std::shared_ptr<OdomModel> & odom_model,
  const std::shared_ptr<LikelihoodFieldMap> & map, double alpha_th,
  double expansion_radius_position, double expansion_radius_orientation, double extraction_rate,
  double range_threshold, bool sensor_reset, bool enable_expansion_resetting)
: Mcl::Mcl(p, num, scan, odom_model, map),
  alpha_threshold_(alpha_th),
  expansion_radius_position_(expansion_radius_position),
  expansion_radius_orientation_(expansion_radius_orientation),
  extraction_rate_(extraction_rate),
  range_threshold_(range_threshold),
  sensor_reset_(sensor_reset),
  enable_expansion_resetting_(enable_expansion_resetting)
{
}

ExpResetMcl2::~ExpResetMcl2() {}

void ExpResetMcl2::sensorUpdate(double lidar_x, double lidar_y, double lidar_t, bool inv)
{
  if (processed_seq_ == scan_.seq_) {
    return;
  }

  Scan scan;
  scan = scan_;

  scan.lidar_pose_x_ = lidar_x;
  scan.lidar_pose_y_ = lidar_y;
  scan.lidar_pose_yaw_ = lidar_t;

  double origin = inv ? scan.angle_max_ : scan.angle_min_;
  int sgn = inv ? -1 : 1;
  for(size_t i = 0; i < scan.ranges_.size() ; i++) {
    scan.directions_16bit_.push_back(Pose::get16bitRepresentation(
                        origin + sgn * i * scan.angle_increment_));
  }

  double valid_pct = 0.0;
  int valid_beams = scan.countValidBeams(&valid_pct);
  if (valid_beams == 0) {
    return;
  }

  // Decide k once so both evaluations of this scan use the same value.
  const double k = effectiveLikelihoodExponent();
  applyLikelihood(scan, k);

  alpha_ = nonPenetrationRate(static_cast<int>(particles_.size() * extraction_rate_), map_.get(),
      scan);
  RCLCPP_DEBUG(rclcpp::get_logger("emcl2_node"), "ALPHA: %f / %f", alpha_, alpha_threshold_);
  last_injected_ = 0;
  if (enable_expansion_resetting_ && alpha_ < alpha_threshold_) {
    RCLCPP_INFO(rclcpp::get_logger("emcl2_node"), "RESET");
    expansionReset();
    // Global localization already scatters particles; do not count during it.
    if (global_localizing_) {
      endEscalationStreak();
    } else if (escalation_count_ > 0) {
      consecutive_resets_++;
      if (consecutive_resets_ >= escalation_count_) {
        if (injected_scans_ == 0) {
          RCLCPP_INFO(
            rclcpp::get_logger("emcl2_node"),
            "Expansion reset escalation started: %d consecutive expansion resets, "
            "replacing %.0f%% of the particles with uniform samples on each reset",
            consecutive_resets_, kEscalationInjectionRate * 100.0);
        }
        injectUniformParticles();
        injected_scans_++;
      }
      // The next reset starts (or continues) the injection. k is decided at the
      // top of a scan, so k = 1 has to be in effect one scan ahead.
      if (consecutive_resets_ >= escalation_count_ - 1 && global_converged_stddev_ > 0.0 &&
        !escalation_tempering_)
      {
        escalation_tempering_ = true;
        tempering_armed_now_ = true;
        RCLCPP_INFO(
          rclcpp::get_logger("emcl2_node"),
          "Escalation tempering started: likelihood_exponent 1 is used until the position "
          "spread falls below %f m", global_converged_stddev_);
      }
    }
    applyLikelihood(scan, k);
  } else {
    endEscalationStreak();
  }

  if (normalizeBelief() > 0.000001) {
    resampling();
  } else {
    resetWeight();
  }

  if (escalation_tempering_ && !tempering_armed_now_ && last_injected_ == 0 &&
    positionSpread() < global_converged_stddev_)
  {
    endEscalationTempering(true);
  }
  tempering_armed_now_ = false;

  if (global_localizing_) {
    const double spread = positionSpread();
    updateGlobalLocalizationState();
    if (!global_localizing_) {
      RCLCPP_INFO(
        rclcpp::get_logger("emcl2_node"),
        "Global localization converged (position spread %f m < %f m); "
        "likelihood_exponent %f is now in effect",
        spread, global_converged_stddev_, likelihood_exponent_);
    }
  }

  processed_seq_ = scan_.seq_;
}

double ExpResetMcl2::nonPenetrationRate(int skip, LikelihoodFieldMap * map, Scan & scan)
{
  if (skip < 1) {
    skip = 1;
  }

  static uint16_t shift = 0;
  const int start = shift % skip;
  const int n = (static_cast<int>(particles_.size()) - start + skip - 1) / skip;
  int counter = 0;
  int penetrating = 0;
#ifdef _OPENMP
  #pragma omp parallel for schedule(dynamic) reduction(+ : counter, penetrating)
#endif
  for (int k = 0; k < n; k++) {
    counter++;
    if (particles_[start + k * skip].wallConflict(
        map, scan, range_threshold_, sensor_reset_, phantom_robust_))
    {
      penetrating++;
    }
  }
  shift++;

  RCLCPP_DEBUG(rclcpp::get_logger("emcl2_node"), "%d %d", penetrating, counter);
  return static_cast<double>((counter - penetrating)) / counter;
}

void ExpResetMcl2::expansionReset(void)
{
  std::uniform_real_distribution<double> ud(-1.0, 1.0);
  for (auto & p : particles_) {
    double length = ud(rng_) * expansion_radius_position_;
    double direction = ud(rng_) * M_PI;

    p.p_.x_ += length * cos(direction);
    p.p_.y_ += length * sin(direction);
    p.p_.t_ += ud(rng_) * expansion_radius_orientation_;
    p.w_ = 1.0 / particles_.size();
  }
}

void ExpResetMcl2::injectUniformParticles(void)
{
  const int num = static_cast<int>(particles_.size());
  const int m = std::max(1, static_cast<int>(num * kEscalationInjectionRate));
  std::vector<Pose> poses;
  map_->drawFreePoses(m, poses);
  // Evenly spaced indices so that the replaced particles do not depend on their order.
  for (size_t i = 0; i < poses.size(); i++) {
    Particle & p = particles_[i * num / poses.size()];
    p.p_ = poses[i];
    p.w_ = 1.0 / num;
  }
  last_injected_ = static_cast<int>(poses.size());
}

void ExpResetMcl2::endEscalationStreak(void)
{
  if (injected_scans_ > 0) {
    RCLCPP_INFO(
      rclcpp::get_logger("emcl2_node"),
      "Expansion reset escalation ended: uniform samples were injected in %d scans",
      injected_scans_);
  }
  consecutive_resets_ = 0;
  injected_scans_ = 0;
}

void ExpResetMcl2::endEscalationTempering(bool log_spread)
{
  if (!escalation_tempering_) {
    return;
  }
  escalation_tempering_ = false;
  if (log_spread) {
    RCLCPP_INFO(
      rclcpp::get_logger("emcl2_node"),
      "Escalation tempering ended: position spread %f m < %f m; "
      "likelihood_exponent %f is now in effect",
      positionSpread(), global_converged_stddev_, likelihood_exponent_);
  } else {
    RCLCPP_INFO(
      rclcpp::get_logger("emcl2_node"),
      "Escalation tempering ended: the particles were replaced");
  }
}

void ExpResetMcl2::applyLikelihood(Scan & scan, double k)
{
  const int num = static_cast<int>(particles_.size());
  if (k == 1.0) {
#ifdef _OPENMP
    #pragma omp parallel for
#endif
    for (int i = 0; i < num; i++) {
      particles_[i].w_ *= particles_[i].likelihood(map_.get(), scan);
    }
    return;
  }

  // For k != 1 the factor (L/L_max)^k is <= 1, so the weight sum shrinks by a factor of at most 1.
  // w *= (L_i / L_max)^k. Dividing by L_max keeps the best particle at a factor
  // of 1, so the weight sum does not underflow for a large k.
  std::vector<double> lik(num);
#ifdef _OPENMP
  #pragma omp parallel for
#endif
  for (int i = 0; i < num; i++) {
    lik[i] = particles_[i].likelihood(map_.get(), scan);
  }
  double lik_max = 0.0;
  for (int i = 0; i < num; i++) {
    lik_max = std::max(lik_max, lik[i]);
  }
  for (int i = 0; i < num; i++) {
    particles_[i].w_ *= (lik_max > 0.0) ? std::pow(lik[i] / lik_max, k) : 0.0;
  }
}

}  // namespace emcl2
