#pragma once

#include <dwal_planner/msg/cluster_group.hpp>
#include <dwal_planner/msg/path_cluster.hpp>
#include <dwal_planner/msg/path.hpp>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <iterator>
#include <limits>
#include <numeric>
#include <utility>
#include <vector>

class DWALClusterIntentEstimator
{
public:
  struct Params
  {
    // Prior (sticky + distance-aware redistribution)
    double alpha = 0.8;        // persistence
    double beta  = 2.0;        // exp(-beta*|dphi|) sharpness

    // Likelihood (split-normal around cluster's min-cost phi_C)
    double eta       = 0.5;    // sigma scaling from span
    double sigma_min = 0.03;   // lower bound for sigma

    // Optional gating
    double min_confidence = 0.0;
  };

  struct Result
  {
    bool valid = false;
    int cluster_index = -1;     // index in msg.clusters
    double confidence = 0.0;    // posterior mass at MAP cluster
    std::vector<double> belief; // full posterior belief over clusters
  };

  explicit DWALClusterIntentEstimator(const Params& p) : p_(p) {}

  void reset()
  {
    belief_.clear();
    prev_ids_.clear();
    prev_phiMean_.clear();
  }

  Result update(double phi_user, const dwal_planner::msg::ClusterGroup& msg)
  {
    Result out;

    const size_t Kt = msg.clusters.size();
    if (Kt == 0) return out;

    // --- Extract cluster representative geometry for time t ---
    //  - id_i       = cluster identifier
    //  - phi_k_i    = minimum path angle
    //  - phi_l_i    = maximum path angle
    //  - phi_C_i    = minimum-cost path angle (likelihood)
    //  - phi_mean_i = mean path angle (transition model)

    std::vector<uint32_t> ids;
    std::vector<double> phi_k, phi_l, phi_C, phi_mean;

    ids.reserve(Kt);
    phi_k.reserve(Kt);
    phi_l.reserve(Kt);
    phi_C.reserve(Kt);
    phi_mean.reserve(Kt);

    for (const auto& c : msg.clusters) {
      if (c.paths.empty()) {
        // Keep placeholders to preserve indexing with msg.clusters
        ids.push_back(c.id);
        phi_k.push_back(0.0);
        phi_l.push_back(0.0);
        phi_C.push_back(0.0);
        phi_mean.push_back(0.0);
        continue;
      }

      double pk =  std::numeric_limits<double>::infinity();
      double pl = -std::numeric_limits<double>::infinity();
      int min_cost = std::numeric_limits<int>::max();

      // Determine angular bounds and minimum path cost
      for (const auto& p : c.paths) {
        pk = std::min(pk, p.phi);
        pl = std::max(pl, p.phi);
        min_cost = std::min(min_cost, static_cast<int>(p.cost));
      }

      // Mean cluster angle
      const double pMean = 0.5 * (pk + pl);

      // Select minimum-cost path closest to the cluster mean
      double pC = 0.0;
      double min_dist = std::numeric_limits<double>::infinity();

      for (const auto& p : c.paths) {
        if (p.cost == min_cost) {
          const double dist = std::abs(p.phi - pMean);

          if (dist < min_dist) {
            min_dist = dist;
            pC = p.phi;
          }
        }
      }

      ids.push_back(c.id);
      phi_k.push_back(pk);
      phi_l.push_back(pl);
      phi_C.push_back(pC);
      phi_mean.push_back(pMean);
    }

    // --- Initialize belief uniformly on first valid call (Eq. 5) ---
    if (belief_.empty() || prev_ids_.empty()) {
      belief_.assign(Kt, 1.0 / std::max<size_t>(1, Kt));
      prev_ids_ = ids;
      prev_phiMean_ = phi_mean;

      // Pick MAP
      const auto [idx, conf] = argmax(belief_);

      out.valid = true;
      out.cluster_index = static_cast<int>(idx);
      out.confidence = conf;
      out.belief = belief_;

      if (out.confidence < p_.min_confidence) out = Result{};

      return out;
    }

    // Prior is defined over the current cluster set (Eq. 6)
    std::vector<double> prior(Kt, 0.0);

    // --- Prior update: sticky + distance-aware transitions ---
    // Matched successor (Eq. 8):
    //   alpha assigned to the matched cluster.
    //   (1-alpha) redistributed among the remaining clusters.
    //
    // Unmatched successor (Eq. 9):
    //   Full probability mass redistributed among all current clusters.
    //
    // Redistribution weights are based on the angular distance
    // between cluster mean angles (Eq. 7).

    for (size_t j = 0; j < prev_ids_.size(); ++j) {
      const double bj = (j < belief_.size()) ? belief_[j] : 0.0;
      if (bj <= 0.0) continue;

      const uint32_t prev_id = prev_ids_[j];
      const double prev_phiMean = prev_phiMean_[j];

      // Find matched successor by cluster ID
      int match = -1;

      for (size_t i = 0; i < Kt; ++i) {
        if (ids[i] == prev_id) {
          match = static_cast<int>(i);
          break;
        }
      }

      // Assign persistence probability to matched successor
      const double sticky_mass = (match >= 0) ? p_.alpha : 0.0;

      if (match >= 0) {
        prior[static_cast<size_t>(match)] += sticky_mass * bj;
      }

      const double spread_mass = 1.0 - sticky_mass;

      // Compute distance-aware redistribution weights
      double Z = 0.0;
      std::vector<double> w(Kt, 0.0);

      for (size_t i = 0; i < Kt; ++i) {
        // Exclude matched successor from redistribution
        if (match >= 0 && static_cast<int>(i) == match) {
          w[i] = 0.0;
          continue;
        }

        // Angular distance between cluster mean angles (Eq. 7)
        const double d = std::abs(phi_mean[i] - prev_phiMean);

        w[i] = std::exp(-p_.beta * d);
        Z += w[i];
      }

      if (Z < 1e-12) {
        // Degenerate case
        if (match >= 0) {
          // Assign all remaining probability mass to the match
          prior[static_cast<size_t>(match)] += (1.0 - p_.alpha) * bj;
        } else {
          // Uniform redistribution
          const double u = 1.0 / std::max<size_t>(1, Kt);

          for (size_t i = 0; i < Kt; ++i) {
            prior[i] += bj * u;
          }
        }
      } else {
        // Normalized distance-aware redistribution
        for (size_t i = 0; i < Kt; ++i) {
          if (match >= 0 && static_cast<int>(i) == match) continue;

          prior[i] += spread_mass * bj * (w[i] / Z);
        }
      }
    }

    normalizeInPlace(prior);

    // --- Likelihood: split-normal around phi_C (Eqs. 12-14) ---
    // Compute posterior in the log domain for numerical stability
    std::vector<double> post(Kt, 0.0);
    std::vector<double> log_post(
      Kt, -std::numeric_limits<double>::infinity());

    double max_log_post = -std::numeric_limits<double>::infinity();

    for (size_t i = 0; i < Kt; ++i) {
      if (!msg.clusters[i].paths.empty() && prior[i] > 0.0) {

        // Asymmetric spreads with lower bounds (Eqs. 13-14)
        const double sigmaL = std::max(
          p_.eta * (phi_C[i] - phi_k[i]), p_.sigma_min);

        const double sigmaR = std::max(
          p_.eta * (phi_l[i] - phi_C[i]), p_.sigma_min);

        const double d = phi_user - phi_C[i];
        const double sigma = (phi_user <= phi_C[i]) ? sigmaL : sigmaR;

        // Unnormalized log-posterior (Eqs. 10, 12)
        log_post[i] = std::log(prior[i])
                    - 0.5 * d * d / (sigma * sigma);

        max_log_post = std::max(max_log_post, log_post[i]);
      }
    }

    // Max subtraction prevents numerical underflow
    if (std::isfinite(max_log_post)) {
      for (size_t i = 0; i < Kt; ++i) {
        post[i] = std::exp(log_post[i] - max_log_post);
      }

      normalizeInPlace(post);
    } else {
      // Fall back to prior if no valid posterior exists
      post = prior;
    }

    // Store posterior and current cluster geometry for next iteration
    belief_ = post;
    prev_ids_ = ids;
    prev_phiMean_ = phi_mean;

    // --- MAP intent estimation (Eq. 15) ---
    const auto [idx, conf] = argmax(belief_);

    out.valid = true;
    out.cluster_index = static_cast<int>(idx);
    out.confidence = conf;
    out.belief = belief_;

    if (out.confidence < p_.min_confidence) out = Result{};

    return out;
  }

private:
  Params p_;

  std::vector<double> belief_;       // Previous posterior belief
  std::vector<uint32_t> prev_ids_;   // Previous cluster IDs
  std::vector<double> prev_phiMean_; // Previous cluster mean angles

  static void normalizeInPlace(std::vector<double>& v)
  {
    double s = std::accumulate(v.begin(), v.end(), 0.0);

    if (s < 1e-12) {
      const double u = 1.0 / std::max<size_t>(1, v.size());

      for (auto& x : v) x = u;
      return;
    }

    for (auto& x : v) x /= s;
  }

  static std::pair<size_t, double> argmax(const std::vector<double>& v)
  {
    if (v.empty()) return {0, 0.0};

    auto it = std::max_element(v.begin(), v.end());

    return {static_cast<size_t>(std::distance(v.begin(), it)), *it};
  }
};
