#include <gtsam/nonlinear/DoglegOptimizer.h>
#include <gtsam/nonlinear/DoglegOptimizerImpl.h>

#pragma once

#include <algorithm>
#include <limits>

namespace risam {
namespace dogleg_internal {
/** There is currently a bug in GTSAM with the implementation of gtsam::DoglegOptimizerImpl::ComputeDoglegPoint.
 * The details of this bug are outlined in the following github issue: https://github.com/borglab/gtsam/issues/1861
 * A quick summary is that ComputeBlend is not safe to use when the delta is equal to the magnitude of the Gauss
 * Newton Step. Since we need this functionality for Dogleg Line Search we provide a fixed version of the relevant
 * section of GTSAM code.
 *
 * When The bug is fixed in gtsam the contents of this namespace can be removed and the calls below to
 * dogleg_internal::ComputeDoglegPoint can be replaced with calls to the GTSAM version of this function
 *
 * NOTE: The below are adapted from the GTSAM code base, see their LICENSE below:
 *  * GTSAM Copyright 2010, Georgia Tech Research Corporation,
 *  * Atlanta, Georgia 30332-0415
 *  * All Rights Reserved
 *  * Authors: Frank Dellaert, et al. (see THANKS for the full author list)
 *
 *  * See LICENSE for the license information
 */
/* ************************************************************************* */
inline gtsam::VectorValues ComputeBlend(double delta, const gtsam::VectorValues& x_u, const gtsam::VectorValues& x_n,
                                        const bool verbose) {
  // Compute inner products
  const double un = dot(x_u, x_n);
  const double uu = dot(x_u, x_u);
  const double nn = dot(x_n, x_n);

  // Compute quadratic formula terms
  const double a = uu - 2. * un + nn;
  const double b = 2. * (un - uu);
  const double c = uu - delta * delta;
  // OREN: the two steps coincide (a graph of two poses does it), so every blend is the Newton step; the
  // quadratic below would divide by a = 0
  if (a <= std::numeric_limits<double>::epsilon() * (uu + nn)) return x_n;
  double sqrt_b_m4ac = std::sqrt(std::max(0.0, b * b - 4 * a * c));

  // Compute blending parameter
  double tau1 = (-b + sqrt_b_m4ac) / (2. * a);
  double tau2 = (-b - sqrt_b_m4ac) / (2. * a);

  double tau;
  const double eps = std::numeric_limits<double>::epsilon();  // BUG FIX LINE 1
  if (-eps <= tau1 && tau1 <= 1.0 + eps) {                    // BUG FIX LINE 2
    assert(!(0.0 <= tau2 && tau2 <= 1.0));
    tau = tau1;
  } else {
    assert(0.0 <= tau2 && tau2 <= 1.0);
    tau = tau2;
  }

  // Compute blended point
  if (verbose) std::cout << "In blend region with fraction " << tau << " of Newton's method point" << std::endl;
  gtsam::VectorValues blend = (1. - tau) * x_u;
  blend += tau * x_n;
  return blend;
}

inline gtsam::VectorValues ComputeDoglegPoint(double delta, const gtsam::VectorValues& dx_u,
                                              const gtsam::VectorValues& dx_n, const bool verbose) {
  // Get magnitude of each update and find out which segment delta falls in
  assert(delta >= 0.0);
  double deltaSq = delta * delta;
  double x_u_norm_sq = dx_u.squaredNorm();
  double x_n_norm_sq = dx_n.squaredNorm();
  if (verbose)
    std::cout << "Steepest descent magnitude " << std::sqrt(x_u_norm_sq) << ", Newton's method magnitude "
              << std::sqrt(x_n_norm_sq) << std::endl;
  if (deltaSq < x_u_norm_sq) {
    // Trust region is smaller than steepest descent update
    gtsam::VectorValues x_d = std::sqrt(deltaSq / x_u_norm_sq) * dx_u;
    if (verbose)
      std::cout << "In steepest descent region with fraction " << std::sqrt(deltaSq / x_u_norm_sq)
                << " of steepest descent magnitude" << std::endl;
    return x_d;
  } else if (deltaSq < x_n_norm_sq) {
    // Trust region boundary is between steepest descent point and Newton's method point
    return ComputeBlend(delta, dx_u, dx_n, verbose);
  } else {
    assert(deltaSq >= x_n_norm_sq);
    if (verbose) std::cout << "In pure Newton's method region" << std::endl;
    // Trust region is larger than Newton's method point
    return dx_n;
  }
}

}  // namespace dogleg_internal

/// @brief Struct to encapsulate the DoglegLineSearch Algorithm
struct DoglegLineSearch {
  /// @brief The type of search to perform
  enum SearchType { OUTWARD, ORIGINAL_OUTWARD, GOLDEN, GRID };

  /// @brief The Type of search sequence to use for OUTWARD search
  enum SearchSequenceType { ARITHMETIC_FIXED, ARITHMETIC_PROP, GEOMETRIC };

  /// @brief The type of bounds to use for OUTWARD search
  enum SearchBoundsType { FIXED, PROP, SCALED };

  /// @brief Parameters used for DoglegLineSearch
  struct Parameters {
    SearchType search_type{OUTWARD};         // The search type to perform
    SearchSequenceType seq_type{GEOMETRIC};  // The search sequence type to use
    SearchBoundsType bounds_type{SCALED};     // The bounds type to use

    double min_delta{0.02};                   // Minimum allowed small delta
    double max_delta{0.5};                    // Maximum allowed delta
    double step_size{1.5};                   // Increase of trust region for outward steps
    double sufficient_decrease_coeff{1e-4};  // Coefficient for sufficient decrease check
    double num_grid_samples{10};            // Number of samples to use for grid search
    double wildfire_threshold{1e-3};
  };

  template <class Rd>
  static gtsam::DoglegOptimizerImpl::IterationResult OutwardSearch(const Parameters& params,
                                                                   const gtsam::VectorValues& dx_u,
                                                                   const gtsam::VectorValues& dx_n, const Rd& isam2,
                                                                   const gtsam::Values& x0) {
    const double F_init_error = isam2.residual(x0);
    const double gn_step = dx_n.norm();
    const size_t num_vars = dx_n.size();

    double max_step, step;
    if (params.bounds_type == SearchBoundsType::FIXED) {
      /// The search bounds (min_step, max_step) are fixed bounds in units of delta
      max_step = std::min(params.max_delta, gn_step);
      step = std::min(params.min_delta, gn_step);
      step = std::min(step, max_step);  // Edge case min_step > max_step
    } else if (params.bounds_type == SearchBoundsType::PROP) {
      /// The search bounds (min_step, max_step) are given as proportions of the GN step
      max_step = params.max_delta * gn_step;
      step = params.min_delta * gn_step;
      step = std::min(step, max_step);  // Edge case min_step > max_step
    } else if (params.bounds_type == SearchBoundsType::SCALED) {
      /// The search bounds are scaled by the number of variables in the system
      max_step = std::min(params.max_delta * num_vars, gn_step);
      step = std::min(params.min_delta * num_vars, gn_step);
      step = std::min(step, max_step);  // Edge case min_step > max_step
    }

    gtsam::DoglegOptimizerImpl::IterationResult result;
    result.dx_d = dogleg_internal::ComputeDoglegPoint(step, dx_u, dx_n, false);
    result.f_error = isam2.residual(x0.retract(result.dx_d));
    result.delta = step;

    // search Increase delta
    double eps = std::numeric_limits<double>::epsilon();
    while (step < max_step - eps) {
      // Update the Step
      if (params.seq_type == SearchSequenceType::GEOMETRIC) {
        // According to a geometric sequence (step_size is multiplier)
        step = std::min(max_step, step * params.step_size);
      } else if (params.seq_type == SearchSequenceType::ARITHMETIC_FIXED) {
        // According to an arithmetic sequence such that step_size is a fixed step
        step = std::min(max_step, step + params.step_size);
      } else if (params.seq_type == SearchSequenceType::ARITHMETIC_PROP) {
        // According to an arithmetic sequence such that step_size is a proportion of the gn_step
        step = std::min(max_step, step + (params.step_size * gn_step));
      }

      gtsam::VectorValues dx_d = dogleg_internal::ComputeDoglegPoint(step, dx_u, dx_n, false);
      gtsam::Values x_d(x0.retract(dx_d));
      double new_F_error = isam2.residual(x_d);
      bool update_decreased_error = new_F_error < result.f_error;
      bool update_has_sufficient_decrease = new_F_error < (F_init_error - params.sufficient_decrease_coeff * step);

      if (update_decreased_error && update_has_sufficient_decrease) {
        result.f_error = new_F_error;
        result.dx_d = dx_d;
        result.delta = step;
      }
    }

    return result;
  }

  template <class Rd>  // OUTWARD SEARCH IS THE BEST ACCORDING TO EXPERIMENTAL RESULTS
  static gtsam::DoglegOptimizerImpl::IterationResult OriginalOutwardSearch(const Parameters& params,
                                                                           const gtsam::VectorValues& dx_u,
                                                                           const gtsam::VectorValues& dx_n,
                                                                           const Rd& isam2, const gtsam::Values& x0) {
    const double F_init_error = isam2.residual(x0);
    const double gn_step = dx_n.norm();
    const size_t num_vars = dx_n.size();

    double max_step, step;
    if (params.bounds_type == SearchBoundsType::FIXED) {
      /// The search bounds (min_step, max_step) are fixed bounds in units of delta
      max_step = std::min(params.max_delta, gn_step);
      step = std::min(params.min_delta, gn_step);
    } else if (params.bounds_type == SearchBoundsType::PROP) {
      /// The search bounds (min_step, max_step) are given as proportions of the GN step
      max_step = params.max_delta * gn_step;
      step = params.min_delta * gn_step;
    } else if (params.bounds_type == SearchBoundsType::SCALED) {
      /// The search bounds are scaled by the number of variables in the system
      max_step = std::min(params.max_delta * num_vars, gn_step);
      step = std::min(params.min_delta * num_vars, gn_step);
    }

    gtsam::DoglegOptimizerImpl::IterationResult result;
    result.dx_d = dogleg_internal::ComputeDoglegPoint(step, dx_u, dx_n, false);
    result.f_error = isam2.residual(x0.retract(result.dx_d));
    result.delta = step;

    // search Increase delta
    bool stay = step < max_step;
    while (stay) {
      // Update the Step
      if (params.seq_type == SearchSequenceType::GEOMETRIC) {
        // According to a geometric sequence (step_size is multiplier)
        step *= params.step_size;
      } else if (params.seq_type == SearchSequenceType::ARITHMETIC_FIXED) {
        // According to an arithmetic sequence such that step_size is a fixed step
        step += params.step_size;
      } else if (params.seq_type == SearchSequenceType::ARITHMETIC_PROP) {
        // According to an arithmetic sequence such that step_size is a proportion of the gn_step
        step += params.step_size * gn_step;
      }

      gtsam::VectorValues dx_d = dogleg_internal::ComputeDoglegPoint(step, dx_u, dx_n, false);
      gtsam::Values x_d(x0.retract(dx_d));
      double new_F_error = isam2.residual(x_d);
      bool update_increased_error = new_F_error > result.f_error;
      bool step_has_sufficient_decrease = new_F_error < (F_init_error - params.sufficient_decrease_coeff * step);
      stay = !(step_has_sufficient_decrease && update_increased_error) && step < max_step;

      if (step_has_sufficient_decrease) {
        result.f_error = new_F_error;
        result.dx_d = dx_d;
        result.delta = step;
      }
    }

    return result;
  }

  template <class Rd>
  static gtsam::DoglegOptimizerImpl::IterationResult GoldenSearch(const Parameters& params,
                                                                  const gtsam::VectorValues& dx_u,
                                                                  const gtsam::VectorValues& dx_n, const Rd& isam2,
                                                                  const gtsam::Values& x0) {
    double a = params.min_delta;
    double b = std::min(params.max_delta, dx_n.norm());
    const double gr = (std::sqrt(5) + 1 / 2);
    double c = b - (b - a) / gr;
    double d = a + (b - a) / gr;

    while (std::abs(b - a) > 0.1) {
      double f_error_c = isam2.residual(dogleg_internal::ComputeDoglegPoint(c, dx_u, dx_n, false));
      double f_error_d = isam2.residual(dogleg_internal::ComputeDoglegPoint(d, dx_u, dx_n, false));
      if (f_error_c < f_error_d) {
        b = d;
      } else {
        a = c;
      }

      c = b - (b - a) / gr;
      d = a + (b - a) / gr;
    }
    double best_delta = (a + b) / 2.0;
    gtsam::DoglegOptimizerImpl::IterationResult result;
    result.dx_d = dogleg_internal::ComputeDoglegPoint(best_delta, dx_u, dx_n, false);
    result.f_error = isam2.residual(x0.retract(result.dx_d));
    result.delta = best_delta;
    return result;
  }

  template <class Rd>
  static gtsam::DoglegOptimizerImpl::IterationResult GridSearch(const Parameters& params,
                                                                const gtsam::VectorValues& dx_u,
                                                                const gtsam::VectorValues& dx_n, const Rd& isam2,
                                                                const gtsam::Values& x0) {
    const double gn_step = dx_n.norm();
    const double max_step = std::min(params.max_delta, gn_step);
    const double min_step = std::min(params.min_delta, gn_step);
    const double step_increment = ((max_step - min_step) / params.num_grid_samples);

    gtsam::DoglegOptimizerImpl::IterationResult result;
    result.dx_d = dogleg_internal::ComputeDoglegPoint(min_step, dx_u, dx_n, false);
    result.f_error = isam2.residual(x0.retract(result.dx_d));
    result.delta = min_step;

    for (size_t i = 1; i <= params.num_grid_samples; i++) {
      double step = min_step + double(i) * step_increment;
      gtsam::VectorValues dx_d = dogleg_internal::ComputeDoglegPoint(step, dx_u, dx_n, false);
      double error = isam2.residual(x0.retract(dx_d));
      if (error < result.f_error) {
        result.dx_d = dx_d;
        result.f_error = error;
        result.delta = step;
      }
    }
    return result;
  }

  /** @brief Computes one iteration of linesearch on the DogLeg Trajectory
   * Step locations are computed by the dogleg point for increasing sizes of the Dogleg trust region
   * @param params: The parameters to use for the linesearch
   * @param dx_u: Cauchy Point
   * @param dx_n: Gauss Newton Point
   * @param isam2: The incremental solver used to compute linear and non-linear error
   * @param x0: The current estimate of values
   */
  template <class Rd>
  static gtsam::DoglegOptimizerImpl::IterationResult Iterate(const Parameters& params, const gtsam::VectorValues& dx_u,
                                                             const gtsam::VectorValues& dx_n, const Rd& isam2,
                                                             const gtsam::Values& x0) {
    switch (params.search_type) {
      case SearchType::OUTWARD:
        return OutwardSearch(params, dx_u, dx_n, isam2, x0);
      case SearchType::ORIGINAL_OUTWARD:
        return OriginalOutwardSearch(params, dx_u, dx_n, isam2, x0);
      case SearchType::GOLDEN:
        return GoldenSearch(params, dx_u, dx_n, isam2, x0);
      case SearchType::GRID:
        return GridSearch(params, dx_u, dx_n, isam2, x0);
      default:
        throw std::runtime_error("Provided DoglegSearchType not implemented");
    };
  }
};

}  // namespace risam