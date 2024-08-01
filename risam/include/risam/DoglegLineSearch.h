#include <gtsam/nonlinear/DoglegOptimizer.h>
#include <gtsam/nonlinear/DoglegOptimizerImpl.h>

#pragma once

namespace risam {
/// @brief Struct to encapsulate the DoglegLineSearch Algorithm
struct DoglegLineSearch {
  /// @brief The type of search to perform
  enum SearchType { OUTWARD, GOLDEN, GRID };

  /// @brief The Type of search sequence to use for OUTWARD search
  enum SearchSequenceType { ARITHMETIC_FIXED, ARITHMETIC_PROP, GEOMETRIC };

  /// @brief The type of bounds to use for OUTWARD search
  enum SearchBoundsType { FIXED, PROP };

  /// @brief Parameters used for DoglegLineSearch
  struct Parameters {
    SearchType search_type{OUTWARD};         // The search type to perform
    SearchSequenceType seq_type{GEOMETRIC};  // The search sequence type to use
    SearchBoundsType bounds_type{FIXED};     // The bounds type to use

    double min_delta{1.0};                  // Minimum allowed small delta
    double max_delta{50};                   // Maximum allowed delta
    double step_size{1.5};                  // Increase of trust region for outward steps
    double sufficent_decrease_coeff{1e-4};  // Coefficient for sufficient decrease check
    double num_grid_samples{100};           // Number of samples to use for grid search
    double wildfire_threshold{1e-3};
  };

  template <class Rd>  // OUTWARD SEARCH IS THE BEST ACCORDING TO EXPERIMENTAL RESULTS
  static gtsam::DoglegOptimizerImpl::IterationResult OutwardSearch(const Parameters& params,
                                                                   const gtsam::VectorValues& dx_u,
                                                                   const gtsam::VectorValues& dx_n, const Rd& isam2,
                                                                   const gtsam::Values& x0) {
    const double F_init_error = isam2.residual(x0);
    const double gn_step = dx_n.norm();

    double max_step, step;
    if (params.bounds_type == SearchBoundsType::FIXED) {
      /// The search bounds (min_step, max_step) are fixed bounds in units of delta
      max_step = std::min(params.max_delta, gn_step);
      step = std::min(params.min_delta, gn_step);
    } else if (params.bounds_type == SearchBoundsType::PROP) {
      /// The search bounds (min_step, max_step) are given as proportions of the GN step
      max_step = params.max_delta * gn_step;
      step = params.min_delta * gn_step;
    }

    gtsam::DoglegOptimizerImpl::IterationResult result;
    result.dx_d = gtsam::DoglegOptimizerImpl::ComputeDoglegPoint(step, dx_u, dx_n, false);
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

      gtsam::VectorValues dx_d = gtsam::DoglegOptimizerImpl::ComputeDoglegPoint(step, dx_u, dx_n, false);
      gtsam::Values x_d(x0.retract(dx_d));
      double new_F_error = isam2.residual(x_d);
      bool update_increased_error = new_F_error > result.f_error;
      bool step_has_sufficient_decrease = new_F_error < (F_init_error - params.sufficent_decrease_coeff * step);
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
      double f_error_c = isam2.residual(gtsam::DoglegOptimizerImpl::ComputeDoglegPoint(c, dx_u, dx_n, false));
      double f_error_d = isam2.residual(gtsam::DoglegOptimizerImpl::ComputeDoglegPoint(d, dx_u, dx_n, false));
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
    result.dx_d = gtsam::DoglegOptimizerImpl::ComputeDoglegPoint(best_delta, dx_u, dx_n, false);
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
    double step = std::min(params.min_delta, gn_step);
    const double step_increment = ((max_step - step) / params.num_grid_samples) + 1e-6;

    gtsam::DoglegOptimizerImpl::IterationResult result;
    result.dx_d = gtsam::DoglegOptimizerImpl::ComputeDoglegPoint(step, dx_u, dx_n, false);
    result.f_error = isam2.residual(x0.retract(result.dx_d));
    result.delta = step;

    while (step <= max_step) {
      gtsam::VectorValues dx_d = gtsam::DoglegOptimizerImpl::ComputeDoglegPoint(step, dx_u, dx_n, false);
      double error = isam2.residual(x0.retract(dx_d));
      if (error < result.f_error) {
        result.dx_d = dx_d;
        result.f_error = error;
        result.delta = step;
      }
      step += step_increment;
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