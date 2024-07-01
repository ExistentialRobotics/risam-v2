#include "risam/GraduatedKernel.h"

#include <limits>

#include "risam/Utilities.h"
namespace risam {

/*********************************************************************************************************************/
double SIGKernel::error(const double &residual, const double &mu) const {
  double r2 = residual * residual;
  double c2 = params_.shape_param * params_.shape_param;
  return 0.5 * (c2 * r2) / (c2 + pow(r2, mu));
}

/*********************************************************************************************************************/
double SIGKernel::weight(const double &residual, const double &mu) const {
  double r2 = residual * residual;
  double c2 = params_.shape_param * params_.shape_param;
  double sqrt_denom = c2 + pow(r2, mu);
  return (c2 * (c2 + pow(r2, mu) * (1 - mu))) / (sqrt_denom * sqrt_denom);
}

/*********************************************************************************************************************/
double SIGKernel::updateMu(const double &mu, const double &residual) const {
  if (params_.mu_update_strat == MuUpdateStrategy::MCGANN_2023) {
    // Mu update empirically discovered and presented in the orig riSAM paper
    return std::min(1.0, mu + (mu - mu_init_ + 0.1) * 1.2);
  } else if (params_.mu_update_strat == MuUpdateStrategy::SIMPLE_HUBER) {
    // Simple mu update of [0, 0.5, 1.0] where 0.5 results in approximately the huber kernel
    return std::min(1.0, mu + 0.5);
  } else if (params_.mu_update_strat == MuUpdateStrategy::KANG_2023) {
    // 3 Step process [0, mu*, 1] where mu* is the inflection point for the current residual
    if (mu == 0.0 && residual > params_.shape_param / std::sqrt(3)) {
      return newtonsMethod([residual, this](double new_mu) { return secondDerivative(residual, new_mu); },
                           [residual, this](double new_mu) { return ddmu_secondDerivative(residual, new_mu); }, 0.5,
                           1e-2);
    } else {
      // If mu != 0.0 then we have already run the mu* update, so return 1.0
      // If r < c/sqrt(3) then the result will be > 1.0 so skip newtons and return 1.0
      return 1.0;
    }
  } else if (params_.mu_update_strat == MuUpdateStrategy::THIRDS) {  // [0.0, 0.33, 0.66, 1.0]
    return std::min(1.0, mu + (1.0 / 3.0));
  } else if (params_.mu_update_strat == MuUpdateStrategy::FOURTHS) {  // [0.0, 0.25, 0.5, 0.75, 1.0]
    return std::min(1.0, mu + 0.25);
  } else if (params_.mu_update_strat == MuUpdateStrategy::ASYM_FOURTHS) {  // [0.0, 0.5, 0.75, 1.0]
    if (mu == 0.0) return 0.5;                                             // Skip 0.25
    return std::min(1.0, mu + 0.25);
  } else if (params_.mu_update_strat == MuUpdateStrategy::NONCONVEX) {  // [0.0, 0.7, 0.9, 1.0]
    if (mu == 0.0) return 0.7;
    return std::min(1.0, mu + 0.2);
  } else {
    throw std::runtime_error("updateMu: requested MuUpdateStrategy is not implemented.");
  }
}

/*********************************************************************************************************************/
double SIGKernel::incrementMuInit(const double &mu) const {
  if (params_.mu_init_inc_strat == MuInitIncrementStrategy::MCGANN_2023) {
    // Mu init update Empirically discovered and presented in the orig riSAM paper [Non-Symmetric]
    return std::min(1.0, mu + (mu - mu_init_ + 0.1) * 1.2);
  } else if (params_.mu_init_inc_strat == MuInitIncrementStrategy::EQUAL_3) {
    // Simple Update with 3 steps from init to final
    return std::min(1.0, mu + (1.0 / 3.0));
  } else if (params_.mu_init_inc_strat == MuInitIncrementStrategy::EQUAL_4) {
    // Simple Update with 4 steps from init to final
    return std::min(1.0, mu + (1.0 / 4.0));
  } else if (params_.mu_init_inc_strat == MuInitIncrementStrategy::EQUAL_5) {
    // Simple Update with 5 steps from init to final
    return std::min(1.0, mu + (1.0 / 5.0));
  } else {
    throw std::runtime_error("incrementMuInit: requested MuInitIncrementStrategy is not implemented.");
  }
}

/*********************************************************************************************************************/
double SIGKernel::incrementMuInitInv(const double &mu) const {
  if (params_.mu_init_inc_strat == MuInitIncrementStrategy::MCGANN_2023) {
    // Mu init update Empirically discovered and presented in the orig riSAM paper [Non-Symmetric]
    return std::max(0.0, mu - 0.1);
  } else if (params_.mu_init_inc_strat == MuInitIncrementStrategy::EQUAL_3) {
    // Simple Update with 3 steps from init to final
    return std::max(0.0, mu - (1.0 / 3.0));
  } else if (params_.mu_init_inc_strat == MuInitIncrementStrategy::EQUAL_4) {
    // Simple Update with 4 steps from init to final
    return std::max(0.0, mu - (1.0 / 4.0));
  } else {
    throw std::runtime_error("incrementMuInit: requested MuInitIncrementStrategy is not implemented.");
  }
}

/*********************************************************************************************************************/
bool SIGKernel::isMuConverged(const double &mu) const { return mu >= convergence_thresh_; }

/*********************************************************************************************************************/
double SIGKernel::secondDerivative(const double &r, const double &mu) const {
  // Setup helpful values
  double c2 = params_.shape_param * params_.shape_param;
  double c4 = c2 * c2;
  double c6 = c4 * c2;

  // Calculate
  double numerator = c6 -                                                    // Constant
                     (c4 * (mu + 2) * (2 * mu - 1) * std::pow(r, 2 * mu)) +  // term 1
                     (c2 * (mu - 1) * (2 * mu - 1) * std::pow(r, 4 * mu));   // term 2
  double denominator = std::pow(c2 + std::pow(r, 2 * mu), 3);

  return numerator / denominator;
}

/*********************************************************************************************************************/
double SIGKernel::ddmu_secondDerivative(const double &r, const double &mu) const {
  // Setup helpful values
  double c2 = params_.shape_param * params_.shape_param;
  double c4 = c2 * c2;
  double c6 = c4 * c2;
  double r2mu = std::pow(r, 2 * mu);
  double r4mu = std::pow(r2mu, 2);
  double r6mu = std::pow(r4mu, 2);
  double mu2 = std::pow(mu, 2);

  double numerator = -(c6 * r2mu * (2 * (mu + 1) * (2 * mu + 1) * std::log(r) + 4 * mu + 3)  // term 1
                       - 2 * c4 * r4mu * ((8 * mu2 - 2) * std::log(r) - 3)                   // term 2
                       + c2 * r6mu * ((4 * mu2 - 6 * mu + 2) * std::log(r) - 4 * mu + 3));   // term 3
  double denominator = std::pow(c2 + r2mu, 4);

  return numerator / denominator;
}
}  // namespace risam