/** @brief Interface for a graduated robust kernel.
 * That is a robust kernel \rho(r_i, \mu) that varies from highly convex (quadratic) when \mu = \mu_{init} to non-convex
 * (robust cost) as \mu trends towards \mu_{final}
 *
 *  @author Dan McGann
 *  @date Mar 2022
 */
#pragma once
#include <gtsam/base/FastVector.h>
#include <gtsam/base/Matrix.h>

#include <boost/math/distributions/chi_squared.hpp>
#include <iostream>

namespace risam {
class GraduatedKernel {
  /** TYPES **/
 public:
  typedef boost::shared_ptr<GraduatedKernel> shared_ptr;

  /** FIELDS **/
 protected:
  /// @brief The initial Value for mu
  const double mu_init_;
  /// @brief The threshold at which to consider mu to be converged
  const double convergence_thresh_;

  /** INTERFACE **/
 public:
  GraduatedKernel(double mu_init, double convergence_thresh)
      : mu_init_(mu_init), convergence_thresh_(convergence_thresh) {}

  /** @brief Computes the graduated robust error of the function
   * Error = \rho(r_i)
   *
   * @param residual: r_i the current (whitened) residual
   * @param mu: \mu the current convexity parameter
   */
  virtual double error(const double &residual, const double &mu) const = 0;

  /** @brief Computes the weight of the graduated robust cost function
   * weight = w(r_i)
   *
   * @param residual: r_i the current (whitened) residual
   * @param mu: \mu the current convexity parameter
   */
  virtual double weight(const double &residual, const double &mu) const = 0;

  /** @brief Weights a linearized system
   * Weight results in the solving of: w_i * r_i^2 = \sqrt(w_i) (A_i x + b_i) = \sqrt(w_i)* A_i x + \sqrt(w_i) * b_i
   *
   * @param A: Whitened linear system from a factor (\Sigma^{-0.5} H_i)
   * @param b: Whitened linear system error from a factor (0.5 * \Sigma^(-0.5) ||h_i(x_i) - z_i||^2 = 0.5 * r_i^2)
   */
  void weightSystem(std::vector<gtsam::Matrix> &A, gtsam::Vector &b, const double &residual, const double &mu) const {
    double sqrt_weight = sqrt(weight(residual, mu));
    for (gtsam::Matrix &Aj : A) {
      Aj *= sqrt_weight;
    }
    b *= sqrt_weight;
  }

  /// @brief Returns the value of \mu_{init} for this graduated kernel
  double muInit() const { return mu_init_; }

  /// @brief Returns the next value of \mu for this graduated kernel
  /// @param mu: The current value of mu
  /// @param residual: The current residual of the factor
  /// @param update_count: The number of mu updates during this graduated solve 0 = just made convex
  virtual double updateMu(const double &mu, const double &residual, const size_t &update_count) const = 0;

  /// @brief Returns an incremented mu_init, used to decrease the influence of known outliers
  virtual double incrementMuInit(const double &mu_init) const = 0;

  /// @brief Returns the previous value of mu_init for this graduated kernel
  virtual double incrementMuInitInv(const double &mu) const = 0;

  /// @brief Returns true iff the value of \mu has converged to a non-convex state
  virtual bool isMuConverged(const double &mu) const = 0;
};

/* ************************************************************************* */
class SIGKernel : public GraduatedKernel {
  /** My version of the Graduated version of the Geman-McClure kernel */

  /** TYPES **/
 public:
  /// @brief Shortcut for shared pointer
  typedef boost::shared_ptr<SIGKernel> shared_ptr;

  /// @brief Strategies for updating Mu between GNC iterations of riSAM
  enum class MuUpdateStrategy {
    MCGANN_2023,      // Geometric Series:  mu[t+1] = mu[t] + (mu[t] + 0.1) * 1.2
    SIMPLE_HUBER,     // Fixed Pattern [mu_init, 0.5, 1.0]
    KANG_CODE_2023,   // Sequence: [mu_init, mu*, 1.0] with early outlier rejection
    KANG_PAPER_2023,  // Sequence: [mu_init, mu*, 1.0] (no early outlier rejection was presented in paper)
    ONESTEP,          // Jump to mu=1.0 after initial convex step
    HALVES,           // Arithmetic Series: mu[t+1] = mu[t] + (1/2)
    THIRDS,           // Arithmetic Series: mu[t+1] = mu[t] + (1/3)
    FOURTHS,          // Arithmetic Series: mu[t+1] = mu[t] + (1/4)
    ASYM_FOURTHS,     // Conditional Arithmetic Series: mu[t+1] = mu[t] + 0.5 if (t==0) else mu[t] + 0.25
    NONCONVEX,        // Conditional Arithmetic Series: mu[t+1] = mu[t] + 0.7 if (t==0) else mu[t] + 0.2
    STABLE  // Conditional Arithmetic Series: mu[t+1] = mu[t] + 0.5 if (t==0), mu[t] + 0.4 if (t==1), else mu[t] + 0.05
  };
  /// @brief Strategies for update Mu_init after convergence
  enum class MuInitIncrementStrategy { MCGANN_2023, EQUAL_3, EQUAL_4, EQUAL_5, EQUAL_10 };

  struct Parameters {
    /// @brief The Chi^2 thresh used to compute the shape parameter.
    /// We expect outliers to have error greater than the inverse cdf of this value
    double chi2_thresh{0.95};
    /// @brief The influence threshold used to compute the shape parameter
    /// We want outliers to exert influence (kernel derivative) less than this value
    double influence_thresh{0.1};
    /// @brief The Degrees of freedom for the Chi^2 distribution
    size_t dof{3};
    /// @brief The shape parameter of the GM kernel.
    /// Computed such that residuals greater than Chi^2 thresh have "influence" or d/dr(\rho(r^2)) < influence_thresh
    double shape_param{2.30425899509};  // For 0.95 Chi^2 thresh 0.1 influence thresh and 3 dof
    /// @brief The update strategy to use for mu updates
    MuUpdateStrategy mu_update_strat{MuUpdateStrategy::MCGANN_2023};
    /// @brief The update strategy to use for mu_init increments
    MuInitIncrementStrategy mu_init_inc_strat{MuInitIncrementStrategy::MCGANN_2023};
    /// @brief User specified mu_init.
    /// This will change the first mu_init used by risam, but mu_init updates can adjust to the absolute mu_init of 0.0
    double initial_mu_init{0.0};

    /// @brief Default Constructor
    explicit Parameters() = default;
    /// @brief Parameterized Constructor
    Parameters(double chi2_thresh, double influence_thresh, size_t dof, MuUpdateStrategy mu_update_strat,
               MuInitIncrementStrategy mu_init_inc_strat, double initial_mu_init)
        : chi2_thresh(chi2_thresh),
          influence_thresh(influence_thresh),
          dof(dof),
          mu_update_strat(mu_update_strat),
          mu_init_inc_strat(mu_init_inc_strat),
          initial_mu_init(initial_mu_init) {
      // Compute the shape param such that anything with residual greater than that defined by the chi2 thresh has an
      // influence (derivative) less than the influence threshold
      const double outlier_residual_thresh =
          boost::math::quantile(boost::math::chi_squared_distribution<double>(dof), chi2_thresh);
      const double t1 = std::sqrt(2 * influence_thresh * std::pow(outlier_residual_thresh, 5));
      const double t2 = influence_thresh * std::pow(outlier_residual_thresh, 2);
      const double t3 = influence_thresh - 2 * outlier_residual_thresh;
      this->shape_param = std::sqrt(-((t1 + t2) / t3));
    }
    /// @brief Static Constructor to work around GCC Bug
    static Parameters Default() { return Parameters(); };
  };

  /** FIELDS **/
 public:
  const Parameters params_;

  /** @brief Params Constructor
   * @param params: The parameters to configure the kernel
   */
  SIGKernel(const Parameters params = Parameters::Default())
      : GraduatedKernel(params.initial_mu_init, 1.0), params_(params) {};

  /** @brief Individual Parameter Constructor
   * @param chi2_thresh: Chi^2 thresh above which we expect outliers
   * @param influence_thresh: The max influence of an outlier
   * @param dof: The degrees of freedom for the Chi^2 distribution
   * @param mu_update_strat: The update strategy to use for mu updates
   * @param mu_init_inc_strat: The update strategy to use for mu_init increments
   * @param initial_mu_init: The initial mu_init to use (this can be changed if incremented)
   */
  SIGKernel(double chi2_thresh, double influence_threshold, size_t dof, MuUpdateStrategy mu_update_strat,
            MuInitIncrementStrategy mu_init_inc_strat, double initial_mu_init)
      : GraduatedKernel(initial_mu_init, 1.0),
        params_(
            Parameters(chi2_thresh, influence_threshold, dof, mu_update_strat, mu_init_inc_strat, initial_mu_init)) {};

  /** Interface **/
 public:
  double error(const double &residual, const double &mu) const override;
  double weight(const double &residual, const double &mu) const override;
  double updateMu(const double &mu, const double &residual, const size_t &update_count) const override;
  double incrementMuInit(const double &mu) const override;
  double incrementMuInitInv(const double &mu) const override;
  bool isMuConverged(const double &mu) const override;

  /** HELPERS **/
 protected:
  /// @brief Second derivative of the SIG Kernel wrt r
  double secondDerivative(const double &r, const double &mu) const;
};
}  // namespace risam
