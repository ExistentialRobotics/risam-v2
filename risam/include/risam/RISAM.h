/** @brief Robust Incremental Smoothing and Mapping (riSAM) is a encapsulates the iSAM2 algorithm for solving
 * incremental SLAM optimization robustly. riSAM uses an efficient form of Graduated Non-Convexity to preform this
 * optimization robust to outlier measurements.
 *
 *  @author Dan McGann
 *  @date Feb 2024
 */
#pragma once
#include <gtsam/nonlinear/ISAM2.h>

#include "risam/DoglegLineSearch.h"
#include "risam/ExtendedISAM2.h"

namespace risam {

class RISAM {
  /** TYPES **/
 public:
  /** @brief Struct Containing all configuration parameters for riSAM
   * See below for details on each parameters
   */
  struct Parameters {
    /// @brief Explicit constructor to use default values
    explicit Parameters() = default;
    /// @brief The parameters for the encapsulated iSAM2 algorithm @Note some are overriden in RISAM::RISAM()
    gtsam::ISAM2Params isam2_params;
    /// @brief Optional params for custom incremental trust region methods
    std::optional<ExtendedISAM2::ExtendedOptimizationParams> optimization_params = DoglegLineSearch::Parameters();

    /// @brief Flag to increment mu_init when we converge in values for outlier factors
    // See RISAM::IncrementMuInit for details
    bool increment_outlier_mu{true};
    /// @brief Increment mu_init if chi^2 > upper bound
    double outlier_mu_chisq_upper_bound{0.95};
    /// @brief  Decrement mu_init if chi^2 < lower bound
    double outlier_mu_chisq_lower_bound{0.25};
    /// @brief Average variable delta.norm() threshold used to identify variable convergence
    double outlier_mu_avg_var_convergence_thresh{0.01};
    /// @brief The number of extra iterations to perform after mu convergence
    size_t number_extra_iters{1};
    /// @brief OREN: with a value, an update with potential outliers never ends worse than refusing them. The cost
    /// is half the squared residuals, each GraduatedFactor's capped at this quantile of the chi^2 of its dimension.
    /// After graduating, the update iterates until that cost stops falling; if it is still above the cost before the
    /// update, the solver is put back as it was and the new factors are added non-convex. nullopt: as published.
    std::optional<double> never_worse_chisq;
  };

  /** @brief Struct containing information about the riSAM update
   * See below for details about the information included
   */
  struct UpdateResult {
    /// @brief The iSAM2 result from the first internal update [Note riSAM may run multiple internal updates]
    gtsam::ISAM2Result isam2_result;

    /// @brief The set variables directly involved in the update
    std::set<gtsam::Key> involved_variables;
    /// @brief The set of variables affected by the update
    std::set<gtsam::Key> affected_variables;
    /// @brief The set of factors convexified in this update
    std::set<gtsam::FactorIndex> convexified_factors;
  };

  /** FIELDS **/
 protected:
  /// @brief Configuration parameters for the riSAM algorithm
  Parameters params_;
  /// @brief The encapsulated iSAM2 algorithm. We use ExtendedISAM2 to get some additional functionality see
  /// ExtendedISAM2 for details
  std::unique_ptr<ExtendedISAM2> solver_;
  /// @brief The current control parameter values for all factors. If factor i is a GraduatedFactor mu_[i] is a
  /// reference to that factors internal state. If factor i is not Graduated mu_[i] is a pointer to a value of Zero
  gtsam::FastVector<std::shared_ptr<double>> mu_;
  /// @brief The current initial control parameter values for all factors. If factor i is not Graduated mu_[i] is a
  /// pointer to a value of Zero
  gtsam::FastVector<std::shared_ptr<double>> mu_inits_;
  /// @brief The set of GraduatedFactors that have been convexified since the last mu_init_ increment
  /// These are the factors that we can increment mu's for the next time variables converge.
  gtsam::FastSet<size_t> factors_to_check_status_;

  /**
   * RISAM maintains its own variable index and factors. These match exactly that of the underlying iSAM2 solver, but
   * lead it since we update RISAM housekeeping before updating the underlying solver.
   */
  /// @brief VariableIndex for the underlying system matches that of solver_ after every update
  gtsam::VariableIndex variable_index_;
  /// @brief The Factors for the underlying system matches that of solver_ after every update
  gtsam::NonlinearFactorGraph factors_;

  /** INTERFACE **/
 public:
  /** @brief Constructs an instance of the riSAM algorithm with provided configuration. Note this constructor will
   * override some values in params.isam2_params.
   * @param params: The configuration parameters for this instance of riSAM
   *
   */
  RISAM(const Parameters& params) : params_(params) {
    // Override user preferences for iSAM2 params
    params_.isam2_params.relinearizeSkip = 1;             // We must have relinearization skip as 1
    params_.isam2_params.cacheLinearizedFactors = false;  // We must not use cached factors
    /** Param override explanation
     * To ensure that we update the current estimated theta_ after each intermediate GNC iteration we must use
     * relinearizeSkip = 1 so that we allow relinearization at any step it is needed.
     *
     * For each intermediate GNC iteration we update mu_ values for convex GraduatedFactors to ensure that
     * GraduatedFactors are linearized according to these mu_ values we must turn off caching that could result in old
     * mu_ being used.
     */

    // Construct the encapsulated solver using the modified parameters.
    solver_ = std::make_unique<ExtendedISAM2>(params_.isam2_params, params_.optimization_params);
  }

  /// @brief Update Interface. See ISAM2 docs for details as parameters match (almost) exactly
  /// @param extra_gnc_involved_keys - overrides internal RISAM logic and performs a robust update.
  /// All extra involved keys will be treated as being apart of the current update wrt factor convexification
  UpdateResult update(const gtsam::NonlinearFactorGraph& new_factors = gtsam::NonlinearFactorGraph(),
                      const gtsam::Values& new_theta = gtsam::Values(),
                      const std::optional<std::set<gtsam::Key>> extra_gnc_involved_keys = std::nullopt,
                      const gtsam::FactorIndices& remove_factor_indices = gtsam::FactorIndices(),
                      const std::optional<gtsam::FastMap<gtsam::Key, int>>& constrained_keys = std::nullopt,
                      const std::optional<gtsam::FastList<gtsam::Key>>& no_relin_keys = std::nullopt,
                      const std::optional<gtsam::FastList<gtsam::Key>>& extra_reelim_keys = std::nullopt,
                      bool force_relinearize = false);

  /// @brief Update Interface. See ISAM2 docs for details as parameters match (almost) exactly
  /// @param force_gnc_solve - overrides internal RISAM logic and performs a robust update
  UpdateResult update(const gtsam::NonlinearFactorGraph& new_factors, const gtsam::Values& new_theta,
                      const std::optional<std::set<gtsam::Key>> extra_gnc_involved_keys,
                      const gtsam::ISAM2UpdateParams& update_params);

  /// @brief OREN: the cost `Parameters::never_worse_chisq` compares, at `values`
  double truncatedCost(const gtsam::Values& values) const;

  /// @brief Returns the current estimate from the solver
  gtsam::Values calculateEstimate();

  /// @brief Returns the underlying factors of the system
  gtsam::NonlinearFactorGraph getFactorsUnsafe() { return factors_; }

  /** @brief Permits manual modification of the solver's linearization point.
   * This function can be used for forcefully set the linearization point used by the solver to a specific value.
   * The variable that is modified should be marked for re-elimination during the next update to see effects.
   * WARN: This function can have strange effects and should only be used by developers who know what they are doing.
   * @param key: The variable for which to modify the linearization point
   * @param value: The new linearization point
   */
  void forceSetLinearization(const gtsam::Key& key, const gtsam::Value& value);

  /** @brief Returns the set of measurements (identified by their factor index) that have been deems outliers.
   * riSAM defines a measurement as an outlier if its current residual is greater than the chi2_threshold provided
   * @param chi2_outlier_thresh - The chi2 threshold used to define outliers
   * WARN: Potentially slow since we iterate over all factors
   * @returns The set of factors that are considered outliers by the RISAM algorithm.
   */
  std::set<size_t> getOutliers(double chi2_outlier_thresh);

  /** HELPERS **/
 protected:
  /** @brief Preforms a robust update to the system.
   * A robust update is required any time new_factors contains GraduatedFactors (i.e. there are potentially new
   * inlier/outlier measurements)
   * @see ISAM2::update for details on params
   */
  UpdateResult updateRobust(const gtsam::NonlinearFactorGraph& new_factors, const gtsam::Values& new_theta,
                            const std::optional<std::set<gtsam::Key>> extra_gnc_involved_keys,
                            const gtsam::ISAM2UpdateParams& update_params);

  /** @brief Update housekeeping information for riSAM this involved:
   * 1. Determining the indicies that each factor in new_factors will be inserted into
   * 2. Update the riSAM fields: factors_ and variable_index_ (they will be ahead of those in solver_ until
   * solver.update() is called)
   * 3. Update mu_ and mu_init_ for the new factors
   * @param new_factors: The new factors for the current update
   * @param update_params: The update parameters for the current update
   */
  void updateHouseKeeping(const gtsam::NonlinearFactorGraph& new_factors,
                          const gtsam::ISAM2UpdateParams& update_params);

  /** @brief Extend or update mu and mu_init for new factors
   * @param new_factors: The new factors for which to extend the containers
   * @param new_factor_indicies: the indicies assigned to each new_factor
   */
  void augmentMu(const gtsam::NonlinearFactorGraph& new_factors, const gtsam::FactorIndices& new_factor_indices);

  /** @brief Increments mu_inits_ for any factor recently convexified.
   * Used to mitigate the long-term affect of measurements that we are confident are outliers
   */
  void incrementMuInits();

  /** @brief Convexifies factors involved in the update
   * Finds all factors inside the total affected set, and involved in the update defined by new factors.
   * Marks those factors as convex and resets mu_ to the factors current mu_init_
   * See RISAM::update for first three parameter details
   * @param update_result: structure containing information about this update, modified by this function to fill in
   * info about involved and affected variables as well as convexified factors
   * @returns The indicies of all factors convexified in the update defined by the given parameters.
   */
  std::set<gtsam::FactorIndex> convexifyInvolvedFactors(
      const gtsam::NonlinearFactorGraph& new_factors, const gtsam::Values& new_theta,
      const std::optional<std::set<gtsam::Key>> extra_gnc_involved_keys,
      gtsam::ISAM2UpdateParams& internal_update_params, UpdateResult& update_result);
};

}  // namespace risam
