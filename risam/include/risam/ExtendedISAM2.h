#pragma once
/** @brief This is an modified version of the iSAM2 algorithm for use with riSAM. The goal is to modify some behavior
 * and extend the functionality that riSAM needs without significantly changing the iSAM2 code.
 *
 * MODIFICATIONS:
 * Brief: We modify the behavior of iSAM2 to require explicitly calling `runBackSubstitution` after updates rather than
 * using iSAM2's internal logic.
 *
 * Explanation: iSAM2 will internally run back-substitution only when needed, and potentially multiple times
 * depending on which functions are called. Because Dog-leg Line Search has a min step this can cause issues. We
 * therefore un-wire the existing behavior and expose running back substitution via `runBackSubstitution`. This gives us
 * more fine-grained control over when back-substitution is run which is necessary for riSAM to run as expected.
 *
 * EXTENTIONS:
 * Additionally we extend the exposed functionality of iSAM2 to permit:
 * - Traversing over the top of the bayes tree affected by an update
 * - Identifying when iSAM2 will preform a batch update
 * - Computing the system residual
 * - Optimizing using Additional algorithms like Dog-leg Line Search and D-iSAM2
 */
#include <gtsam/nonlinear/ISAM2.h>
#include <risam/DoglegLineSearch.h>

#include <optional>
#include <variant>

class ExtendedISAM2 : public gtsam::ISAM2 {
  /** TYPES **/
 public:
  /// @brief Variant type for extended optimization method parameters.
  typedef std::variant<risam::DoglegLineSearch::Parameters> ExtendedOptimizationParams;

  /** FIELDS **/
 private:
  std::optional<ExtendedOptimizationParams> extended_optimization_params_;

  /** EXTENDED INTERFACE **/
 public:
  /** @brief Constructor to permit configuration with extended optimization params.
   * @param params: The parameters used by base ISAM2
   * @param extended_optimization_params: Parameters for the extended optimization methods. If provided we ignore the
   * optimization params in ISAM2Params. If nullopt we use the the ISAM2Params::optimizationParams.
   */
  ExtendedISAM2(const gtsam::ISAM2Params& params = gtsam::ISAM2Params(),
                const std::optional<ExtendedOptimizationParams>& extended_optimization_params = std::nullopt)
      : gtsam::ISAM2(params), extended_optimization_params_(extended_optimization_params) {}

  /** @brief Accumulates the keys from the underlying bayes tree that are affected by an update directly involving
   * params keys.
   * @param keys: The keys that start the traversal. (i.e. the keys directly affected by an update.)
   * @returns Keys touched by bayes tree traversal
   *
   * Traverse a bayes tree starting at cliques that include any key in param keys in their frontal set, and along all
   * paths to the root. This traversal accumulates all keys in the frontal set of touched cliques.
   */
  gtsam::KeySet traverseTop(const gtsam::KeyVector& keys) const;

  /** @brief PreComputes information about an update that will be determined by iSAM2.
   * Specifically, computes the set of all affected keys and whether or not we meet the threshold to preform a batch
   * step. The set of all affected keys include keys involved in new factors, keys involved due to relinearization,
   * keys involved by update parameters, and keys affected when repairing the top of the bayes tree due to all above
   * involved keys,
   * @param See ISAM2::update for details on parameters as these match exactly.
   * @returns The set of all affected keys, and a flag indicating if this will be a batch update
   */
  std::pair<gtsam::KeySet, bool> preComputeUpdateInfo(const gtsam::NonlinearFactorGraph& newFactors,
                                                      const gtsam::Values& newTheta,
                                                      const gtsam::ISAM2UpdateParams& updateParams) const;

  /** @brief Computes the residual of the non-linear system
   * In GTSAM `error` is defined as $0.5 ||h(x) - z||_\Sigma^2$.
   * This function returns the "residual" defined as $r = ||h(z) - z||_\Sigma$ for normal factors and $\rho(r)$ for
   * robust factors which is used by the Dog-Leg Line Search algorithm.
   * @param values: The values at which to evaluate the non-linear residual.
   */
  double residual(const gtsam::Values& values) const;

  /** @brief Computes the residual of the non-linear system
   * @param delta: The delta relative to the current linearization point at which to evaluate the residual
   */
  double residual(const boost::optional<gtsam::VectorValues>& delta = boost::none) const;

  /** @brief Runs partial back substitution for the current system.
   * This function replaces the behavior of iSAM2::updateDelta but gives the user control over when it is called.
   * Marked as const BUT actually modifies delta_ which is mutable in iSAM2;
   * @param force_full_solve: If true updates all variables in the system
   */
  void runBackSubstitution(bool force_full_solve = false) const;

  /** @brief Permits manual modification of the solver's linearization point.
   * This function can be used for forcefully set the linearization point used by the solver to a specific value.
   * The variable that is modified should be marked for re-elimination during the next update to see effects.
   * WARN: This function can have strange effects and should only be used by developers who know what they are doing.
   * @param key: The variable for which to modify the linearization point
   * @param value: The new linearization point
   */
  void forceSetLinearization(const gtsam::Key& key, const gtsam::Value& value);

  /** HELPERS **/
 protected:
  /** @brief Internal helper to run the extended optimization methods (Dog-leg Line Search and D-iSAM2).
   * Called only by runBackSubstitution.
   * @param force_full_solve: If true updates all variables in the system
   */
  void runBackSubExtended(bool force_full_solve = false) const;

  /// @brief Traversal helper for a path from a clique to the root used by traverseTop
  void traversePath(gtsam::KeySet& traversedKeys, gtsam::ISAM2::sharedClique clique) const;
  /// @brief Traversal helper for clique used by traverseTop
  void traverseClique(gtsam::KeySet& traversedKeys, gtsam::ISAM2::sharedClique clique) const;
};