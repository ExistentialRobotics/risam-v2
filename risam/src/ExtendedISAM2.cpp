#include "risam/ExtendedISAM2.h"

#include <gtsam/nonlinear/DoglegOptimizerImpl.h>
#include <gtsam/nonlinear/ISAM2-impl.h>

/**
 * #### ##    ## ######## ######## ########  ########    ###     ######  ########
 *  ##  ###   ##    ##    ##       ##     ## ##         ## ##   ##    ## ##
 *  ##  ####  ##    ##    ##       ##     ## ##        ##   ##  ##       ##
 *  ##  ## ## ##    ##    ######   ########  ######   ##     ## ##       ######
 *  ##  ##  ####    ##    ##       ##   ##   ##       ######### ##       ##
 *  ##  ##   ###    ##    ##       ##    ##  ##       ##     ## ##    ## ##
 * #### ##    ##    ##    ######## ##     ## ##       ##     ##  ######  ########
 */

/*********************************************************************************************************************/
gtsam::KeySet ExtendedISAM2::traverseTop(const gtsam::KeyVector& keys) const {
  gtsam::KeySet traversedKeys;
  // process each key of the new factor
  for (const gtsam::Key& j : keys) {
    typename Nodes::const_iterator node = nodes_.find(j);
    if (node != nodes_.end()) {
      // traverse path from clique to root
      this->traversePath(traversedKeys, node->second);
    }
  }
  return traversedKeys;
}

/*********************************************************************************************************************/
std::pair<gtsam::KeySet, bool> ExtendedISAM2::preComputeUpdateInfo(const gtsam::NonlinearFactorGraph& newFactors,
                                                                   const gtsam::Values& newTheta,
                                                                   const gtsam::ISAM2UpdateParams& updateParams) const {
  // Temp variables required by inputs below
  gtsam::ISAM2Result result;
  gtsam::UpdateImpl update(params_, updateParams);

  // Gather the Keys involved from update params
  update.computeUnusedKeys(newFactors, variableIndex_, result.keysWithRemovedFactors, &result.unusedKeys);
  update.gatherInvolvedKeys(newFactors, nonlinearFactors_, result.keysWithRemovedFactors, &result.markedKeys);
  update.updateKeys(result.markedKeys, &result);

  // Gather keys involved due to relinearization threshold
  gtsam::KeySet relinKeys;
  result.variablesRelinearized = 0;
  if (update.relinarizationNeeded(update_count_ + 1)) {  // Update could has not been incremented so add one
    relinKeys = update.gatherRelinearizeKeys(roots_, delta_, fixedVariables_, &result.markedKeys);
    if (!relinKeys.empty()) update.findFluid(roots_, relinKeys, &result.markedKeys, result.details());
    result.variablesRelinearized = result.markedKeys.size();
  }

  // Get the top of the bayes tree affected by all the involved keys
  gtsam::KeySet affectedKeys = traverseTop(gtsam::KeyVector(result.markedKeys.begin(), result.markedKeys.end()));

  // Add the new keys to get the entire set of keys affected by the update
  gtsam::KeySet newKeys = newFactors.keys();
  affectedKeys.insert(newKeys.begin(), newKeys.end());

  // Return the affected keys and wether or not this will be a batch update
  return std::make_pair(affectedKeys, affectedKeys.size() >= theta_.size() * 0.65);
}

/*********************************************************************************************************************/
void ExtendedISAM2::runBackSubstitution(bool force_full_solve) const {
  // If not configured with extended options use the optimizers included in gtsam's and configured in the iSAM2 params
  if (!extended_optimization_params_.has_value()) {
    gtsam::ISAM2::updateDelta(force_full_solve);
  }
  // Otherwise use the extended methods as configured in the extended_optimization_params_
  else {
    runBackSubExtended(force_full_solve);
  }
}

/*********************************************************************************************************************/
double ExtendedISAM2::residual(const gtsam::Values& values) const {
  double residual = 0.0;
  for (auto factor : nonlinearFactors_) {
    // Error returns $0.5 ||h(x) - z||_Sigma^2$
    residual += std::sqrt(2 * factor->error(values));
  }
  return residual;
}

/*********************************************************************************************************************/
double ExtendedISAM2::residual(const boost::optional<gtsam::VectorValues>& delta) const {
  gtsam::Values theta = theta_;  // use but do not modify the current linearization point
  if (delta) {
    theta = theta.retract(*delta);
  }
  return residual(theta);
}

/**
 *  #######  ##     ## ######## ########  ########  #### ########  ########  ######
 * ##     ## ##     ## ##       ##     ## ##     ##  ##  ##     ## ##       ##    ##
 * ##     ## ##     ## ##       ##     ## ##     ##  ##  ##     ## ##       ##
 * ##     ## ##     ## ######   ########  ########   ##  ##     ## ######    ######
 * ##     ##  ##   ##  ##       ##   ##   ##   ##    ##  ##     ## ##             ##
 * ##     ##   ## ##   ##       ##    ##  ##    ##   ##  ##     ## ##       ##    ##
 *  #######     ###    ######## ##     ## ##     ## #### ########  ########  ######
 */

/*********************************************************************************************************************/
void ExtendedISAM2::updateDelta(bool force_full_solve) const {
  // Null Opt
  /** For riSAM we require that we run back-substitution ONCE explicitly after each call to update.
   * To ensure this works properly we un-wire the updateDelta machinery that iSAM2 uses which can sometimes call
   * updateDelta multiple times per update. Instead we require that a user (in this case the riSAM implementation) MUST
   * explicitly call runBackSubstitution once after each call to update.
   */
}

/**
 * ##     ## ######## ##       ########  ######## ########   ######
 * ##     ## ##       ##       ##     ## ##       ##     ## ##    ##
 * ##     ## ##       ##       ##     ## ##       ##     ## ##
 * ######### ######   ##       ########  ######   ########   ######
 * ##     ## ##       ##       ##        ##       ##   ##         ##
 * ##     ## ##       ##       ##        ##       ##    ##  ##    ##
 * ##     ## ######## ######## ##        ######## ##     ##  ######
 */

/*********************************************************************************************************************/
void ExtendedISAM2::runBackSubExtended(bool force_full_solve) const {
  if (std::holds_alternative<risam::DoglegLineSearch::Parameters>(*extended_optimization_params_)) {
    // If using Dogleg, do a Dogleg step
    const risam::DoglegLineSearch::Parameters& linesearch_params =
        std::get<risam::DoglegLineSearch::Parameters>(*extended_optimization_params_);
    const double effectiveWildfireThreshold = force_full_solve ? 0.0 : linesearch_params.wildfire_threshold;

    // Compute Newton's method step
    gtsam::DeltaImpl::UpdateGaussNewtonDelta(roots_, deltaReplacedMask_, effectiveWildfireThreshold, &deltaNewton_);

    // Compute steepest descent step
    const gtsam::VectorValues gradAtZero = this->gradientAtZero();
    gtsam::DeltaImpl::UpdateRgProd(roots_, deltaReplacedMask_, gradAtZero, &RgProd_);
    const gtsam::VectorValues dx_u = gtsam::DeltaImpl::ComputeGradientSearch(gradAtZero, RgProd_);
    deltaReplacedMask_.clear();

    // Do the DogLeg Line Search
    gtsam::DoglegOptimizerImpl::IterationResult doglegResult(
        risam::DoglegLineSearch::Iterate(linesearch_params, dx_u, deltaNewton_, *this, theta_));

    // Update Delta and linear step
    delta_ = doglegResult.dx_d;
  }
}

/*********************************************************************************************************************/
void ExtendedISAM2::traversePath(gtsam::KeySet& traversedKeys, gtsam::ISAM2::sharedClique clique) const {
  // base case is nullptr, if so we do nothing and return empties above
  if (clique) {
    // traverse me
    this->traverseClique(traversedKeys, clique);
    // traverse path above me
    this->traversePath(traversedKeys, typename gtsam::ISAM2::Clique::shared_ptr(clique->parent_.lock()));
  }
}

/*********************************************************************************************************************/
void ExtendedISAM2::traverseClique(gtsam::KeySet& traversedKeys, gtsam::ISAM2::sharedClique clique) const {
  traversedKeys.insert(clique->conditional()->frontals().begin(), clique->conditional()->frontals().end());
}
