#include "risam/GraduatedFactor.h"

namespace risam {
/* ************************************************************************* */
GraduatedFactor::GraduatedFactor(GraduatedKernel::shared_ptr kernel) : kernel_(kernel) {
  mu_ = std::make_shared<double>(kernel_->muInit());
}

/* ************************************************************************* */
GraduatedFactor::GraduatedFactor(const GraduatedFactor& other) : kernel_(other.kernel_) {
  mu_ = std::make_shared<double>(*(other.mu_));
}

/* ************************************************************************* */
const GraduatedKernel::shared_ptr GraduatedFactor::kernel() const { return kernel_; }

}  // namespace risam