/** @brief Utilities file
 *
 *  @author Dan McGann
 *  @date Feb 2024
 */
#pragma once
#include <functional>

namespace risam {
// TODO (dan) Test this and compare to binary search
double newtonsMethod(std::function<double(double)> f, std::function<double(double)> f_prime, double x,
                     double tol = 1e-4) {
  while (std::abs(f(x)) > tol) {
    x = x - (f(x) / f_prime(x));
  }
  return x;
}

}  // namespace risam