/** @brief Utilities file
 *
 *  @author Dan McGann
 *  @date Feb 2024
 */
#pragma once
#include <functional>

namespace risam {
inline double bisectionMuSearch(std::function<double(double)> f, double a, double b, double tol = 1e-9) {
  double fa = f(a);
  double fb = f(b);

  // Guard Code
  if (fa < tol) return a;  // Special case for SIGKernel Mu

  // Bisection Search
  double c;
  while ((b - a) / 2.0 > tol) {
    c = (a + b) / 2.0;
    double fc = f(c);
    if (std::abs(fc) < tol) { // Convergence Check
      break;
    } else if (fc * fa < 0) {  // Split Left
      b = c;
      fb = fc;
    } else {  // Split Right
      a = c;
      fa = fc;
    }
  }
  return c;
}

}  // namespace risam