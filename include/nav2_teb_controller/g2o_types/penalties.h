#ifndef PENALTIES_H
#define PENALTIES_H

#include <algorithm>
#include <cmath>
#include <Eigen/Core>
#include <g2o/stuff/misc.h>

namespace nav2_teb_controller
{

/**
 * @brief Linear penalty function for bounding \c var to the interval \f$ -a < var < a \f$
 * @param var The scalar that should be bounded
 * @param a lower and upper absolute bound
 * @param epsilon safty margin (move bound to the interior of the interval)
 * @see penaltyBoundToIntervalDerivative
 * @return Penalty / cost value that is nonzero if the constraint is not satisfied
 */
inline double penaltyBoundToInterval(const double& var,const double& a,const double& epsilon)
{
  // Effective half-width a - epsilon, clamped at 0: with a < epsilon the
  // interval would otherwise invert (penalty never 0, jump at var = epsilon).
  const double bound = std::max(a - epsilon, 0.0);
  if (var < -bound)
  {
    return (-var - bound);
  }
  if (var <= bound)
  {
    return 0.;
  }
  return (var - bound);
}

/**
 * @brief Linear penalty function for bounding \c var to the interval \f$ a < var < b \f$
 * @param var The scalar that should be bounded
 * @param a lower bound
 * @param b upper bound
 * @param epsilon safty margin (move bound to the interior of the interval)
 * @see penaltyBoundToIntervalDerivative
 * @return Penalty / cost value that is nonzero if the constraint is not satisfied
 */
inline double penaltyBoundToInterval(const double& var,const double& a, const double& b, const double& epsilon)
{
  // Shrink [a, b] by epsilon on both sides; if that crosses over (b - a < 2 eps),
  // collapse to the midpoint so the penalty stays continuous and non-negative.
  double lo = a + epsilon;
  double hi = b - epsilon;
  if (lo > hi)
  {
    lo = hi = 0.5 * (a + b);
  }
  if (var < lo)
  {
    return (-var + lo);
  }
  if (var <= hi)
  {
    return 0.;
  }
  return (var - hi);
}


/**
 * @brief Linear penalty function for bounding \c var from below: \f$ a < var \f$
 * @param var The scalar that should be bounded
 * @param a lower bound
 * @param epsilon safty margin (move bound to the interior of the interval)
 * @see penaltyBoundFromBelowDerivative
 * @return Penalty / cost value that is nonzero if the constraint is not satisfied
 */
inline double penaltyBoundFromBelow(const double& var, const double& a,const double& epsilon)
{
  if (var >= a+epsilon)
  {
    return 0.;
  }
  else
  {
    return (-var + (a+epsilon));
  }
}

/**
 * @brief Derivative of the linear penalty function for bounding \c var to the interval \f$ -a < var < a \f$
 * @param var The scalar that should be bounded
 * @param a lower and upper absolute bound
 * @param epsilon safty margin (move bound to the interior of the interval)
 * @see penaltyBoundToInterval
 * @return Derivative of the penalty function w.r.t. \c var
 */
inline double penaltyBoundToIntervalDerivative(const double& var,const double& a, const double& epsilon)
{
  const double bound = std::max(a - epsilon, 0.0);
  if (var < -bound)
  {
    return -1;
  }
  if (var <= bound)
  {
    return 0.;
  }
  return 1;
}

/**
 * @brief Derivative of the linear penalty function for bounding \c var to the interval \f$ a < var < b \f$
 * @param var The scalar that should be bounded
 * @param a lower bound
 * @param b upper bound
 * @param epsilon safty margin (move bound to the interior of the interval)
 * @see penaltyBoundToInterval
 * @return Derivative of the penalty function w.r.t. \c var
 */
inline double penaltyBoundToIntervalDerivative(const double& var,const double& a, const double& b, const double& epsilon)
{
  double lo = a + epsilon;
  double hi = b - epsilon;
  if (lo > hi)
  {
    lo = hi = 0.5 * (a + b);
  }
  if (var < lo)
  {
    return -1;
  }
  if (var <= hi)
  {
    return 0.;
  }
  return 1;
}


/**
 * @brief Derivative of the linear penalty function for bounding \c var from below: \f$ a < var \f$
 * @param var The scalar that should be bounded
 * @param a lower bound
 * @param epsilon safty margin (move bound to the interior of the interval)
 * @see penaltyBoundFromBelow
 * @return Derivative of the penalty function w.r.t. \c var
 */
inline double penaltyBoundFromBelowDerivative(const double& var, const double& a,const double& epsilon)
{
  if (var >= a+epsilon)
  {
    return 0.;
  }
  else
  {
    return -1;
  }
}


} // namespace nav2_teb_controller


#endif // PENALTIES_H
