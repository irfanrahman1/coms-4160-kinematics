#include "line_search.h"
#include <iostream>

double line_search(
  const std::function<double(const Eigen::VectorXd &)> & f,
  const std::function<void(Eigen::VectorXd &)> & proj_z,
  const Eigen::VectorXd & z,
  const Eigen::VectorXd & dz,
  const double max_step)
{
  /////////////////////////////////////////////////////////////////////////////
  // Replace with your code
  double E0 = f(z);
  double sigma = max_step;

  // keep halving the step until the energy goes down
  for (int k = 0; k < 60; k++) {
      Eigen::VectorXd znew = z + sigma * dz;
      proj_z(znew);
      if (f(znew) < E0) {
          return sigma;
      }
      sigma = sigma / 2.0;
  }
  return 0;
  /////////////////////////////////////////////////////////////////////////////
}
