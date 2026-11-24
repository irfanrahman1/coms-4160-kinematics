#include "kinematics_jacobian.h"
#include "transformed_tips.h"
#include <iostream>

void kinematics_jacobian(
  const Skeleton & skeleton,
  const Eigen::VectorXi & b,
  Eigen::MatrixXd & J)
{
  /////////////////////////////////////////////////////////////////////////////
  // Replace with your code
  J = Eigen::MatrixXd::Zero(b.size()*3, skeleton.size()*3);

  double h = 1e-7;
  Eigen::VectorXd x0 = transformed_tips(skeleton, b);

  // finite differences: nudge one angle at a time
  for (int j = 0; j < skeleton.size(); j++) {
      for (int a = 0; a < 3; a++) {
          Skeleton copy = skeleton;
          copy[j].xzx(a) += h;
          Eigen::VectorXd x1 = transformed_tips(copy, b);
          J.col(j*3 + a) = (x1 - x0) / h;
      }
  }
  /////////////////////////////////////////////////////////////////////////////
}
