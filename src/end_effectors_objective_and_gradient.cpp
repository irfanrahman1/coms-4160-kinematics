#include "end_effectors_objective_and_gradient.h"
#include "transformed_tips.h"
#include "kinematics_jacobian.h"
#include "copy_skeleton_at.h"
#include <iostream>

void end_effectors_objective_and_gradient(
  const Skeleton & skeleton,
  const Eigen::VectorXi & b,
  const Eigen::VectorXd & xb0,
  std::function<double(const Eigen::VectorXd &)> & f,
  std::function<Eigen::VectorXd(const Eigen::VectorXd &)> & grad_f,
  std::function<void(Eigen::VectorXd &)> & proj_z)
{
  /////////////////////////////////////////////////////////////////////////////
  // Replace with your code
  f = [&](const Eigen::VectorXd & A)->double
  {
      Skeleton copy = copy_skeleton_at(skeleton, A);
      Eigen::VectorXd x = transformed_tips(copy, b);
      return (x - xb0).squaredNorm();
  };
  grad_f = [&](const Eigen::VectorXd & A)->Eigen::VectorXd
  {
        Skeleton copy = copy_skeleton_at(skeleton, A);
        Eigen::VectorXd x = transformed_tips(copy, b);
        Eigen::MatrixXd J;
        kinematics_jacobian(copy, b, J);
        Eigen::VectorXd dEdx = 2.0 * (x - xb0);
        return J.transpose() * dEdx;
  };
  proj_z = [&](Eigen::VectorXd & A)
  {
      assert(skeleton.size()*3 == A.size());
      for (int i = 0; i < skeleton.size(); i++) {
          for (int a = 0; a < 3; a++) {
              double lo = skeleton[i].xzx_min(a);
              double hi = skeleton[i].xzx_max(a);
              if (A(i*3 + a) < lo) {
                  A(i*3 + a) = lo;
              }
              if (A(i*3 + a) > hi) {
                  A(i*3 + a) = hi;
              }
          }
      }
  };
  /////////////////////////////////////////////////////////////////////////////
}
