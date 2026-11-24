#include "transformed_tips.h"
#include "forward_kinematics.h"

Eigen::VectorXd transformed_tips(
  const Skeleton & skeleton, 
  const Eigen::VectorXi & b)
{
  /////////////////////////////////////////////////////////////////////////////
  // Replace with your code
  std::vector<Eigen::Affine3d,Eigen::aligned_allocator<Eigen::Affine3d> > T;
  forward_kinematics(skeleton, T);

  Eigen::VectorXd tips(3 * b.size());
  for (int i = 0; i < b.size(); i++) {
      int k = b(i);
      // the tip of the canonical bone is (length, 0, 0)
      Eigen::Vector3d canonical_tip(skeleton[k].length, 0, 0);
      Eigen::Vector3d tip = T[k] * skeleton[k].rest_T * canonical_tip;
      tips(3*i + 0) = tip(0);
      tips(3*i + 1) = tip(1);
      tips(3*i + 2) = tip(2);
  }
  return tips;
  /////////////////////////////////////////////////////////////////////////////
}
