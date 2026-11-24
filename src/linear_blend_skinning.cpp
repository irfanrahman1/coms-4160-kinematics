#include "linear_blend_skinning.h"

void linear_blend_skinning(
  const Eigen::MatrixXd & V,
  const Skeleton & skeleton,
  const std::vector<Eigen::Affine3d,Eigen::aligned_allocator<Eigen::Affine3d> > & T,
  const Eigen::MatrixXd & W,
  Eigen::MatrixXd & U)
{
  /////////////////////////////////////////////////////////////////////////////
  // Replace with your code
  U = Eigen::MatrixXd::Zero(V.rows(), 3);

  for (int i = 0; i < V.rows(); i++) {
      Eigen::Vector3d v = V.row(i).transpose();
      Eigen::Vector3d sum(0,0,0);
      for (int j = 0; j < skeleton.size(); j++) {
          int w = skeleton[j].weight_index;
          if (w != -1) {
              sum += W(i, w) * (T[j] * v);
          }
      }
      U.row(i) = sum.transpose();
  }
  /////////////////////////////////////////////////////////////////////////////
}
