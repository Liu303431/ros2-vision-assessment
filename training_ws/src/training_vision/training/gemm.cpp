// Optional CPU acceleration for NumPy installations using reference BLAS.
#include <Eigen/Core>
using Matrix = Eigen::Matrix<float,Eigen::Dynamic,Eigen::Dynamic,Eigen::RowMajor>;
extern "C" void product(const float *a,const float *b,float *c,int m,int n,int k) {
  Eigen::Map<Matrix>(c,m,n).noalias() =
      Eigen::Map<const Matrix>(a,m,k) * Eigen::Map<const Matrix>(b,k,n);
}
