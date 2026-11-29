#include <iostream>
#include <Eigen/Dense>

#include "base.hpp"

int main()
{
    Eigen::MatrixXd A(4, 2);
    A <<  1,  0,
         -1,  0,
          0,  1,
          0, -1;

    Eigen::VectorXd b(4);
    b << 2, -2, 3, 0;

    const auto dim = polytopeDimension(A, b);

    std::cout << "Expected dimension: 1\n";
    std::cout << "Computed dimension: " << dim << '\n';

    return dim == 1 ? 0 : 1;
}