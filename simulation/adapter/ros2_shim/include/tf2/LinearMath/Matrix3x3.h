#pragma once

#include <Eigen/Geometry>
#include <tf2/LinearMath/Quaternion.h>

namespace tf2 {
class Matrix3x3 {
  public:
    Matrix3x3() = default;
    Matrix3x3(double a, double b, double c, double d, double e, double f, double g, double h, double i) {
        matrix_ << a, b, c, d, e, f, g, h, i;
    }

    const double *operator[](int row) const { return matrix_.data() + 3 * row; }

    void setRotation(const Quaternion &q) {
        matrix_ = Eigen::Quaterniond(q.w(), q.x(), q.y(), q.z()).normalized().toRotationMatrix();
    }

    void getRotation(Quaternion &q) const {
        const Eigen::Quaterniond rotation(matrix_);
        q = Quaternion(rotation.x(), rotation.y(), rotation.z(), rotation.w());
    }

  private:
    Eigen::Matrix<double, 3, 3, Eigen::RowMajor> matrix_;
};
} // namespace tf2
