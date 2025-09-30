#pragma once

#include <Eigen/Dense>

namespace reve_pkg
{
using Vector3x1 = Eigen::Matrix<double,3,1>;
using Matrix3x3 = Eigen::Matrix<double,3,3>;
using Matrix = Eigen::Matrix<double, Eigen::Dynamic, Eigen::Dynamic>;
using Vector = Eigen::Matrix<double, Eigen::Dynamic, 1>;
using Vector4x1 = Eigen::Matrix<double,4,1>;

// detection vector
struct targetIndex { 
    enum : int{
        azimuth = 0,        // rad]
        elevation,          // [rad]
        x_r, y_r, z_r,      // point position in radar frame [m]
        radial_distance,    // radila distance [m]
        r_x, r_y, r_z,      // unit-ray components [-] (unit vector)
        v_doppler,          // doppler [m/s]
        SIZE
    };
};

using Target = Eigen::Matrix<double, targetIndex::SIZE, 1>;

template <typename T>
using AlignedVector = std::vector<T, Eigen::aligned_allocator<T>>;

}