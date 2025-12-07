#pragma once

#define PCL_NO_PRECOMPILE

#include <pcl/point_types.h>
#include <pcl/register_point_struct.h>
#include <Eigen/Core>
#include <cstdint>
#include <pcl/filters/voxel_grid.h>
#include <pcl/filters/uniform_sampling.h>
#include <pcl/filters/random_sample.h>
#include <pcl/filters/filter.h>

namespace loam {

struct EIGEN_ALIGN16 PointOS1_128
{
    PCL_ADD_POINT4D;  // x, y, z, padding
    float intensity;
    uint32_t t;
    uint16_t reflectivity;
    uint8_t ring;
    uint16_t ambient;
    uint32_t range;

    EIGEN_MAKE_ALIGNED_OPERATOR_NEW

    static inline PointOS1_128 make(float x, float y, float z, float intensity,
                                    uint32_t t, uint16_t reflectivity, uint8_t ring,
                                    uint16_t ambient, uint32_t range)
    {
        PointOS1_128 pt;
        pt.x = x;
        pt.y = y;
        pt.z = z;
        pt.intensity = intensity;
        pt.t = t;
        pt.reflectivity = reflectivity;
        pt.ring = ring;
        pt.ambient = ambient;
        pt.range = range;
        return pt;
    }
};

} // namespace loam

// Rejestracja typu w PCL
POINT_CLOUD_REGISTER_POINT_STRUCT(
    loam::PointOS1_128,
    (float, x, x)
    (float, y, y)
    (float, z, z)
    (float, intensity, intensity)
    (uint32_t, t, t)
    (uint16_t, reflectivity, reflectivity)
    (uint8_t, ring, ring)
    (uint16_t, ambient, ambient)
    (uint32_t, range, range)
)
