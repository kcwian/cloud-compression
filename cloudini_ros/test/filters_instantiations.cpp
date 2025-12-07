#include "cloudini_ros/PointOS1_128.h"
#include <pcl/filters/voxel_grid.h>
#include <pcl/filters/uniform_sampling.h>
#include <pcl/filters/random_sample.h>
#include <pcl/filters/filter.h>
#include <pcl/filters/filter_indices.h>

template class pcl::PCLBase<loam::PointOS1_128>;
template class pcl::Filter<loam::PointOS1_128>;
template class pcl::FilterIndices<loam::PointOS1_128>;
template class pcl::VoxelGrid<loam::PointOS1_128>;
template class pcl::UniformSampling<loam::PointOS1_128>;
template class pcl::RandomSample<loam::PointOS1_128>;
