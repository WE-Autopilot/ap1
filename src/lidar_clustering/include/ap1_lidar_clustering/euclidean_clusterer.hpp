// Euclidean clustering for the AP1 LiDAR pipeline.
//
// The two clustering methods are ported from Autoware Core's
// autoware_euclidean_cluster_object_detector (Apache-2.0, Copyright TIER IV, Inc.).
// Autoware's node only publishes cluster centroids and does not install its headers,
// so the algorithm lives here, unchanged, plus the filters AP1 needs on top of it:
// a z crop, a horizontal range limit and a minimum cluster height.
//
// This file has no ROS dependency so it can be unit tested on its own.

#ifndef AP1_LIDAR_CLUSTERING__EUCLIDEAN_CLUSTERER_HPP_
#define AP1_LIDAR_CLUSTERING__EUCLIDEAN_CLUSTERER_HPP_

#include <pcl/point_cloud.h>
#include <pcl/point_types.h>

#include <Eigen/Core>

#include <cstddef>
#include <string>
#include <vector>

namespace ap1::lidar_clustering
{

enum class ClusteringMethod
{
  // pcl::EuclideanClusterExtraction on every point (Autoware: euclidean_cluster).
  kEuclidean,
  // Downsample to voxel centroids, cluster the centroids in 2D, then assign every raw point
  // to its voxel's cluster (Autoware: voxel_grid_based_euclidean_cluster). Much faster on
  // dense clouds.
  kVoxelGrid,
};

struct ClusteringParams
{
  ClusteringMethod method{ClusteringMethod::kVoxelGrid};

  // --- Autoware parameters (same names and meaning) ---
  // Max distance between neighbouring points (or voxel centroids) in the same cluster [m].
  float tolerance{0.7f};
  // Clusters with fewer points are treated as noise and dropped.
  int min_cluster_size{10};
  // Clusters with more points are dropped and counted as too_large.
  int max_cluster_size{20000};
  // kEuclidean only: cluster in 3D instead of on the x/y plane. Autoware's voxel-grid
  // method always clusters in 2D, and so does this port.
  bool use_height{false};
  // kVoxelGrid only: voxel size in x and y [m]. Voxels span the full z range.
  float voxel_leaf_size{0.3f};
  // kVoxelGrid only: voxels with fewer points are ignored.
  int min_points_number_per_voxel{1};

  // --- AP1 filters ---
  // Clusters shorter than this (max z - min z) are dropped [m].
  float min_height{0.3f};
  // Points farther than this from the origin on the x/y plane are dropped before
  // clustering [m]. 0 or less disables the limit.
  float max_range{50.0f};
  // Points outside [min_z, max_z] are dropped before clustering [m]. Used as the ground
  // stand-in until the ground filter (#88) publishes the non-ground cloud.
  float min_z{-1000.0f};
  float max_z{1000.0f};
};

struct Cluster
{
  pcl::PointCloud<pcl::PointXYZ> points;
  Eigen::Vector3f min_point{Eigen::Vector3f::Zero()};
  Eigen::Vector3f max_point{Eigen::Vector3f::Zero()};
  Eigen::Vector3f centroid{Eigen::Vector3f::Zero()};

  float height() const { return max_point.z() - min_point.z(); }
};

struct ClusteringStats
{
  std::size_t input_points{0};
  // Points left after the finite / z / range filters, i.e. the points that were clustered.
  std::size_t clustered_points{0};
  std::size_t too_small{0};
  std::size_t too_large{0};
  std::size_t too_short{0};
};

struct ClusteringResult
{
  std::vector<Cluster> clusters;
  ClusteringStats stats;
};

// Returns an empty string when the parameters are valid, otherwise a description of the
// first problem found.
std::string validate(const ClusteringParams & params);

// Clusters `input` and returns every cluster that passes the size and height filters.
// Points keep the input frame; nothing is transformed.
ClusteringResult cluster_points(
  const pcl::PointCloud<pcl::PointXYZ> & input, const ClusteringParams & params);

}  // namespace ap1::lidar_clustering

#endif  // AP1_LIDAR_CLUSTERING__EUCLIDEAN_CLUSTERER_HPP_
