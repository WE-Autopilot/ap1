// Clustering methods ported from Autoware Core's autoware_euclidean_cluster_object_detector
// (Apache-2.0, Copyright TIER IV, Inc.). See euclidean_clusterer.hpp.

#include "ap1_lidar_clustering/euclidean_clusterer.hpp"

#include <pcl/filters/voxel_grid.h>
#include <pcl/search/kdtree.h>
#include <pcl/segmentation/extract_clusters.h>

#include <cmath>
#include <limits>
#include <unordered_map>
#include <utility>
#include <vector>

namespace ap1::lidar_clustering
{
namespace
{

using Cloud = pcl::PointCloud<pcl::PointXYZ>;
using IndexGroups = std::vector<std::vector<int>>;

// Groups of point indices into the filtered cloud, one per raw cluster, before the size and
// height checks. `too_large` counts clusters already dropped for exceeding max_cluster_size.
struct RawClusters
{
  IndexGroups groups;
  std::size_t too_large{0};
};

Cloud::Ptr prefilter(const Cloud & input, const ClusteringParams & params)
{
  Cloud::Ptr out(new Cloud);
  out->points.reserve(input.points.size());

  const bool limit_range = params.max_range > 0.0f;
  const float max_range_sq = params.max_range * params.max_range;

  for (const auto & p : input.points) {
    if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z)) {
      continue;
    }
    if (p.z < params.min_z || p.z > params.max_z) {
      continue;
    }
    if (limit_range && p.x * p.x + p.y * p.y > max_range_sq) {
      continue;
    }
    out->points.push_back(p);
  }
  out->width = static_cast<std::uint32_t>(out->points.size());
  out->height = 1;
  out->is_dense = true;
  return out;
}

Cloud::Ptr flatten(const Cloud & cloud)
{
  Cloud::Ptr out(new Cloud);
  out->points.reserve(cloud.points.size());
  for (const auto & p : cloud.points) {
    out->points.emplace_back(p.x, p.y, 0.0f);
  }
  out->width = static_cast<std::uint32_t>(out->points.size());
  out->height = 1;
  out->is_dense = true;
  return out;
}

std::vector<pcl::PointIndices> extract(const Cloud::Ptr & cloud, float tolerance)
{
  pcl::search::KdTree<pcl::PointXYZ>::Ptr tree(new pcl::search::KdTree<pcl::PointXYZ>);
  tree->setInputCloud(cloud);

  std::vector<pcl::PointIndices> cluster_indices;
  pcl::EuclideanClusterExtraction<pcl::PointXYZ> ec;
  ec.setClusterTolerance(tolerance);
  // Bounds are applied afterwards so oversized clusters can be counted, as Autoware does.
  ec.setMinClusterSize(1);
  ec.setMaxClusterSize(static_cast<int>(cloud->points.size()));
  ec.setSearchMethod(tree);
  ec.setInputCloud(cloud);
  ec.extract(cluster_indices);
  return cluster_indices;
}

// Autoware euclidean_cluster: PCL Euclidean extraction on the points (flattened unless
// use_height is set).
RawClusters cluster_euclidean(const Cloud::Ptr & cloud, const ClusteringParams & params)
{
  const Cloud::Ptr search_cloud = params.use_height ? cloud : flatten(*cloud);

  RawClusters raw;
  for (auto & item : extract(search_cloud, params.tolerance)) {
    if (static_cast<int>(item.indices.size()) > params.max_cluster_size) {
      ++raw.too_large;
      continue;
    }
    raw.groups.push_back(std::move(item.indices));
  }
  return raw;
}

// Autoware voxel_grid_based_euclidean_cluster: cluster voxel centroids on the x/y plane,
// then give every raw point the cluster of its voxel.
RawClusters cluster_voxel_grid(const Cloud::Ptr & cloud, const ClusteringParams & params)
{
  RawClusters raw;

  Cloud::Ptr centroids(new Cloud);
  pcl::VoxelGrid<pcl::PointXYZ> voxel_grid;
  // Voxels span the whole z range, as in Autoware.
  voxel_grid.setLeafSize(params.voxel_leaf_size, params.voxel_leaf_size, 100000.0f);
  voxel_grid.setMinimumPointsNumberPerVoxel(
    static_cast<unsigned int>(params.min_points_number_per_voxel));
  voxel_grid.setInputCloud(cloud);
  voxel_grid.setSaveLeafLayout(true);
  voxel_grid.filter(*centroids);
  if (centroids->points.empty()) {
    return raw;
  }

  const auto cluster_indices = extract(flatten(*centroids), params.tolerance);

  // The key is the index getCentroidIndexAt() returns for the raw points below. Do not
  // recompute it from centroid coordinates: float rounding at cell borders loses points.
  std::unordered_map<int, std::size_t> voxel_to_cluster;
  voxel_to_cluster.reserve(centroids->points.size());
  for (std::size_t cluster_id = 0; cluster_id < cluster_indices.size(); ++cluster_id) {
    for (const int centroid_idx : cluster_indices[cluster_id].indices) {
      voxel_to_cluster[centroid_idx] = cluster_id;
    }
  }

  // Each group is capped at max_cluster_size + 1 points so an oversized cluster is still
  // recognised below without copying all of it (Autoware does the same).
  IndexGroups groups(cluster_indices.size());
  const auto cap = static_cast<std::size_t>(params.max_cluster_size);
  for (std::size_t i = 0; i < cloud->points.size(); ++i) {
    const auto & p = cloud->points[i];
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Warray-bounds"  // PCL 1.14 + GCC 13 false positive
    const int centroid_idx =
      voxel_grid.getCentroidIndexAt(voxel_grid.getGridCoordinates(p.x, p.y, p.z));
#pragma GCC diagnostic pop
    const auto it = voxel_to_cluster.find(centroid_idx);
    if (it != voxel_to_cluster.end() && groups[it->second].size() <= cap) {
      groups[it->second].push_back(static_cast<int>(i));
    }
  }

  for (auto & group : groups) {
    if (group.size() > cap) {
      ++raw.too_large;
      continue;
    }
    raw.groups.push_back(std::move(group));
  }
  return raw;
}

Cluster make_cluster(const Cloud & cloud, const std::vector<int> & indices)
{
  Cluster cluster;
  cluster.points.points.reserve(indices.size());

  constexpr float kInf = std::numeric_limits<float>::infinity();
  Eigen::Vector3f min_point(kInf, kInf, kInf);
  Eigen::Vector3f max_point(-kInf, -kInf, -kInf);
  Eigen::Vector3d sum = Eigen::Vector3d::Zero();

  for (const int idx : indices) {
    const auto & p = cloud.points[static_cast<std::size_t>(idx)];
    cluster.points.points.push_back(p);
    const Eigen::Vector3f v(p.x, p.y, p.z);
    min_point = min_point.cwiseMin(v);
    max_point = max_point.cwiseMax(v);
    sum += v.cast<double>();
  }

  cluster.points.width = static_cast<std::uint32_t>(cluster.points.points.size());
  cluster.points.height = 1;
  cluster.points.is_dense = true;
  cluster.min_point = min_point;
  cluster.max_point = max_point;
  cluster.centroid = (sum / static_cast<double>(indices.size())).cast<float>();
  return cluster;
}

}  // namespace

std::string validate(const ClusteringParams & params)
{
  if (!(params.tolerance > 0.0f)) {
    return "tolerance must be > 0";
  }
  if (params.min_cluster_size < 1) {
    return "min_cluster_size must be >= 1";
  }
  if (params.max_cluster_size < params.min_cluster_size) {
    return "max_cluster_size must be >= min_cluster_size";
  }
  if (params.method == ClusteringMethod::kVoxelGrid) {
    if (!(params.voxel_leaf_size > 0.0f)) {
      return "voxel_leaf_size must be > 0 for the voxel_grid method";
    }
    if (params.min_points_number_per_voxel < 1) {
      return "min_points_number_per_voxel must be >= 1";
    }
  }
  if (params.min_height < 0.0f) {
    return "min_height must be >= 0";
  }
  if (params.min_z > params.max_z) {
    return "min_z must be <= max_z";
  }
  return "";
}

ClusteringResult cluster_points(const Cloud & input, const ClusteringParams & params)
{
  ClusteringResult result;
  result.stats.input_points = input.points.size();

  const Cloud::Ptr cloud = prefilter(input, params);
  result.stats.clustered_points = cloud->points.size();
  if (cloud->points.empty()) {
    return result;
  }

  RawClusters raw = params.method == ClusteringMethod::kEuclidean
                      ? cluster_euclidean(cloud, params)
                      : cluster_voxel_grid(cloud, params);
  result.stats.too_large = raw.too_large;

  result.clusters.reserve(raw.groups.size());
  for (const auto & group : raw.groups) {
    if (static_cast<int>(group.size()) < params.min_cluster_size) {
      ++result.stats.too_small;
      continue;
    }
    Cluster cluster = make_cluster(*cloud, group);
    if (cluster.height() < params.min_height) {
      ++result.stats.too_short;
      continue;
    }
    result.clusters.push_back(std::move(cluster));
  }
  return result;
}

}  // namespace ap1::lidar_clustering
