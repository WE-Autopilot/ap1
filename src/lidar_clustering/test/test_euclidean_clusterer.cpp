#include "ap1_lidar_clustering/euclidean_clusterer.hpp"

#include <gtest/gtest.h>

#include <cmath>
#include <limits>
#include <string>

namespace
{

using ap1::lidar_clustering::cluster_points;
using ap1::lidar_clustering::ClusteringMethod;
using ap1::lidar_clustering::ClusteringParams;
using ap1::lidar_clustering::validate;
using Cloud = pcl::PointCloud<pcl::PointXYZ>;

// Fills a box with points on a regular grid (spacing 0.1 m), corners included.
void add_box(
  Cloud & cloud, float x0, float y0, float z0, float dx, float dy, float dz, float step = 0.1f)
{
  const int nx = static_cast<int>(std::round(dx / step));
  const int ny = static_cast<int>(std::round(dy / step));
  const int nz = static_cast<int>(std::round(dz / step));
  for (int i = 0; i <= nx; ++i) {
    for (int j = 0; j <= ny; ++j) {
      for (int k = 0; k <= nz; ++k) {
        cloud.points.emplace_back(x0 + i * step, y0 + j * step, z0 + k * step);
      }
    }
  }
  cloud.width = static_cast<std::uint32_t>(cloud.points.size());
  cloud.height = 1;
}

class ClustererTest : public ::testing::TestWithParam<ClusteringMethod>
{
protected:
  ClusteringParams params() const
  {
    ClusteringParams p;
    p.method = GetParam();
    p.tolerance = 0.5f;
    p.min_cluster_size = 5;
    p.max_cluster_size = 100000;
    p.voxel_leaf_size = 0.2f;
    p.min_height = 0.3f;
    p.max_range = 50.0f;
    return p;
  }
};

TEST_P(ClustererTest, EmptyCloudGivesNoClusters)
{
  const auto result = cluster_points(Cloud{}, params());
  EXPECT_TRUE(result.clusters.empty());
  EXPECT_EQ(result.stats.input_points, 0u);
  EXPECT_EQ(result.stats.clustered_points, 0u);
}

TEST_P(ClustererTest, TinyCloudBelowMinClusterSizeIsDropped)
{
  Cloud cloud;
  cloud.points.emplace_back(5.0f, 0.0f, 0.0f);
  cloud.points.emplace_back(5.0f, 0.0f, 1.0f);  // tall enough, but only 2 points
  cloud.width = 2;
  cloud.height = 1;

  const auto result = cluster_points(cloud, params());
  EXPECT_TRUE(result.clusters.empty());
  EXPECT_EQ(result.stats.too_small, 1u);
}

TEST_P(ClustererTest, ClustersShorterThanMinHeightAreDropped)
{
  Cloud cloud;
  add_box(cloud, 5.0f, 0.0f, 0.0f, 1.0f, 1.0f, 0.1f);    // 0.1 m tall: kerb-like, dropped
  add_box(cloud, 5.0f, 5.0f, 0.0f, 1.0f, 1.0f, 1.0f);    // 1.0 m tall: kept

  const auto result = cluster_points(cloud, params());
  ASSERT_EQ(result.clusters.size(), 1u);
  EXPECT_NEAR(result.clusters[0].height(), 1.0f, 1e-4f);
  EXPECT_EQ(result.stats.too_short, 1u);
}

TEST_P(ClustererTest, ClusterExactlyMinHeightIsKept)
{
  Cloud cloud;
  for (int i = 0; i < 10; ++i) {
    cloud.points.emplace_back(5.0f + 0.05f * i, 0.0f, 0.0f);
    cloud.points.emplace_back(5.0f + 0.05f * i, 0.0f, 0.3f);
  }
  cloud.width = static_cast<std::uint32_t>(cloud.points.size());
  cloud.height = 1;

  const auto result = cluster_points(cloud, params());
  ASSERT_EQ(result.clusters.size(), 1u);
  EXPECT_FLOAT_EQ(result.clusters[0].height(), 0.3f);
}

TEST_P(ClustererTest, SeparatedNeighboursAreNotMerged)
{
  Cloud cloud;
  // Two 0.5 x 0.5 x 1.5 m objects 1.5 m apart (gap > tolerance 0.5 m).
  add_box(cloud, 10.0f, 0.0f, 0.0f, 0.5f, 0.5f, 1.5f);
  add_box(cloud, 10.0f, 2.0f, 0.0f, 0.5f, 0.5f, 1.5f);

  const auto result = cluster_points(cloud, params());
  EXPECT_EQ(result.clusters.size(), 2u);
}

TEST_P(ClustererTest, TouchingObjectsMergeIntoOneCluster)
{
  Cloud cloud;
  add_box(cloud, 10.0f, 0.0f, 0.0f, 0.5f, 0.5f, 1.5f);
  add_box(cloud, 10.0f, 0.7f, 0.0f, 0.5f, 0.5f, 1.5f);  // 0.2 m gap < tolerance

  const auto result = cluster_points(cloud, params());
  EXPECT_EQ(result.clusters.size(), 1u);
}

TEST_P(ClustererTest, PointsBeyondMaxRangeAreIgnored)
{
  Cloud cloud;
  add_box(cloud, 20.0f, 0.0f, 0.0f, 0.5f, 0.5f, 1.0f);  // inside 50 m
  add_box(cloud, 60.0f, 0.0f, 0.0f, 0.5f, 0.5f, 1.0f);  // outside

  const auto result = cluster_points(cloud, params());
  ASSERT_EQ(result.clusters.size(), 1u);
  EXPECT_LT(result.clusters[0].centroid.x(), 50.0f);
}

TEST_P(ClustererTest, MaxRangeZeroDisablesTheLimit)
{
  Cloud cloud;
  add_box(cloud, 60.0f, 0.0f, 0.0f, 0.5f, 0.5f, 1.0f);
  auto p = params();
  p.max_range = 0.0f;

  EXPECT_EQ(cluster_points(cloud, p).clusters.size(), 1u);
}

TEST_P(ClustererTest, ZCropRemovesGroundSoObjectsSeparate)
{
  Cloud cloud;
  add_box(cloud, 0.0f, -3.0f, 0.0f, 20.0f, 6.0f, 0.0f, 0.2f);  // ground plane at z = 0
  add_box(cloud, 5.0f, -2.0f, 0.0f, 0.5f, 0.5f, 1.5f);
  add_box(cloud, 5.0f, 2.0f, 0.0f, 0.5f, 0.5f, 1.5f);

  // Without the crop the ground connects everything into one cluster.
  auto p = params();
  const auto merged = cluster_points(cloud, p);
  EXPECT_EQ(merged.clusters.size(), 1u);

  // The stand-in for the ground filter: drop everything below 0.15 m.
  p.min_z = 0.15f;
  const auto split = cluster_points(cloud, p);
  EXPECT_EQ(split.clusters.size(), 2u);
}

TEST_P(ClustererTest, OversizedClustersAreCountedAndDropped)
{
  Cloud cloud;
  add_box(cloud, 5.0f, 0.0f, 0.0f, 1.0f, 1.0f, 1.0f);  // 11^3 = 1331 points
  auto p = params();
  p.max_cluster_size = 500;

  const auto result = cluster_points(cloud, p);
  EXPECT_TRUE(result.clusters.empty());
  EXPECT_EQ(result.stats.too_large, 1u);
}

TEST_P(ClustererTest, BoundsAndCentroidAreCorrect)
{
  Cloud cloud;
  add_box(cloud, 4.0f, -1.0f, 0.5f, 2.0f, 1.0f, 1.0f);

  const auto result = cluster_points(cloud, params());
  ASSERT_EQ(result.clusters.size(), 1u);
  const auto & c = result.clusters[0];
  EXPECT_NEAR(c.min_point.x(), 4.0f, 1e-4f);
  EXPECT_NEAR(c.min_point.y(), -1.0f, 1e-4f);
  EXPECT_NEAR(c.min_point.z(), 0.5f, 1e-4f);
  EXPECT_NEAR(c.max_point.x(), 6.0f, 1e-4f);
  EXPECT_NEAR(c.max_point.y(), 0.0f, 1e-4f);
  EXPECT_NEAR(c.max_point.z(), 1.5f, 1e-4f);
  EXPECT_NEAR(c.centroid.x(), 5.0f, 1e-3f);
  EXPECT_NEAR(c.centroid.y(), -0.5f, 1e-3f);
  EXPECT_NEAR(c.centroid.z(), 1.0f, 1e-3f);
  EXPECT_EQ(c.points.points.size(), cloud.points.size());
}

TEST_P(ClustererTest, NonFinitePointsAreIgnored)
{
  Cloud cloud;
  add_box(cloud, 5.0f, 0.0f, 0.0f, 0.5f, 0.5f, 1.0f);
  const std::size_t finite_points = cloud.points.size();
  const float nan = std::numeric_limits<float>::quiet_NaN();
  cloud.points.emplace_back(nan, 0.0f, 0.0f);
  cloud.points.emplace_back(5.0f, std::numeric_limits<float>::infinity(), 0.0f);
  cloud.width = static_cast<std::uint32_t>(cloud.points.size());

  const auto result = cluster_points(cloud, params());
  ASSERT_EQ(result.clusters.size(), 1u);
  EXPECT_EQ(result.clusters[0].points.points.size(), finite_points);
  EXPECT_EQ(result.stats.clustered_points, finite_points);
}

INSTANTIATE_TEST_SUITE_P(
  BothMethods, ClustererTest,
  ::testing::Values(ClusteringMethod::kEuclidean, ClusteringMethod::kVoxelGrid),
  [](const ::testing::TestParamInfo<ClusteringMethod> & info) {
    return info.param == ClusteringMethod::kEuclidean ? std::string("Euclidean")
                                                      : std::string("VoxelGrid");
  });

TEST(ValidateTest, DefaultsAreValid) { EXPECT_EQ(validate(ClusteringParams{}), ""); }

TEST(ValidateTest, RejectsBadParameters)
{
  ClusteringParams p;
  p.tolerance = 0.0f;
  EXPECT_NE(validate(p), "");

  p = ClusteringParams{};
  p.min_cluster_size = 0;
  EXPECT_NE(validate(p), "");

  p = ClusteringParams{};
  p.min_cluster_size = 100;
  p.max_cluster_size = 10;
  EXPECT_NE(validate(p), "");

  p = ClusteringParams{};
  p.method = ClusteringMethod::kVoxelGrid;
  p.voxel_leaf_size = 0.0f;
  EXPECT_NE(validate(p), "");

  p = ClusteringParams{};
  p.min_z = 1.0f;
  p.max_z = 0.0f;
  EXPECT_NE(validate(p), "");
}

TEST(ValidateTest, VoxelLeafSizeIgnoredForEuclidean)
{
  ClusteringParams p;
  p.method = ClusteringMethod::kEuclidean;
  p.voxel_leaf_size = 0.0f;
  EXPECT_EQ(validate(p), "");
}

}  // namespace
