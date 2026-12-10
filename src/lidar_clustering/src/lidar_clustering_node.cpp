// ROS 2 wrapper around ap1::lidar_clustering::cluster_points.
//
// Subscribes:  input  (sensor_msgs/PointCloud2, non-ground cloud in base_link, SensorDataQoS)
// Publishes:   output (ap1_msgs/LidarClusterArray, same header as the input cloud)
//              ~/debug/clusters (sensor_msgs/PointCloud2 with x, y, z, uint32 cluster_id;
//              only built while something subscribes, e.g. RViz)

#include "ap1_lidar_clustering/euclidean_clusterer.hpp"

#include <ap1_msgs/msg/lidar_cluster.hpp>
#include <ap1_msgs/msg/lidar_cluster_array.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/msg/point_field.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>
#include <std_msgs/msg/header.hpp>

#include <pcl_conversions/pcl_conversions.h>
#include <tf2/exceptions.h>
#include <tf2/time.h>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <tf2_sensor_msgs/tf2_sensor_msgs.hpp>

#include <chrono>
#include <cstdint>
#include <memory>
#include <stdexcept>
#include <string>

namespace ap1::lidar_clustering
{

class LidarClusteringNode : public rclcpp::Node
{
public:
  explicit LidarClusteringNode(const rclcpp::NodeOptions & options)
  : Node("lidar_clustering", options)
  {
    const std::string method = declare_parameter<std::string>("method", "voxel_grid");
    if (method == "euclidean") {
      params_.method = ClusteringMethod::kEuclidean;
    } else if (method == "voxel_grid") {
      params_.method = ClusteringMethod::kVoxelGrid;
    } else {
      throw std::invalid_argument(
        "parameter 'method' must be 'euclidean' or 'voxel_grid', got '" + method + "'");
    }
    params_.tolerance = static_cast<float>(declare_parameter<double>("tolerance", 0.7));
    params_.min_cluster_size =
      static_cast<int>(declare_parameter<std::int64_t>("min_cluster_size", 10));
    params_.max_cluster_size =
      static_cast<int>(declare_parameter<std::int64_t>("max_cluster_size", 20000));
    params_.use_height = declare_parameter<bool>("use_height", false);
    params_.voxel_leaf_size = static_cast<float>(declare_parameter<double>("voxel_leaf_size", 0.3));
    params_.min_points_number_per_voxel =
      static_cast<int>(declare_parameter<std::int64_t>("min_points_number_per_voxel", 1));
    params_.min_height = static_cast<float>(declare_parameter<double>("min_height", 0.3));
    params_.max_range = static_cast<float>(declare_parameter<double>("max_range", 50.0));
    params_.min_z = static_cast<float>(declare_parameter<double>("min_z", -1000.0));
    params_.max_z = static_cast<float>(declare_parameter<double>("max_z", 1000.0));

    const std::string error = validate(params_);
    if (!error.empty()) {
      throw std::invalid_argument("invalid clustering parameters: " + error);
    }

    // Empty: cluster in the input frame (normal case, #88 already publishes base_link).
    // Set it only for the dev stand-in, when the input is the raw lidar cloud.
    target_frame_ = declare_parameter<std::string>("target_frame", "");
    if (!target_frame_.empty()) {
      tf_buffer_ = std::make_unique<tf2_ros::Buffer>(get_clock());
      tf_listener_ = std::make_unique<tf2_ros::TransformListener>(*tf_buffer_);
    }

    sub_ = create_subscription<sensor_msgs::msg::PointCloud2>(
      "input", rclcpp::SensorDataQoS().keep_last(1),
      [this](const sensor_msgs::msg::PointCloud2::ConstSharedPtr msg) { on_cloud(msg); });

    // Reliable publishers work with both reliable and best-effort subscribers.
    pub_ = create_publisher<ap1_msgs::msg::LidarClusterArray>("output", rclcpp::QoS(1));
    debug_pub_ = create_publisher<sensor_msgs::msg::PointCloud2>("~/debug/clusters", 1);

    RCLCPP_INFO(
      get_logger(), "method=%s tolerance=%.2f min/max_cluster_size=%d/%d min_height=%.2f "
      "max_range=%.1f z=[%.2f, %.2f] target_frame='%s'",
      method.c_str(), params_.tolerance, params_.min_cluster_size, params_.max_cluster_size,
      params_.min_height, params_.max_range, params_.min_z, params_.max_z,
      target_frame_.c_str());
  }

private:
  void on_cloud(const sensor_msgs::msg::PointCloud2::ConstSharedPtr & msg)
  {
    const auto start = std::chrono::steady_clock::now();

    sensor_msgs::msg::PointCloud2 transformed;
    const sensor_msgs::msg::PointCloud2 * cloud_msg = msg.get();
    if (!target_frame_.empty() && msg->header.frame_id != target_frame_) {
      try {
        // Latest transform: this path only exists for the static lidar -> base_link extrinsic.
        const auto tf =
          tf_buffer_->lookupTransform(target_frame_, msg->header.frame_id, tf2::TimePointZero);
        tf2::doTransform(*msg, transformed, tf);
        cloud_msg = &transformed;
      } catch (const tf2::TransformException & e) {
        RCLCPP_WARN_THROTTLE(
          get_logger(), *get_clock(), 2000, "Skipping cloud, no transform %s -> %s: %s",
          msg->header.frame_id.c_str(), target_frame_.c_str(), e.what());
        return;
      }
    }

    pcl::PointCloud<pcl::PointXYZ> cloud;
    if (cloud_msg->width * cloud_msg->height > 0) {
      pcl::fromROSMsg(*cloud_msg, cloud);
    }

    const ClusteringResult result = cluster_points(cloud, params_);

    // Published every cycle, empty when nothing is found, so consumers can tell
    // "no obstacles" from "node down".
    ap1_msgs::msg::LidarClusterArray out;
    out.header = cloud_msg->header;
    out.clusters.reserve(result.clusters.size());
    for (std::size_t i = 0; i < result.clusters.size(); ++i) {
      out.clusters.push_back(to_msg(result.clusters[i], static_cast<std::uint32_t>(i), out.header));
    }
    pub_->publish(out);

    if (debug_pub_->get_subscription_count() > 0) {
      debug_pub_->publish(to_debug_cloud(result, out.header));
    }

    const double ms =
      std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - start).count();
    RCLCPP_DEBUG(
      get_logger(),
      "%zu pts in, %zu clustered, %zu clusters (dropped: %zu small, %zu large, %zu short) "
      "in %.1f ms",
      result.stats.input_points, result.stats.clustered_points, result.clusters.size(),
      result.stats.too_small, result.stats.too_large, result.stats.too_short, ms);
    if (result.stats.too_large > 0) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 5000,
        "%zu cluster(s) dropped for exceeding max_cluster_size=%d", result.stats.too_large,
        params_.max_cluster_size);
    }
  }

  static ap1_msgs::msg::LidarCluster to_msg(
    const Cluster & cluster, std::uint32_t id, const std_msgs::msg::Header & header)
  {
    ap1_msgs::msg::LidarCluster msg;
    msg.id = id;
    msg.centroid.x = cluster.centroid.x();
    msg.centroid.y = cluster.centroid.y();
    msg.centroid.z = cluster.centroid.z();
    msg.min_point.x = cluster.min_point.x();
    msg.min_point.y = cluster.min_point.y();
    msg.min_point.z = cluster.min_point.z();
    msg.max_point.x = cluster.max_point.x();
    msg.max_point.y = cluster.max_point.y();
    msg.max_point.z = cluster.max_point.z();
    msg.height = cluster.height();
    msg.point_count = static_cast<std::uint32_t>(cluster.points.points.size());
    pcl::toROSMsg(cluster.points, msg.points);
    msg.points.header = header;
    return msg;
  }

  static sensor_msgs::msg::PointCloud2 to_debug_cloud(
    const ClusteringResult & result, const std_msgs::msg::Header & header)
  {
    std::size_t total = 0;
    for (const auto & c : result.clusters) {
      total += c.points.points.size();
    }

    sensor_msgs::msg::PointCloud2 out;
    out.header = header;
    sensor_msgs::PointCloud2Modifier modifier(out);
    modifier.setPointCloud2Fields(
      4, "x", 1, sensor_msgs::msg::PointField::FLOAT32, "y", 1,
      sensor_msgs::msg::PointField::FLOAT32, "z", 1, sensor_msgs::msg::PointField::FLOAT32,
      "cluster_id", 1, sensor_msgs::msg::PointField::UINT32);
    modifier.resize(total);

    sensor_msgs::PointCloud2Iterator<float> it_x(out, "x");
    sensor_msgs::PointCloud2Iterator<float> it_y(out, "y");
    sensor_msgs::PointCloud2Iterator<float> it_z(out, "z");
    sensor_msgs::PointCloud2Iterator<std::uint32_t> it_id(out, "cluster_id");
    for (std::size_t i = 0; i < result.clusters.size(); ++i) {
      for (const auto & p : result.clusters[i].points.points) {
        *it_x = p.x;
        *it_y = p.y;
        *it_z = p.z;
        *it_id = static_cast<std::uint32_t>(i);
        ++it_x;
        ++it_y;
        ++it_z;
        ++it_id;
      }
    }
    return out;
  }

  ClusteringParams params_;
  std::string target_frame_;
  std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
  std::unique_ptr<tf2_ros::TransformListener> tf_listener_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr sub_;
  rclcpp::Publisher<ap1_msgs::msg::LidarClusterArray>::SharedPtr pub_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr debug_pub_;
};

}  // namespace ap1::lidar_clustering

#include <rclcpp_components/register_node_macro.hpp>
RCLCPP_COMPONENTS_REGISTER_NODE(ap1::lidar_clustering::LidarClusteringNode)
