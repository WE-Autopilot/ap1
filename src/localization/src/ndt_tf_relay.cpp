#include <algorithm>
#include <chrono>
#include <cmath>
#include <deque>
#include <functional>
#include <optional>
#include <stdexcept>
#include <vector>

#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/pose_with_covariance_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <std_srvs/srv/set_bool.hpp>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <tf2_ros/buffer.hpp>
#include <tf2_ros/transform_broadcaster.hpp>
#include <tf2_ros/transform_listener.hpp>

using namespace std::chrono_literals;

namespace
{
constexpr char map_frame[] = "map";
constexpr char odom_frame[] = "odom";
constexpr char base_frame[] = "base_link";
// A lost NDT takes over 100 ms per scan. Keep only the newest scans, so it catches up
// instead of matching old ones and reporting its pose seconds late.
constexpr std::size_t max_queued_scans = 3;
using PoseGuess = geometry_msgs::msg::PoseWithCovarianceStamped;
using Match = geometry_msgs::msg::PoseStamped;
using Scan = sensor_msgs::msg::PointCloud2;
using GroundTruth = nav_msgs::msg::Odometry;
using Activation = std_srvs::srv::SetBool;
using SteadyClock = std::chrono::steady_clock;

class NdtTfRelay : public rclcpp::Node
{
public:
  NdtTfRelay()
  : Node("ndt_tf_relay"), buffer_(get_clock()), listener_(buffer_, this, false),
    broadcaster_(this)
  {
    const auto origin = declare_parameter("mapping_origin", std::vector<double>{});
    if (origin.size() != 7) {
      throw std::invalid_argument("mapping_origin must contain x y z qx qy qz qw");
    }
    tf2::Quaternion rotation(origin[3], origin[4], origin[5], origin[6]);
    if (!(rotation.length2() > 0.0) ||
      !std::all_of(origin.begin(), origin.end(), [](double value) {return std::isfinite(value);}))
    {
      throw std::invalid_argument("mapping_origin must contain a finite pose and valid quaternion");
    }
    map_to_world_ = tf2::Transform(
      rotation.normalized(), tf2::Vector3(origin[0], origin[1], origin[2])).inverse();

    const auto delay_ms = declare_parameter<int>("guess_delivery_delay_ms", 20);
    if (delay_ms < 1 || delay_ms >= 1000) {
      throw std::invalid_argument("guess_delivery_delay_ms must be between 1 and 999");
    }
    guess_delivery_delay_ = std::chrono::milliseconds(delay_ms);
    // Offset test: start map -> odom this far (map frame, metres) from ground truth.
    initial_offset_ = tf2::Vector3(
      declare_parameter<double>("initial_offset_x", 0.0),
      declare_parameter<double>("initial_offset_y", 0.0), 0.0);
    guess_pub_ = create_publisher<PoseGuess>("initial_guess", 10);
    scan_pub_ = create_publisher<Scan>("ndt_points", rclcpp::SensorDataQoS());
    activation_client_ = create_client<Activation>("ndt_trigger");

    loaded_map_sub_ = create_subscription<Scan>(
      "ndt_loaded_map", rclcpp::QoS(1).transient_local(), [this](const Scan & map) {
        if (map.width > 0) {
          map_ready_ = true;
          loaded_map_sub_.reset();
          RCLCPP_INFO(get_logger(), "NDT loaded its initial map");
        }
      });
    gt_sub_ = create_subscription<GroundTruth>(
      "ground_truth", rclcpp::SensorDataQoS(), [this](GroundTruth::ConstSharedPtr msg) {
        if (!ground_truth_ && msg->header.frame_id == "carla_map" &&
          msg->child_frame_id == base_frame)
        {
          ground_truth_ = msg;
        }
      });
    match_sub_ = create_subscription<Match>(
      "ndt_pose", 10, [this](const Match & msg) {apply_match(msg);});
    scan_sub_ = create_subscription<Scan>(
      "lidar_points", rclcpp::SensorDataQoS().keep_last(32),
      [this](Scan::ConstSharedPtr msg) {
        const rclcpp::Time stamp(msg->header.stamp);
        if (stamp.nanoseconds() <= 0 || (last_scan_stamp_ && stamp <= *last_scan_stamp_)) {
          return;
        }
        last_scan_stamp_ = stamp;
        if (scans_.size() == max_queued_scans) {
          scans_.pop_front();
          RCLCPP_WARN_THROTTLE(
            get_logger(), *get_clock(), 2000, "NDT input queue full; dropped oldest scan");
        }
        scans_.push_back({msg, SteadyClock::now()});
      });
    timer_ = create_wall_timer(5ms, std::bind(&NdtTfRelay::tick, this));
  }

private:
  struct QueuedScan
  {
    Scan::ConstSharedPtr message;
    SteadyClock::time_point received;
  };

  void activate()
  {
    if (activation_pending_ || !activation_client_->service_is_ready()) {
      return;
    }
    auto request = std::make_shared<Activation::Request>();
    request->data = true;
    activation_pending_ = true;
    activation_client_->async_send_request(
      request, [this](rclcpp::Client<Activation>::SharedFuture future) {
        activated_ = future.get()->success;
        activation_pending_ = false;
        if (activated_) {
          RCLCPP_INFO(get_logger(), "NDT scan matcher activated");
        } else {
          RCLCPP_WARN(get_logger(), "NDT activation rejected: %s", future.get()->message.c_str());
        }
      });
  }

  void update_tf()
  {
    if (!buffer_.canTransform(odom_frame, base_frame, tf2::TimePointZero)) {
      return;
    }

    const auto latest_odom = buffer_.lookupTransform(odom_frame, base_frame, tf2::TimePointZero);
    const rclcpp::Time latest_stamp(latest_odom.header.stamp);
    if (!first_odom_) {
      first_odom_ = latest_odom;
    }
    if (!map_to_odom_) {
      if (!ground_truth_) {
        return;
      }
      const rclcpp::Time seed_stamp(ground_truth_->header.stamp);
      // Playback may deliver the first truth sample just before dead reckoning starts.
      const auto first_stamp = rclcpp::Time(first_odom_->header.stamp);
      if (seed_stamp > latest_stamp) {
        return;
      }
      const bool use_first_odom = seed_stamp < first_stamp &&
        (seed_stamp.nanoseconds() == 0 || !buffer_.canTransform(odom_frame, base_frame, seed_stamp));
      const auto seed_odom = use_first_odom ? *first_odom_ :
        buffer_.lookupTransform(odom_frame, base_frame, seed_stamp);
      tf2::Transform odom_to_base;
      tf2::Transform world_to_base;
      tf2::fromMsg(seed_odom.transform, odom_to_base);
      tf2::fromMsg(ground_truth_->pose.pose, world_to_base);
      map_to_odom_ = tf2::Transform(tf2::Quaternion::getIdentity(), initial_offset_) *
        map_to_world_ * world_to_base * odom_to_base.inverse();
      publish_tf(seed_stamp);
      RCLCPP_INFO(
        get_logger(), "Seeded map -> odom from first CARLA ground-truth pose (offset %.2f, %.2f m)",
        initial_offset_.x(), initial_offset_.y());
    }

    if (latest_stamp > *last_tf_stamp_) {
      publish_tf(latest_stamp);
    }
  }

  void publish_tf(const rclcpp::Time & stamp)
  {
    geometry_msgs::msg::TransformStamped transform;
    transform.header.frame_id = map_frame;
    transform.child_frame_id = odom_frame;
    transform.header.stamp = stamp;
    transform.transform = tf2::toMsg(*map_to_odom_);
    buffer_.setTransform(transform, get_name());
    broadcaster_.sendTransform(transform);
    last_tf_stamp_ = stamp;
  }

  void apply_match(const Match & match)
  {
    const rclcpp::Time stamp(match.header.stamp);
    if (!map_to_odom_ || match.header.frame_id != map_frame || stamp.nanoseconds() <= 0 ||
      (last_match_stamp_ && stamp <= *last_match_stamp_))
    {
      return;
    }
    try {
      const auto odometry = buffer_.lookupTransform(odom_frame, base_frame, stamp);
      tf2::Transform map_to_base;
      tf2::Transform odom_to_base;
      tf2::fromMsg(match.pose, map_to_base);
      tf2::fromMsg(odometry.transform, odom_to_base);
      map_to_odom_ = map_to_base * odom_to_base.inverse();
      last_match_stamp_ = stamp;
      // Replace the correction at the match stamp and carry it forward to live odometry.
      const auto latest_stamp = *last_tf_stamp_;
      publish_tf(stamp);
      if (latest_stamp >= stamp) {
        // Ensure the live correction has a unique timestamp even when odometry is paused.
        publish_tf(latest_stamp + rclcpp::Duration(0, 1));
      }
    } catch (const tf2::TransformException & error) {
      RCLCPP_WARN(get_logger(), "Cannot apply NDT match: %s", error.what());
    }
  }

  void tick()
  {
    try {
      update_tf();
    } catch (const tf2::TransformException & error) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "Waiting for odometry: %s", error.what());
    }
    if (!activated_) {
      activate();
    }
    const auto now = SteadyClock::now();
    if (map_ready_ && ready_scan_ && now >= forward_at_) {
      last_forwarded_stamp_ = rclcpp::Time(ready_scan_->header.stamp);
      match_deadline_ = now + 100ms;
      scan_pub_->publish(*ready_scan_);
      ready_scan_.reset();
    }

    while (!scans_.empty() && now - scans_.front().received > 5s) {
      scans_.pop_front();
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 2000, "Dropped LiDAR scan while waiting for NDT or TF");
    }
    // Give the last scan a chance to correct TF before computing the next guess.
    // NDT only publishes a pose for converged matches, so waiting must be bounded.
    const bool awaiting_match = last_forwarded_stamp_ && now < match_deadline_ &&
      (!last_match_stamp_ || *last_match_stamp_ < *last_forwarded_stamp_);
    if (!activated_ || awaiting_match || ready_scan_ || scans_.empty() || !map_to_odom_ ||
      guess_pub_->get_subscription_count() == 0 || scan_pub_->get_subscription_count() == 0)
    {
      return;
    }

    const auto & scan = scans_.front().message;
    const rclcpp::Time stamp(scan->header.stamp);
    if (!buffer_.canTransform(base_frame, scan->header.frame_id, stamp)) {
      return;
    }
    try {
      // Hold the last map correction constant and query the continuous odom leg
      // at the scan stamp, even when the scan was queued during an NDT update.
      const auto transform = buffer_.lookupTransform(
        map_frame, *last_tf_stamp_, base_frame, stamp, odom_frame);
      PoseGuess guess;
      guess.header = transform.header;
      guess.header.stamp = stamp;
      guess.pose.pose.position.x = transform.transform.translation.x;
      guess.pose.pose.position.y = transform.transform.translation.y;
      guess.pose.pose.position.z = transform.transform.translation.z;
      guess.pose.pose.orientation = transform.transform.rotation;
      guess_pub_->publish(guess);
      // SmartPoseBuffer needs a sample strictly after the scan. Hold the scan-time pose
      // for one nanosecond so interpolation uses exactly the TF guess.
      guess.header.stamp = stamp + rclcpp::Duration(0, 1);
      guess_pub_->publish(guess);

      ready_scan_ = scan;
      forward_at_ = now + guess_delivery_delay_;
      scans_.pop_front();
    } catch (const tf2::TransformException &) {
      // LiDAR stamps can lead the odom stream. Retry after processing more TF callbacks.
    }
  }

  tf2_ros::Buffer buffer_;
  tf2_ros::TransformListener listener_;
  tf2_ros::TransformBroadcaster broadcaster_;
  tf2::Transform map_to_world_;
  std::optional<tf2::Transform> map_to_odom_;
  std::optional<geometry_msgs::msg::TransformStamped> first_odom_;
  std::optional<rclcpp::Time> last_tf_stamp_;
  std::optional<rclcpp::Time> last_match_stamp_;
  std::optional<rclcpp::Time> last_scan_stamp_;
  std::optional<rclcpp::Time> last_forwarded_stamp_;
  GroundTruth::ConstSharedPtr ground_truth_;
  tf2::Vector3 initial_offset_;
  std::deque<QueuedScan> scans_;
  Scan::ConstSharedPtr ready_scan_;
  SteadyClock::time_point forward_at_;
  SteadyClock::time_point match_deadline_;
  std::chrono::milliseconds guess_delivery_delay_;
  bool activation_pending_{false};
  bool activated_{false};
  bool map_ready_{false};
  rclcpp::Publisher<PoseGuess>::SharedPtr guess_pub_;
  rclcpp::Publisher<Scan>::SharedPtr scan_pub_;
  rclcpp::Subscription<Scan>::SharedPtr loaded_map_sub_;
  rclcpp::Subscription<GroundTruth>::SharedPtr gt_sub_;
  rclcpp::Subscription<Match>::SharedPtr match_sub_;
  rclcpp::Subscription<Scan>::SharedPtr scan_sub_;
  rclcpp::Client<Activation>::SharedPtr activation_client_;
  rclcpp::TimerBase::SharedPtr timer_;
};
}  // namespace

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<NdtTfRelay>());
  rclcpp::shutdown();
  return 0;
}
