// Tells P&C when to trust the pose: NDT's status on /ap1/localization/health (ICD #14).
//
// A scan is good when its NVTL is at least nvtl_threshold and NDT stopped before
// max_iterations. ERROR until the first good scan (ICD #18) and after 3 bad scans in a
// row; WARN on 1 or 2; OK again on the next good scan.

#include <chrono>
#include <memory>
#include <string>

#include <autoware_internal_debug_msgs/msg/float32_stamped.hpp>
#include <autoware_internal_debug_msgs/msg/int32_stamped.hpp>
#include <diagnostic_msgs/msg/diagnostic_array.hpp>
#include <rclcpp/rclcpp.hpp>

using namespace std::chrono_literals;

namespace
{
using autoware_internal_debug_msgs::msg::Float32Stamped;
using autoware_internal_debug_msgs::msg::Int32Stamped;
using diagnostic_msgs::msg::DiagnosticArray;
using diagnostic_msgs::msg::DiagnosticStatus;
using diagnostic_msgs::msg::KeyValue;

constexpr int lost_after_scans = 3;  // 0.3 s at 10 Hz

class NdtHealthNode : public rclcpp::Node
{
public:
  NdtHealthNode()
  : Node("ndt_health_node"),
    nvtl_threshold_(declare_parameter<double>("nvtl_threshold", 2.8)),
    max_iterations_(declare_parameter<int>("ndt.max_iterations", 30))
  {
    pub_ = create_publisher<DiagnosticArray>("/ap1/localization/health", 10);
    nvtl_sub_ = create_subscription<Float32Stamped>(
      "/localization/ndt/nearest_voxel_transformation_likelihood", 10,
      [this](const Float32Stamped & msg) {nvtl_ = msg; update();});
    iterations_sub_ = create_subscription<Int32Stamped>(
      "/localization/ndt/iteration_num", 10,
      [this](const Int32Stamped & msg) {iterations_ = msg; update();});
    timer_ = create_timer(100ms, [this]() {publish();});
  }

private:
  void update()
  {
    // NDT publishes the two separately; judge the scan once both are in.
    if (nvtl_.stamp != iterations_.stamp) {
      return;
    }
    judged_nvtl_ = nvtl_.data;
    judged_iterations_ = iterations_.data;
    converged_ = nvtl_.data >= nvtl_threshold_ && iterations_.data < max_iterations_;
    if (converged_) {
      lost_ = false;
      bad_scans_ = 0;
    } else if (++bad_scans_ >= lost_after_scans) {
      lost_ = true;
    }
  }

  void publish()
  {
    DiagnosticStatus status;
    status.name = "localization: ndt";
    status.hardware_id = "ndt_scan_matcher";
    if (lost_) {
      status.level = DiagnosticStatus::ERROR;
      status.message = "NDT lost or not converged yet";
    } else if (bad_scans_ > 0) {
      status.level = DiagnosticStatus::WARN;
      status.message = "Last NDT match was bad";
    } else {
      status.level = DiagnosticStatus::OK;
      status.message = "NDT matching";
    }
    const auto add = [&status](const char * key, const std::string & value) {
        KeyValue pair;
        pair.key = key;
        pair.value = value;
        status.values.push_back(pair);
      };
    add("nvtl", std::to_string(judged_nvtl_));
    add("iterations", std::to_string(judged_iterations_));
    add("converged", converged_ ? "true" : "false");

    DiagnosticArray health;
    health.header.stamp = now();
    health.status.push_back(status);
    pub_->publish(health);
  }

  const double nvtl_threshold_;
  const int max_iterations_;
  Float32Stamped nvtl_;
  Int32Stamped iterations_;
  // The last scan judged, so a message never mixes two scans.
  float judged_nvtl_{0.0f};
  int judged_iterations_{0};
  bool converged_{false};
  bool lost_{true};
  int bad_scans_{0};
  rclcpp::Publisher<DiagnosticArray>::SharedPtr pub_;
  rclcpp::Subscription<Float32Stamped>::SharedPtr nvtl_sub_;
  rclcpp::Subscription<Int32Stamped>::SharedPtr iterations_sub_;
  rclcpp::TimerBase::SharedPtr timer_;
};
}  // namespace

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<NdtHealthNode>());
  rclcpp::shutdown();
  return 0;
}
