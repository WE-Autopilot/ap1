#ifndef AP1_CONTROL_CONTROL_CONFIG_HPP
#define AP1_CONTROL_CONTROL_CONFIG_HPP

#include <string>

namespace ap1::control
{

struct ControlConfig
{
    // Loop & freshness guards
    double control_rate_hz{50.0};
    double trajectory_timeout_s{0.5};
    double speed_timeout_s{0.35};
    double tf_timeout_s{0.25};
    double max_future_skew_s{0.1};
    double horizon_grace_s{0.1};

    // Vehicle geometry & physical limits (REP-103)
    double wheelbase_m{2.5};
    double delta_max_rad{0.5};
    double max_steering_rate_rad_s{1.0};
    double max_speed_mps{3.0};
    double a_max_mps2{2.0};
    double d_max_mps2{3.0};
    double hold_stop_decel_mps2{2.0};

    // Pure Pursuit lateral controller
    double lookahead_min_m{1.5};
    double lookahead_gain_s{0.6};
    double lookahead_max_m{4.0};
    double min_lookahead_dist_m{0.25};

    // Feedforward + PI longitudinal controller
    double kp_speed{1.2};
    double ki_speed{0.3};
    double kff_accel{1.0};
    double integral_limit_mps{2.0};
    double ff_dt_s{0.1};

    // Stopping & sensor tolerances
    double stop_speed_threshold_mps{0.05};
    double negative_speed_tolerance_mps{0.1};

    // Frames
    std::string odom_frame{"odom"};
    std::string base_frame{"base_link"};

    static ControlConfig defaults();
    void validate() const;
};

}  // namespace ap1::control

#endif  // AP1_CONTROL_CONTROL_CONFIG_HPP
