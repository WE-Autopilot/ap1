#ifndef AP1_CONTROL_ACTUATION_SINK_HPP
#define AP1_CONTROL_ACTUATION_SINK_HPP

#include "ap1/control/control_types.hpp"

namespace ap1::control
{

/// Pure C++ actuation seam for plugging an in-process physical kart pin-driver
/// directly into ap1_control without extra ROS messages or nodes.
class IActuationSink
{
  public:
    virtual ~IActuationSink() = default;
    virtual void apply(const ControlOutput& cmd) = 0;
};

}  // namespace ap1::control

#endif  // AP1_CONTROL_ACTUATION_SINK_HPP
