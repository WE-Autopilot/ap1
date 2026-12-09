# Atomic physical-unit control command from ap1_control to platform actuation
# (CARLA Ackermann bridge or future in-process physical kart pin layer).
# Frame: base_link (REP-103: +x forward, +y left, +steering left).

uint8 DISENGAGED=0
uint8 DRIVE=1
uint8 HOLD_STOP=2
uint8 ESTOP=3

std_msgs/Header header

# Front-wheel steering angle in radians (REP-103: + left, - right).
float32 steering_angle
# Commanded steering rate in radians per second.
float32 steering_angle_velocity
# Target forward speed in metres per second [0, max_speed_mps].
float32 speed
# Target longitudinal acceleration in metres per second squared.
float32 acceleration
# Active control safety mode (DISENGAGED / DRIVE / HOLD_STOP / ESTOP).
uint8 mode
