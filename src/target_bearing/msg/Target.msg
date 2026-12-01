# Source image timestamp; frame_id is the configured local NED frame.
std_msgs/Header header
# True only when this frame contains a matched measurement (angles use its filtered center).
bool detected
# True for short-gap prediction without a matched measurement; detected is then false.
bool predicted
# Track has passed confirmation; retained during the bounded prediction interval.
bool confirmed
# A real, time-aligned aircraft attitude is available (not the display-only fallback).
bool attitude_valid
# Measured OR predicted target has calibration and current valid attitude; else angles are NaN.
bool bearing_valid
# False for vertical rays: yaw is then a numeric zero placeholder (if bearing_valid).
bool yaw_valid
# Radians: pitch up positive; yaw north=0, east=+pi/2, range [-pi,pi].
float64 pitch
float64 yaw
