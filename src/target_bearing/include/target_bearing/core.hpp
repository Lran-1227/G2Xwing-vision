#pragma once
#include <deque>
#include <opencv2/opencv.hpp>
#include <optional>
#include <vector>

namespace target {
struct Config {
  bool color_edges = true, track_clipped = true;
  double edge_low = 25, edge_high = 60, min_contrast = 16, min_area = 64;
  double max_area_fraction = .9, min_solidity = 0, min_circularity = 0;
  double max_aspect = 6, min_score = .45, gate_pixels = 85;
  double size_ratio_min = .30, size_ratio_max = 3.0;
  double min_edge_support = .35, contrast_scale = 60, contrast_weight = .65;
  bool sky_prior_enabled = true, cloud_filter_enabled = true;
  bool sky_scene_gate = false;
  bool red_only = false; // Optional high-saturation red target selection (BGR dominance).
  double scene_min_blue_fraction = .05, scene_border_fraction = .10;
  double scene_min_border_blue_fraction = .05, scene_min_border_sky_fraction = .75;
  double scene_min_local_sky_fraction = .70;
  double sky_h_min = 85, sky_h_max = 130, sky_s_min = 25, sky_v_min = 35;
  double sky_color_tolerance = 32;
  double cloud_s_max = 65, cloud_v_min = 100, cloud_fraction = .65;
  double cloud_blur_sigma = 1.5, cloud_min_sharpness = .25, cloud_min_edge_support = .60;
  bool suppress_duplicates = true;
  double duplicate_iou = .30, duplicate_containment = .60;
  double fragment_area_ratio = .15, fragment_margin_pixels = 10, fragment_color_distance = 35;
  double association_size_weight = .25;
  double association_color_weight = .75, association_overlap_weight = .35;
  double center_weight = .25, size_weight = .15;
  int rope_kernel = 1, close_kernel = 11, confirm_frames = 3, max_missed = 3;
  bool kalman_enabled = true;
  double measurement_std = 2., acceleration_std = 1200., initial_velocity_std = 200.;
  double filter_reset_distance = 40., prediction_max_seconds = .200;
  int prediction_max_frames = 24;
};
struct Candidate {
  cv::Point2d center;
  double diameter = 0, score = 0;
  cv::Rect box;
  bool clipped = false;
  cv::Vec3d color;
  cv::Mat foreground; // local masks within box; holes remain empty
};
struct Result {
  bool sky_scene = true;
  std::vector<Candidate> candidates;
  int selected = -1;
  bool confirmed = false;
  // Raw candidates remain unchanged. target contains the filtered/predicted selection.
  std::optional<Candidate> target;
  bool predicted = false;
};
// Filter before association, preserving the original order of retained candidates.
void suppressDuplicates(std::vector<Candidate> &candidates, const Config &config);
class Detector {
public:
  explicit Detector(Config config);
  Result update(const cv::Mat &bgr, double dt = 1. / 120.);
  void reset();

private:
  Config c_;
  cv::Mat close_kernel_, open_kernel_;
  std::optional<Candidate> previous_;
  int hits_ = 0, missed_ = 0;
  cv::KalmanFilter motion_{4, 2, 0, CV_64F};
  double since_measurement_ = 0;
  cv::Size frame_size_;
  void initializeMotion(cv::Point2d center);
  cv::Point2d predictMotion(double dt);
};
// Quaternion stored as w,x,y,z; maps FRD body vectors into NED.
using Quat = cv::Vec4d;
bool normalize(Quat &q);
cv::Matx33d rotation(const Quat &q);
bool validRotation(const cv::Matx33d &r);
struct Attitude {
  int64_t stamp;
  Quat q;
};
class AttitudeBuffer {
public:
  explicit AttitudeBuffer(size_t capacity = 500) : capacity_(capacity) {}
  bool push(Attitude a);
  bool sample(int64_t stamp, double tolerance, Quat &q, double &error) const;

private:
  size_t capacity_;
  std::deque<Attitude> samples_;
};
struct Bearing {
  cv::Vec3d ray;
  double pitch, yaw;
  bool yaw_valid;
};
Bearing project(cv::Point2d pixel, const cv::Matx33d &k, const cv::Mat &distortion,
                const cv::Matx33d &body_camera, const Quat &ned_body, double yaw_epsilon);
} // namespace target
