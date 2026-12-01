#include "target_bearing/core.hpp"
#include <algorithm>
#include <cmath>
#include <limits>
#include <numeric>
#include <stdexcept>

namespace target {
namespace {
cv::Mat colorGradient(const cv::Mat &image) {
  cv::Mat dx, dy, gradient, strongest;
  cv::Sobel(image, dx, CV_32F, 1, 0, 3);
  cv::Sobel(image, dy, CV_32F, 0, 1, 3);
  gradient = cv::abs(dx) + cv::abs(dy);
  std::vector<cv::Mat> channels;
  cv::split(gradient, channels);
  cv::max(channels[0], channels[1], strongest);
  cv::max(strongest, channels[2], strongest);
  return strongest;
}
// Median of the surrounding ring: tolerate small foreground intrusions without a fixed sky hue.
cv::Scalar backgroundMedian(const cv::Mat &image, const cv::Mat &mask) {
  int histogram[3][256] = {}, count = 0;
  for (int y = 0; y < image.rows; ++y) {
    const auto *pixels = image.ptr<cv::Vec3b>(y);
    const auto *valid = mask.ptr<uchar>(y);
    for (int x = 0; x < image.cols; ++x)
      if (valid[x]) {
        for (int channel = 0; channel < 3; ++channel)
          ++histogram[channel][pixels[x][channel]];
        ++count;
      }
  }
  cv::Scalar result;
  for (int channel = 0; channel < 3; ++channel) {
    int sum = 0;
    for (int value = 0; value < 256; ++value) {
      sum += histogram[channel][value];
      if (sum > count / 2) {
        result[channel] = value;
        break;
      }
    }
  }
  return result;
}
} // namespace
void suppressDuplicates(std::vector<Candidate> &candidates, const Config &c) {
  if (!c.suppress_duplicates || candidates.size() < 2)
    return;
  std::vector<size_t> order(candidates.size());
  std::iota(order.begin(), order.end(), 0);
  std::stable_sort(order.begin(), order.end(), [&](size_t a, size_t b) {
    if (candidates[a].box.area() != candidates[b].box.area())
      return candidates[a].box.area() > candidates[b].box.area();
    return candidates[a].score > candidates[b].score;
  });
  std::vector<bool> removed(candidates.size(), false);
  for (size_t i = 0; i < order.size(); ++i) {
    const auto a = order[i];
    if (removed[a])
      continue;
    const auto &large = candidates[a];
    const double large_area = large.box.area();
    const cv::Rect2d expanded(large.box.x - c.fragment_margin_pixels,
                              large.box.y - c.fragment_margin_pixels,
                              large.box.width + 2 * c.fragment_margin_pixels,
                              large.box.height + 2 * c.fragment_margin_pixels);
    for (size_t j = i + 1; j < order.size(); ++j) {
      const auto b = order[j];
      if (removed[b])
        continue;
      const auto &small = candidates[b];
      const double small_area = small.box.area();
      if (small_area <= 0 || large_area <= 0)
        continue;
      double overlap = (large.box & small.box).area();
      bool duplicate = overlap / (large_area + small_area - overlap) >= c.duplicate_iou ||
                       overlap / small_area >= c.duplicate_containment;
      // A small same-colour fragment close to the outside edge may have zero IoU.
      // Require size, proximity and colour agreement together, not just nearby centres.
      double color_distance = 0;
      for (int channel = 0; channel < 3; ++channel)
        color_distance =
            std::max(color_distance, std::abs(large.color[channel] - small.color[channel]));
      bool fragment =
          small_area / large_area <= c.fragment_area_ratio &&
          color_distance <= c.fragment_color_distance &&
          (expanded & cv::Rect2d(small.box)).area() / small_area >= c.duplicate_containment;
      if (duplicate || fragment)
        removed[b] = true;
    }
  }
  size_t keep = 0;
  for (size_t i = 0; i < candidates.size(); ++i)
    if (!removed[i]) {
      if (keep != i)
        candidates[keep] = std::move(candidates[i]);
      ++keep;
    }
  candidates.resize(keep);
}
Detector::Detector(Config c) : c_(c) {
  for (double value : {c.measurement_std, c.acceleration_std, c.initial_velocity_std,
                       c.filter_reset_distance, c.prediction_max_seconds})
    if (!std::isfinite(value) || value <= 0)
      throw std::invalid_argument(
          "Kalman noise, reset distance and prediction time must be positive and finite");
  if (c.prediction_max_frames < 0)
    throw std::invalid_argument("prediction_max_frames must be nonnegative");
  if (c.rope_kernel < 1 || c.rope_kernel % 2 == 0 || c.confirm_frames < 1 || c.max_missed < 0 ||
      !(c.edge_low >= 0 && c.edge_high > c.edge_low && c.min_contrast > 0 &&
        c.min_contrast <= 255 && c.min_area > 0 && c.max_area_fraction > 0 &&
        c.max_area_fraction <= 1 && c.min_solidity >= 0 && c.min_solidity <= 1 &&
        c.min_circularity >= 0 && c.min_circularity <= 1 &&
        (c.max_aspect == 0 || c.max_aspect >= 1) && c.min_score >= 0 && c.min_score <= 1 &&
        c.gate_pixels > 0 && c.size_ratio_min > 0 && c.size_ratio_min < 1 && c.size_ratio_max > 1 &&
        c.center_weight >= 0 && c.size_weight >= 0 && c.min_edge_support >= 0 &&
        c.min_edge_support <= 1 && c.contrast_scale > 0 && c.contrast_weight >= 0 &&
        c.contrast_weight <= 1 && c.association_size_weight >= 0 &&
        c.association_color_weight >= 0 && c.association_overlap_weight >= 0 && c.sky_h_min >= 0 &&
        c.sky_h_min <= c.sky_h_max && c.sky_h_max <= 179 && c.sky_s_min >= 0 &&
        c.sky_s_min <= 255 && c.sky_v_min >= 0 && c.sky_v_min <= 255 && c.sky_color_tolerance > 0 &&
        c.sky_color_tolerance <= 255 && c.cloud_s_max >= 0 && c.cloud_s_max <= 255 &&
        c.cloud_v_min >= 0 && c.cloud_v_min <= 255 && c.cloud_fraction > 0 &&
        c.cloud_fraction <= 1 && c.cloud_blur_sigma > 0 && c.cloud_blur_sigma <= 5 &&
        c.cloud_min_sharpness >= 0 && c.cloud_min_sharpness < 1 && c.cloud_min_edge_support >= 0 &&
        c.cloud_min_edge_support <= 1 && c.scene_min_blue_fraction > 0 &&
        c.scene_min_blue_fraction <= 1 && c.scene_border_fraction > 0 &&
        c.scene_border_fraction < .5 && c.scene_min_border_blue_fraction > 0 &&
        c.scene_min_border_blue_fraction <= 1 && c.scene_min_border_sky_fraction > 0 &&
        c.scene_min_border_sky_fraction <= 1 && c.scene_min_local_sky_fraction > 0 &&
        c.scene_min_local_sky_fraction <= 1 && c.duplicate_iou > 0 && c.duplicate_iou <= 1 &&
        c.duplicate_containment > 0 && c.duplicate_containment <= 1 && c.fragment_area_ratio >= 0 &&
        c.fragment_area_ratio < 1 && c.fragment_margin_pixels >= 0 &&
        c.fragment_margin_pixels <= 100 && c.fragment_color_distance >= 0 &&
        c.fragment_color_distance <= 255))
    throw std::invalid_argument("Invalid detector parameters");
  close_kernel_ = cv::getStructuringElement(cv::MORPH_ELLIPSE, {3, 3});
  open_kernel_ = cv::getStructuringElement(cv::MORPH_ELLIPSE, {c.rope_kernel, c.rope_kernel});
}
void Detector::reset() {
  previous_.reset();
  hits_ = missed_ = 0;
  since_measurement_ = 0;
}
void Detector::initializeMotion(cv::Point2d center) {
  motion_.statePost = (cv::Mat_<double>(4, 1) << center.x, center.y, 0., 0.);
  motion_.measurementMatrix = cv::Mat::zeros(2, 4, CV_64F);
  motion_.measurementMatrix.at<double>(0, 0) = 1;
  motion_.measurementMatrix.at<double>(1, 1) = 1;
  cv::setIdentity(motion_.measurementNoiseCov, cv::Scalar(c_.measurement_std * c_.measurement_std));
  motion_.errorCovPost = cv::Mat::zeros(4, 4, CV_64F);
  for (int i = 0; i < 4; ++i) {
    double sigma = i < 2 ? c_.measurement_std : c_.initial_velocity_std;
    motion_.errorCovPost.at<double>(i, i) = sigma * sigma;
  }
}
cv::Point2d Detector::predictMotion(double dt) {
  motion_.transitionMatrix = cv::Mat::eye(4, 4, CV_64F);
  motion_.transitionMatrix.at<double>(0, 2) = dt;
  motion_.transitionMatrix.at<double>(1, 3) = dt;
  // Independent per-axis acceleration noise; units are processing pixels and seconds.
  double q = c_.acceleration_std * c_.acceleration_std;
  double p = q * dt * dt * dt * dt / 4., cross = q * dt * dt * dt / 2., v = q * dt * dt;
  motion_.processNoiseCov =
      (cv::Mat_<double>(4, 4) << p, 0, cross, 0, 0, p, 0, cross, cross, 0, v, 0, 0, cross, 0, v);
  const auto &state = motion_.predict();
  return {state.at<double>(0), state.at<double>(1)};
}
Result Detector::update(const cv::Mat &bgr, double dt) {
  if (!std::isfinite(dt) || dt <= 0)
    throw std::invalid_argument("image interval must be positive and finite");
  if (bgr.size() != frame_size_)
    reset();
  frame_size_ = bgr.size();
  if (previous_ && c_.kalman_enabled) {
    since_measurement_ += dt;
    // Do not carry velocity/confirmation across a time-expired track, even on reacquisition.
    if (since_measurement_ > c_.prediction_max_seconds)
      reset();
  }
  cv::Point2d expected;
  cv::Rect expected_box;
  if (previous_) {
    expected = c_.kalman_enabled ? predictMotion(dt) : previous_->center;
    auto shift = expected - previous_->center;
    expected_box = previous_->box + cv::Point(cvRound(shift.x), cvRound(shift.y));
  }
  Result result;
  cv::Mat clean, source, edges, evidence;
  cv::medianBlur(bgr, clean, 3);
  cv::Mat hsv, sky, cloud_like, sky_background;
  if (c_.sky_prior_enabled || c_.cloud_filter_enabled || c_.sky_scene_gate)
    cv::cvtColor(clean, hsv, cv::COLOR_BGR2HSV);
  if (c_.sky_prior_enabled || c_.sky_scene_gate)
    cv::inRange(hsv, cv::Scalar(c_.sky_h_min, c_.sky_s_min, c_.sky_v_min),
                cv::Scalar(c_.sky_h_max, 255, 255), sky);
  if (c_.cloud_filter_enabled || c_.sky_scene_gate)
    cv::inRange(hsv, cv::Scalar(0, 0, c_.cloud_v_min), cv::Scalar(179, c_.cloud_s_max, 255),
                cloud_like);
  if (c_.sky_scene_gate) {
    sky_background = sky | cloud_like;
    int band = std::max(1, cvRound(std::min(bgr.cols, bgr.rows) * c_.scene_border_fraction));
    cv::Mat border(bgr.size(), CV_8U, cv::Scalar(255));
    if (bgr.cols > 2 * band && bgr.rows > 2 * band)
      border(cv::Rect(band, band, bgr.cols - 2 * band, bgr.rows - 2 * band)).setTo(0);
    double border_area = cv::countNonZero(border);
    if (double(cv::countNonZero(sky)) / bgr.total() < c_.scene_min_blue_fraction ||
        cv::countNonZero(sky & border) / border_area < c_.scene_min_border_blue_fraction ||
        cv::countNonZero(sky_background & border) / border_area <
            c_.scene_min_border_sky_fraction) {
      // Loss of the required background invalidates the lock immediately, not after
      // the usual missed-frame grace period. No stale target is emitted.
      reset();
      result.sky_scene = false;
      return result;
    }
  }
  if (c_.color_edges)
    source = clean;
  else
    cv::cvtColor(clean, source, cv::COLOR_BGR2GRAY);
  cv::Canny(source, edges, c_.edge_low, c_.edge_high);
  cv::dilate(edges, evidence, close_kernel_);
  cv::morphologyEx(edges, edges, cv::MORPH_CLOSE, close_kernel_);
  std::vector<std::vector<cv::Point>> contours;
  std::vector<cv::Vec4i> hierarchy;
  cv::findContours(edges, contours, hierarchy, cv::RETR_TREE, cv::CHAIN_APPROX_SIMPLE);
  std::vector<bool> accepted(contours.size(), false);
  for (size_t contour_id = 0; contour_id < contours.size(); ++contour_id) {
    int depth = 0;
    bool ancestor_accepted = false;
    for (int parent = hierarchy[contour_id][3]; parent >= 0; parent = hierarchy[parent][3]) {
      ++depth;
      ancestor_accepted = ancestor_accepted || accepted[parent];
    }
    // Canny contours come in outer/inner pairs. If a cloud was rejected, inspect
    // objects enclosed by it; if an object was accepted, do not re-detect its holes.
    if (depth % 2 || ancestor_accepted)
      continue;
    const auto &contour = contours[contour_id];
    if (cv::contourArea(contour) < c_.min_area)
      continue;
    auto box = cv::boundingRect(contour);
    int pad = std::clamp(int(std::max(box.width, box.height) * .2), 4, 20);
    cv::Rect roi = (box + cv::Size(pad * 2, pad * 2) - cv::Point(pad, pad)) &
                   cv::Rect(0, 0, bgr.cols, bgr.rows);
    auto local = contour;
    for (auto &p : local)
      p -= roi.tl();
    cv::Mat inside = cv::Mat::zeros(roi.size(), CV_8U), outer, ring;
    cv::drawContours(inside, std::vector<std::vector<cv::Point>>{local}, -1, cv::Scalar(255),
                     cv::FILLED);
    cv::dilate(inside, outer, cv::Mat::ones(2 * pad + 1, 2 * pad + 1, CV_8U));
    cv::subtract(outer, inside, ring);
    int ring_area = cv::countNonZero(ring);
    if (!ring_area)
      continue;
    if (c_.sky_scene_gate && double(cv::countNonZero(ring & sky_background(roi))) / ring_area <
                                 c_.scene_min_local_sky_fraction)
      continue;
    cv::Scalar bg = backgroundMedian(clean(roi), ring);
    cv::Mat difference, distance;
    std::vector<cv::Mat> channels;
    cv::absdiff(clean(roi), bg, difference);
    cv::split(difference, channels);
    cv::max(channels[0], channels[1], distance);
    cv::max(distance, channels[2], distance);
    // Segment against local sky, not one average object colour: preserve multicolour lobes and
    // holes.
    cv::Mat refined = (distance >= c_.min_contrast) & inside;
    // A blue hue alone must not erase a blue balloon: only suppress blue pixels that
    // also resemble the local background. Brightness is not restricted to one sky shade.
    if (c_.sky_prior_enabled)
      refined.setTo(0, sky(roi) & (distance < c_.sky_color_tolerance));
    cv::morphologyEx(refined, refined, cv::MORPH_CLOSE, close_kernel_);
    if (c_.rope_kernel > 1)
      cv::morphologyEx(refined, refined, cv::MORPH_OPEN, open_kernel_);
    cv::Mat labels, stats, centers;
    int components = cv::connectedComponentsWithStats(refined, labels, stats, centers, 8, CV_32S);
    for (int id = 1; id < components; ++id) {
      double area = stats.at<int>(id, cv::CC_STAT_AREA);
      if (area < c_.min_area || area > bgr.total() * c_.max_area_fraction)
        continue;
      cv::Rect local_box(stats.at<int>(id, cv::CC_STAT_LEFT), stats.at<int>(id, cv::CC_STAT_TOP),
                         stats.at<int>(id, cv::CC_STAT_WIDTH),
                         stats.at<int>(id, cv::CC_STAT_HEIGHT));
      cv::Rect global_box = local_box + roi.tl();
      bool clipped = global_box.x <= 1 || global_box.y <= 1 || global_box.br().x >= bgr.cols - 1 ||
                     global_box.br().y >= bgr.rows - 1;
      if (clipped && (!c_.track_clipped || !previous_))
        continue;
      cv::Mat foreground = labels(local_box) == id;
      if (c_.max_aspect > 0 || c_.min_circularity > 0 || c_.min_solidity > 0) {
        std::vector<std::vector<cv::Point>> outlines;
        cv::findContours(foreground, outlines, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_SIMPLE);
        if (outlines.empty())
          continue;
        auto largest = std::max_element(outlines.begin(), outlines.end(), [](auto &a, auto &b) {
          return cv::contourArea(a) < cv::contourArea(b);
        });
        if (c_.max_aspect > 0) {
          // Measure along the object's own axes: diagonal thin objects must also be rejected.
          const auto size = cv::minAreaRect(*largest).size;
          double short_side = std::min(size.width, size.height);
          if (short_side <= 0 || std::max(size.width, size.height) / short_side > c_.max_aspect)
            continue;
        }
        if (c_.min_circularity > 0 || c_.min_solidity > 0) {
          std::vector<cv::Point> hull;
          cv::convexHull(*largest, hull);
          double perimeter = cv::arcLength(*largest, true);
          if (4 * CV_PI * area / std::max(1., perimeter * perimeter) < c_.min_circularity ||
              area / std::max(1., cv::contourArea(hull)) < c_.min_solidity)
            continue;
        }
      }
      cv::Mat eroded, boundary;
      cv::erode(foreground, eroded, close_kernel_, {-1, -1}, 1, cv::BORDER_CONSTANT, cv::Scalar(0));
      cv::subtract(foreground, eroded, boundary);
      int boundary_count = cv::countNonZero(boundary);
      double support =
          double(cv::countNonZero(boundary & evidence(global_box))) / std::max(1, boundary_count);
      if (support < c_.min_edge_support)
        continue;
      double contrast = cv::mean(distance(local_box), foreground)[0];
      if (c_.cloud_filter_enabled &&
          std::max(cv::countNonZero(foreground & cloud_like(global_box)) / area,
                   double(cv::countNonZero(cloud_like(global_box))) / global_box.area()) >=
              c_.cloud_fraction) {
        // Also examine the box: an open cloud contour can be a blue rim around a white
        // interior. Crisp edges lose strength under extra blur; diffuse edges change little.
        int halo = int(std::ceil(3 * c_.cloud_blur_sigma)) + 2;
        cv::Rect gradient_roi =
            (global_box + cv::Size(2 * halo, 2 * halo) - cv::Point(halo, halo)) &
            cv::Rect(0, 0, bgr.cols, bgr.rows);
        cv::Mat smooth, sharp;
        clean(gradient_roi).convertTo(smooth, CV_32F);
        cv::GaussianBlur(smooth, smooth, {}, c_.cloud_blur_sigma);
        cv::Mat fine = colorGradient(clean(gradient_roi)), coarse = colorGradient(smooth);
        sharp = (fine > c_.edge_low) & (coarse <= fine * (1 - c_.cloud_min_sharpness));
        cv::dilate(sharp, sharp, close_kernel_);
        cv::Rect crop = global_box - gradient_roi.tl();
        double sharp_support =
            double(cv::countNonZero(boundary & sharp(crop))) / std::max(1, boundary_count);
        if (sharp_support < c_.cloud_min_edge_support)
          continue;
      }
      double score = c_.contrast_weight * std::min(1., contrast / c_.contrast_scale) +
                     (1 - c_.contrast_weight) * support;
      if (score < c_.min_score)
        continue;
      Candidate candidate;
      candidate.center = {centers.at<double>(id, 0) + roi.x, centers.at<double>(id, 1) + roi.y};
      candidate.diameter = 2 * std::sqrt(area / CV_PI);
      candidate.score = score;
      candidate.box = global_box;
      candidate.clipped = clipped;
      auto color = cv::mean(clean(global_box), foreground);
      // Keep the default general detector; SITL red-balloon experiments can reject clouds/terrain.
      if (c_.red_only && !(color[2] > 80 && color[2] > 1.5 * color[1] && color[2] > 1.5 * color[0]))
        continue;
      candidate.color = {color[0], color[1], color[2]};
      candidate.foreground = foreground;
      result.candidates.push_back(candidate);
      accepted[contour_id] = true;
    }
  }
  suppressDuplicates(result.candidates, c_);
  double best = -std::numeric_limits<double>::infinity();
  for (size_t i = 0; i < result.candidates.size(); ++i) {
    const auto &t = result.candidates[i];
    double quality;
    if (previous_) {
      double gate = c_.gate_pixels + .25 * std::hypot(previous_->box.width, previous_->box.height);
      double dist = cv::norm(t.center - expected), ratio = t.diameter / previous_->diameter;
      if (dist >= gate || ratio <= c_.size_ratio_min || ratio >= c_.size_ratio_max)
        continue;
      double overlap = (t.box & expected_box).area();
      double iou = overlap / (double(t.box.area()) + expected_box.area() - overlap);
      double color_difference = cv::norm(t.color - previous_->color) / (255 * std::sqrt(3.));
      quality = -dist / gate - c_.association_size_weight * std::abs(std::log(ratio)) -
                c_.association_color_weight * color_difference -
                c_.association_overlap_weight * (1 - iou);
    } else {
      quality = t.score -
                c_.center_weight * std::hypot((t.center.x - bgr.cols * .5) / bgr.cols,
                                              (t.center.y - bgr.rows * .5) / bgr.rows) +
                c_.size_weight * t.diameter / std::min(bgr.cols, bgr.rows);
    }
    if (quality > best) {
      best = quality;
      result.selected = int(i);
    }
  }
  if (result.selected < 0) {
    ++missed_;
    if (c_.kalman_enabled) {
      if (previous_ && hits_ >= c_.confirm_frames && missed_ <= c_.prediction_max_frames &&
          since_measurement_ <= c_.prediction_max_seconds && std::isfinite(expected.x) &&
          std::isfinite(expected.y) && expected.x >= 0 && expected.x < bgr.cols &&
          expected.y >= 0 && expected.y < bgr.rows) {
        result.target = *previous_;
        result.target->center = expected;
        result.target->box = expected_box;
        result.predicted = result.confirmed = true;
      } else {
        reset();
      }
    } else {
      hits_ = 0;
      if (missed_ > c_.max_missed)
        reset();
    }
  } else {
    auto &chosen = result.candidates[result.selected];
    cv::Point2d center = chosen.center;
    if (c_.kalman_enabled) {
      if (!previous_ || cv::norm(center - expected) > c_.filter_reset_distance) {
        initializeMotion(center);
        hits_ = 0;
      } else {
        const auto &state = motion_.correct((cv::Mat_<double>(2, 1) << center.x, center.y));
        center = {state.at<double>(0), state.at<double>(1)};
      }
    }
    missed_ = 0;
    since_measurement_ = 0;
    hits_ = std::min(hits_ + 1, c_.confirm_frames);
    result.confirmed = hits_ >= c_.confirm_frames;
    result.target = chosen;
    result.target->center = center;
    auto shift = center - chosen.center;
    result.target->box += cv::Point(cvRound(shift.x), cvRound(shift.y));
    previous_ = chosen;
  }
  return result;
}
bool normalize(Quat &q) {
  double n = cv::norm(q);
  if (!std::isfinite(n) || n < 1e-9)
    return false;
  q /= n;
  return true;
}
cv::Matx33d rotation(const Quat &q) {
  double w = q[0], x = q[1], y = q[2], z = q[3];
  return {1 - 2 * (y * y + z * z), 2 * (x * y - z * w),     2 * (x * z + y * w),
          2 * (x * y + z * w),     1 - 2 * (x * x + z * z), 2 * (y * z - x * w),
          2 * (x * z - y * w),     2 * (y * z + x * w),     1 - 2 * (x * x + y * y)};
}
bool validRotation(const cv::Matx33d &r) {
  return cv::checkRange(cv::Mat(r)) && cv::norm(cv::Mat(r.t() * r - cv::Matx33d::eye())) < 1e-5 &&
         std::abs(cv::determinant(r) - 1) < 1e-5;
}
bool AttitudeBuffer::push(Attitude a) {
  if (a.stamp <= 0 || !normalize(a.q))
    return false;
  auto it = std::lower_bound(samples_.begin(), samples_.end(), a.stamp,
                             [](auto &s, int64_t t) { return s.stamp < t; });
  if (it != samples_.end() && it->stamp == a.stamp)
    *it = a;
  else
    samples_.insert(it, a);
  while (samples_.size() > capacity_)
    samples_.pop_front();
  return true;
}
bool AttitudeBuffer::sample(int64_t stamp, double tolerance, Quat &q, double &error) const {
  if (samples_.empty() || stamp <= 0)
    return false;
  auto hi = std::lower_bound(samples_.begin(), samples_.end(), stamp,
                             [](auto &s, int64_t t) { return s.stamp < t; });
  if (hi == samples_.begin() || hi == samples_.end() || hi->stamp == stamp) {
    auto &s = hi == samples_.end() ? samples_.back() : *hi;
    error = std::abs(double(s.stamp - stamp)) * 1e-9;
    q = s.q;
    return error <= tolerance;
  }
  auto lo = std::prev(hi);
  error = std::max(stamp - lo->stamp, hi->stamp - stamp) * 1e-9;
  if (error > tolerance)
    return false;
  double a = double(stamp - lo->stamp) / double(hi->stamp - lo->stamp);
  Quat b = hi->q;
  double dot = lo->q.dot(b);
  if (dot < 0) {
    b = -b;
    dot = -dot;
  }
  dot = std::clamp(dot, -1., 1.);
  if (dot > .9995)
    q = lo->q * (1 - a) + b * a;
  else {
    double theta = std::acos(dot);
    q = (lo->q * std::sin((1 - a) * theta) + b * std::sin(a * theta)) / std::sin(theta);
  }
  return normalize(q);
}
Bearing project(cv::Point2d pixel, const cv::Matx33d &k, const cv::Mat &d, const cv::Matx33d &bc,
                const Quat &nb, double epsilon) {
  std::vector<cv::Point2d> points{pixel}, normal;
  cv::undistortPoints(points, normal, k, d);
  cv::Vec3d ray = rotation(nb) * bc * cv::Vec3d(normal[0].x, normal[0].y, 1);
  ray /= cv::norm(ray);
  double horizontal = std::hypot(ray[0], ray[1]);
  bool valid = horizontal > epsilon;
  // Vertical rays have no azimuth; publish a finite zero placeholder, with yaw_valid=false.
  return {ray, std::atan2(-ray[2], horizontal), valid ? std::atan2(ray[1], ray[0]) : 0.0, valid};
}
} // namespace target
