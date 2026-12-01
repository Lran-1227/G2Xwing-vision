#include "target_bearing/core.hpp"
#include "target_bearing/msg/target.hpp"
#include <atomic>
#include <condition_variable>
#include <cv_bridge/cv_bridge.hpp>
#include <geometry_msgs/msg/quaternion_stamped.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <thread>

using namespace std::chrono_literals;
class BearingNode : public rclcpp::Node {
public:
  BearingNode() : Node("target_bearing"), attitudes_(500) {
    auto image_topic = param<std::string>("topics.image", "/camera/image_raw");
    auto attitude_topic = param<std::string>("topics.attitude", "/aircraft/attitude_ned");
    auto info_topic = param<std::string>("topics.camera_info", "/camera/camera_info");
    auto output_topic = param<std::string>("topics.bearings", "/target/bearings");
    auto annotated_topic = param<std::string>("topics.annotated", "/target/annotated");
    frame_ = param<std::string>("geometry.ned_frame", "aircraft_ned");
    attitude_frame_ = param<std::string>("geometry.attitude_frame", "ned");
    auto matrix =
        param<std::vector<double>>("geometry.R_body_camera", {0., 1., 0., 1., 0., 0., 0., 0., -1.});
    if (matrix.size() != 9)
      throw std::invalid_argument("R_body_camera must contain 9 row-major values");
    std::copy(matrix.begin(), matrix.end(), body_camera_.val);
    if (!target::validRotation(body_camera_))
      throw std::invalid_argument("R_body_camera must be a proper rotation");
    epsilon_ = param<double>("geometry.yaw_epsilon", 1e-5);
    auto intrinsic = param<std::vector<double>>("calibration.intrinsics", {0., 0., 0., 0.});
    if (intrinsic.size() != 4)
      throw std::invalid_argument("intrinsics: [fx,fy,cx,cy]");
    fallback_k_ = {intrinsic[0], 0, intrinsic[2], 0, intrinsic[1], intrinsic[3], 0, 0, 1};
    auto distortion = param<std::vector<double>>("calibration.distortion", {0., 0., 0., 0., 0.});
    if (distortion.size() != 4 && distortion.size() != 5 && distortion.size() != 8 &&
        distortion.size() != 12 && distortion.size() != 14)
      throw std::invalid_argument("unsupported distortion length");
    fallback_d_ = cv::Mat(distortion).clone();
    fallback_w_ = param<int>("calibration.width", 352);
    fallback_h_ = param<int>("calibration.height", 288);
    fallback_confirmed_ = param<bool>("calibration.confirmed", false);
    use_info_ = param<bool>("calibration.use_camera_info", true);
    process_width_ = param<int>("processing.width", 352);
    cv::setNumThreads(param<int>("processing.opencv_threads", 2));
    annotated_fps_ = param<double>("processing.annotated_fps", 30.);
    overlay_locked_only_ = param<bool>("overlay.locked_only", true);
    overlay_show_centroid_ = param<bool>("overlay.show_centroid", true);
    overlay_show_status_ = param<bool>("overlay.show_status", false);
    overlay_show_fps_ = param<bool>("overlay.show_fps", true);
    overlay_zero_attitude_ = param<bool>("overlay.zero_attitude_preview", true);
    overlay_fps_period_ = param<double>("overlay.fps_update_ms", 500.) * .001;
    if (!std::isfinite(overlay_fps_period_) || overlay_fps_period_ <= 0)
      throw std::invalid_argument("overlay.fps_update_ms must be positive and finite");
    tolerance_ = param<double>("sync.attitude_tolerance_ms", 50.) * .001;
    wait_ms_ = param<int>("sync.wait_for_attitude_ms", 0);
    max_age_ = param<double>("sync.max_image_age_ms", 200.) * .001;
    reset_gap_ = param<double>("tracking.reset_gap_ms", 250.) * .001;
    target::Config c;
    c.color_edges = param<bool>("detector.color_edges", true);
    c.track_clipped = param<bool>("detector.track_clipped", true);
#define D(field, name) c.field = param<double>("detector." name, c.field)
    D(edge_low, "edge_low");
    D(edge_high, "edge_high");
    D(min_contrast, "min_contrast");
    D(min_area, "min_area");
    D(max_area_fraction, "max_area_fraction");
    D(min_solidity, "min_solidity");
    D(min_circularity, "min_circularity");
    D(max_aspect, "max_aspect");
    D(min_score, "min_score");
    D(gate_pixels, "gate_pixels");
    D(size_ratio_min, "size_ratio_min");
    D(size_ratio_max, "size_ratio_max");
    D(center_weight, "selection_center_weight");
    D(size_weight, "selection_size_weight");
    D(min_edge_support, "min_edge_support");
    c.sky_prior_enabled = param<bool>("detector.sky_prior_enabled", c.sky_prior_enabled);
    c.sky_scene_gate = param<bool>("detector.sky_scene_gate", c.sky_scene_gate);
    D(scene_min_blue_fraction, "scene_min_blue_fraction");
    D(scene_border_fraction, "scene_border_fraction");
    D(scene_min_border_blue_fraction, "scene_min_border_blue_fraction");
    D(scene_min_border_sky_fraction, "scene_min_border_sky_fraction");
    D(scene_min_local_sky_fraction, "scene_min_local_sky_fraction");
    c.red_only = param<bool>("detector.red_only", c.red_only);
    c.cloud_filter_enabled = param<bool>("detector.cloud_filter_enabled", c.cloud_filter_enabled);
    D(sky_h_min, "sky_h_min");
    D(sky_h_max, "sky_h_max");
    D(sky_s_min, "sky_s_min");
    D(sky_v_min, "sky_v_min");
    D(sky_color_tolerance, "sky_color_tolerance");
    D(cloud_s_max, "cloud_s_max");
    D(cloud_v_min, "cloud_v_min");
    D(cloud_fraction, "cloud_fraction");
    D(cloud_blur_sigma, "cloud_blur_sigma");
    D(cloud_min_sharpness, "cloud_min_sharpness");
    D(cloud_min_edge_support, "cloud_min_edge_support");
    c.suppress_duplicates = param<bool>("detector.suppress_duplicates", c.suppress_duplicates);
    D(duplicate_iou, "duplicate_iou");
    D(duplicate_containment, "duplicate_containment");
    D(fragment_area_ratio, "fragment_area_ratio");
    D(fragment_margin_pixels, "fragment_margin_pixels");
    D(fragment_color_distance, "fragment_color_distance");
    D(contrast_scale, "contrast_scale");
    D(contrast_weight, "contrast_weight");
    D(association_size_weight, "association_size_weight");
    D(association_color_weight, "association_color_weight");
    D(association_overlap_weight, "association_overlap_weight");
#undef D
    c.rope_kernel = param<int>("detector.rope_open_kernel", 1);
    c.close_kernel = param<int>("detector.close_kernel", 11);
    c.confirm_frames = param<int>("detector.confirm_frames", 3);
    c.max_missed = param<int>("detector.max_missed", 3);
    c.kalman_enabled = param<bool>("tracking.kalman_enabled", c.kalman_enabled);
    c.measurement_std = param<double>("tracking.measurement_std_pixels", c.measurement_std);
    c.acceleration_std = param<double>("tracking.acceleration_std_pixels_s2", c.acceleration_std);
    c.initial_velocity_std =
        param<double>("tracking.initial_velocity_std_pixels_s", c.initial_velocity_std);
    c.filter_reset_distance =
        param<double>("tracking.reset_distance_pixels", c.filter_reset_distance);
    c.prediction_max_frames = param<int>("tracking.prediction_max_frames", c.prediction_max_frames);
    c.prediction_max_seconds =
        param<double>("tracking.prediction_max_ms", c.prediction_max_seconds * 1000.) * .001;
    detector_ = std::make_unique<target::Detector>(c);
    if (process_width_ < 16 || fallback_w_ < 1 || fallback_h_ < 1 ||
        !(epsilon_ > 0 && epsilon_ < 1) ||
        !(annotated_fps_ > 0 && tolerance_ > 0 && max_age_ > 0 && reset_gap_ > 0) || wait_ms_ < 0 ||
        wait_ms_ > 1000 || !cv::checkRange(cv::Mat(fallback_k_)) || !cv::checkRange(fallback_d_) ||
        (fallback_confirmed_ && (intrinsic[0] <= 0 || intrinsic[1] <= 0)))
      throw std::invalid_argument("invalid geometry/calibration/timing parameters");
    bearings_pub_ = create_publisher<target_bearing::msg::Target>(
        output_topic, rclcpp::SensorDataQoS().keep_last(1));
    image_pub_ = create_publisher<sensor_msgs::msg::Image>(annotated_topic,
                                                           rclcpp::SensorDataQoS().keep_last(1));
    image_sub_ = create_subscription<sensor_msgs::msg::Image>(
        image_topic, rclcpp::SensorDataQoS().keep_last(1),
        [this](sensor_msgs::msg::Image::ConstSharedPtr msg) {
          {
            std::lock_guard<std::mutex> lock(mutex_);
            latest_ = msg;
          }
          cv_.notify_one();
        });
    attitude_sub_ = create_subscription<geometry_msgs::msg::QuaternionStamped>(
        attitude_topic, rclcpp::SensorDataQoS().keep_last(100),
        [this](geometry_msgs::msg::QuaternionStamped::ConstSharedPtr msg) {
          if (!attitude_frame_.empty() && msg->header.frame_id != attitude_frame_) {
            RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
                                 "Attitude frame must be '%s' (FRD to NED quaternion)",
                                 attitude_frame_.c_str());
            return;
          }
          const auto &q = msg->quaternion;
          int64_t stamp = rclcpp::Time(msg->header.stamp).nanoseconds();
          {
            std::lock_guard<std::mutex> lock(mutex_);
            if (attitudes_.push({stamp, {q.w, q.x, q.y, q.z}}))
              last_attitude_stamp_ = std::max(last_attitude_stamp_, stamp);
          }
          cv_.notify_one();
        });
    info_sub_ = create_subscription<sensor_msgs::msg::CameraInfo>(
        info_topic, rclcpp::SensorDataQoS().keep_last(1),
        [this](sensor_msgs::msg::CameraInfo::ConstSharedPtr msg) {
          std::lock_guard<std::mutex> lock(mutex_);
          info_ = msg;
        });
    worker_ = std::thread([this] { run(); });
    RCLCPP_INFO(get_logger(), "Image: %s, FRD->NED quaternion: %s, bearings: %s",
                image_topic.c_str(), attitude_topic.c_str(), output_topic.c_str());
  }
  ~BearingNode() {
    stop_ = true;
    cv_.notify_all();
    if (worker_.joinable())
      worker_.join();
  }

private:
  template <class T> T param(const std::string &name, T value) {
    rcl_interfaces::msg::ParameterDescriptor descriptor;
    descriptor.read_only = true;
    return declare_parameter<T>(name, value, descriptor);
  }
  bool calibration(const sensor_msgs::msg::Image &image,
                   const sensor_msgs::msg::CameraInfo::ConstSharedPtr &info, cv::Matx33d &k,
                   cv::Mat &d) {
    if (use_info_ && info) {
      // Deliberately reject ROI/binning: a driver must publish the effective full-frame
      // calibration.
      if (info->header.frame_id != image.header.frame_id || info->width != image.width ||
          info->height != image.height || info->binning_x > 1 || info->binning_y > 1 ||
          info->roi.x_offset || info->roi.y_offset || info->roi.width || info->roi.height ||
          (info->distortion_model != "plumb_bob" &&
           info->distortion_model != "rational_polynomial") ||
          !(info->d.size() == 4 || info->d.size() == 5 || info->d.size() == 8 ||
            info->d.size() == 12 || info->d.size() == 14))
        return false;
      std::copy(info->k.begin(), info->k.end(), k.val);
      d = cv::Mat(info->d).clone();
      return k(0, 0) > 0 && k(1, 1) > 0 && cv::checkRange(cv::Mat(k)) && cv::checkRange(d);
    }
    if (!fallback_confirmed_)
      return false;
    double sx = double(image.width) / fallback_w_, sy = double(image.height) / fallback_h_;
    // Only uniform resolution changes; cropping/aspect changes require a new calibration.
    if (std::abs(sx - sy) > 1e-3)
      return false;
    k = fallback_k_;
    k(0, 0) *= sx;
    k(1, 1) *= sy;
    k(0, 2) = (k(0, 2) + .5) * sx - .5;
    k(1, 2) = (k(1, 2) + .5) * sy - .5;
    d = fallback_d_;
    return true;
  }
  void run() {
    auto last_annotated = std::chrono::steady_clock::time_point::min();
    auto stat_start = std::chrono::steady_clock::now();
    auto fps_start = stat_start;
    size_t fps_frames = 0;
    double display_fps = 0;
    size_t count = 0;
    double total_ms = 0;
    int64_t previous_stamp = 0;
    std::string previous_frame;
    cv::Size previous_size;
    while (!stop_) {
      sensor_msgs::msg::Image::ConstSharedPtr msg;
      sensor_msgs::msg::CameraInfo::ConstSharedPtr info;
      target::Quat q;
      bool attitude_ok = false;
      double time_error = std::numeric_limits<double>::quiet_NaN();
      {
        std::unique_lock<std::mutex> lock(mutex_);
        cv_.wait(lock, [this] { return stop_ || latest_; });
        if (stop_)
          break;
        msg = std::move(latest_);
        int64_t stamp = rclcpp::Time(msg->header.stamp).nanoseconds();
        cv_.wait_for(lock, std::chrono::milliseconds(wait_ms_),
                     [&] { return stop_ || last_attitude_stamp_ >= stamp; });
        if (stop_)
          break;
        info = info_;
        attitude_ok = attitudes_.sample(stamp, tolerance_, q, time_error);
      }
      auto begin = std::chrono::steady_clock::now();
      try {
        target_bearing::msg::Target output;
        output.header = msg->header;
        output.header.frame_id = frame_;
        const double nan = std::numeric_limits<double>::quiet_NaN();
        output.pitch = output.yaw = nan;
        int64_t stamp = rclcpp::Time(msg->header.stamp).nanoseconds();
        double age = (now() - rclcpp::Time(msg->header.stamp)).seconds();
        bool fresh = stamp > 0 && age >= -tolerance_ && age <= max_age_;
        if (!fresh) {
          detector_->reset();
          previous_stamp = 0;
          bearings_pub_->publish(output);
          continue;
        }
        double dt = previous_stamp ? (stamp - previous_stamp) * 1e-9 : 1. / 120.;
        if ((previous_stamp && (dt <= 0 || dt > reset_gap_)) ||
            previous_frame != msg->header.frame_id ||
            previous_size != cv::Size(msg->width, msg->height)) {
          detector_->reset();
          dt = 1. / 120.;
        }
        previous_stamp = stamp;
        previous_frame = msg->header.frame_id;
        previous_size = cv::Size(msg->width, msg->height);
        auto view = cv_bridge::toCvShare(msg, "bgr8");
        cv::Mat image;
        int width = std::min(process_width_, view->image.cols),
            height = cvRound(double(view->image.rows) * width / view->image.cols);
        if (width != view->image.cols)
          cv::resize(view->image, image, {width, height}, 0, 0, cv::INTER_AREA);
        else
          image = view->image;
        auto result = detector_->update(image, dt);
        cv::Matx33d k;
        cv::Mat d;
        bool calibrated = calibration(*msg, info, k, d);
        output.attitude_valid = attitude_ok;
        output.detected = result.selected >= 0;
        output.predicted = result.predicted;
        output.confirmed = result.confirmed;
        const std::string status = !result.sky_scene  ? "NON_SKY_SCENE"
                                   : !calibrated      ? "CALIBRATION_REQUIRED"
                                   : !attitude_ok     ? "ATTITUDE_UNAVAILABLE"
                                   : !result.target   ? "NO_SELECTED_TARGET"
                                   : output.predicted ? "PREDICTED"
                                                      : "OK";
        double sx = double(msg->width) / image.cols, sy = double(msg->height) / image.rows;
        cv::Point2d selected_pixel;
        if (result.target) {
          const auto &c = *result.target;
          selected_pixel = {(c.center.x + .5) * sx - .5, (c.center.y + .5) * sy - .5};
          if (calibrated && attitude_ok) {
            auto a = target::project(selected_pixel, k, d, body_camera_, q, epsilon_);
            output.pitch = a.pitch;
            output.yaw = a.yaw;
            output.yaw_valid = a.yaw_valid;
            output.bearing_valid = true;
          }
        }
        bearings_pub_->publish(output);
        auto current = std::chrono::steady_clock::now();
        ++fps_frames;
        double fps_elapsed = std::chrono::duration<double>(current - fps_start).count();
        if (fps_elapsed >= overlay_fps_period_) {
          display_fps = fps_frames / fps_elapsed;
          fps_frames = 0;
          fps_start = current;
        }
        if (image_pub_->get_subscription_count() > 0 &&
            (last_annotated == std::chrono::steady_clock::time_point::min() ||
             std::chrono::duration<double>(current - last_annotated).count() >=
                 1. / annotated_fps_)) {
          last_annotated = current;
          cv::Mat overlay = image.clone();
          const bool locked = result.target && result.confirmed;
          for (size_t i = 0; i < result.candidates.size(); ++i) {
            if (overlay_locked_only_ || (locked && int(i) == result.selected))
              continue;
            auto &c = result.candidates[i];
            auto color =
                int(i) == result.selected ? cv::Scalar(0, 255, 0) : cv::Scalar(0, 200, 255);
            cv::rectangle(overlay, c.box, color, 1);
          }
          if (locked) {
            const auto &target = *result.target;
            // Orange distinguishes prediction from a measurement without adding warning text.
            auto color = result.predicted ? cv::Scalar(0, 165, 255) : cv::Scalar(0, 255, 0);
            cv::rectangle(overlay, target.box, color, 1);
            if (overlay_show_centroid_)
              cv::drawMarker(overlay, target.center, color, cv::MARKER_CROSS, 8, 1);
          }
          if (overlay_show_fps_)
            cv::putText(overlay, cv::format("FPS %.1f", display_fps), {5, 16},
                        cv::FONT_HERSHEY_SIMPLEX, .4, {0, 255, 255}, 1);
          double preview_pitch = nan, preview_yaw = nan;
          if (locked) {
            const auto &b = output;
            if (b.bearing_valid) {
              preview_pitch = b.pitch;
              preview_yaw = b.yaw;
            } else if (calibrated && !attitude_ok && overlay_zero_attitude_) {
              // Euler roll/pitch/yaw = 0 means the identity quaternion, NOT all-zero q.
              // This estimate is display-only: never mutate the published ROS result.
              auto preview =
                  target::project(selected_pixel, k, d, body_camera_, {1, 0, 0, 0}, epsilon_);
              preview_pitch = preview.pitch;
              preview_yaw = preview.yaw;
            }
          }
          auto pitch_text = std::isfinite(preview_pitch)
                                ? cv::format("%.1f", preview_pitch * 180 / CV_PI)
                                : std::string("--");
          auto yaw_text = std::isfinite(preview_yaw) ? cv::format("%.1f", preview_yaw * 180 / CV_PI)
                                                     : std::string("--");
          cv::putText(overlay, "P " + pitch_text + " Y " + yaw_text + " deg", {5, 34},
                      cv::FONT_HERSHEY_SIMPLEX, .4, {0, 255, 0}, 1);
          if (overlay_show_status_)
            cv::putText(overlay, status, {5, 52}, cv::FONT_HERSHEY_SIMPLEX, .4, {0, 255, 255}, 1);
          image_pub_->publish(*cv_bridge::CvImage(msg->header, "bgr8", overlay).toImageMsg());
        }
        ++count;
        total_ms +=
            std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - begin)
                .count();
        double elapsed = std::chrono::duration<double>(current - stat_start).count();
        if (elapsed >= 5) {
          RCLCPP_INFO(get_logger(), "vision %.1f fps, mean %.2f ms, image age %.1f ms, %s",
                      count / elapsed, total_ms / count, age * 1000, status.c_str());
          stat_start = current;
          count = 0;
          total_ms = 0;
        }
      } catch (const std::exception &e) {
        detector_->reset();
        previous_stamp = 0;
        RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 2000, "Image rejected: %s", e.what());
      }
    }
  }
  std::string frame_, attitude_frame_;
  cv::Matx33d body_camera_, fallback_k_;
  cv::Mat fallback_d_;
  int fallback_w_, fallback_h_, process_width_, wait_ms_;
  bool fallback_confirmed_, use_info_;
  bool overlay_locked_only_, overlay_show_status_, overlay_show_fps_, overlay_zero_attitude_;
  bool overlay_show_centroid_;
  double overlay_fps_period_;
  double epsilon_, annotated_fps_, tolerance_, max_age_, reset_gap_;
  std::mutex mutex_;
  std::condition_variable cv_;
  std::atomic<bool> stop_{false};
  std::thread worker_;
  target::AttitudeBuffer attitudes_;
  int64_t last_attitude_stamp_ = 0;
  std::unique_ptr<target::Detector> detector_;
  sensor_msgs::msg::Image::ConstSharedPtr latest_;
  sensor_msgs::msg::CameraInfo::ConstSharedPtr info_;
  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr image_sub_;
  rclcpp::Subscription<sensor_msgs::msg::CameraInfo>::SharedPtr info_sub_;
  rclcpp::Subscription<geometry_msgs::msg::QuaternionStamped>::SharedPtr attitude_sub_;
  rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr image_pub_;
  rclcpp::Publisher<target_bearing::msg::Target>::SharedPtr bearings_pub_;
};
int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  try {
    rclcpp::spin(std::make_shared<BearingNode>());
  } catch (const std::exception &e) {
    fprintf(stderr, "bearing_node: %s\n", e.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}
