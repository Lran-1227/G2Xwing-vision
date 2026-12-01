#include "target_bearing/core.hpp"
#include <iostream>
#include <stdexcept>

void check(bool value, const char *why) {
  if (!value)
    throw std::runtime_error(why);
}
cv::Mat scene(int x = -1, int y = 144) {
  cv::Mat image(288, 352, CV_8UC3, cv::Scalar(200, 160, 110));
  if (x >= 0)
    cv::circle(image, {x, y}, 16, {25, 25, 25}, -1);
  return image;
}
int main() {
  try {
    cv::setNumThreads(1);
    target::Config c;
    // Retain coverage of configurable short frame/time caps.
    c.prediction_max_frames = 2;
    c.prediction_max_seconds = .060;
    target::Detector detector(c);
    double raw_error = 0, filtered_error = 0;
    for (int i = 0; i < 100; ++i) {
      auto r = detector.update(scene(176 + (i % 2 ? 2 : -2)));
      check(r.target && r.selected >= 0 && !r.predicted, "lost noisy measurement");
      if (i > 20) {
        raw_error += std::pow(r.candidates[r.selected].center.x - 176, 2);
        filtered_error += std::pow(r.target->center.x - 176, 2);
      }
    }
    check(filtered_error < raw_error * .5, "stationary jitter was not reduced");

    detector.reset();
    target::Result r;
    for (int i = 0; i < 40; ++i)
      r = detector.update(scene(80 + 2 * i));
    check(r.confirmed && std::abs(r.target->center.x - 158) < 2, "constant speed tracking lag");
    double last = r.target->center.x;
    for (int n = 1; n <= 2; ++n) {
      r = detector.update(scene());
      check(r.selected == -1 && r.target && r.predicted && r.confirmed, "missing prediction");
      check(std::abs(r.target->center.x - (last + 2 * n)) < 2,
            "prediction did not follow velocity");
    }
    r = detector.update(scene(164));
    check(r.selected >= 0 && r.confirmed && !r.predicted, "short reacquisition lost confirmation");
    detector.update(scene());
    detector.update(scene());
    r = detector.update(scene());
    check(!r.target && !r.predicted && !r.confirmed, "prediction exceeded frame limit");
    r = detector.update(scene(250));
    check(r.target && !r.confirmed && std::abs(r.target->center.x - 250) < 1,
          "new target inherited old position or confirmation");

    // Unconfirmed targets must not become confirmed by extrapolation.
    detector.reset();
    detector.update(scene(100));
    r = detector.update(scene());
    check(!r.target && !r.confirmed, "unconfirmed target predicted");
    for (int i = 0; i < 3; ++i)
      r = detector.update(scene(100));
    r = detector.update(scene(), .061);
    check(!r.target && !r.predicted, "prediction exceeded elapsed-time limit");
    r = detector.update(scene(100));
    check(r.target && !r.confirmed, "expired lock reused confirmation");
    for (int i = 0; i < 3; ++i)
      r = detector.update(scene(100));
    r = detector.update(scene(155));
    check(r.target && !r.confirmed && std::abs(r.target->center.x - 155) < 1,
          "large innovation was not reset");

    c.prediction_max_frames = 0;
    target::Detector no_prediction(c);
    for (int i = 0; i < 3; ++i)
      no_prediction.update(scene(176));
    check(!no_prediction.update(scene()).target, "disabled prediction produced a target");
    c.kalman_enabled = false;
    target::Detector raw(c);
    for (int i = 0; i < 4; ++i) {
      r = raw.update(scene(160 + i * 3));
      check(cv::norm(r.target->center - r.candidates[r.selected].center) < 1e-9,
            "disabled filter changed raw centroid");
    }
    check(!raw.update(scene()).target, "disabled filter predicted");

    c = target::Config{};
    target::Detector variable_dt(c);
    double x = 100;
    for (int i = 0; i < 35; ++i) {
      double dt = i % 2 ? .01 : .02;
      x += 100 * dt;
      r = variable_dt.update(scene(cvRound(x)), dt);
    }
    r = variable_dt.update(scene(), .015);
    check(r.predicted && std::abs(r.target->center.x - (x + 1.5)) < 2,
          "variable frame interval prediction wrong");
    // A resized input and a rejected strict sky scene must discard the filter state.
    cv::Mat resized;
    cv::resize(scene(176), resized, {176, 144});
    r = variable_dt.update(resized);
    check(!r.confirmed && !r.predicted, "resolution change kept old lock");
    c.sky_scene_gate = true;
    target::Detector strict(c);
    for (int i = 0; i < 3; ++i)
      strict.update(scene(176));
    r = strict.update(cv::Mat(288, 352, CV_8UC3, cv::Scalar(60, 60, 60)));
    check(!r.sky_scene && !r.target && !r.predicted, "strict scene rejection predicted");

    // Predicting beyond the image must stop, not clamp the point to an edge.
    c = target::Config{};
    c.gate_pixels = 300;
    c.filter_reset_distance = 300;
    c.prediction_max_frames = 10;
    c.prediction_max_seconds = .2;
    target::Detector exit_frame(c);
    for (int i = 0; i < 8; ++i)
      r = exit_frame.update(scene(100 + i * 30));
    r = exit_frame.update(scene(), .04);
    check(!r.target && !r.predicted, "outside-image prediction published");
    // Default 200 ms horizon at camera rate and lower processing rates.
    for (double dt : {1. / 120., 1. / 60., 1. / 30.}) {
      target::Detector extended(target::Config{});
      for (int i = 0; i < 30; ++i)
        r = extended.update(scene(100 + i), dt);
      check(r.confirmed, "extended track did not confirm");
      const double last_x = r.target->center.x;
      const int frames = cvRound(.2 / dt);
      for (int n = 1; n <= frames; ++n) {
        r = extended.update(scene(), dt);
        check(r.predicted && r.confirmed && r.selected < 0,
              "default prediction stopped before 200 ms");
        check(std::abs(r.target->center.x - (last_x + n)) < 2,
              "extended prediction did not follow motion");
      }
      r = extended.update(scene(), dt);
      check(!r.target && !r.predicted && !r.confirmed,
            "default prediction exceeded 200 ms");
      r = extended.update(scene(140), dt);
      check(r.target && !r.confirmed, "expired extended track kept confirmation");
    }
    target::Detector recovery(target::Config{});
    for (int i = 0; i < 10; ++i)
      recovery.update(scene(150), .01);
    for (int i = 0; i < 19; ++i)
      check(recovery.update(scene(), .01).predicted, "190 ms prediction missing");
    r = recovery.update(scene(150), .005);
    check(r.selected >= 0 && r.confirmed && !r.predicted,
          "reacquisition within 200 ms lost confirmation");
    bool invalid = false;
    try {
      c.measurement_std = std::numeric_limits<double>::quiet_NaN();
      target::Detector bad(c);
    } catch (const std::invalid_argument &) {
      invalid = true;
    }
    check(invalid, "nonfinite noise parameter accepted");
    std::cout << "PASS: jitter reduction, velocity/variable-dt prediction, two-frame recovery, "
                 "200ms prediction/recovery at 30/60/120 FPS, frame/time expiry, unconfirmed/reset/disabled filter, scene/size/FOV reset\n";
  } catch (const std::exception &e) {
    std::cerr << e.what() << '\n';
    return 1;
  }
}
