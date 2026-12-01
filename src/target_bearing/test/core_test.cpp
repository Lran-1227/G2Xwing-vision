#include "target_bearing/core.hpp"
#include <iostream>
#include <stdexcept>
void check(bool ok, const char *message) {
  if (!ok)
    throw std::runtime_error(message);
}
void near(double a, double b) {
  check(std::abs(a - b) < 1e-5, "angle mismatch");
}
int main() {
  try {
    using namespace target;
    cv::Matx33d mount(0, 1, 0, 1, 0, 0, 0, 0, -1), k(200, 0, 160, 0, 200, 120, 0, 0, 1);
    Quat identity{1, 0, 0, 0};
    cv::Mat d = cv::Mat::zeros(5, 1, CV_64F);
    check(validRotation(mount), "mount");
    check(!validRotation(cv::Matx33d::zeros()), "bad mount accepted");
    auto a = project({160, 120}, k, d, mount, identity, 1e-5);
    near(a.pitch, CV_PI / 2);
    check(!a.yaw_valid && a.yaw == 0.0, "zenith yaw must use zero placeholder");
    a = project({160.0001, 120}, k, d, mount, identity, 1e-5);
    check(!a.yaw_valid && a.yaw == 0.0, "near-vertical yaw must use zero placeholder");
    a = project({160.01, 120}, k, d, mount, identity, 1e-5);
    check(a.yaw_valid, "non-vertical yaw incorrectly invalid");
    near(a.yaw, CV_PI / 2);
    a = project({160, 120}, k, d, mount, {0, 1, 0, 0}, 1e-5);
    near(a.pitch, -CV_PI / 2);
    check(!a.yaw_valid && a.yaw == 0.0, "nadir yaw must use zero placeholder");
    a = project({160, 220}, k, d, mount, identity, 1e-5);
    near(a.yaw, 0);
    near(a.pitch, std::atan(2.));
    a = project({260, 120}, k, d, mount, identity, 1e-5);
    near(a.yaw, CV_PI / 2);
    a = project({160, 220}, k, d, mount, {std::sqrt(.5), 0, 0, std::sqrt(.5)}, 1e-5);
    near(a.yaw, CV_PI / 2);
    Quat zero{0, 0, 0, 0};
    check(!normalize(zero), "zero quaternion");
    AttitudeBuffer buffer;
    check(!buffer.push({0, identity}), "zero stamp");
    buffer.push({1000000000, identity});
    buffer.push({1100000000, {std::sqrt(.5), 0, 0, std::sqrt(.5)}});
    double error;
    Quat q;
    check(buffer.sample(1050000000, .06, q, error), "slerp failed");
    near(q[0], std::cos(CV_PI / 8));
    near(q[3], std::sin(CV_PI / 8));
    check(!buffer.sample(1300000000, .05, q, error), "stale accepted");
    buffer.push({1100000000, {-std::sqrt(.5), 0, 0, -std::sqrt(.5)}});
    check(buffer.sample(1050000000, .06, q, error), "negative quaternion");
    near(q[0], std::cos(CV_PI / 8));
    Config config;
    bool rejected = false;
    try {
      config.rope_kernel = 4;
      Detector bad(config);
    } catch (...) {
      rejected = true;
    }
    check(rejected, "even kernel");
    config = Config{};
    std::vector<cv::Scalar> colors{{30, 30, 30},  {245, 245, 245}, {0, 0, 230},
                                   {0, 180, 0},   {220, 0, 0},     {0, 220, 220},
                                   {220, 0, 220}, {220, 220, 0},   {140, 80, 30}};
    for (auto color : colors) {
      Config rope_config = config;
      rope_config.rope_kernel =
          7; // Explicit legacy option: default now preserves thin target limbs.
      Detector detector(rope_config);
      cv::Mat image(288, 352, CV_8UC3, cv::Scalar(200, 160, 110));
      cv::ellipse(image, {175, 110}, {25, 32}, 0, 0, 360, color, -1);
      cv::line(image, {175, 141}, {180, 275}, color, 2);
      cv::Mat noise(image.size(), CV_16SC3);
      cv::RNG rng(17);
      rng.fill(noise, cv::RNG::NORMAL, 0, 2);
      cv::Mat noisy;
      image.convertTo(noisy, CV_16SC3);
      noisy += noise;
      noisy.convertTo(image, CV_8UC3);
      Result result;
      for (int i = 0; i < 3; ++i)
        result = detector.update(image);
      check(result.selected >= 0 && result.confirmed, "colored target detection");
      check(cv::norm(result.candidates[result.selected].center - cv::Point2d(175, 110)) < 3,
            "rope biased center");
      auto missing = detector.update(cv::Mat(288, 352, CV_8UC3, cv::Scalar(200, 160, 110)));
      check(missing.selected == -1 && missing.predicted && missing.confirmed && missing.target,
            "confirmed track must bridge a short miss with an explicit prediction");
    }
    std::cout << "PASS: NED projection, quaternion interpolation, invalid data, 9 "
                 "colors/noise/rope/tracking\n";
  } catch (const std::exception &e) {
    std::cerr << e.what() << '\n';
    return 1;
  }
  return 0;
}
