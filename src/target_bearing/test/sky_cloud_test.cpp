#include "target_bearing/core.hpp"
#include <iostream>
#include <stdexcept>

void check(bool ok, const std::string &message) {
  if (!ok)
    throw std::runtime_error(message);
}

cv::Mat cloudy(cv::Scalar sky, double sigma) {
  cv::Mat alpha = cv::Mat::zeros(288, 352, CV_32F);
  cv::ellipse(alpha, {176, 144}, {85, 44}, 0, 0, 360, 1, -1);
  cv::circle(alpha, {144, 119}, 34, 1, -1);
  cv::circle(alpha, {197, 118}, 30, 1, -1);
  cv::GaussianBlur(alpha, alpha, {}, sigma);
  cv::Mat image(alpha.size(), CV_8UC3);
  for (int y = 0; y < image.rows; ++y)
    for (int x = 0; x < image.cols; ++x) {
      double a = alpha.at<float>(y, x);
      for (int c = 0; c < 3; ++c)
        image.at<cv::Vec3b>(y, x)[c] = cv::saturate_cast<uchar>(sky[c] * (1 - a) + 230 * a);
    }
  return image;
}

int main() {
  try {
    cv::setNumThreads(2);
    const std::vector<cv::Scalar> skies{{150, 85, 25}, {200, 160, 110}, {240, 210, 170}};
    const std::vector<cv::Scalar> colors{{30, 30, 30},  {245, 245, 245}, {0, 0, 230},
                                         {0, 180, 0},   {220, 0, 0},     {0, 220, 220},
                                         {220, 0, 220}, {220, 220, 0},   {80, 15, 0}};
    int cloud_false_positives_without_filter = 0;
    for (const auto &sky : skies) {
      // Dark, medium and pale blue backgrounds, including white and blue targets.
      for (const auto &color : colors) {
        cv::Mat image(288, 352, CV_8UC3, sky);
        cv::ellipse(image, {176, 144}, {24, 32}, 0, 0, 360, color, -1);
        auto found = target::Detector(target::Config{}).update(image);
        check(found.selected >= 0, "missed distinct target on blue sky");
        check(cv::norm(found.candidates[found.selected].center - cv::Point2d(176, 144)) < 3,
              "blue sky biased centroid");
      }
      // Some faint clouds already fail basic edge/contrast checks; the remaining
      // false positives must be removed by the additional cloud filter.
      for (double sigma : {2.0, 3.0, 4.0}) {
        auto image = cloudy(sky, sigma);
        target::Config old;
        old.cloud_filter_enabled = false;
        if (!target::Detector(old).update(image).candidates.empty())
          ++cloud_false_positives_without_filter;
        check(target::Detector(target::Config{}).update(image).candidates.empty(),
              "soft cloud accepted, sigma=" + std::to_string(sigma));
        // Target outside the cloud must remain available after cloud rejection.
        cv::circle(image, {45, 55}, 15, {245, 245, 245}, -1);
        auto result = target::Detector(target::Config{}).update(image);
        check(result.candidates.size() == 1 && result.selected >= 0,
              "white target beside cloud not isolated");
        check(cv::norm(result.candidates[result.selected].center - cv::Point2d(45, 55)) < 3,
              "selected cloud instead of target");
        image = cloudy(sky, sigma);
        cv::circle(image, {176, 144}, 15, {30, 30, 30}, -1);
        auto inside = target::Detector(target::Config{}).update(image);
        check(inside.candidates.size() == 1 && inside.selected >= 0,
              "target enclosed by cloud contour was lost");
        check(cv::norm(inside.candidates[inside.selected].center - cv::Point2d(176, 144)) < 3,
              "cloud-enclosed target centroid incorrect");
      }
    }
    check(cloud_false_positives_without_filter > 0,
          "cloud scenes do not exercise the additional filter");
    // Slightly different blue patches should no longer be treated as objects.
    cv::Mat blue_patch(288, 352, CV_8UC3, cv::Scalar(200, 160, 110));
    cv::circle(blue_patch, {176, 144}, 30, {225, 185, 135}, -1);
    target::Config no_prior;
    no_prior.sky_prior_enabled = false;
    check(!target::Detector(no_prior).update(blue_patch).candidates.empty(),
          "blue patch regression scene not detected without prior");
    check(target::Detector(target::Config{}).update(blue_patch).candidates.empty(),
          "sky-like blue patch accepted");
    target::Config strict;
    strict.sky_scene_gate = true; // Legacy strict mode remains explicitly opt-in.
    // Strict mode intentionally rejects all-cloud/white-wall scenes without blue evidence.
    cv::Mat overcast(288, 352, CV_8UC3, cv::Scalar(210, 210, 210));
    cv::circle(overcast, {176, 144}, 22, {30, 30, 30}, -1);
    auto no_sky = target::Detector(strict).update(overcast);
    check(!no_sky.sky_scene && no_sky.candidates.empty(), "all-cloud scene bypassed sky gate");
    target::Config unrestricted;
    check(!unrestricted.sky_scene_gate, "scene gate must default to disabled");
    check(target::Detector(unrestricted).update(overcast).selected >= 0,
          "sky_scene_gate=false should allow legacy overcast detection");
    for (cv::Scalar background : {cv::Scalar(210, 210, 210), cv::Scalar(70, 100, 140),
                                  cv::Scalar(50, 140, 50), cv::Scalar(90, 90, 90)}) {
      cv::Mat indoor(288, 352, CV_8UC3, background);
      cv::circle(indoor, {176, 144}, 22, {10, 10, 10}, -1);
      auto rejected = target::Detector(strict).update(indoor);
      check(!rejected.sky_scene && rejected.candidates.empty() && rejected.selected == -1,
            "non-sky background produced detection");
      check(target::Detector(unrestricted).update(indoor).selected >= 0,
            "indoor regression must be detectable with gate disabled");
    }
    // A large blue poster/object in a white room is not evidence at the frame border.
    cv::Mat poster(288, 352, CV_8UC3, cv::Scalar(210, 210, 210));
    cv::rectangle(poster, {70, 55, 212, 178}, {200, 160, 110}, -1);
    cv::circle(poster, {176, 144}, 22, {10, 10, 10}, -1);
    check(!target::Detector(strict).update(poster).sky_scene,
          "central blue object bypassed border gate");
    // Plenty of sky globally, but the object's immediate background is non-sky.
    cv::Mat mixed(288, 352, CV_8UC3, cv::Scalar(200, 160, 110));
    cv::rectangle(mixed, {130, 0, 90, 288}, {70, 100, 140}, -1);
    cv::circle(mixed, {176, 144}, 18, {10, 10, 10}, -1);
    auto local_rejected = target::Detector(strict).update(mixed);
    check(local_rejected.sky_scene && local_rejected.candidates.empty(),
          "non-sky local background bypassed ring gate");
    check(target::Detector(unrestricted).update(mixed).selected >= 0,
          "local-background regression not detected with gate disabled");
    // Scene rejection clears an existing lock immediately; reacquisition must reconfirm.
    cv::Mat clear(288, 352, CV_8UC3, cv::Scalar(200, 160, 110));
    cv::circle(clear, {176, 144}, 22, {30, 30, 30}, -1);
    target::Detector tracking(strict);
    for (int i = 0; i < 3; ++i)
      no_sky = tracking.update(clear);
    check(no_sky.confirmed, "failed to lock before scene transition");
    no_sky = tracking.update(overcast);
    check(!no_sky.sky_scene && !no_sky.confirmed && no_sky.selected == -1,
          "non-sky transition retained stale lock");
    auto again = tracking.update(clear);
    check(again.selected >= 0 && !again.confirmed, "sky reacquisition reused old confirmation");
    // Modest lens blur/noise on a white target should not be treated as a diffuse cloud.
    cv::Mat white(288, 352, CV_8UC3, cv::Scalar(200, 160, 110));
    cv::circle(white, {176, 144}, 22, {245, 245, 245}, -1);
    cv::GaussianBlur(white, white, {}, .7);
    cv::Mat noisy, noise(white.size(), CV_16SC3);
    white.convertTo(noisy, CV_16SC3);
    cv::RNG(23).fill(noise, cv::RNG::NORMAL, 0, 2);
    noisy += noise;
    noisy.convertTo(white, CV_8UC3);
    check(target::Detector(target::Config{}).update(white).selected >= 0,
          "mildly blurred white target rejected");
    target::Config invalid;
    invalid.sky_h_min = 150;
    bool rejected = false;
    try {
      target::Detector detector(invalid);
    } catch (const std::invalid_argument &) {
      rejected = true;
    }
    check(rejected, "invalid sky hue range accepted");
    std::cout << "PASS: deep/pale blue sky, nine target colours, soft cloud rejection, "
                 "white target beside cloud, target enclosed by cloud, blue patch suppression, "
                 "strict scene/local gates, lock reset, mildly blurred white target; suppressed "
              << cloud_false_positives_without_filter << " extra cloud scenes\n";
  } catch (const std::exception &e) {
    std::cerr << e.what() << '\n';
    return 1;
  }
  return 0;
}
