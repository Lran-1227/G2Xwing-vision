#include "target_bearing/core.hpp"
#include <iostream>
#include <stdexcept>

void check(bool ok, const std::string &why) {
  if (!ok)
    throw std::runtime_error(why);
}
cv::Mat silhouette(int shape) {
  cv::Mat mask = cv::Mat::zeros(288, 352, CV_8U);
  cv::Point center(176, 144);
  if (shape == 0)
    cv::ellipse(mask, center, {60, 12}, 0, 0, 360, 255, -1); // moderate 5:1 tube
  if (shape == 1) {                                          // U: centroid falls in empty sky
    cv::ellipse(mask, {176, 130}, {55, 60}, 0, 0, 180, 255, 15);
    cv::line(mask, {121, 130}, {121, 75}, 255, 15);
    cv::line(mask, {231, 130}, {231, 75}, 255, 15);
  }
  if (shape == 2)
    cv::ellipse(mask, center, {65, 48}, 0, 0, 360, 255, 15); // ring
  if (shape == 3) {                                          // concave five-armed star
    std::vector<cv::Point> polygon;
    for (int i = 0; i < 10; ++i) {
      double angle = i * CV_PI / 5 - CV_PI / 2, r = i % 2 ? 19 : 70;
      polygon.emplace_back(cvRound(center.x + r * std::cos(angle)),
                           cvRound(center.y + r * std::sin(angle)));
    }
    cv::fillPoly(mask, std::vector<std::vector<cv::Point>>{polygon}, 255);
  }
  if (shape == 4) { // connected flower petals
    for (int i = 0; i < 6; ++i)
      cv::circle(mask,
                 {cvRound(176 + 34 * std::cos(i * CV_PI / 3)),
                  cvRound(144 + 34 * std::sin(i * CV_PI / 3))},
                 23, 255, -1);
    cv::circle(mask, center, 20, 255, -1);
  }
  if (shape == 5) { // branched animal-like tube shape
    std::vector<std::vector<cv::Point>> lines{
        {{105, 115}, {120, 100}, {140, 125}, {225, 125}, {245, 95}},
        {{145, 125}, {125, 193}},
        {{160, 125}, {170, 192}},
        {{217, 125}, {240, 193}},
        {{223, 125}, {205, 189}},
        {{128, 104}, {115, 75}, {145, 95}}};
    cv::polylines(mask, lines, false, 255, 11);
  }
  if (shape == 6) { // bent thin tube
    std::vector<cv::Point> points;
    for (int x = 100; x <= 252; ++x)
      points.emplace_back(x, cvRound(144 + 35 * std::sin((x - 100) * CV_PI / 76)));
    cv::polylines(mask, std::vector<std::vector<cv::Point>>{points}, false, 255, 7);
  }
  if (shape == 7)
    cv::ellipse(mask, center, {24, 33}, 0, 0, 360, 255, -1);
  return mask;
}
cv::Mat scene(const cv::Mat &mask, cv::Scalar color, bool multicolor, int seed) {
  cv::Mat image(mask.size(), CV_8UC3);
  // Smooth sky gradient, with noise, rather than one perfectly uniform background.
  for (int y = 0; y < image.rows; ++y)
    for (int x = 0; x < image.cols; ++x) {
      int gradient = (x - image.cols / 2) / 30 + (y - image.rows / 2) / 40;
      image.at<cv::Vec3b>(y, x) = {uchar(200 + gradient), uchar(160 + gradient),
                                   uchar(110 + gradient)};
    }
  image.setTo(color, mask);
  if (multicolor) {
    cv::Mat right = mask.clone();
    right.colRange(0, 176).setTo(0);
    image.setTo(cv::Scalar(20, 30, 240), right);
  }
  cv::Mat noisy, noise(image.size(), CV_16SC3);
  image.convertTo(noisy, CV_16SC3);
  cv::RNG(seed).fill(noise, cv::RNG::NORMAL, 0, 2);
  noisy += noise;
  noisy.convertTo(image, CV_8UC3);
  return image;
}
int main(int argc, char **argv) {
  try {
    cv::setNumThreads(2);
    std::vector<cv::Scalar> colors{{30, 30, 30},  {245, 245, 245}, {0, 0, 230},
                                   {0, 180, 0},   {220, 0, 0},     {0, 220, 220},
                                   {220, 0, 220}, {220, 220, 0},   {140, 80, 30}};
    cv::Mat gallery(288 * 2, 352 * 4, CV_8UC3);
    for (int shape = 0; shape < 8; ++shape) {
      auto truth = silhouette(shape);
      for (size_t color = 0; color < colors.size(); ++color) {
        target::Detector detector(target::Config{});
        auto image = scene(truth, colors[color], shape == 1 || shape == 4, 17);
        target::Result result;
        for (int i = 0; i < 3; ++i)
          result = detector.update(image);
        std::string context = "shape=" + std::to_string(shape) + ", color=" + std::to_string(color);
        check(result.selected >= 0 && result.confirmed, "missed " + context);
        const auto &candidate = result.candidates[result.selected];
        auto moments = cv::moments(truth, true);
        check(cv::norm(candidate.center -
                       cv::Point2d(moments.m10 / moments.m00, moments.m01 / moments.m00)) < 4,
              "centroid biased " + context);
        check(cv::countNonZero(candidate.foreground) > .75 * cv::countNonZero(truth),
              "lost limbs or multicolor part " + context);
        if (shape == 2) {
          check(result.candidates.size() == 1, "ring hole incorrectly emitted as another target");
          check(truth.at<uchar>(cv::Point(candidate.center)) == 0,
                "ring centroid test not exercising hole");
        }
        if (color == 0) {
          cv::rectangle(image, candidate.box, {0, 255, 0}, 1);
          cv::drawMarker(image, candidate.center, {0, 255, 0}, cv::MARKER_CROSS, 12, 2);
          cv::putText(image, "shape " + std::to_string(shape), {5, 18}, cv::FONT_HERSHEY_SIMPLEX,
                      .5, {0, 0, 0}, 1);
          image.copyTo(gallery(cv::Rect((shape % 4) * 352, (shape / 4) * 288, 352, 288)));
        }
      }
      // Translate and rotate, maintaining association of the current area centroid.
      target::Detector moving(target::Config{});
      cv::Point2d previous;
      bool have_previous = false;
      for (int frame = 0; frame < 25; ++frame) {
        auto transform = cv::getRotationMatrix2D({176, 144}, frame * 2.0, 1.0);
        transform.at<double>(0, 2) += frame - 12;
        cv::Mat rotated;
        cv::warpAffine(truth, rotated, transform, truth.size(), cv::INTER_NEAREST);
        auto result = moving.update(scene(rotated, {35, 35, 35}, false, frame));
        check(result.selected >= 0, "lost moving shape " + std::to_string(shape));
        const auto &candidate = result.candidates[result.selected];
        auto moments = cv::moments(rotated, true);
        check(cv::norm(candidate.center -
                       cv::Point2d(moments.m10 / moments.m00, moments.m01 / moments.m00)) < 4,
              "moving centroid biased");
        if (have_previous)
          check(cv::norm(candidate.center - previous) < 15, "centroid jumped");
        if (frame >= 2)
          check(result.confirmed, "moving confirmation lost");
        previous = candidate.center;
        have_previous = true;
      }
    }
    // Reject excessive elongation at every orientation, while keeping moderate tubes.
    for (int angle : {0, 30, 45, 60, 90}) {
      cv::Mat thin = cv::Mat::zeros(288, 352, CV_8U);
      cv::ellipse(thin, {176, 144}, {80, 7}, angle, 0, 360, 255, -1);
      auto image = scene(thin, {30, 30, 30}, false, 17);
      check(target::Detector(target::Config{}).update(image).candidates.empty(),
            "excessively thin target accepted at " + std::to_string(angle));
      target::Config unrestricted;
      unrestricted.max_aspect = 0;
      check(!target::Detector(unrestricted).update(image).candidates.empty(),
            "max_aspect=0 should preserve thin target");
    }
    // Weak sky-coloured silhouettes should be rejected, distinct ones retained.
    for (int contrast : {14, 40}) {
      cv::Mat image(288, 352, CV_8UC3, cv::Scalar(200, 160, 110));
      cv::circle(image, {176, 144}, 30, {200. - contrast, 160., 110.}, -1);
      auto result = target::Detector(target::Config{}).update(image);
      check(result.candidates.empty() == (contrast == 14), "contrast filtering incorrect");
      if (contrast == 14) {
        target::Config previous;
        previous.sky_prior_enabled = false;
        previous.min_contrast = 12;
        previous.min_edge_support = .25;
        previous.min_score = .40;
        check(!target::Detector(previous).update(image).candidates.empty(),
              "weak-contrast regression scene not detected with previous thresholds");
      }
    }
    // Color evidence should prevent a nearby differently colored target taking over.
    target::Detector association(target::Config{});
    cv::Mat image(288, 352, CV_8UC3, cv::Scalar(200, 160, 110));
    cv::circle(image, {150, 140}, 17, {20, 20, 220}, -1);
    auto initial = association.update(image);
    check(initial.selected >= 0, "initial association");
    image.setTo(cv::Scalar(200, 160, 110));
    cv::circle(image, {176, 140}, 17, {20, 20, 220}, -1);
    cv::circle(image, {130, 140}, 17, {220, 20, 20}, -1);
    auto next = association.update(image);
    check(next.selected >= 0, "association lost");
    check(next.candidates[next.selected].center.x > 160, "switched to different color");
    target::Detector blank(target::Config{});
    check(blank.update(scene(cv::Mat::zeros(288, 352, CV_8U), {0, 0, 0}, false, 17))
              .candidates.empty(),
          "noise-only sky false positive");
    if (argc > 1)
      check(cv::imwrite(argv[1], gallery), "cannot write gallery");
    std::cout << "PASS: 8 shapes x 9 colors, multicolor/gradient/noise, moving silhouettes, "
                 "area centroid, association, rotated slender rejection, contrast filtering\n";
  } catch (const std::exception &e) {
    std::cerr << e.what() << '\n';
    return 1;
  }
  return 0;
}
