#include "target_bearing/core.hpp"
#include <stdexcept>
int main() {
  target::Config c;
  c.red_only = true;
  c.confirm_frames = 1;
  target::Detector detector(c);
  cv::Mat image(480, 640, CV_8UC3, cv::Scalar(200, 160, 110));
  cv::circle(image, {200, 240}, 18, cv::Scalar(0, 0, 240), -1);
  cv::circle(image, {400, 240}, 40, cv::Scalar(0, 220, 0), -1);
  auto result = detector.update(image);
  if (!result.target || cv::norm(result.target->center - cv::Point2d(200, 240)) > 2)
    throw std::runtime_error("red filter did not select red target");
  image.setTo(cv::Scalar(200, 160, 110));
  cv::circle(image, {400, 240}, 40, cv::Scalar(0, 220, 0), -1);
  detector.reset();
  if (!detector.update(image).candidates.empty())
    throw std::runtime_error("non-red candidate survived red filter");
}
