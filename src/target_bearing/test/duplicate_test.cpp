#include "target_bearing/core.hpp"
#include <iostream>
#include <stdexcept>

void check(bool ok, const char *why) {
  if (!ok)
    throw std::runtime_error(why);
}
target::Candidate candidate(cv::Rect box, cv::Vec3d color = {30, 30, 30}, double score = .8) {
  target::Candidate c;
  c.box = box;
  c.center = {box.x + box.width / 2., box.y + box.height / 2.};
  c.diameter = 2 * std::sqrt(box.area() / CV_PI);
  c.score = score;
  c.color = color;
  c.foreground = cv::Mat(box.size(), CV_8U, cv::Scalar(255));
  return c;
}
int main() {
  try {
    cv::setNumThreads(2);
    target::Config config;
    auto big = candidate({50, 50, 100, 100});
    auto inside = candidate({80, 80, 10, 10}, {230, 230, 230});
    auto outside = candidate({152, 100, 8, 8});
    std::vector<target::Candidate> boxes{outside, inside, big};
    target::suppressDuplicates(boxes, config);
    check(boxes.size() == 1 && boxes[0].box == big.box, "inner/outer fragments retained");
    check(boxes[0].center == big.center && boxes[0].diameter == big.diameter,
          "suppression changed target centroid or size");
    // Comparable neighbours, different colours, and distant small targets remain separate.
    boxes = {big, candidate({152, 65, 50, 50}), candidate({100, 153, 8, 8}, {0, 0, 230}),
             candidate({175, 180, 8, 8})};
    target::suppressDuplicates(boxes, config);
    check(boxes.size() == 4, "independent neighbouring targets suppressed");
    auto higher_score = candidate({53, 53, 100, 100}, {30, 30, 30}, .9);
    boxes = {big, higher_score};
    target::suppressDuplicates(boxes, config);
    check(boxes.size() == 1 && boxes[0].box == higher_score.box, "duplicate IoU/tie-break failed");
    // Moderate overlap previously survived both the 0.70 IoU and 0.85 coverage thresholds.
    boxes = {big, candidate({95, 50, 100, 100}, {0, 0, 230})}; // IoU ~= 0.379, coverage 0.55
    target::Config previous = config;
    previous.duplicate_iou = .70;
    previous.duplicate_containment = .85;
    auto loose = boxes;
    target::suppressDuplicates(loose, previous);
    check(loose.size() == 2, "moderate-overlap fixture did not pass previous thresholds");
    target::suppressDuplicates(boxes, config);
    check(boxes.size() == 1, "moderate-overlap IoU suppression failed");
    // A partly nested tiny box has almost zero IoU, but substantial coverage of itself.
    boxes = {big, candidate({142, 75, 12, 12}, {0, 0, 230})};
    loose = boxes;
    target::suppressDuplicates(loose, previous);
    check(loose.size() == 2, "partial-small-box fixture did not pass previous thresholds");
    target::suppressDuplicates(boxes, config);
    check(boxes.size() == 1, "partial-small-box coverage suppression failed");
    boxes = {big, candidate({125, 50, 100, 100}, {0, 0, 230})}; // IoU ~= 0.143
    target::suppressDuplicates(boxes, config);
    check(boxes.size() == 2, "low-overlap comparable targets suppressed");
    // Non-transitive suppression: an already discarded duplicate cannot erase a third target.
    boxes = {big, candidate({65, 50, 100, 100}), candidate({157, 100, 15, 15})};
    target::suppressDuplicates(boxes, config);
    check(boxes.size() == 2 && boxes[1].box.x == 157, "discarded box suppressed another target");
    config.suppress_duplicates = false;
    boxes = {outside, inside, big};
    target::suppressDuplicates(boxes, config);
    check(boxes.size() == 3, "disabled suppression still removed targets");
    // Exercise the full detector, not only the candidate post-processing stage.
    cv::Mat image(288, 352, CV_8UC3, cv::Scalar(200, 160, 110));
    cv::rectangle(image, {70, 80, 90, 90}, {30, 30, 30}, -1);
    cv::rectangle(image, {164, 112, 6, 14}, {30, 30, 30}, -1);
    auto raw = target::Detector(config).update(image);
    check(raw.candidates.size() == 2, "fragment fixture must have two raw detections");
    config.suppress_duplicates = true;
    target::Detector filtered(config);
    target::Result result;
    for (int i = 0; i < 3; ++i)
      result = filtered.update(image);
    check(result.candidates.size() == 1 && result.selected == 0 && result.confirmed,
          "detector did not suppress before tracking");
    check(cv::norm(result.candidates[0].center - cv::Point2d(114.5, 124.5)) < 2,
          "fragment affected retained target centre");
    cv::rectangle(image, {164, 112, 6, 14}, {0, 0, 230}, -1);
    check(target::Detector(config).update(image).candidates.size() == 2,
          "different-colour neighbouring target suppressed in image");
    std::cout << "PASS: overlapping/nested/external fragments, independent neighbours, "
                 "order/tie-break, unchanged centroid, disabled mode, detector tracking\n";
  } catch (const std::exception &e) {
    std::cerr << e.what() << '\n';
    return 1;
  }
  return 0;
}
