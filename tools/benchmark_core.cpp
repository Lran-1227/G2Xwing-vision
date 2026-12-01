// Offline profiling only. Usage: benchmark_core image.png
#include "target_bearing/core.hpp"
#include <chrono>
#include <iostream>
int main(int argc, char **argv) {
  if (argc != 2) return 2;
  cv::Mat image = cv::imread(argv[1]);
  if (image.empty()) return 2;
  for (int threads : {1, 2, 3, 4}) {
    cv::setNumThreads(threads);
    target::Detector detector(target::Config{});
    for (int i = 0; i < 20; ++i) detector.update(image);
    auto start = std::chrono::steady_clock::now();
    size_t candidates = 0;
    for (int i = 0; i < 200; ++i) candidates += detector.update(image).candidates.size();
    double seconds = std::chrono::duration<double>(std::chrono::steady_clock::now()-start).count();
    std::cout << "threads=" << threads << " fps=" << 200/seconds
              << " mean_ms=" << seconds*5 << " candidates=" << candidates/200.0 << std::endl;
  }
}
