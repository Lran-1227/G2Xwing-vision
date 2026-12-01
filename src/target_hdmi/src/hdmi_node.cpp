#include <cstdio>
#include <cv_bridge/cv_bridge.hpp>
#include <opencv2/opencv.hpp>
#include <rclcpp/rclcpp.hpp>
#include <regex>
#include <sensor_msgs/msg/image.hpp>
#include <spawn.h>
#include <sys/wait.h>
#include <thread>
extern char **environ;

class HdmiNode : public rclcpp::Node {
public:
  HdmiNode() : Node("target_hdmi") {
    auto topic = param<std::string>("topic", "/target/annotated");
    width_ = param<int>("width", 800);
    height_ = param<int>("height", 600);
    margin_ = param<int>("margin", 20);
    fps_ = param<double>("fps", 30.);
    stale_ = param<double>("stale_seconds", .5);
    auto fullscreen = param<bool>("fullscreen", true);
    auto fit = param<bool>("fit_screen", true);
    auto output = param<std::string>("output", "HDMI-1"), mode = param<std::string>("mode", "");
    auto rate = param<std::string>("rate", "");
    int threads = param<int>("opencv_threads", 1);
    cv::setNumThreads(threads);
    if (width_ < 64 || height_ < 64 || margin_ < 0 || 2 * margin_ >= std::min(width_, height_) ||
        !(fps_ > 0 && fps_ <= 240 && stale_ > 0))
      throw std::invalid_argument("invalid display parameters");
    if (!rate.empty() && mode.empty())
      throw std::invalid_argument("rate requires mode");
    if (!mode.empty()) {
      std::vector<std::string> args{"xrandr", "--output", output, "--mode", mode};
      if (!rate.empty()) {
        args.push_back("--rate");
        args.push_back(rate);
      }
      std::vector<char *> argv;
      for (auto &a : args)
        argv.push_back(a.data());
      argv.push_back(nullptr);
      pid_t pid;
      int status = 0;
      // argv rather than shell interpolation: YAML strings cannot execute shell commands.
      if (posix_spawnp(&pid, "xrandr", nullptr, nullptr, argv.data(), environ) != 0)
        throw std::runtime_error("Cannot execute xrandr");
      if (waitpid(pid, &status, 0) < 0 || !WIFEXITED(status) || WEXITSTATUS(status) != 0)
        throw std::runtime_error("HDMI mode unavailable; inspect xrandr");
    }
    if (fullscreen && fit) {
      FILE *f = popen("xrandr --current 2>/dev/null", "r");
      if (f) {
        char line[1024];
        std::string text;
        while (fgets(line, sizeof(line), f))
          text += line;
        pclose(f);
        std::smatch match;
        if (std::regex_search(text, match, std::regex("current ([0-9]+) x ([0-9]+)"))) {
          width_ = std::stoi(match[1]);
          height_ = std::stoi(match[2]);
        }
      }
    }
    if (2 * margin_ >= std::min(width_, height_))
      throw std::invalid_argument("margin exceeds detected screen");
    sub_ = create_subscription<sensor_msgs::msg::Image>(
        topic, rclcpp::SensorDataQoS().keep_last(1),
        [this](sensor_msgs::msg::Image::ConstSharedPtr msg) {
          latest_ = msg;
          received_ = std::chrono::steady_clock::now();
        });
    cv::namedWindow("Target HDMI", cv::WINDOW_NORMAL);
    cv::resizeWindow("Target HDMI", width_, height_);
    if (fullscreen)
      cv::setWindowProperty("Target HDMI", cv::WND_PROP_FULLSCREEN, cv::WINDOW_FULLSCREEN);
    RCLCPP_INFO(get_logger(), "Display %dx%d @ %.1f Hz, source %s", width_, height_, fps_,
                topic.c_str());
  }
  ~HdmiNode() {
    cv::destroyAllWindows();
  }
  void run() {
    auto period = std::chrono::duration<double>(1. / fps_);
    sensor_msgs::msg::Image::ConstSharedPtr displayed;
    cv::Mat canvas;
    bool was_stale = true;
    while (rclcpp::ok()) {
      auto start = std::chrono::steady_clock::now();
      rclcpp::spin_some(shared_from_this());
      bool stale = !latest_ || std::chrono::duration<double>(start - received_).count() > stale_;
      if (latest_) {
        auto age = (now() - rclcpp::Time(latest_->header.stamp)).seconds();
        stale = stale || age > stale_ || age < -.1;
      }
      if (canvas.empty() || latest_ != displayed || stale != was_stale) {
        canvas = cv::Mat::zeros(height_, width_, CV_8UC3);
        if (!stale) {
          try {
            auto view = cv_bridge::toCvShare(latest_, "bgr8");
            double scale = std::min(double(width_ - 2 * margin_) / view->image.cols,
                                    double(height_ - 2 * margin_) / view->image.rows);
            int w = std::max(1, cvRound(view->image.cols * scale)),
                h = std::max(1, cvRound(view->image.rows * scale));
            cv::resize(view->image, canvas(cv::Rect((width_ - w) / 2, (height_ - h) / 2, w, h)),
                       {w, h}, 0, 0, cv::INTER_LINEAR);
          } catch (const std::exception &e) {
            RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 2000, "Display image rejected: %s",
                                  e.what());
            stale = true;
          }
        }
        if (stale)
          cv::putText(canvas, "WAITING FOR FRESH IMAGE", {margin_ + 10, height_ / 2},
                      cv::FONT_HERSHEY_SIMPLEX, .7, {0, 200, 255}, 2);
        cv::imshow("Target HDMI", canvas);
        displayed = latest_;
        was_stale = stale;
      }
      if (cv::waitKey(1) == 27)
        break;
      std::this_thread::sleep_until(
          start + std::chrono::duration_cast<std::chrono::steady_clock::duration>(period));
    }
  }

private:
  template <class T> T param(const std::string &name, T value) {
    rcl_interfaces::msg::ParameterDescriptor d;
    d.read_only = true;
    return declare_parameter<T>(name, value, d);
  }
  int width_, height_, margin_;
  double fps_, stale_;
  sensor_msgs::msg::Image::ConstSharedPtr latest_;
  std::chrono::steady_clock::time_point received_;
  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr sub_;
};
int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  try {
    auto node = std::make_shared<HdmiNode>();
    node->run();
  } catch (const std::exception &e) {
    fprintf(stderr, "hdmi_node: %s\n", e.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}
