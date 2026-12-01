#include <cv_bridge/cv_bridge.hpp>
#include <fcntl.h>
#include <linux/videodev2.h>
#include <opencv2/opencv.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sys/ioctl.h>
#include <thread>
#include <unistd.h>

// Optional USB source, kept in this package so the workspace still has exactly two packages.
class CameraNode : public rclcpp::Node {
public:
  CameraNode() : Node("target_camera") {
    device_ = param<std::string>("device", "/dev/video0");
    frame_ = param<std::string>("frame_id", "camera_optical");
    auto topic = param<std::string>("topic", "/camera/image_raw");
    width_ = param<int>("width", 352);
    height_ = param<int>("height", 288);
    fps_ = param<double>("fps", 120.);
    auto fourcc = param<std::string>("fourcc", "YUYV");
    int buffers = param<int>("buffers", 2);
    offset_ = param<double>("timestamp_offset_ms", 0.) * .001;
    int exposure = param<int>("exposure_absolute", 60), gain = param<int>("gain", -1);
    bool manual = param<bool>("manual_exposure", true);
    cv::setNumThreads(param<int>("opencv_threads", 2));
    if (width_ < 16 || height_ < 16 || !(fps_ > 0) || fourcc.size() != 4 || buffers < 1 ||
        !std::isfinite(offset_))
      throw std::invalid_argument("invalid camera parameters");
    if (!capture_.open(device_, cv::CAP_V4L2))
      throw std::runtime_error("Cannot open USB camera");
    capture_.set(cv::CAP_PROP_FOURCC,
                 cv::VideoWriter::fourcc(fourcc[0], fourcc[1], fourcc[2], fourcc[3]));
    capture_.set(cv::CAP_PROP_FRAME_WIDTH, width_);
    capture_.set(cv::CAP_PROP_FRAME_HEIGHT, height_);
    capture_.set(cv::CAP_PROP_FPS, fps_);
    capture_.set(cv::CAP_PROP_BUFFERSIZE, buffers);
    if (cvRound(capture_.get(cv::CAP_PROP_FRAME_WIDTH)) != width_ ||
        cvRound(capture_.get(cv::CAP_PROP_FRAME_HEIGHT)) != height_)
      throw std::runtime_error("Camera did not accept configured resolution");
    int fd = open(device_.c_str(), O_RDWR);
    if (fd >= 0) {
      auto set = [&](uint32_t id, int value) {
        v4l2_control c{};
        c.id = id;
        c.value = value;
        if (ioctl(fd, VIDIOC_S_CTRL, &c) < 0)
          RCLCPP_WARN(get_logger(), "V4L2 control %u=%d failed", id, value);
      };
      set(V4L2_CID_EXPOSURE_AUTO, manual ? V4L2_EXPOSURE_MANUAL : V4L2_EXPOSURE_APERTURE_PRIORITY);
      if (manual) {
        set(V4L2_CID_EXPOSURE_ABSOLUTE, exposure);
        set(V4L2_CID_EXPOSURE_AUTO_PRIORITY, 0);
      }
      if (gain >= 0)
        set(V4L2_CID_GAIN, gain);
      close(fd);
    }
    publisher_ =
        create_publisher<sensor_msgs::msg::Image>(topic, rclcpp::SensorDataQoS().keep_last(1));
    RCLCPP_INFO(get_logger(), "Camera %dx%d negotiated %.1f FPS, FOURCC %.0f", width_, height_,
                capture_.get(cv::CAP_PROP_FPS), capture_.get(cv::CAP_PROP_FOURCC));
  }
  void run() {
    cv::Mat image;
    auto start = std::chrono::steady_clock::now();
    size_t count = 0;
    while (rclcpp::ok()) {
      // Host receipt timestamp, not exposure hardware time. Offset can compensate measured latency.
      if (!capture_.read(image) || image.empty())
        throw std::runtime_error("Camera capture failed");
      std_msgs::msg::Header header;
      header.stamp = now() + rclcpp::Duration::from_seconds(offset_);
      header.frame_id = frame_;
      publisher_->publish(*cv_bridge::CvImage(header, "bgr8", image).toImageMsg());
      ++count;
      auto current = std::chrono::steady_clock::now();
      double elapsed = std::chrono::duration<double>(current - start).count();
      if (elapsed >= 5) {
        RCLCPP_INFO(get_logger(), "capture/publish %.1f fps", count / elapsed);
        start = current;
        count = 0;
      }
    }
  }

private:
  template <class T> T param(const std::string &name, T value) {
    rcl_interfaces::msg::ParameterDescriptor d;
    d.read_only = true;
    return declare_parameter<T>(name, value, d);
  }
  cv::VideoCapture capture_;
  std::string device_, frame_;
  int width_, height_;
  double fps_, offset_;
  rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr publisher_;
};
int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  try {
    auto node = std::make_shared<CameraNode>();
    node->run();
  } catch (const std::exception &e) {
    fprintf(stderr, "camera_node: %s\n", e.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}
