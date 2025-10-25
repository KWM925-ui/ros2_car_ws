#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <cv_bridge/cv_bridge.h>
#include <opencv2/opencv.hpp>
#include <camera_info_manager/camera_info_manager.hpp>  
#include <sensor_msgs/msg/camera_info.hpp>

class CameraDriver : public rclcpp::Node
{
public:
  CameraDriver(): Node("camera_driver"),
  timer_(nullptr),
  cap1_(0),               // /dev/video0
  cap2_(1)                // /dev/video1
  {
    // 发布者
    pub1_ = create_publisher<sensor_msgs::msg::Image>("/local_camera_1/image_raw", 10);
    pub2_ = create_publisher<sensor_msgs::msg::Image>("/local_camera_2/image_raw", 10);

    // 参数设置
    cap1_.set(cv::CAP_PROP_FRAME_WIDTH, 640);
    cap1_.set(cv::CAP_PROP_FRAME_HEIGHT, 480);
    cap2_.set(cv::CAP_PROP_FRAME_WIDTH, 640);
    cap2_.set(cv::CAP_PROP_FRAME_HEIGHT, 480);

    if (!cap1_.isOpened()) RCLCPP_ERROR(get_logger(), "无法打开相机1 /dev/video0");
    if (!cap2_.isOpened()) RCLCPP_ERROR(get_logger(), "无法打开相机2 /dev/video1");

    // 30 Hz 定时
    timer_ = create_wall_timer(std::chrono::milliseconds(33),std::bind(&CameraDriver::timer_callback, this));
    RCLCPP_INFO(get_logger(), "相机驱动节点启动");
  }

  ~CameraDriver()
  {
    if (cap1_.isOpened()) cap1_.release();
    if (cap2_.isOpened()) cap2_.release();
  }

private:
  void timer_callback()
  {
    cv::Mat frame1, frame2;
    bool ret1 = cap1_.read(frame1);
    bool ret2 = cap2_.read(frame2);

    rclcpp::Time current_time = this->now();

    if (ret1 && !frame1.empty())
    {
      auto img_msg = cv_bridge::CvImage(std_msgs::msg::Header(),"bgr8", frame1).toImageMsg();
      img_msg->header.stamp = current_time;
      img_msg->header.frame_id = "camera1";
      pub1_->publish(*img_msg);
    }
    else
    {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 1000,"相机1读取失败");
    }

    if (ret2 && !frame2.empty())
    {
      auto img_msg = cv_bridge::CvImage(std_msgs::msg::Header(),"bgr8", frame2).toImageMsg();
      img_msg->header.stamp = current_time;
      img_msg->header.frame_id = "camera2";
      pub2_->publish(*img_msg);
    }
    else
    {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 1000,"相机2读取失败");
    }
  }


  rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr pub1_;
  rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr pub2_;
  rclcpp::TimerBase::SharedPtr timer_;
  cv::VideoCapture cap1_;
  cv::VideoCapture cap2_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<CameraDriver>());
  rclcpp::shutdown();
  return 0;
}