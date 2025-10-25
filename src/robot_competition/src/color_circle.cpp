#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <geometry_msgs/msg/point.hpp>
#include <cv_bridge/cv_bridge.h>
#include <opencv2/opencv.hpp>
#include <string>
#include <vector>


class CircleDetector : public rclcpp::Node 
{
public:
    CircleDetector() : Node("circle_detector") 
    {
        //=============================================================参数化========================================================
        // ---------- 话题（参数化） ----------
        img_topic_ = this->declare_parameter<std::string>("topics.image",  "/local_camera_2/image_raw");
        out_topic_ = this->declare_parameter<std::string>("topics.output", "/circle_position");

        // ---------- 高斯模糊（参数化） ----------
        blur_kernel_ = this->declare_parameter<int>("preproc.blur_kernel", 9);
        sigma_x_     = this->declare_parameter<double>("preproc.sigma_x",  2.0);
        sigma_y_     = this->declare_parameter<double>("preproc.sigma_y",  2.0);

        // ---------- HoughCircles（参数化） ----------
        dp_              = this->declare_parameter<double>("hough.dp", 1.0);
        minDist_divisor_ = this->declare_parameter<double>("hough.minDist_divisor", 8.0);
        param1_          = this->declare_parameter<double>("hough.param1", 100.0);
        param2_          = this->declare_parameter<double>("hough.param2",  30.0);
        minR_            = this->declare_parameter<int>("hough.minRadius",  20);
        maxR_            = this->declare_parameter<int>("hough.maxRadius", 100);

//=============================================================参数化========================================================
        // 订阅机械臂相机图像
        camera_sub_ = this->create_subscription<sensor_msgs::msg::Image>(img_topic_, 10,std::bind(&CircleDetector::image_callback, this, std::placeholders::_1));
            
        // 发布色环圆心位置
        circle_pub_  = this->create_publisher<geometry_msgs::msg::Point>(out_topic_, 10);

        // // 图像尺寸（假设640x480）
        // image_width_ = 640;
        // image_height_ = 480;
        
        // // 目标位置：图像中心偏上20mm
        // // 假设像素到毫米的转换比例（需要现场标定）
        // pixel_to_mm_ratio_ = 0.5; // 1像素 = 0.5mm
        // target_x_ = image_width_ / 2;
        // target_y_ = image_height_ / 2 - (20.0 / pixel_to_mm_ratio_); // 偏上20mm
        
        // // 位置容差：±5mm
        // tolerance_pixels_ = 5.0 / pixel_to_mm_ratio_;

        RCLCPP_INFO(this->get_logger(), "色环位置检测节点启动！");
    }

private:
    std::string img_topic_, out_topic_;
    rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr camera_sub_;
    rclcpp::Publisher<geometry_msgs::msg::Point>::SharedPtr circle_pub_ ;

    //int image_width_;
    //int image_height_;
    //double target_x_;
    //double target_y_;
    //double pixel_to_mm_ratio_;
    //double tolerance_pixels_;

      // 预处理参数
    int    blur_kernel_;
    double sigma_x_, sigma_y_;

    // Hough 参数
    double dp_, minDist_divisor_, param1_, param2_;
    int    minR_, maxR_;

    void image_callback(const sensor_msgs::msg::Image::SharedPtr msg)
    {
        try
        {
            cv_bridge::CvImagePtr cv_ptr = cv_bridge::toCvCopy(msg, "bgr8");
            cv::Mat frame = cv_ptr->image;

            // 转换为灰度图
            cv::Mat gray;
            cv::cvtColor(frame, gray, cv::COLOR_BGR2GRAY);

            // 高斯模糊减少噪声
            cv::Mat blurred;
            cv::GaussianBlur(gray, blurred, cv::Size(blur_kernel_, blur_kernel_), sigma_x_, sigma_y_);

            // 计算最小圆心间距（按行数/除数），保持原有“rows/8”逻辑的参数化
            double minDist = static_cast<double>(gray.rows) / std::max(1.0, minDist_divisor_);

            // Hough 圆检测（全部用参数替换原硬编码）
            std::vector<cv::Vec3f> circles;
            cv::HoughCircles(
                blurred, circles, cv::HOUGH_GRADIENT,
                dp_,              // 原硬编码 1
                minDist,          // 原硬编码 gray.rows/8
                param1_,          // 原硬编码 100
                param2_,          // 原硬编码 30
                minR_,            // 原硬编码 20
                maxR_             // 原硬编码 100
            );

            if (!circles.empty()) 
            {
                // 取检测到的第一个圆
                cv::Vec3f circle = circles[0];
                cv::Point center(cvRound(circle[0]), cvRound(circle[1]));
                int radius = cvRound(circle[2]);

                // 发布圆心位置
                auto circle_pos = geometry_msgs::msg::Point();
                circle_pos.x = center.x;
                circle_pos.y = center.y;
                circle_pos.z = radius;  // 使用z字段存储半径
                circle_pub_->publish(circle_pos);

                RCLCPP_DEBUG(this->get_logger(), "检测到色环圆心: (%.1f, %.1f), 半径: %.1f", center.x, center.y, radius);
            }
        }
        catch (const cv_bridge::Exception& e) 
        {
            RCLCPP_ERROR(this->get_logger(), "CV Bridge error: %s", e.what());
        }
    }
};

int main(int argc, char** argv) 
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<CircleDetector>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}