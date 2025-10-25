#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/string.hpp"
#include <opencv2/opencv.hpp>
#include <cv_bridge/cv_bridge.h>
#include <sensor_msgs/msg/image.hpp>
#include <vector>
#include <map>
#include <algorithm>   // for std::clamp
#include <functional>  // for std::bind / std::placeholders
#include <string>      // （建议加上，虽然多数间接包含了）


class SEECOLORNODE : public rclcpp::Node
{
public:
    SEECOLORNODE() : Node("see_color_node")
    {
        //=============================================================参数化========================================================
        std::string img_topic = this->declare_parameter("topics.image", "/local_camera_2/image_raw");
        std::string out_topic = this->declare_parameter("topics.output", "/detected_color");

        roi_w_frac_ = this->declare_parameter("roi.width_frac", 0.333);
        roi_h_frac_ = this->declare_parameter("roi.height_frac", 0.333);
        roi_cx_     = this->declare_parameter("roi.cx_frac", 0.5);
        roi_cy_     = this->declare_parameter("roi.cy_frac", 0.5);
        score_th_   = this->declare_parameter("score_threshold", 0.10);

        //=============================================================参数化========================================================
        // 订阅机械臂相机图像（用于识别物料和色环颜色）
        camera_sub_ = this->create_subscription<sensor_msgs::msg::Image>(img_topic, 10,std::bind(&SEECOLORNODE::image_callback, this, std::placeholders::_1));

        // 发布颜色识别结果（物料颜色或色环颜色）
        color_publisher_ = this->create_publisher<std_msgs::msg::String>(out_topic, 10);

        // 初始化HSV颜色范围
        setup_color_ranges();

        RCLCPP_INFO(this->get_logger(), "颜色识别节点启动！");
    }

private:
    rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr camera_sub_;
    rclcpp::Publisher<std_msgs::msg::String>::SharedPtr color_publisher_;
    std::map<std::string, std::vector<cv::Scalar>> color_ranges_;

    double roi_w_frac_{0.333}, roi_h_frac_{0.333}, roi_cx_{0.5}, roi_cy_{0.5};
    double score_th_{0.10};

    void setup_color_ranges()
    {
        auto get3 = [&](const std::string &key, const std::vector<int> &def)->cv::Scalar 
        {
            // ROS 2 参数以 vector<int> 读入，顺序 H,S,V
            std::vector<int> v = this->declare_parameter<std::vector<int>>(key, def);
            if (v.size() < 3) v = def;
            return cv::Scalar(v[0], v[1], v[2]);
        };

        // 红色（两段）
        cv::Scalar red1_lo = get3("hsv.red1_lower", {  0,100,100});
        cv::Scalar red1_hi = get3("hsv.red1_upper", { 10,255,255});
        cv::Scalar red2_lo = get3("hsv.red2_lower", {160,100,100});
        cv::Scalar red2_hi = get3("hsv.red2_upper", {180,255,255});
        color_ranges_["red"] = { red1_lo, red1_hi, red2_lo, red2_hi };

        // 绿色
        cv::Scalar gr_lo = get3("hsv.green_lower", { 40,100,100});
        cv::Scalar gr_hi = get3("hsv.green_upper", { 80,255,255});
        color_ranges_["green"] = { gr_lo, gr_hi };

        // 蓝色
        cv::Scalar bl_lo = get3("hsv.blue_lower", {100,100,100});
        cv::Scalar bl_hi = get3("hsv.blue_upper", {130,255,255});
        color_ranges_["blue"] = { bl_lo, bl_hi };
    }

    void image_callback(const sensor_msgs::msg::Image::SharedPtr msg)
    {
        try
        {
            cv_bridge::CvImagePtr cv_ptr = cv_bridge::toCvCopy(msg, "bgr8");
            cv::Mat frame = cv_ptr->image;
            if (frame.empty()) return;

            // 转换为HSV颜色空间
            cv::Mat hsv;
            cv::cvtColor(frame, hsv, cv::COLOR_BGR2HSV);

            int W = frame.cols, H = frame.rows;
            int roi_w = std::clamp(static_cast<int>(W * roi_w_frac_), 1, W);
            int roi_h = std::clamp(static_cast<int>(H * roi_h_frac_), 1, H);
            int cx    = std::clamp(static_cast<int>(W * roi_cx_),     0, W - 1);
            int cy    = std::clamp(static_cast<int>(H * roi_cy_),     0, H - 1);
            int x     = std::clamp(cx - roi_w / 2, 0, W - roi_w);
            int y     = std::clamp(cy - roi_h / 2, 0, H - roi_h);

            cv::Rect roi(x, y, roi_w, roi_h);
            cv::Mat hsv_roi = hsv(roi);
            
            // 检测每种颜色的得分
            std::map<std::string, double> color_scores;

                for (const auto &kv : color_ranges_) 
                {
                const std::string &name = kv.first;
                const auto &ranges = kv.second;

                cv::Mat mask;
                if (name == "red") 
                {
                    cv::Mat m1, m2;
                    cv::inRange(hsv_roi, ranges[0], ranges[1], m1);
                    cv::inRange(hsv_roi, ranges[2], ranges[3], m2);
                    mask = m1 | m2;
                } 
                else 
                {
                    cv::inRange(hsv_roi, ranges[0], ranges[1], mask);
                }

                double score = static_cast<double>(cv::countNonZero(mask)) / (roi_w * roi_h);
                color_scores[name] = score;
            }


            // 找到得分最高的颜色
            std::string detected_color = "unknown";
            double max_score = 0.0;
            
            for (const auto &kv : color_scores) 
            {
                if (kv.second > max_score && kv.second > score_th_) 
                {
                    max_score = kv.second;
                    detected_color = kv.first;
                }
            }

            if (detected_color != "unknown") 
            {
                std_msgs::msg::String out;
                out.data = detected_color;
                color_publisher_->publish(out);
                RCLCPP_DEBUG(this->get_logger(), "检测到颜色: %s (score=%.3f)", detected_color.c_str(), max_score);
            }
        }
        catch(const cv_bridge::Exception& e)
        {
            RCLCPP_ERROR(this->get_logger(), "cv_bridge 错误: %s", e.what());
        }
    }
};

int main(int argc,char** argv)
{
    rclcpp::init(argc,argv);
    auto node = std::make_shared<SEECOLORNODE>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}