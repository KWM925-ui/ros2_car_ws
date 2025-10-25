#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/image.hpp"
#include "std_msgs/msg/string.hpp"
#include "cv_bridge/cv_bridge.h"
#include "opencv2/opencv.hpp"
#include <zbar.h>

class QRCodeGetNODE : public rclcpp::Node
{
public:
    QRCodeGetNODE() : Node("get_qrcode_node")
    {
//=============================================================参数化========================================================
    std::string img = this->declare_parameter("topics.image", "/local_camera_1/image_raw");
    std::string out = this->declare_parameter("topics.output", "/qr_code");
//=============================================================参数化========================================================
        //订阅相机图像
        camera_sub_ = this->create_subscription<sensor_msgs::msg::Image>(img, 10, std::bind(&QRCodeGetNODE::image_callback,this,std::placeholders::_1));

        //发布QR码识别结果
        qr_publisher_ = this->create_publisher<std_msgs::msg::String>(out,10);

        RCLCPP_INFO(this->get_logger(),"QR码识别完成！");
    }

private:

    //声明
    rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr camera_sub_;
    rclcpp::Publisher<std_msgs::msg::String>::SharedPtr qr_publisher_;


    void image_callback(const sensor_msgs::msg::Image::SharedPtr msg)//这里的msg是图像消息,以后可以用msg->data访问
    {
        try
        {
            cv_bridge::CvImagePtr cv_ptr = cv_bridge::toCvCopy(msg, "bgr8");
            cv::Mat frame = cv_ptr->image;
            
            // 转换为灰度图
            cv::Mat gray;
            cv::cvtColor(frame, gray, cv::COLOR_BGR2GRAY);
            
            // 使用ZBar C++版本
            zbar::ImageScanner scanner;
            scanner.set_config(zbar::ZBAR_NONE, zbar::ZBAR_CFG_ENABLE, 1);
            
            zbar::Image zbar_image(gray.cols, gray.rows, "Y800", 
                                gray.data, gray.cols * gray.rows);
            
            int n = scanner.scan(zbar_image);
            if(n > 0) 
            {
                for(zbar::Image::SymbolIterator symbol = zbar_image.symbol_begin();symbol != zbar_image.symbol_end(); ++symbol) 
                {
                    std::string qr_data = symbol->get_data();
                    RCLCPP_INFO(this->get_logger(), "识别到QR码: %s", qr_data.c_str());
                    
                    auto qr_msg = std_msgs::msg::String();
                    qr_msg.data = qr_data;
                    qr_publisher_->publish(qr_msg);
                    break;
                }
            }
        }
        catch(const cv_bridge::Exception &e)
        {
            RCLCPP_ERROR(this->get_logger(),"cv_bridge 错误: %s",e.what());
            return;
        }
        catch(const std::exception &e)
        {
            RCLCPP_ERROR(this->get_logger(), "QR码识别错误: %s", e.what());
        }
    }
};

int main(int argc,char** argv)
{
    rclcpp::init(argc,argv);
    auto node = std::make_shared<QRCodeGetNODE>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}