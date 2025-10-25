#include "rclcpp/rclcpp.hpp"
#include <nav_msgs/msg/odometry.hpp> /*里程计数据*/
#include <libserial/SerialPort.h>
#include <string>
#include <iostream>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2_ros/transform_broadcaster.h>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <vector>
#include <cstdint>  // 用于 uint8_t
#include <sensor_msgs/msg/imu.hpp>
#include <sstream>
#include <std_msgs/msg/int32.hpp>
#include <std_msgs/msg/float32.hpp>
#include <cmath>         // M_PI

//using namespace std;


//初始化模块
class Get_Data_Node : public rclcpp::Node
{
public: 
    Get_Data_Node() : Node("get_data_node")
    {
        RCLCPP_INFO(this->get_logger(), "获取pdpm_raw数据节点");

        //创建里程计发布者
        odom_pub_ = this->create_publisher<nav_msgs::msg::Odometry>("/odom", 10);//发布到话题"odom"

        //创建IMU原始数据发布者
        imu_pub_ = this->create_publisher<sensor_msgs::msg::Imu>("/imu/data", 10);//发布到话题"imu"

        //tf 广播器
        tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);

        //打开串口通信
        try
        {
            ser_.Open("/dev/ttyUSB0");//打开IMU串口
            ser2_.Open("/dev/ttyUSB1");//打开编码器串口

            ser_.SetBaudRate(LibSerial::BaudRate::BAUD_115200);
            ser2_.SetBaudRate(LibSerial::BaudRate::BAUD_115200);

            //设置 1 秒超时
            ser_.SetVTime(10);   // 10 × 0.1秒 = 1秒
            ser2_.SetVTime(10);

            if(ser_.IsOpen())
            {
                RCLCPP_INFO(this->get_logger(),"串口1已打开!");
            }

            if(ser2_.IsOpen())
            {
                RCLCPP_INFO(this->get_logger(),"串口2已打开!");
            }

            //定时器每100毫秒读取一次串口数据，只要timer_还活着定时器就会一直触发
            timer_ = this->create_wall_timer(
                std::chrono::milliseconds(100),
                std::bind(&Get_Data_Node::read_and_publish_data,this)//将函数read_and_publish_data绑定到类，this就是类实例
            );
        }
        catch(const std::exception& e)
        {
            RCLCPP_FATAL(this->get_logger(), "串口打开失败: %s", e.what());
            rclcpp::shutdown(); // 关闭节点
        }
    }
    ~Get_Data_Node() 
    {
        try {
            if (ser_.IsOpen()) 
            {
                ser_.Close();
                RCLCPP_INFO(this->get_logger(), "串口1已关闭");
            }
            if (ser2_.IsOpen()) 
            {
                ser2_.Close();
                RCLCPP_INFO(this->get_logger(), "串口2已关闭");
            }
        } 
        catch (const std::exception &e) 
        {
            RCLCPP_ERROR(this->get_logger(), "关闭串口时出错: %s", e.what());
        }
    }

//=========================================================================================================================================================================================================

private:
        //串口数据读取与处理模块
        void read_and_publish_data()
        {
            LibSerial::DataBuffer read_buf(256);
            size_t before = read_buf.size();          // 记录原始长度
            ser_.Read(read_buf, 0, 0);                // 0,0 → 非阻塞立即返回
            size_t bytes_read = read_buf.size() - before; // 计算实际读取的字节数

            //处理串口1（IMU据数）
            if(bytes_read > 0)//检查串口是否有数据可读，有数据才会继续，整数值会被隐式转换为布尔值：非零整数会转换为 true，零则转换为 false
            {
                static std::vector<uint8_t> buf;//静态变量，函数结束后也不销毁，用来攒字符，再次进函数时继续在上次的基础上追加
            
                for(size_t i = 0; i < bytes_read; ++i)
                {
                    uint8_t c = read_buf[i];
                    buf.push_back(c);

                    //查找帧头0x55 - 检查倒数第二个字节是否为0x55
                    if(buf.size() >= 11 && buf[buf.size()-11] == 0x55)
                    {
                        if(buf.size() >= static_cast<size_t>(11))
                        {
                            // 从缓冲区末尾提取完整帧
                            std::vector<uint8_t> frame(buf.end() - 11, buf.end());
                            if(frame.back() == checksum(frame))
                            {
                                handle_imu_frame(frame);
                            }
                            
                            // 删除已处理部分，保留最后10个字节
                            if(buf.size() > static_cast<size_t>(11))
                            {
                                buf.erase(buf.begin(), buf.end() - 10);
                            }
                            else
                            {
                                buf.clear();
                            }
                        }
                    }
                }
                if(buf.size() > 256) 
                {
                    RCLCPP_WARN(this->get_logger(), "IMU buffer overflow, clearing.");
                    buf.clear();
                }
            }

            //读取串口2数据
            LibSerial::DataBuffer read_buf2(256);
            size_t before2  = read_buf2.size();          // 记录原始长度
            ser2_.Read(read_buf2, 0, 0);                // 0,0 → 非阻塞立即返回
            size_t bytes_read2 = read_buf2.size() - before2; // 计算实际读取的字节数

            //处理串口2（脉冲数据）
            if(bytes_read2 > 0)//检查串口是否有数据可读，有数据才会继续
            {
                static std::vector<uint8_t> buf_2;//静态变量，函数结束后也不销毁，用来攒字符，再次进函数时继续在上次的基础上追加。

                for(size_t i = 0; i < bytes_read2; ++i)
                {
                    uint8_t c = read_buf2[i];
                    buf_2.push_back(c);

                    // 查找编码器数据帧头 '#'，完整帧9字节
                    if(buf_2.size() >= 9 && buf_2[0] == '#')
                    {
                        std::vector<uint8_t> frame(buf_2.begin(), buf_2.begin() + 9);
                        parse_encoder_frame(frame);
                        buf_2.erase(buf_2.begin(), buf_2.begin() + 9);
                    }
                    
                    if(buf_2.size() > 32) 
                    {
                        buf_2.clear();
                    }
                }              
            }
        } 
  
//======================================================================================================================================

//
        uint8_t checksum(const std::vector<uint8_t> &frame)
        {
            uint8_t sum = 0;
            for (size_t i = 0;i < frame.size() - 1;i++)
                sum += frame[i];
            return sum;
        }
        
//=====================================================================================================================================

        //数据解析帧根据功能码分发IMU数据
        void handle_imu_frame(const std::vector<uint8_t> &frame)
        { 
            if(frame.size() < 11 || frame[0] != 0x55) return;
            uint8_t func = frame[1];
            if(func == 0x59 && frame.size() < 11) return;       // +这一行
            
            switch(func)
            {
                case 0x53:  // 角度
                    publish_imu_angle(frame);
                    break;
                case 0x52:  // 角速度
                    publish_imu_gyro(frame);
                    break;
                case 0x51:  // 加速度
                    publish_imu_accel(frame);
                    break;
                case 0x59:  // 四元数
                    publish_imu_quaternion(frame);
                    break;
                default:
                    break;
            }
        }

//=====================================================================================================================================

//数据转换模块---解析原始字节数据并转换为物理量

        void publish_imu_angle(const std::vector<uint8_t> &frame)
            {
                // 解析角度数据: 0x55 0x53 RollL RollH PitchL PitchH YawL YawH TL TH SUM
                int16_t roll = (frame[3] << 8) | frame[2];
                int16_t pitch = (frame[5] << 8) | frame[4];
                int16_t yaw = (frame[7] << 8) | frame[6];
                
                // 存储角度数据用于后续IMU消息
                roll_ = roll / 32768.0 * 180.0 * M_PI / 180.0;
                pitch_ = pitch / 32768.0 * 180.0 * M_PI / 180.0;
                yaw_ = yaw / 32768.0 * 180.0 * M_PI / 180.0;
                
                has_angle_ = true;
                check_and_publish_imu();
            }

            void publish_imu_gyro(const std::vector<uint8_t> &frame)
            {
                // 解析角速度数据: 0x55 0x52 WxL WxH WyL WyH WzL WzH TL TH SUM
                int16_t wx = (frame[3] << 8) | frame[2];
                int16_t wy = (frame[5] << 8) | frame[4];
                int16_t wz = (frame[7] << 8) | frame[6];
                
                angular_velocity_x_ = wx / 32768.0 * 2000.0 * M_PI / 180.0;
                angular_velocity_y_ = wy / 32768.0 * 2000.0 * M_PI / 180.0;
                angular_velocity_z_ = wz / 32768.0 * 2000.0 * M_PI / 180.0;
                
                has_gyro_ = true;
                check_and_publish_imu();
            }

            void publish_imu_accel(const std::vector<uint8_t> &frame)
            {
                // 解析加速度数据: 0x55 0x51 AxL AxH AyL AyH AzL AzH TL TH SUM
                int16_t ax = (frame[3] << 8) | frame[2];
                int16_t ay = (frame[5] << 8) | frame[4];
                int16_t az = (frame[7] << 8) | frame[6];
                
                acceleration_x_ = ax / 32768.0 * 16.0 * 9.80665;
                acceleration_y_ = ay / 32768.0 * 16.0 * 9.80665;
                acceleration_z_ = az / 32768.0 * 16.0 * 9.80665;
                
                has_accel_ = true;
                check_and_publish_imu();
            }

//=====================================================================================================================================

            //用四元数
            void publish_imu_quaternion(const std::vector<uint8_t> &frame)
            {
                sensor_msgs::msg::Imu imu_msg;
                imu_msg.header.stamp = this->now();
                imu_msg.header.frame_id = "imu_link";  // 确保frame_id正确

                int16_t q0_raw = (frame[3] << 8) | frame[2];
                int16_t q1_raw = (frame[5] << 8) | frame[4];
                int16_t q2_raw = (frame[7] << 8) | frame[6];
                int16_t q3_raw = (frame[9] << 8) | frame[8];

                double q0 = q0_raw / 32768.0;
                double q1 = q1_raw / 32768.0;
                double q2 = q2_raw / 32768.0;
                double q3 = q3_raw / 32768.0;

                imu_msg.orientation.x = q1;
                imu_msg.orientation.y = q2;
                imu_msg.orientation.z = q3;
                imu_msg.orientation.w = q0;

                // 如果已经收到其他数据，也填充进去
                if(has_accel_)
                {
                    imu_msg.linear_acceleration.x = acceleration_x_;
                    imu_msg.linear_acceleration.y = acceleration_y_;
                    imu_msg.linear_acceleration.z = acceleration_z_;
                }
                
                if(has_gyro_)
                {
                    imu_msg.angular_velocity.x = angular_velocity_x_;
                    imu_msg.angular_velocity.y = angular_velocity_y_;
                    imu_msg.angular_velocity.z = angular_velocity_z_;
                }

                imu_pub_->publish(imu_msg);
            }

//=====================================================================================================================================

        // /收集齐所有传感器数据后发布完整IMU消息
        void check_and_publish_imu()
        {
            // 当收到所有类型的数据时，发布完整的IMU消息
            if(has_accel_ && has_gyro_ && has_angle_)
            {
                sensor_msgs::msg::Imu imu_msg;
                imu_msg.header.stamp = this->now();
                imu_msg.header.frame_id = "imu_link"; 

                imu_msg.linear_acceleration.x = acceleration_x_;
                imu_msg.linear_acceleration.y = acceleration_y_;
                imu_msg.linear_acceleration.z = acceleration_z_;

                imu_msg.angular_velocity.x = angular_velocity_x_;
                imu_msg.angular_velocity.y = angular_velocity_y_;
                imu_msg.angular_velocity.z = angular_velocity_z_;

                // 从欧拉角转换为四元数
                tf2::Quaternion q;
                q.setRPY(roll_, pitch_, yaw_);

                // 添加协方差（重要！）
                // 线性加速度协方差 (假设噪声较大)
                imu_msg.linear_acceleration_covariance = 
                {
                    0.1, 0.0, 0.0,
                    0.0, 0.1, 0.0,
                    0.0, 0.0, 0.1
                };
                
                // 角速度协方差
                imu_msg.angular_velocity_covariance = 
                {
                    0.05, 0.0, 0.0,
                    0.0, 0.05, 0.0,
                    0.0, 0.0, 0.05
                };
                
                // 方向协方差
                imu_msg.orientation_covariance = 
                {
                    0.05, 0.0, 0.0,    // 对应0.05度方差
                    0.0, 0.05, 0.0, 
                    0.0, 0.0, 0.1      // Z轴（偏航）精度较差
                };

                imu_pub_->publish(imu_msg);

                // 重置标志
                has_accel_ = false;
                has_gyro_ = false;
                has_angle_ = false;
            }
        }

//=====================================================================================================================================

        //解析编码器数据帧
        void parse_encoder_frame(const std::vector<uint8_t> &frame)
        {
            if(frame.size() != 9 || frame[0] != '#') 
            {
                RCLCPP_WARN(this->get_logger(), "编码器数据帧格式错误");
                return;
            }

            // 解析四个int16_t数据（小端序）
            int16_t fl = static_cast<int16_t>((frame[2] << 8) | frame[1]);  // 前左轮
            int16_t fr = static_cast<int16_t>((frame[4] << 8) | frame[3]);  // 前右轮
            int16_t rl = static_cast<int16_t>((frame[6] << 8) | frame[5]);  // 后左轮
            int16_t rr = static_cast<int16_t>((frame[8] << 8) | frame[7]);  // 后右轮

            RCLCPP_DEBUG(this->get_logger(), "编码器数据: 前左轮=%d, 前右轮=%d, 后左轮=%d, 后右轮=%d", fl, fr, rl, rr);

            // 计算里程计
            update_odometry(fl, fr, rl, rr);
        }
        
//=====================================================================================================================================        

//根据四轮编码器数据计算机器人位姿
        void update_odometry(int16_t fl, int16_t fr, int16_t rl, int16_t rr)
        {
            static double x = 0, y = 0, yaw = 0;
            static int16_t prev_fl = 0, prev_fr = 0, prev_rl = 0, prev_rr = 0;
            static rclcpp::Time last_odom_time = this->now();
            static bool first_odom_update = true;

            auto current_time = this->now();
                
                // 初始化时间
                if (first_odom_update) 
                {
                    last_odom_time = current_time;
                    prev_fl = fl; prev_fr = fr; prev_rl = rl; prev_rr = rr;
                    first_odom_update = false;
                    return;
                }
                
                // 计算时间间隔
                double dt = (current_time - last_odom_time).seconds();
                if (dt <= 0) return;
                
                last_odom_time = current_time;

                // 处理编码器溢出 (假设是16位有符号编码器)
                    auto delta_with_overflow = [](int16_t current, int16_t previous) -> int32_t 
                {
                    int32_t current32 = static_cast<int32_t>(current);
                    int32_t previous32 = static_cast<int32_t>(previous);
                    int32_t diff = current32 - previous32;
                    
                    // 处理16位有符号整数溢出
                    if (diff > 32767) {
                        diff -= 65536;
                    } else if (diff < -32768) {
                        diff += 65536;
                    }
                    return diff;
                };

                // 计算 delta 脉冲
                int32_t d_fl = delta_with_overflow(fl, prev_fl);
                int32_t d_fr = delta_with_overflow(fr, prev_fr);
                int32_t d_rl = delta_with_overflow(rl, prev_rl);
                int32_t d_rr = delta_with_overflow(rr, prev_rr);
                
                prev_fl = fl; prev_fr = fr; prev_rl = rl; prev_rr = rr;

                // 机器人参数 (需要根据实际情况调整)
                double ticks_per_rev = 3200.0;    // 编码器每转脉冲数
                double wheel_radius = 0.038;       // 轮子半径 (米)
                double wheel_circumference = 2.0 * M_PI * wheel_radius;  // 轮子周长
                
                // 机器人几何参数
                double track_width = 0.226;        // 左右轮距 (米)

                // 转换为实际位移 (米)
                double dl_left = (d_fl / ticks_per_rev) * wheel_circumference;
                double dr_left = (d_rl / ticks_per_rev) * wheel_circumference;
                double dl_right = (d_fr / ticks_per_rev) * wheel_circumference;
                double dr_right = (d_rr / ticks_per_rev) * wheel_circumference;

                // 取同侧轮子的平均值 (改进的差分驱动模型)
                double left_distance = (dl_left + dr_left) / 2.0;
                double right_distance = (dl_right + dr_right) / 2.0;

                // 计算线位移和角位移
                double linear_distance = (left_distance + right_distance) / 2.0;
                double angular_distance = (right_distance - left_distance) / track_width;

                // 更新位姿
                yaw += angular_distance;

                // 归一化角度到 [-π, π]
                while (yaw > M_PI) yaw -= 2.0 * M_PI;
                while (yaw < -M_PI) yaw += 2.0 * M_PI;
                
                x += linear_distance * cos(yaw);
                y += linear_distance * sin(yaw);

                // 计算速度
                double vx = linear_distance / dt;
                double vz = -angular_distance / dt;

                // 发布 odom
                publish_odom(x, y, yaw, vx, vz);
        }

//=====================================================================================================================================

        //发布里程计消息和TF变换
        void publish_odom(double x,double y,double yaw,double vx,double vz)
        {
            nav_msgs::msg::Odometry odom_msg; //创建里程计消息对象，准备往里面填东西

            //补全帧 ID 和 时间戳
            odom_msg.header.frame_id = "odom";//父坐标系
            odom_msg.child_frame_id = "base_link";//子坐标系
            odom_msg.header.stamp = this->now();//odom_msg这条消息的时间戳

            //填位置
            odom_msg.pose.pose.position.x = x;
            odom_msg.pose.pose.position.y = y;

            //yaw转四元数
            tf2::Quaternion q;
            q.setRPY(0,0,yaw);// roll=0, pitch=0, yaw=yaw

            odom_msg.pose.pose.orientation.x = q.x();
            odom_msg.pose.pose.orientation.y = q.y();
            odom_msg.pose.pose.orientation.z = q.z();
            odom_msg.pose.pose.orientation.w = q.w();

                
            //填速度
            odom_msg.twist.twist.linear.x = vx;
            odom_msg.twist.twist.angular.z = vz;

            //协方差 (需要按照实际情况调整)
            constexpr double pc = 1e-2;   // 位置协方差
            constexpr double tc = 1e-1;   // 角度协方差
            constexpr double vc = 1e-1;   // 速度协方差
            constexpr double wc = 1e-1;   // 角速度协方差
            
            odom_msg.pose.covariance = {pc, 0, 0, 0, 0, 0,
                                        0, pc, 0, 0, 0, 0,
                                        0, 0, pc, 0, 0, 0,
                                        0, 0, 0, tc, 0, 0,
                                        0, 0, 0, 0, tc, 0,
                                        0, 0, 0, 0, 0, tc};
                                        
            odom_msg.twist.covariance = {vc, 0, 0, 0, 0, 0,
                                        0, vc, 0, 0, 0, 0,
                                        0, 0, vc, 0, 0, 0,
                                        0, 0, 0, wc, 0, 0,
                                        0, 0, 0, 0, wc, 0,
                                        0, 0, 0, 0, 0, wc};

            //7、发布odom
            odom_pub_->publish(odom_msg);
            RCLCPP_INFO(this->get_logger(), "发布 odom: x = %.2f, y = %.2f, yaw = %.2f, vx = %.2f, vz = %.2f", x, y, yaw, vx, vz);

            //8、广播tf
            // geometry_msgs::msg::TransformStamped t;
            // t.header.frame_id = "odom";
            // t.child_frame_id = "base_link";//child_frame_id 必须跟 URDF 里的 link 名字完全一致（大小写敏感）
            // t.transform.translation.x = x;
            // t.transform.translation.y = y;
            // t.transform.translation.z = 0.0;
            // t.transform.rotation = odom_msg.pose.pose.orientation;
            // tf_broadcaster_->sendTransform(t);
        }

    //声明里程计、IMU发布器
    rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_pub_;//发布消息类型为nav_msgs::msg::Odometry
    rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr imu_pub_;//发布消息类型为nav_msgs::msg::Odometry

    //定时器
    rclcpp::TimerBase::SharedPtr timer_;

    //声明所有串口对象
    LibSerial::SerialPort ser_;
    LibSerial::SerialPort ser2_;

    //广播器
    std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;

    //IMU数据存储
    double acceleration_x_ = 0.0, acceleration_y_ = 0.0, acceleration_z_ = 0.0;
    double angular_velocity_x_ = 0.0, angular_velocity_y_ = 0.0, angular_velocity_z_ = 0.0;
    double roll_ = 0.0, pitch_ = 0.0, yaw_ = 0.0;
    bool has_accel_ = false, has_gyro_ = false, has_angle_ = false;

};

int main(int argc, char ** argv)
{
    rclcpp::init(argc,argv);
    rclcpp::spin(std::make_shared<Get_Data_Node>());
    rclcpp::shutdown();
    return 0;
}