  #include "rclcpp/rclcpp.hpp"
  #include "geometry_msgs/msg/twist.hpp" /*速度数据*/
  #include <libserial/SerialPort.h>
  #include <sstream>
  #include <string>
  #include <iomanip>

  class VehicleDriverNode : public rclcpp::Node
  {
  public: 
      VehicleDriverNode() : Node("vehicle_driver_node")
      {
        //=============================================================参数化========================================================
        std::string dev = this->declare_parameter("serial.device", "/dev/ttyUSB3");
        int baud        = this->declare_parameter("serial.baud", 115200);
        int vtime_ds    = this->declare_parameter("serial.vtime_ds", 10);
        std::string cmd = this->declare_parameter("topics.cmd_vel", "/cmd_vel");
        //=============================================================参数化========================================================
              
        //创建订阅者，订阅cmd_vel话题
        cmd_vel_subscriber_ = this->create_subscription<geometry_msgs::msg::Twist>(cmd,10,std::bind(&VehicleDriverNode::cmd_vel_callback,this,std::placeholders::_1));

          //std::bind用于绑定成员函数（此处是cmd_vel_callback）到特定对象（这里是this，即 VehicleDriverNode 实例）
          //std::placeholders::_1的_1表示cmd_vel_callback函数的第一个参数会被传递进来
          //并不是每次都需要使用 std::placeholders::_1，它只是在你要绑定带参数的成员函数时要有

        //打开串口通信
        try 
        {
          ser_.Open(dev);
          ser_.SetBaudRate(static_cast<LibSerial::BaudRate>(baud));
          ser_.SetVTime(vtime_ds);
          if (ser_.IsOpen()) 
          {
            RCLCPP_INFO(this->get_logger(), "底盘串口已打开: %s, baud=%d, vtime=%d ds", dev.c_str(), baud, vtime_ds);
          } 
          else 
          {
            RCLCPP_ERROR(this->get_logger(), "串口打开失败: %s", dev.c_str());
          }
        } 
        catch (const std::exception& e) 
        {
          RCLCPP_ERROR(this->get_logger(), "串口初始化异常: %s", e.what());
        }
      }

      ~VehicleDriverNode() override
      {
        try 
        {
          if (ser_.IsOpen()) 
          {
            ser_.Close();
            RCLCPP_INFO(this->get_logger(), "底盘串口已关闭");
          }
        } 
        catch (const std::exception& e) 
        {
          RCLCPP_ERROR(this->get_logger(), "关闭底盘串口出错: %s", e.what());
        }
      }

  private:
      //处理速度指令的回调
      void cmd_vel_callback(const geometry_msgs::msg::Twist::SharedPtr msg)
      {
        //两行代码提取了从 cmd_vel 话题接收到的 Twist 消息中的 线速度（linear.x）、 角速度（angular.z）
        double linear_x =  msg->linear.x;
        double linear_y =  msg->linear.y; 
        double angular_v = msg->angular.z;

        //将数据转化为串口指令
        std::string command = create_serial_command(linear_x, linear_y,angular_v);

        //发送串口指令
        if(ser_.IsOpen())
        {
            ser_.Write(command);//将生成的串口指令发送到小车的控制硬件，write 是串口写入数据的方法
            RCLCPP_INFO(this->get_logger(),"发送指令：%s",command.c_str());//将指令转化为c格式数据到终端
        }
      }

      //create_serial_command 函数根据线速度和角速度生成一个适合硬件的串口指令
      std::string create_serial_command(float linear_x, float linear_y, float angular_v)
      {
        // 将三个浮点数格式化为固定长度的字符串
        std::stringstream ss;
        ss << std::fixed << std::setprecision(3);
        
        // 每个浮点数格式化为6字符宽度（包括符号和小数点）
        ss << std::setw(6) << linear_x;
        ss << std::setw(6) << linear_y; 
        ss << std::setw(6) << angular_v;
        
        std::string command_content = ss.str();
        
        // 移除多余空格，确保总长度正确
        // 这里假设每个数都是6字符，总共18字符
        if (command_content.length() != 18) 
        {
            RCLCPP_WARN(this->get_logger(), "数据长度异常: %zu", command_content.length());
            // 截断或填充到18字符
            command_content.resize(18, ' ');
        }
        // 构建完整指令: # + 2(长度) + 18字符数据 + !
        return "#2" + command_content + "!";
      };

        rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_subscriber_ ;//声明了一个名为cmd_vel_subscriber_的订阅者，也就是初始化，对这个cmd_vel_subscrption的实现在最上面
        LibSerial::SerialPort ser_;  // 创建一个串口对象
   };

  int main(int argc, char ** argv)
  {
    rclcpp::init(argc,argv);
    rclcpp::spin(std::make_shared<VehicleDriverNode>());
    rclcpp::shutdown();
    return 0;
  }