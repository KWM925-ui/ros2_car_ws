#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_msgs/msg/bool.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <rclcpp/qos.hpp>
#include <string>
#include <chrono>
#include <libserial/SerialPort.h>
#include <vector>
#include <algorithm>

enum class ArmState
{
    IDLE,
    
    //取料状态序列（原料区 → 机器人）
    PICK_WAIT_COLOR,
    PICK_LIFT_UP,
    JIAZHU_1,
    PICK_GRIP_MATERIAL,
    PICK_ROTATE_TO_PROCESS,
    PICK_TURNTABLE_ROTATE,
    
    //放置状态序列（机器人 → 粗加工区）
    PLACE_TO_PROCESS_WAIT,
    PLACE_TO_PROCESS_GRIP,
    JIAZHU_2,
    PLACE_TO_PROCESS_ROTATE,
    PLACE_TO_PROCESS_RELEASE,
    
    //从加工区取料序列（粗加工区 → 机器人）
    PICK_FROM_PROCESS_WAIT_CIRCLE,
    PICK_FROM_PROCESS_LIFT,
    PICK_FROM_PROCESS_GRIP,
    WAIT_AFTER_LIFT,
    PICK_FROM_PROCESS_ROTATE,
    
    //放置到暂存区序列（机器人 → 暂存区）
    PLACE_TO_STORAGE_WAIT_CIRCLE,
    PLACE_TO_STORAGE_LIFT,
    JIAZHU_3,
    PLACE_TO_STORAGE_GRIP,
    PLACE_TO_STORAGE_RELEASE,
    
    BATCH_COMPLETE,
    FINISH
};

class ArmController : public rclcpp::Node
{
public:
    ArmController() : Node("arm_controller_node")
    {
//=============================================================参数化========================================================
        //串口
        serial_dev_  = this->declare_parameter<std::string>("serial.device", "/dev/ttyUSB2");
        serial_baud_ = this->declare_parameter<int>("serial.baud", 115200);

        // 话题
        pick_wait_timeout_      = this->declare_parameter("durations_s.pick_wait_timeout", 30.0);
        pick_lift_up_s_         = this->declare_parameter("durations_s.pick_lift_up", 1.5);
        jiazhu1_s_              = this->declare_parameter("durations_s.jiazhu1", 2.0);
        pick_grip_s_            = this->declare_parameter("durations_s.pick_grip", 1.0);
        rotate_to_proc_s_       = this->declare_parameter("durations_s.rotate_to_process", 1.5);
        turntable_rotate_s_     = this->declare_parameter("durations_s.turntable_rotate", 1.5);
        place_release_s_        = this->declare_parameter("durations_s.place_release", 0.75);
        pick_from_process_lift_s_= this->declare_parameter("durations_s.pick_from_process_lift", 1.0);
        pick_from_process_grip_s_= this->declare_parameter("durations_s.pick_from_process_grip", 1.5);
        wait_after_lift_s_      = this->declare_parameter("durations_s.wait_after_lift", 0.5);
        pick_from_process_rotate_s_ = this->declare_parameter("durations_s.pick_from_process_rotate", 1.0);
        place_to_storage_lift_s_    = this->declare_parameter("durations_s.place_to_storage_lift", 2.0);
        jiazhu3_s_              = this->declare_parameter("durations_s.jiazhu3", 1.0);
        batch_complete_wait_s_  = this->declare_parameter("durations_s.batch_complete_wait", 2.0);
        finish_wait_s_          = this->declare_parameter("durations_s.finish_wait", 2.0);

        // 舵机高度
        h_pick_     = this->declare_parameter("servo.height_pick",    -20);
        h_carry_    = this->declare_parameter("servo.height_carry",    40);
        htaoshang_  = this->declare_parameter("servo.height套上",      30); // 注意：与 YAML 完全一致
        h_release_  = this->declare_parameter("servo.height_release", -20);

        topic_arm_command_  = this->declare_parameter<std::string>("topics.arm_command",   "/arm_command");
        topic_arm_status_   = this->declare_parameter<std::string>("topics.arm_status",    "/arm_status");
        topic_arm_done_     = this->declare_parameter<std::string>("topics.arm_completed", "/arm_action_completed");
        topic_detected_col_ = this->declare_parameter<std::string>("topics.detected_color","/detected_color"); 

//=============================================================参数化========================================================

        // 初始化串口 - 舵机控制串口        
        try 
        {
            serial_port_.Open(serial_dev_);
            serial_port_.SetBaudRate(static_cast<LibSerial::BaudRate>(serial_baud_));
            RCLCPP_INFO(this->get_logger(), "舵机串口已打开: %s, baud=%d", serial_dev_.c_str(), serial_baud_);
        } 
        catch (const std::exception &e) 
        {
            RCLCPP_ERROR(this->get_logger(), "无法打开舵机串口 %s: %s", serial_dev_.c_str(), e.what());
        }
        //订阅视觉消息
        detected_color_sub_ = this->create_subscription<std_msgs::msg::String>(topic_detected_col_, 10, std::bind(&ArmController::detected_color_callback, this, std::placeholders::_1));        //circle_sub_ =  this->create_subscription<std_msgs::msg::String>("/circle_position", 10, std::bind(&ArmController::circle_callback, this, std::placeholders::_1));

        //订阅状态机指令
        arm_command_sub_ = this->create_subscription<std_msgs::msg::String>(topic_arm_command_, 10, std::bind(&ArmController::arm_command_callback, this, std::placeholders::_1));

        // 发布机械臂状态
        arm_status_pub_ = this->create_publisher<std_msgs::msg::String>(topic_arm_status_, 10);
        arm_completed_pub_ = this->create_publisher<std_msgs::msg::Bool>(topic_arm_done_, 10);
            
        // 状态机定时器
        state_machine_timer_ = this->create_wall_timer(std::chrono::milliseconds(50),std::bind(&ArmController::state_machine_loop, this));        

        // 初始化状态
        current_state_ = ArmState::IDLE;
        material_count_ = 0;
        target_colors_.clear();
        current_color_index_ = 0;
        // 舵机初始位置
        current_platform_addition_ = 1;     // 云台位置 (1前、2左、3后中、4后右)
        current_lift_height_ = 0;        // 升降高度
        current_grip_state_ = 1;         // 夹子状态 (1:松开, 2:夹紧)
        current_detected_color_.clear();        
        
        RCLCPP_INFO(this->get_logger(), "机械臂节点启动");
    }

    ~ArmController() 
    {
        try 
        {
            if (serial_port_.IsOpen()) 
            {
                serial_port_.Close();
                RCLCPP_INFO(this->get_logger(), "舵机串口已关闭");
            }
        } 
        catch (const std::exception &e) 
        {
            RCLCPP_ERROR(this->get_logger(), "关闭舵机串口时出错: %s", e.what());
        }
    }

private:
    // 串口
    LibSerial::SerialPort serial_port_;
    std::string serial_dev_;
    int serial_baud_;

    // 话题（参数注入）
    std::string topic_arm_command_;
    std::string topic_arm_status_;
    std::string topic_arm_done_;
    std::string topic_detected_col_;

    // 通信
    rclcpp::Subscription<std_msgs::msg::String>::SharedPtr arm_command_sub_;
    rclcpp::Subscription<std_msgs::msg::String>::SharedPtr detected_color_sub_;
    rclcpp::Publisher<std_msgs::msg::String>::SharedPtr arm_status_pub_;
    rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr arm_completed_pub_;
    rclcpp::TimerBase::SharedPtr state_machine_timer_;

    // 状态
    ArmState current_state_;
    int material_count_ = 0;
    int current_color_index_ = 0;
    std::vector<std::string> target_colors_;
    std::string current_detected_color_ = "";
    rclcpp::Time state_start_time_;

    // 舵机当前位置
    int current_platform_addition_;
    int current_lift_height_;
    int current_grip_state_;

    // 已有参数对应的成员
    double pick_wait_timeout_;
    double pick_lift_up_s_;
    double jiazhu1_s_;
    double pick_grip_s_;
    double rotate_to_proc_s_;
    double turntable_rotate_s_;
    double place_release_s_;
    double pick_from_process_lift_s_;
    double pick_from_process_grip_s_;
    double wait_after_lift_s_;
    double pick_from_process_rotate_s_;
    double place_to_storage_lift_s_;
    double jiazhu3_s_;
    double batch_complete_wait_s_;
    double finish_wait_s_;
    int h_pick_;
    int h_carry_;
    int htaoshang_;
    int h_release_;
    
    // 舵机控制函数
    void send_servo_command(int platform_addition, int lift_height, int grip_state) 
    {
        if (!serial_port_.IsOpen()) 
        {
            RCLCPP_WARN(this->get_logger(), "串口未打开，无法发送舵机指令");
            return;
        }

        int8_t lift = static_cast<int8_t>(std::clamp(lift_height, -127, 127));

        // 构建指令数据 - 3个uint8_t
        uint8_t data[3] = 
        {
            static_cast<int8_t>(platform_addition), 
            static_cast<int8_t>(lift),
            static_cast<int8_t>(grip_state)
        };

        // 构建完整指令: # + 1(长度) + 3个数据字节 + !
        std::vector<int8_t> command;
        command.push_back('#');   // 起始符
        command.push_back(1);     // 长度字段，固定为1表示后面有3个数据字节
        command.insert(command.end(), data, data + 3); // 添加3个数据字节
        command.push_back('!');   // 结束符

        try
        {
            serial_port_.Write(command);
            
            // 更新当前位置
            current_platform_addition_ = platform_addition;
            current_lift_height_ = lift_height;
            current_grip_state_ = grip_state;
        }
        catch (const std::exception &e) 
        {
            RCLCPP_ERROR(this->get_logger(), "舵机指令发送失败: %s", e.what());
        }
    }

    std::string format_3digit(int value) 
    {
        value = std::max(0, std::min(999, value));
        std::string str = std::to_string(value);
        while (str.length() < 3) str = "0" + str;
        return str;
    }
                
    // 状态机处理
    void state_machine_loop() 
    {
        switch (current_state_) 
        {
            case ArmState::IDLE:
                handle_idle_state();
                break;
                
            // 取料状态序列
            case ArmState::PICK_WAIT_COLOR:
                handle_pick_wait_color_state();
                break;
            case ArmState::PICK_LIFT_UP:
                handle_pick_lift_up_state();
                break;
            case ArmState::JIAZHU_1:
                handle_jiazhu_1_state();
                break;
            case ArmState::PICK_GRIP_MATERIAL:
                handle_pick_grip_material_state();
                break;
            case ArmState::PICK_ROTATE_TO_PROCESS:
                handle_pick_rotate_to_process_state();
                break;
            case ArmState::PICK_TURNTABLE_ROTATE:
                handle_pick_turntable_rotate_state();
                break;
                
            // 放置到粗加工区序列
            case ArmState::PLACE_TO_PROCESS_WAIT:
                handle_place_to_process_wait_state();
                break;
            case ArmState::PLACE_TO_PROCESS_GRIP:
                handle_place_to_process_grip_state();
                break;
            case ArmState::JIAZHU_2:
                handle_jiazhu_2_state();
                break;
            case ArmState::PLACE_TO_PROCESS_ROTATE:
                handle_place_to_process_rotate_state();
                break;
            case ArmState::PLACE_TO_PROCESS_RELEASE:
                handle_place_to_process_release_state();
                break;
                
            // 从加工区取料序列
            case ArmState::PICK_FROM_PROCESS_WAIT_CIRCLE:
                handle_pick_from_process_wait_circle_state();
                break;
            case ArmState::PICK_FROM_PROCESS_LIFT:
                handle_pick_from_process_lift_state();
                break;
            case ArmState::PICK_FROM_PROCESS_GRIP:
                handle_pick_from_process_grip_state();
                break;
            case ArmState::WAIT_AFTER_LIFT:
                handle_wait_after_lift_state();
                break;
            case ArmState::PICK_FROM_PROCESS_ROTATE:
                handle_pick_from_process_rotate_state();
                break;
                
            // 放置到暂存区序列
            case ArmState::PLACE_TO_STORAGE_WAIT_CIRCLE:
                handle_place_to_storage_wait_circle_state();
                break;
            case ArmState::PLACE_TO_STORAGE_LIFT:
                handle_place_to_storage_lift_state();
                break;
            case ArmState::JIAZHU_3:
                handle_jiazhu_3_state();
                break;
            case ArmState::PLACE_TO_STORAGE_GRIP:
                handle_place_to_storage_grip_state();
                break;
            case ArmState::PLACE_TO_STORAGE_RELEASE:
                handle_place_to_storage_release_state();
                break;
            case ArmState::BATCH_COMPLETE:
                handle_batch_complete_state();
                break;
            case ArmState::FINISH:
                handle_finish_state();
                break;
        }
    }

 // ========== 通用状态处理 ==========

    void handle_idle_state() 
    {
        // 等待指令，保持所有舵机在初始位置
        send_servo_command(1, 0, 1);
        publish_arm_status("IDLE");
    }

  // ========== 原料区取物料状态处理 ==========
    
    //等待颜色识别节点检测到当前目标颜色
    void handle_pick_wait_color_state() 
    {
        publish_arm_status("PICK_WAIT_COLOR");

        if (current_color_index_ >= target_colors_.size())
        {
            current_state_ = ArmState::BATCH_COMPLETE;
            return;
        }

        auto elapsed = this->now() - state_start_time_;

        // 添加超时检查
        if (elapsed.seconds() > pick_wait_timeout_) 
        {
            RCLCPP_WARN(this->get_logger(), "等待颜色识别超时，跳过当前颜色");
            current_color_index_++;
            if (current_color_index_ < target_colors_.size()) 
            {
                current_state_ = ArmState::PICK_WAIT_COLOR;
                state_start_time_ = this->now();
            } 
            else
            {
                current_state_ = ArmState::BATCH_COMPLETE;
            }
            return;
        }
        
        // 等待识别到当前目标颜色的物料
        if (current_color_index_ < target_colors_.size() && current_detected_color_ == target_colors_[current_color_index_]) 
        {
            RCLCPP_INFO(this->get_logger(), "检测到目标颜色[%d/%zu]: %s", current_color_index_ + 1, target_colors_.size(), target_colors_[current_color_index_].c_str());
            current_detected_color_.clear();  // 清掉，防止重复触发
            current_state_ = ArmState::PICK_LIFT_UP;
            state_start_time_ = this->now();
        }
        else
        {
            RCLCPP_DEBUG(this->get_logger(), "等待目标颜色[%d/%zu]: %s, 当前颜色: %s", current_color_index_ + 1, target_colors_.size(), target_colors_[current_color_index_].c_str(), current_detected_color_.c_str());
        }
    }
    
    void handle_pick_lift_up_state() 
    {
        publish_arm_status("PICK_LIFT_UP");
        
        auto elapsed = this->now() - state_start_time_;
        if (elapsed.seconds() >= pick_lift_up_s_) 
        {
            current_state_ = ArmState::JIAZHU_1;
            state_start_time_ = this->now();
            send_servo_command(current_platform_addition_, h_pick_, 1);// 保持高度，准备夹取 
        }
    }

    void handle_jiazhu_1_state()
    {
        publish_arm_status("JIAZHU_1");

        auto elapsed = this->now() - state_start_time_;
        if (elapsed.seconds() >= jiazhu1_s_) 
        {
            current_state_ = ArmState::PICK_GRIP_MATERIAL;
            state_start_time_ = this->now();
            send_servo_command(current_platform_addition_, h_pick_, 2);//夹住
        }
    }
    
    // 控制夹子舵机夹紧物料
    void handle_pick_grip_material_state() 
    {
        publish_arm_status("PICK_GRIP_MATERIAL");
        
        auto elapsed = this->now() - state_start_time_;
        
        if (elapsed.seconds() >= pick_grip_s_) 
        {
            // 夹取完成，开始旋转
            RCLCPP_INFO(this->get_logger(), "夹取完成，开始旋转到加工区");
            current_state_ = ArmState::PICK_ROTATE_TO_PROCESS;
            state_start_time_ = this->now();
            current_platform_addition_ += 1;
            send_servo_command(current_platform_addition_, h_carry_, 2);// 旋转时保持夹紧
        }
    }

    void handle_pick_rotate_to_process_state() 
    {
        publish_arm_status("PICK_ROTATE_TO_PROCESS");
        
        // 等待1.5秒旋转完成
        auto elapsed = this->now() - state_start_time_;
        if (elapsed.seconds() >= rotate_to_proc_s_) 
        {
            current_state_ = ArmState::PICK_TURNTABLE_ROTATE;
            state_start_time_ = this->now();
            send_servo_command(current_platform_addition_, h_carry_, 1);//放下   
            current_color_index_++;  // 移动到下一个颜色        
        }

    }

    // 准备下一个物料
    void handle_pick_turntable_rotate_state() 
    {
        publish_arm_status("PICK_TURNTABLE_ROTATE");
        
        auto elapsed = this->now() - state_start_time_;
        if (elapsed.seconds() >= turntable_rotate_s_) 
        {
            send_servo_command(1, 0, 1);

            if (current_color_index_ < target_colors_.size()) 
            {
                // 还有更多物料，继续取下一个
                current_state_ = ArmState::PICK_WAIT_COLOR;
                RCLCPP_INFO(this->get_logger(), "准备取下一个物料[%d/%zu]", current_color_index_ + 1, target_colors_.size());
            } 
            else 
            {
                // 批次完成
                current_state_ = ArmState::BATCH_COMPLETE;
                RCLCPP_INFO(this->get_logger(), "批次取料完成"); 
                current_platform_addition_ = 1; // 复位云台位置
            }
            state_start_time_ = this->now();
        }
    }

    // ========== 放物料状态处理 ==========

    //等待色环识别节点检测到目标色环
    void handle_place_to_process_wait_state() 
    {
        publish_arm_status("PLACE_TO_PROCESS_WAIT");

        // 直接进入夹取状态，因为状态机已经完成颜色匹配和位置微调
        current_state_ = ArmState::PLACE_TO_PROCESS_GRIP;
        state_start_time_ = this->now();
        current_platform_addition_ += 1;
        send_servo_command(current_platform_addition_, h_carry_, 1);  // 抬升到取料高度
    }

    // 控制夹子舵机夹紧物料
    void handle_place_to_process_grip_state() 
    {
        publish_arm_status("PLACE_TO_PROCESS_GRIP");
        
        auto elapsed = this->now() - state_start_time_;

        if (elapsed.seconds() >= pick_grip_s_) 
        {
            current_state_ = ArmState::JIAZHU_2;
            state_start_time_ = this->now();
            send_servo_command(current_platform_addition_, htaoshang_, 1); //将夹子“套上”
        }
    }

    void handle_jiazhu_2_state()
    {
        publish_arm_status("JIAZHU_2");
        
        auto elapsed = this->now() - state_start_time_;

        if (elapsed.seconds() >= pick_grip_s_) 
        {
            current_state_ = ArmState::PLACE_TO_PROCESS_ROTATE;
            state_start_time_ = this->now();
            send_servo_command(current_platform_addition_, htaoshang_, 2); //夹好
        }
    }

    // 控制云台旋转回去
    void handle_place_to_process_rotate_state() 
    {
        publish_arm_status("PLACE_TO_PROCESS_ROTATE");
        
        auto elapsed = this->now() - state_start_time_;
        if (elapsed.seconds() >= rotate_to_proc_s_) 
        {
            current_state_ = ArmState::PLACE_TO_PROCESS_RELEASE;
            state_start_time_ = this->now();
            send_servo_command(1, h_release_, 2);
        }
    }

    // 控制夹子舵机松开物料
    void handle_place_to_process_release_state() 
    {
        publish_arm_status("PLACE_TO_PROCESS_RELEASE");
        
        auto elapsed = this->now() - state_start_time_;
        if (elapsed.seconds() >= place_release_s_) 
        {
            //放下物料
            send_servo_command(1, h_release_, 1);
            // 当前物料放置完成，索引下移
            current_color_index_++;

            if (current_color_index_ < target_colors_.size()) 
            {
                // 还有更多物料要放置
                current_state_ = ArmState::PLACE_TO_PROCESS_WAIT;
                RCLCPP_INFO(this->get_logger(), "准备放置下一个物料[%d/%zu]", current_color_index_ + 1, target_colors_.size());
            }
            else 
            {
                // 批次完成
                current_state_ = ArmState::BATCH_COMPLETE;
                material_count_ = 0;
                current_color_index_ = 0;
                current_platform_addition_ = 1; // 云台复位
                RCLCPP_INFO(this->get_logger(), "放置批次完成");
                send_servo_command(current_platform_addition_, 0, 1);
            }

            state_start_time_ = this->now();
        }
    }

    // 从加工区取料序列
    void handle_pick_from_process_wait_circle_state() 
    {
        publish_arm_status("PICK_FROM_PROCESS_WAIT_CIRCLE");

        if (current_color_index_ >= target_colors_.size())
        {
            current_state_ = ArmState::BATCH_COMPLETE;
            return;
        }
        
        if (current_color_index_ < target_colors_.size() && current_detected_color_ == target_colors_[current_color_index_]) 
        {
            RCLCPP_INFO(this->get_logger(), "检测到目标颜色[%d/%zu]: %s, 开始放置", current_color_index_ + 1, target_colors_.size(), target_colors_[current_color_index_].c_str());
            current_detected_color_.clear();  // 清掉，防止重复触发
            current_state_ = ArmState::PICK_FROM_PROCESS_LIFT;
            state_start_time_ = this->now();
            send_servo_command(1, h_pick_, 1);//套上
        }
        else
        {
            RCLCPP_DEBUG(this->get_logger(), "等待颜色：%s",target_colors_[current_color_index_].c_str());
        }
    }

    //夹上
    void handle_pick_from_process_lift_state() 
    {
        publish_arm_status("PICK_FROM_PROCESS_LIFT");
        
        auto elapsed = this->now() - state_start_time_;
        if (elapsed.seconds() >= pick_from_process_lift_s_) 
        {
            current_state_ = ArmState::PICK_FROM_PROCESS_GRIP;
            state_start_time_ = this->now();
            send_servo_command(1, h_pick_, 2);
        }
    }

    void handle_pick_from_process_grip_state() 
    {
        publish_arm_status("PICK_FROM_PROCESS_GRIP");
        
        auto elapsed = this->now() - state_start_time_;
        if (elapsed.seconds() >= pick_from_process_grip_s_) 
        {
            current_state_ = ArmState::WAIT_AFTER_LIFT;
            state_start_time_ = this->now();
            current_platform_addition_ += 1;
            send_servo_command(current_platform_addition_, h_carry_, 2);
        }
    }

    void handle_wait_after_lift_state() 
    {
        publish_arm_status("WAIT_AFTER_LIFT");
        
        auto elapsed = this->now() - state_start_time_;
        if (elapsed.seconds() >= wait_after_lift_s_) 
        {
            current_state_ = ArmState::PICK_FROM_PROCESS_ROTATE;
            state_start_time_ = this->now();
            send_servo_command(current_platform_addition_, h_carry_, 1);
        }
    }

    void handle_pick_from_process_rotate_state() 
    {
        publish_arm_status("PICK_FROM_PROCESS_ROTATE");
        
        auto elapsed = this->now() - state_start_time_;
        if (elapsed.seconds() >= pick_from_process_rotate_s_) 
        {
            material_count_++;
            current_color_index_++;
            send_servo_command(1, 0, 1);
            if (material_count_ < 3) 
            {
                RCLCPP_INFO(this->get_logger(),"未完成!");
                current_state_ = ArmState::PICK_FROM_PROCESS_WAIT_CIRCLE;
            }
            else 
            {
                current_state_ = ArmState::BATCH_COMPLETE;
                material_count_ = 0;
                current_color_index_ = 0;
                current_platform_addition_ = 1; // 云台复位
                RCLCPP_INFO(this->get_logger(), "批次取料完成");
                send_servo_command(current_platform_addition_, 0, 1);
            }
            state_start_time_ = this->now();
        }
    }

    // 放置到暂存区序列
    void handle_place_to_storage_wait_circle_state() 
    {
        publish_arm_status("PLACE_TO_STORAGE_WAIT_CIRCLE");

        // 直接进入夹取状态，因为状态机已经完成颜色匹配和位置微调
        current_state_ = ArmState::PLACE_TO_STORAGE_LIFT;
        state_start_time_ = this->now();
        current_platform_addition_ += 1;
        send_servo_command(current_platform_addition_, h_carry_, 1);  
    }

    void handle_place_to_storage_lift_state() 
    {
        publish_arm_status("PLACE_TO_STORAGE_LIFT");
        
        auto elapsed = this->now() - state_start_time_;

        if (elapsed.seconds() >= place_to_storage_lift_s_) 
        {
            current_state_ = ArmState::JIAZHU_3;
            state_start_time_ = this->now();
            send_servo_command(current_platform_addition_, htaoshang_, 1); //将夹子“套上”
        }
    }

    void handle_jiazhu_3_state()
    {
        publish_arm_status("JIAZHU_3");
        
        auto elapsed = this->now() - state_start_time_;

        if (elapsed.seconds() >= jiazhu3_s_) 
        {
            current_state_ = ArmState::PLACE_TO_STORAGE_GRIP;
            state_start_time_ = this->now();
            send_servo_command(current_platform_addition_, htaoshang_, 2); //夹好
        }
    }

    void handle_place_to_storage_grip_state() 
    {
        publish_arm_status("PLACE_TO_STORAGE_GRIP");
        
        auto elapsed = this->now() - state_start_time_;
        if (elapsed.seconds() >= pick_grip_s_) 
        {
            current_state_ = ArmState::PLACE_TO_STORAGE_RELEASE;
            state_start_time_ = this->now();
            
            send_servo_command(1, h_release_, 2);        
        }
    }

    void handle_place_to_storage_release_state() 
    {
        publish_arm_status("PLACE_TO_STORAGE_RELEASE");
        
        auto elapsed = this->now() - state_start_time_;
        if (elapsed.seconds() >= wait_after_lift_s_) 
        {
            current_color_index_++; 
            send_servo_command(1, 0, 1);

            if (current_color_index_ < target_colors_.size()) 
            {
                current_state_ = ArmState::PLACE_TO_STORAGE_WAIT_CIRCLE;
                RCLCPP_INFO(this->get_logger(), "准备放置下一个物料到暂存区[%d/%zu]", current_color_index_ + 1, target_colors_.size());
            }
            else 
            {
                current_state_ = ArmState::BATCH_COMPLETE;
                RCLCPP_INFO(this->get_logger(), "放置到暂存区批次完成");
                current_color_index_ = 0;
                material_count_ = 0;
                current_platform_addition_ = 1;
            }
            state_start_time_ = this->now();
        }
    }

    void handle_batch_complete_state() 
    {
        publish_arm_status("BATCH_COMPLETE");
        auto elapsed = this->now() - state_start_time_;

        if (elapsed.seconds() >= batch_complete_wait_s_) 
        {
            // 发送完成信号
            auto completed_msg = std_msgs::msg::Bool();
            completed_msg.data = true;
            arm_completed_pub_->publish(completed_msg);
            
            current_state_ = ArmState::IDLE;
            material_count_ = 0;
            current_color_index_ = 0;
        }
    }

    void handle_finish_state() 
    {
        auto elapsed = this->now() - state_start_time_;
        
        if (elapsed.seconds() >= finish_wait_s_) 
        {
            send_servo_command(1, 0, 1);
            // 发送完成信号
            auto completed_msg = std_msgs::msg::Bool();
            completed_msg.data = true;
            arm_completed_pub_->publish(completed_msg);
            
            current_state_ = ArmState::IDLE;
            RCLCPP_INFO(this->get_logger(), "任务完成，机械臂已复位");
        }
    }
    
    // ===================回调函数=======================

    void color_callback(const std_msgs::msg::String::SharedPtr msg) 
    {
        current_detected_color_ = msg->data;// 把字符串存进 current_detected_color_ 
        RCLCPP_DEBUG(this->get_logger(), "接收到颜色: %s", current_detected_color_.c_str());
    }
    
    // void circle_callback(const std_msgs::msg::String::SharedPtr msg) 
    // {
    //     current_detected_color_ = msg->data;// 把字符串存进 detectcurrent_detected_color_ed_circle_ 
    //     RCLCPP_DEBUG(this->get_logger(), "接收到色环信息: %s", current_detected_color_.c_str());
    // }

    void detected_color_callback(const std_msgs::msg::String::SharedPtr msg) 
    {
        current_detected_color_ = msg->data;
        RCLCPP_DEBUG(this->get_logger(), "接收到色环颜色: %s", current_detected_color_.c_str());
    }
    
    void arm_command_callback(const std_msgs::msg::String::SharedPtr msg) 
    {
        std::string full_command = msg->data;
        RCLCPP_INFO(this->get_logger(), "接收到机械臂指令: %s", full_command.c_str());

        //按 "|" 分割指令
        auto delimiter_pos = full_command.find('|');
        std::string color_part = full_command.substr(0, delimiter_pos);
        std::string action_part = full_command.substr(delimiter_pos + 1);

        if(color_part.find("target_colors:") != 0)
        {
            RCLCPP_ERROR(this->get_logger(), "指令格式错误，缺少颜色序列");
            return;
        }

        //解析颜色序列（可能是单个颜色或多个颜色）
        std::string colors_str = color_part.substr(std::string("target_colors:").length());
        target_colors_.clear();
        size_t pos = 0;

        while ((pos = colors_str.find(',')) != std::string::npos) 
        {
            target_colors_.push_back(colors_str.substr(0, pos));
            colors_str.erase(0, pos + 1);
        }

        target_colors_.push_back(colors_str);

        RCLCPP_INFO(this->get_logger(), "设置目标颜色序列:");
        
        for (const auto& color : target_colors_) 
        {
            RCLCPP_INFO(this->get_logger(), "  - %s", color.c_str());
        }

        send_servo_command(1, 0, 1);
        
        // 解析动作指令
        if (action_part  == "start_pick_batch") 
        {
            material_count_ = 0;
            current_color_index_ = 0;
            current_state_ = ArmState::PICK_WAIT_COLOR;
            state_start_time_ = this->now();
        } 
        else if (action_part  == "start_place_to_process") 
        {
            material_count_ = 0;
            current_color_index_ = 0;
            current_state_ = ArmState::PLACE_TO_PROCESS_WAIT;
            state_start_time_ = this->now();
        }
        else if (action_part  == "start_pick_from_process") 
        {
            material_count_ = 0;
            current_color_index_ = 0;
            current_state_ = ArmState::PICK_FROM_PROCESS_WAIT_CIRCLE;
            state_start_time_ = this->now();
        }
        else if (action_part  == "start_place_to_storage") 
        {
            material_count_ = 0;
            current_color_index_ = 0;
            current_state_ = ArmState::PLACE_TO_STORAGE_WAIT_CIRCLE;
            state_start_time_ = this->now();
        }
    }

    //===================================================================================

    void publish_arm_status(const std::string& status) 
    {
        auto status_msg = std_msgs::msg::String();
        status_msg.data = status;
        arm_status_pub_->publish(status_msg);
    }
};

    int main(int argc, char** argv) 
    {
        rclcpp::init(argc, argv);
        auto node = std::make_shared<ArmController>();
        rclcpp::spin(node);
        rclcpp::shutdown();
        return 0;
    }