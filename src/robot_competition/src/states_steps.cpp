#include "rclcpp/rclcpp.hpp"
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include "sensor_msgs/msg/imu.hpp"
#include <std_msgs/msg/string.hpp>
#include <std_msgs/msg/bool.hpp>
#include <map>
#include <vector>
#include <string>
#include <cmath>
#include <algorithm>
#include <geometry_msgs/msg/point.hpp>
    

enum class RobotState
{
    INIT,
    MOVE_TO_QR,
    READ_QR_CODE,

    // 新增3个通用状态
    WAIT_COLOR_MATCH,        // 等待颜色匹配
    ADJUST_POSITION,         // 位置微调  
    SEND_ARM_COMMAND,        // 发送机械臂指令

    MOVE_TO_MATERIAL_FIRST,//前往原料区第一批
    MOVE_RIGHT_135MM_MATERIAL,//向右横移135mm并停止
    PICK_FIRST_BATCH,
    MOVE_LEFT_135MM_MATERIAL,//向左横移135mm并停止

    MOVE_TO_TURNING_POINT_1_FIRST,//移动到转向点1并逆时针旋转90度

    MOVE_TO_PROCESS_FIRST,//前往粗加工区第一批
    MOVE_RIGHT_135MM_PROCESS,//向右横移135mm并停止

    PICK_FROM_PROCESS_FIRST,
    MOVE_LEFT_135MM_PROCESS,//向左横移135mm并停止

    MOVE_TO_TURNING_POINT_2_FIRST,//移动到转向点2并逆时针旋转90度

    MOVE_TO_STORAGE_FIRST,//前往暂存区第一批
    MOVE_RIGHT_135MM_STORAGE_FIRST,//向右横移135mm并停止
    MOVE_LEFT_135MM_STORAGE_FIRST,//向左横移135mm并停止

    MOVE_TO_TURNING_POINT_3_FIRST,//移动到转向点3并顺时针旋转180度

    RETURN_TO_START_FIRST,//回到起点

    MOVE_TO_MATERIAL_SECOND,//前往原料区第二批
    MOVE_RIGHT_135MM_MATERIAL_SECOND,//向右横移135mm并停止
    PICK_SECOND_BATCH,
    MOVE_LEFT_135MM_MATERIAL_SECOND,//向左横移135mm并停止

    MOVE_TO_TURNING_POINT_1_SECOND,//移动到转向点1并逆时针旋转90度

    MOVE_TO_PROCESS_SECOND,//前往粗加工区第二批
    MOVE_RIGHT_135MM_PROCESS_SECOND,//向右横移135mm并停止
    PICK_FROM_PROCESS_SECOND,
    MOVE_LEFT_135MM_PROCESS_SECOND,//向左横移135mm并停止

    MOVE_TO_TURNING_POINT_2_SECOND,//移动到转向点2并逆时针旋转90度

    MOVE_TO_STORAGE_SECOND,//前往暂存区第二批
    MOVE_RIGHT_135MM_STORAGE_SECOND,//向右横移135mm并停止
    MOVE_LEFT_135MM_STORAGE_SECOND,//向左横移135mm并停止

    MOVE_TO_TURNING_POINT_3_SECOND,//移动到转向点3并顺时针旋转180度
    
    RETURN_TO_START,
    FINISH
};

class StatesStepsNode : public rclcpp::Node
{
public:
    StatesStepsNode() : Node("states_steps")
    {
//========================================================参数声明=====================================================================
    // 读取话题名
    const auto topic_cmd_vel        = this->declare_parameter<std::string>("topics.cmd_vel",        "/cmd_vel");
    const auto topic_odom           = this->declare_parameter<std::string>("topics.odom",           "/odometry/filtered");
    const auto topic_qr             = this->declare_parameter<std::string>("topics.qr_code",        "/qr_code");
    const auto topic_arm_cmd        = this->declare_parameter<std::string>("topics.arm_command",    "/arm_command");
    const auto topic_arm_completed  = this->declare_parameter<std::string>("topics.arm_completed",  "/arm_action_completed");
    const auto topic_detected_color = this->declare_parameter<std::string>("topics.detected_color", "/detected_color");
    const auto topic_circle_position     = this->declare_parameter<std::string>("topics.circle_position","/circle_position");


    int timer_ms = this->declare_parameter<int>("timer_ms", 50);


    // 读取“走到点”控制参数
    max_lin_   = this->declare_parameter("move_ctrl.max_lin", 0.30);
    mid_lin_   = this->declare_parameter("move_ctrl.mid_lin", 0.15);
    low_lin_   = this->declare_parameter("move_ctrl.low_lin", 0.05);
    dist_s1_   = this->declare_parameter("move_ctrl.dist_slow1", 0.30);
    dist_s2_   = this->declare_parameter("move_ctrl.dist_slow2", 0.10);
    k_ang_L_   = this->declare_parameter("move_ctrl.angle_kp_large", 0.80);
    k_ang_S_   = this->declare_parameter("move_ctrl.angle_kp_small", 1.20);
    max_ang_   = this->declare_parameter("move_ctrl.max_ang", 1.0);
    pos_tol_   = this->declare_parameter("move_ctrl.pos_tol", 0.03);
    yaw_switch_= this->declare_parameter("move_ctrl.yaw_switch", 0.20);

    // 搜索/微调参数
    search_v_  = this->declare_parameter("color_search.step_speed", 0.15);
    search_t_  = this->declare_parameter("color_search.step_time", 1.0);
    diff_min_  = this->declare_parameter("color_search.diff_min", 0);
    diff_max_  = this->declare_parameter("color_search.diff_max", 2);

    adj_v_     = this->declare_parameter("circle_adjust.step_speed_xy", 0.02);
    adj_t_     = this->declare_parameter("circle_adjust.step_time", 0.5);
    auto target_px = this->declare_parameter<std::vector<double>>("circle_adjust.target_px", std::vector<double>{320.0, 200.0});
    target_x_ = target_px.at(0);
    target_y_ = target_px.at(1);
    tol_px_    = this->declare_parameter("circle_adjust.tol_px", 10.0);

    use_time_sideways_ = this->declare_parameter("circle_adjust.use_time_based_sideways", false);
    side_v_   = this->declare_parameter("circle_adjust.sideways_speed", 0.15);
    side_t_   = this->declare_parameter("circle_adjust.sideways_time_for_135", 0.9);

    lat_shift_= this->declare_parameter("lateral_shift_m", 0.135);

    // 时间参数
    qr_to_     = this->declare_parameter("timeouts.qr_read_s", 10.0);
    pick_to_   = this->declare_parameter("timeouts.pick_batch_s", 60.0);
    arm_to_    = this->declare_parameter("timeouts.arm_action_s", 30.0);

    positions_["start"] = this->declare_parameter<std::vector<double>>("positions.start", {0.0, 0.0, 0.0});

    positions_["qr_code"] = this->declare_parameter<std::vector<double>>("positions.qr_code", {0.65, 0.0, 0.0});

    positions_["material_area_before"] = this->declare_parameter<std::vector<double>>("positions.material_before", {1.6, 0.0, 0.0});

    positions_["turning_point_1"] = this->declare_parameter<std::vector<double>>("positions.turn_1", {1.85, 0.0, -M_PI/2});

    positions_["process_area_before"] = this->declare_parameter<std::vector<double>>("positions.process_before", {1.85, -1.015, -M_PI/2});

    positions_["turning_point_2"] = this->declare_parameter<std::vector<double>>("positions.turn_2", {1.85, -2.03, -M_PI});

    positions_["storage_area_before"] = this->declare_parameter<std::vector<double>>("positions.storage_before", {0.95, -2.03, -M_PI});

    positions_["turning_point_3"] = this->declare_parameter<std::vector<double>>("positions.turn_3", {0.05, -2.03, M_PI});

//=======================================================================================================================================


        //初始化状态
        current_state_ = RobotState::INIT;

        //发布控制指令
        cmd_vel_publisher_        = this->create_publisher<geometry_msgs::msg::Twist>(topic_cmd_vel, 10);
        task_display_publisher_   = this->create_publisher<std_msgs::msg::String>("/task_display", 10); 
        arm_command_publisher_    = this->create_publisher<std_msgs::msg::String>(topic_arm_cmd, 10);


        //订阅必要的话题
        odom_subscription_             = this->create_subscription<nav_msgs::msg::Odometry>(topic_odom, 10, std::bind(&StatesStepsNode::odom_callback, this, std::placeholders::_1));
        qr_code_subscription_          = this->create_subscription<std_msgs::msg::String>(topic_qr, 10, std::bind(&StatesStepsNode::qr_code_callback, this, std::placeholders::_1));
        arm_completed_subscription_ = this->create_subscription<std_msgs::msg::Bool>(topic_arm_completed, 10, std::bind(&StatesStepsNode::arm_completed_callback, this, std::placeholders::_1));

        //色环颜色和位置
        detected_color_sub_ = this->create_subscription<std_msgs::msg::String>(topic_detected_color, 10,std::bind(&StatesStepsNode::detected_color_callback, this, std::placeholders::_1));
        circle_position_sub_ = this->create_subscription<geometry_msgs::msg::Point>(topic_circle_position, 10,std::bind(&StatesStepsNode::circle_position_callback, this, std::placeholders::_1));

        //状态机主循环，50ms启动一次状态机循环函数
        state_machine_timer_ =this->create_wall_timer(std::chrono::milliseconds(timer_ms),std::bind(&StatesStepsNode::state_machine_loop, this));//此回调函数不需要传参所以不用占位符

        //已知的目标位置（根据ppt中尺寸设置，都是大概的估值，后期需调整）
        //positions_["start"] = {0.0, 0.0, 0.0};                    // 启停区
        //positions_["qr_code"] = {0.65, 0.0, 0.0};                  // QR码位置 

        //positions_["material_area_before"] = {1.6, 0.0, 0.0};     // 原料区前
        //{1.6 , 0.135, 0.0}; // 向右横移135mm（原料区）
        //{1.6, 0.0, 0.0};      //回到原料区前

        //positions_["turning_point_1"] = {1.85, 0.0, -M_PI/2}; // 转向点1，逆时针旋转90度

        //positions_["process_area_before"] = {1.85, -1.015, -M_PI/2}; // 粗加工区前
        // {1.85 + 0.135, -1.015, -M_PI/2};//粗加工区向右横移135mm
        // {1.85, -1.015, -M_PI/2};//回到粗加工区前

       //positions_["turning_point_2"] = {1.85, -2.03, -M_PI}; // 转向点2，逆时针旋转90度

        //positions_["storage_area_before"] = {0.95, -2.03, -M_PI};   // 暂存区前
        //{0.95, -2.165, -M_PI}; // 暂存区向右横移135mm
        // {0.95, -2.03, -M_PI};     //回到暂存区前

        //positions_["turning_point_3"] = {0.05, -2.03, M_PI}; // 转向点3，顺时针旋转180度

        // 初始化变量
        arm_action_completed_ = false;
        waiting_for_arm_ = false;
        current_task_code_ = "";
        first_batch_order_.clear();
        second_batch_order_.clear();

        // 搜索状态变量
        forward_count_ = 0;
        backward_count_ = 0;
        search_direction_ = 1;

        RCLCPP_INFO(this->get_logger(),"state_machine_node 已经启动！");
    }

private:
    RobotState current_state_;

    rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_publisher_;
    rclcpp::Publisher<std_msgs::msg::String>::SharedPtr task_display_publisher_;
    rclcpp::Publisher<std_msgs::msg::String>::SharedPtr arm_command_publisher_;

    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_subscription_;
    rclcpp::Subscription<std_msgs::msg::String>::SharedPtr qr_code_subscription_;
    rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr arm_completed_subscription_;

    rclcpp::Subscription<std_msgs::msg::String>::SharedPtr detected_color_sub_;
    rclcpp::Subscription<geometry_msgs::msg::Point>::SharedPtr circle_position_sub_;


    rclcpp::TimerBase::SharedPtr state_machine_timer_;


    //声明时间戳
    rclcpp::Time qr_read_start_time_;
    rclcpp::Time material_pick_start_time_;
    rclcpp::Time material_place_start_time_;
    rclcpp::Time storage_place_start_time_;
    rclcpp::Time mission_start_time_;
    rclcpp::Time state_start_time_;


    // 存储当前状态数据
    std::map<std::string, std::vector<double>> positions_;
    geometry_msgs::msg::Pose current_pose_;
    std::string current_task_code_;
    std::vector<std::string> first_batch_order_;
    std::vector<std::string> second_batch_order_;
    bool arm_action_completed_ = false;
    bool waiting_for_arm_ = false;

    std::string current_detected_color_;
    double circle_position_x_;
    double circle_position_y_;
    double circle_radius_;
    bool circle_position_received_ = false;
    
    int forward_count_;
    int backward_count_;
    int search_direction_;

    std::string current_operation_type_;  // "process_first", "storage_first", "process_second", "storage_second"
    int current_material_index_;     

    double max_lin_, mid_lin_, low_lin_, dist_s1_, dist_s2_, k_ang_L_, k_ang_S_, max_ang_, pos_tol_, yaw_switch_;
    double search_v_, search_t_;
    double adj_v_, adj_t_, target_x_, target_y_, tol_px_;
    bool   use_time_sideways_;
    double side_v_, side_t_;
    double lat_shift_;
    double qr_to_, pick_to_, arm_to_;
    
//========================回调函数======================================================

    void odom_callback(const nav_msgs::msg::Odometry::SharedPtr msg) 
    {
        //从里程计话题获取当前位置
        current_pose_ = msg->pose.pose;
        //msg->pose 访问 Odometry 消息中的 pose 字段，pose 是 geometry_msgs::msg::PoseWithCovariance 类型，包含了位置信息和姿态信息。
        //msg->pose.pose 进一步访问 PoseWithCovariance 类型中的 pose 字段，它是 geometry_msgs::msg::Pose 类型，包含了位置（position）和姿态（orientation）信息。
    }

    void detected_color_callback(const std_msgs::msg::String::SharedPtr msg)
    {
        current_detected_color_ = msg->data;
        RCLCPP_DEBUG(this->get_logger(), "接收到色环颜色: %s", current_detected_color_.c_str());
    }

    void circle_position_callback(const geometry_msgs::msg::Point::SharedPtr msg)
    {
        circle_position_x_ = msg->x;
        circle_position_y_ = msg->y;
        circle_radius_ = msg->z;
        circle_position_received_ = true;
    }
    
    //根据任务码解析出颜色顺序，分别对应两批物料顺序
    void qr_code_callback(const std_msgs::msg::String::SharedPtr msg) 
    {
        current_task_code_ = msg->data;//将接收到的二维码字符串存储到 current_task_code_ 中
        RCLCPP_INFO(this->get_logger(), "接收到QR码: %s", current_task_code_.c_str());
        
        // 解析任务码，例如 "123+231"
        size_t plus_pos = current_task_code_.find('+');//这行代码在 current_task_code_ 中查找 + 符号的“位置”，如果找到 + 符号，plus_pos 将被设置为 + 符号的位置。否则，plus_pos 将被设置为 std::string::npos
        if (plus_pos != std::string::npos) 
        {
            std::string first_part = current_task_code_.substr(0, 3);//substr(0, 3) 表示从字符串的第 0 个字符开始，提取 3 个字符
            std::string second_part = current_task_code_.substr(plus_pos + 1, 3);
            
            // 转换为颜色顺序
            first_batch_order_ = decode_color_sequence(first_part);//第一轮
            second_batch_order_ = decode_color_sequence(second_part);//第二轮

            RCLCPP_INFO(this->get_logger(), "第一批顺序: %s %s %s", first_batch_order_[0].c_str(), first_batch_order_[1].c_str(), first_batch_order_[2].c_str());
            RCLCPP_INFO(this->get_logger(), "第二批顺序: %s %s %s", second_batch_order_[0].c_str(), second_batch_order_[1].c_str(), second_batch_order_[2].c_str());            
        }
    }
        
    void arm_completed_callback(const std_msgs::msg::Bool::SharedPtr msg) 
    {
        if (msg->data) 
        {
            RCLCPP_INFO(this->get_logger(), "机械臂动作完成");
            arm_action_completed_ = true; 
            waiting_for_arm_ = false;
        }
    }

//========================================================================================================================================================
    void state_machine_loop()
    {
        switch (current_state_)
        {
            case RobotState::INIT:
                handle_init_state();
                break;
            case RobotState::MOVE_TO_QR:
                handle_move_to_qr_state();
                break;
            case RobotState::READ_QR_CODE: 
                handle_read_qr_state();
                break;
            case RobotState::WAIT_COLOR_MATCH:
                handle_wait_color_match_state();
                break;
            case RobotState::ADJUST_POSITION:
                handle_adjust_position_state();
                break;
            case RobotState::SEND_ARM_COMMAND:
                handle_send_arm_command_state();
                break;
            case RobotState::MOVE_TO_MATERIAL_FIRST: 
                handle_move_to_material_first_state();
                break;
            case RobotState::MOVE_RIGHT_135MM_MATERIAL:
                handle_move_right_135mm_material_state();
                break;
            case RobotState::PICK_FIRST_BATCH: 
                handle_pick_first_batch_state();
                break;
            case RobotState::MOVE_LEFT_135MM_MATERIAL:
                handle_move_left_135mm_material_state();
                break;
            case RobotState::MOVE_TO_TURNING_POINT_1_FIRST:
                handle_move_to_turning_point_1_first_state();
                break;
            case RobotState::MOVE_TO_PROCESS_FIRST:
                handle_move_to_process_first_state();
                break;
            case RobotState::MOVE_RIGHT_135MM_PROCESS:
                handle_move_right_135mm_process_state();
                break;
            case RobotState::PICK_FROM_PROCESS_FIRST: 
                handle_pick_from_process_first_state();
                break;
            case RobotState::MOVE_LEFT_135MM_PROCESS:
                handle_move_left_135mm_process_state();
                break;
            case RobotState::MOVE_TO_TURNING_POINT_2_FIRST:
                handle_move_to_turning_point_2_first_state();
                break;
            case RobotState::MOVE_TO_STORAGE_FIRST:
                handle_move_to_storage_first_state();
                break;
            case RobotState::MOVE_RIGHT_135MM_STORAGE_FIRST:
                handle_move_right_135mm_storage_first_state();
                break;
            case RobotState::MOVE_LEFT_135MM_STORAGE_FIRST:
                handle_move_left_135mm_storage_first_state();
                break;
            case RobotState::MOVE_TO_TURNING_POINT_3_FIRST:
                handle_move_to_turning_point_3_first_state();
                break;
            //先回到起点再去取第二批
            case RobotState::RETURN_TO_START_FIRST: 
                handle_return_to_start_first_state();
                break;
            case RobotState::MOVE_TO_MATERIAL_SECOND:
                handle_move_to_material_second_state();
                break;
            case RobotState::MOVE_RIGHT_135MM_MATERIAL_SECOND:
                handle_move_right_135mm_material_second_state();
                break;
            case RobotState::PICK_SECOND_BATCH:
                handle_pick_second_batch_state();
                break;
            case RobotState::MOVE_LEFT_135MM_MATERIAL_SECOND:
                handle_move_left_135mm_material_second_state();
                break;
            case RobotState::MOVE_TO_TURNING_POINT_1_SECOND:
                handle_move_to_turning_point_1_second_state();
                break;
            case RobotState::MOVE_TO_PROCESS_SECOND: 
                handle_move_to_process_second_state();
                break;
            case RobotState::MOVE_RIGHT_135MM_PROCESS_SECOND:
                handle_move_right_135mm_process_second_state();
                break;
            case RobotState::PICK_FROM_PROCESS_SECOND:
                handle_pick_from_process_second_state();
                break;
            case RobotState::MOVE_LEFT_135MM_PROCESS_SECOND:
                handle_move_left_135mm_process_second_state();
                break;
            case RobotState::MOVE_TO_TURNING_POINT_2_SECOND:
                handle_move_to_turning_point_2_second_state();
                break;
            case RobotState::MOVE_TO_STORAGE_SECOND: 
                handle_move_to_storage_second_state();
                break;
            case RobotState::MOVE_RIGHT_135MM_STORAGE_SECOND:
                handle_move_right_135mm_storage_second_state();
                break;
            case RobotState::MOVE_LEFT_135MM_STORAGE_SECOND:
                handle_move_left_135mm_storage_second_state();
                break;
            case RobotState::MOVE_TO_TURNING_POINT_3_SECOND:
                handle_move_to_turning_point_3_second_state();
                break;
            case RobotState::RETURN_TO_START: 
                handle_return_to_start_state();
                break;
            case RobotState::FINISH: 
                handle_finish_state();
                break;
        }
    }

//========================================================================================================================================================

    void handle_init_state()
    {
        RCLCPP_INFO(this->get_logger(), "INI State - 等待开始信号");
        // 切换到移动到QR码状态
        current_state_ = RobotState::MOVE_TO_QR;
        state_start_time_ = this->now();
    }

//========================================================================================================================================================

    void handle_move_to_qr_state()
    {
        RCLCPP_INFO(this->get_logger(),"MOVE_TO_QR State - 去扫码");

        if(move_to_position("qr_code"))
        {
            current_state_ = RobotState::READ_QR_CODE;
            qr_read_start_time_ = this->now();
            //记录下当前时间，存储在 qr_read_start_time_ 中。this->now() 返回当前节点的时间戳
        }
    }

//========================================================================================================================================================

    void handle_read_qr_state()
    {
        RCLCPP_INFO(this->get_logger(),"READ_QR_CODE State - 读QR码拿顺序");
        
        // 保持静止
        geometry_msgs::msg::Twist twist;
        cmd_vel_publisher_->publish(twist);
        
        auto current_time = this->now();
        auto elapsed = (current_time - qr_read_start_time_).seconds();

        // 检查是否成功读取QR码 - 一旦识别成功立即继续
        if(!current_task_code_.empty())
        {
            //更新任务显示
            std_msgs::msg::String display_msg;
            display_msg.data = "Task:" + current_task_code_;
            task_display_publisher_->publish(display_msg);

            //状态机立即切换到下一个状态
            current_state_ = RobotState::MOVE_TO_MATERIAL_FIRST;
            RCLCPP_INFO(this->get_logger(), "QR码读取成功！任务码: %s，前往原料区", current_task_code_.c_str());
        }
        else
        {
            // 添加超时保护，避免无限等待
            if(elapsed > qr_to_)  // 10秒超时
            {
                RCLCPP_ERROR(this->get_logger(), "QR码读取超时");
                current_state_ = RobotState::MOVE_TO_MATERIAL_FIRST;
            }
            else
            {
                RCLCPP_DEBUG(this->get_logger(), "等待QR码识别... 已等待 %.1f秒", elapsed);
            }
        }
    }
//========================================================================================================================================================    

    void handle_move_to_material_first_state()
    {
        RCLCPP_INFO(this->get_logger(),"MOVE_TO_MATERIAL_FIRST State - 去原料区");

        if(move_to_position("material_area_before"))
        {
            current_state_ = RobotState::MOVE_RIGHT_135MM_MATERIAL;
            state_start_time_ = this->now();
            RCLCPP_INFO(this->get_logger(), "到达原料区，开始第一批取料");
        }
    }

//======================================================================================================================================
    void handle_move_right_135mm_material_state()
    {
        RCLCPP_INFO(this->get_logger(), "向右横移135mm（原料区）");
        
        if (move_sideways(lat_shift_, "right")) 
        {
            current_state_ = RobotState::PICK_FIRST_BATCH;
            RCLCPP_INFO(this->get_logger(), "横向移动完成，开始取料");
        }
    }
//========================================================================================================================================================

    void handle_pick_first_batch_state()
    {
        if (arm_action_completed_) 
        {
            waiting_for_arm_ = false;
            arm_action_completed_ = false;   // 清掉，防止重复触发
            current_state_ = RobotState::MOVE_LEFT_135MM_MATERIAL;
            RCLCPP_INFO(this->get_logger(), "第一批取料完成（来自arm_control信号）");
            return;
        }

        if (!waiting_for_arm_) 
        {
            // 第一步：构造整个第一批颜色序列
            std::string color_sequence = "";
            for (const auto& color : first_batch_order_) 
            {
                color_sequence += color + ",";
            }
            if (!color_sequence.empty()) 
            {
                color_sequence.pop_back(); // 移除最后一个逗号
            }
            
            // 第二步：构造完整指令：颜色序列 | 动作指令
            auto cmd = std_msgs::msg::String();
            cmd.data = "target_colors:" + color_sequence + "|start_pick_batch";
            arm_command_publisher_->publish(cmd);
            
            waiting_for_arm_ = true;
            arm_action_completed_ = false;
            state_start_time_ = this->now();
            
            RCLCPP_INFO(this->get_logger(), "发送机械臂指令: %s", cmd.data.c_str());
        } 
        else if (waiting_for_arm_) 
        {
            auto elapsed = (this->now() - state_start_time_).seconds();
            if (elapsed > pick_to_) 
            {
                RCLCPP_ERROR(this->get_logger(), "取料超时，强制继续");
                waiting_for_arm_ = false;
                current_state_ = RobotState::MOVE_LEFT_135MM_MATERIAL;
            }
        }
    }
//==============================================================================================================================
    void handle_move_left_135mm_material_state()
    {
        RCLCPP_INFO(this->get_logger(), "向左横移135mm（原料区）");
        
        if (move_sideways(lat_shift_, "left")) {
            current_state_ = RobotState::MOVE_TO_TURNING_POINT_1_FIRST;
            RCLCPP_INFO(this->get_logger(), "横向移动完成，前往转向点1");
        }
    }
//=====================================================================================================
    void handle_move_to_turning_point_1_first_state()
    {
        RCLCPP_INFO(this->get_logger(), "转向点1 - 逆时针旋转90度");
        
        if (move_to_position("turning_point_1")) 
        { // 逆时针90度
            current_state_ = RobotState::MOVE_TO_PROCESS_FIRST;
            RCLCPP_INFO(this->get_logger(), "转向完成，前往粗加工区");
        }
    }
//========================================================================================================================================================

    void handle_move_to_process_first_state()
    {
        RCLCPP_INFO(this->get_logger(),"MOVE_TO_PROCESS_FIRST State - 去加工了");

        if (move_to_position("process_area_before"))
        {
            current_state_ = RobotState::MOVE_RIGHT_135MM_PROCESS;
            state_start_time_ = this->now();
            RCLCPP_INFO(this->get_logger(), "到达粗加工区，开始放置物料");
        }
    }

//========================================================================================================================================================
    void handle_move_to_turning_point_2_first_state() 
    {
        RCLCPP_INFO(this->get_logger(), "转向点2 - 逆时针旋转90度");
        if (move_to_position("turning_point_2")) 
        {
            current_state_ = RobotState::MOVE_TO_STORAGE_FIRST;
            RCLCPP_INFO(this->get_logger(), "转向完成，前往暂存区");
        }
    }
//========================================================================================================================================================

    void handle_pick_from_process_first_state()
    {
        RCLCPP_INFO(this->get_logger(), "PICK_FROM_PROCESS_FIRST State - 从粗加工区逐件取回（进入颜色匹配）");

        // 设定当前操作类型，用于 get_target_color() 与 发送指令选择
        current_operation_type_ = "process_pick_first";
        current_material_index_ = 0;
        forward_count_ = 0;
        backward_count_ = 0;

        current_state_ = RobotState::WAIT_COLOR_MATCH; // 复用：颜色匹配 -> 微调 -> 发送单件抓取
    }
//========================================================================================================================================================
    void handle_move_left_135mm_process_state()
    {
        RCLCPP_INFO(this->get_logger(), "向左横移135mm（加工区）");
        
        if (move_sideways(lat_shift_, "left")) 
        {
            current_state_ = RobotState::MOVE_TO_TURNING_POINT_2_FIRST;
            RCLCPP_INFO(this->get_logger(), "横向移动完成，前往转向点2");
        }
    }
//========================================================================================================================================================
    void handle_move_right_135mm_process_state()
    {
        if (move_sideways(lat_shift_, "right")) 
        {
            // 设置当前操作类型和物料索引
            current_operation_type_ = "process_first";
            current_material_index_ = 0;
            forward_count_ = 0;
            backward_count_ = 0;
            
            // 进入颜色匹配状态
            current_state_ = RobotState::WAIT_COLOR_MATCH;
            RCLCPP_INFO(this->get_logger(), "开始第一批加工区放置流程");
        }
    }

//========================================================================================================================================================
    void handle_wait_color_match_state()
    {
        RCLCPP_INFO(this->get_logger(), "等待颜色匹配 - 操作类型: %s, 物料索引: %d", current_operation_type_.c_str(), current_material_index_);
        
        // 获取当前目标颜色
        std::string target_color = get_target_color();
        
        if (target_color.empty()) 
        {
            RCLCPP_ERROR(this->get_logger(), "无法获取目标颜色");
            current_state_ = RobotState::SEND_ARM_COMMAND;
            return;
        }
        
        // 检查颜色是否匹配
        if (current_detected_color_ == target_color) 
        {
            RCLCPP_INFO(this->get_logger(), "颜色匹配成功: %s", target_color.c_str());
            current_state_ = RobotState::ADJUST_POSITION;
            state_start_time_ = this->now();
            forward_count_ = 0;
            backward_count_ = 0;
        }
        else 
        {
            // 颜色不匹配，移动搜索
            RCLCPP_INFO(this->get_logger(), "颜色不匹配，目标: %s, 当前: %s", target_color.c_str(), current_detected_color_.c_str());
            perform_color_search();
        }
    }
 //========================================================================================================================================================

    //位置微调状态
    void handle_adjust_position_state()
    {
        RCLCPP_INFO(this->get_logger(), "位置微调: %s", current_operation_type_.c_str());

        if (!circle_position_received_) 
        {
            RCLCPP_DEBUG(this->get_logger(), "等待接收色环位置信息");
            return;
        }
        
        if (is_circle_position_correct())
        {
            RCLCPP_INFO(this->get_logger(), "位置正确，准备发送机械臂指令");
            current_state_ = RobotState::SEND_ARM_COMMAND;
            state_start_time_ = this->now();
        } 
        else 
        {
            // 继续位置微调
            adjust_circle_position();
        }
    }

 //========================================================================================================================================================
    // 发送机械臂指令状态
    void handle_send_arm_command_state()
    {
        RCLCPP_INFO(this->get_logger(), "发送机械臂指令 - 操作类型: %s, 物料索引: %d", current_operation_type_.c_str(), current_material_index_);
        
        if (!waiting_for_arm_) 
        {
            // 构造单个颜色的指令（不是整个批次）
            std::string target_color = get_target_color();
            if (target_color.empty()) 
            {
                RCLCPP_ERROR(this->get_logger(), "无法获取目标颜色");
                return;
            }
            
            // 根据操作类型选择对应的机械臂指令
            std::string arm_action = "";
            if (current_operation_type_ == "process_first" || current_operation_type_ == "process_second") 
            {
                arm_action = "start_place_to_process";
            } 
            else if (current_operation_type_ == "storage_first" || current_operation_type_ == "storage_second") 
            {
                arm_action = "start_place_to_storage";
            }
            else if (current_operation_type_ == "process_pick_first" || current_operation_type_ == "process_pick_second") 
            {
                arm_action = "start_pick_from_process"; 
            }   
            
            if (!arm_action.empty()) 
            {
                auto cmd = std_msgs::msg::String();
                cmd.data = "target_colors:" + target_color + "|" + arm_action;
                arm_command_publisher_->publish(cmd);
                
                waiting_for_arm_ = true;
                arm_action_completed_ = false;
                state_start_time_ = this->now();
                
                RCLCPP_INFO(this->get_logger(), "发送机械臂指令: %s", cmd.data.c_str());
            }
        } 
        else 
        {
            if (arm_action_completed_)
            {
                waiting_for_arm_ = false;
                arm_action_completed_ = false;
                
                // 移动到下一个物料或下一个状态
                current_material_index_++;
                
                if (current_material_index_ < 3) 
                {
                    // 还有更多物料要处理，回到颜色匹配状态
                    current_state_ = RobotState::WAIT_COLOR_MATCH;  
                    RCLCPP_INFO(this->get_logger(), "准备处理下一个物料 [%d/3]", current_material_index_ + 1);
                } 
                else 
                {
                    // 当前批次完成，根据操作类型进入下一个状态
                    if (current_operation_type_ == "process_first") 
                    {
                        current_state_ = RobotState::PICK_FROM_PROCESS_FIRST;
                        RCLCPP_INFO(this->get_logger(), "加工区第一批放置完成，准备取回");
                    } 
                    else if (current_operation_type_ == "storage_first") 
                    {
                        current_state_ = RobotState::MOVE_LEFT_135MM_STORAGE_FIRST;
                        RCLCPP_INFO(this->get_logger(), "暂存区第一批放置完成，准备向左移动");
                    } 
                    else if (current_operation_type_ == "process_second") 
                    {
                        current_state_ = RobotState::PICK_FROM_PROCESS_SECOND;
                        RCLCPP_INFO(this->get_logger(), "加工区第二批放置完成，准备取回");
                    } 
                    else if (current_operation_type_ == "storage_second") 
                    {
                        current_state_ = RobotState::MOVE_LEFT_135MM_STORAGE_SECOND;
                        RCLCPP_INFO(this->get_logger(), "暂存区第二批放置完成，准备向左移动");
                    }
                    else if (current_operation_type_ == "process_pick_first") 
                    {
                        current_state_ = RobotState::MOVE_LEFT_135MM_PROCESS; // 取回完，退出加工区
                    } 
                    else if (current_operation_type_ == "process_pick_second") 
                    {
                        current_state_ = RobotState::MOVE_LEFT_135MM_PROCESS_SECOND;
                    }

                    RCLCPP_INFO(this->get_logger(), "当前批次放置完成");
                }
            } 
            else 
            {
                // 检查超时
                auto elapsed = (this->now() - state_start_time_).seconds();
                if (elapsed > arm_to_) 
                {
                    RCLCPP_ERROR(this->get_logger(), "机械臂动作超时，强制继续");
                    waiting_for_arm_ = false;
                    
                    // 强制移动到下一个物料或下一个状态
                    current_material_index_++;
                    
                    if (current_material_index_ < 3) 
                    {
                        current_state_ = RobotState::WAIT_COLOR_MATCH;
                        RCLCPP_INFO(this->get_logger(), "超时后继续处理下一个物料 [%d/3]", current_material_index_ + 1);
                    } 
                    else 
                    {
                        // 根据操作类型进入下一个状态
                        if (current_operation_type_ == "process_first") 
                        {
                            current_state_ = RobotState::PICK_FROM_PROCESS_FIRST;
                        } else if (current_operation_type_ == "storage_first") 
                        {
                            current_state_ = RobotState::MOVE_LEFT_135MM_STORAGE_FIRST;
                        } else if (current_operation_type_ == "process_second") 
                        {
                            current_state_ = RobotState::PICK_FROM_PROCESS_SECOND;
                        } else if (current_operation_type_ == "storage_second") 
                        {
                            current_state_ = RobotState::MOVE_LEFT_135MM_STORAGE_SECOND;
                        }
                        RCLCPP_INFO(this->get_logger(), "超时后当前批次完成");
                    }
                }
            }
        }
    }
//========================================================================================================================================================

    void handle_move_to_storage_first_state()
    {
        RCLCPP_INFO(this->get_logger(),"MOVE_TO_STORAGE_FIRST State - 去仓库放东西");

        if (move_to_position("storage_area_before")) 
        {
            current_state_ = RobotState::MOVE_RIGHT_135MM_STORAGE_FIRST;
            storage_place_start_time_ = this->now();
        }
    }
//================================================================================================================================
    void handle_move_right_135mm_storage_first_state()
    {
        RCLCPP_INFO(this->get_logger(), "向右横移135mm（存储区）");
        
        if (move_sideways(lat_shift_, "right")) 
        {
            current_operation_type_ = "storage_first";
            current_material_index_ = 0;
            forward_count_ = 0;
            backward_count_ = 0;
            current_state_ = RobotState::WAIT_COLOR_MATCH;
            RCLCPP_INFO(this->get_logger(), "开始第一批暂存区放置流程");
        }
    }
//========================================================================================================================================================

    void handle_place_to_storage_first_state()
    {

        // 1. 如果本批次已经完成，直接跳转
        if (arm_action_completed_)
        {
            waiting_for_arm_ = false;
            arm_action_completed_ = false;   // 清掉，防止重复触发
            current_state_ = RobotState::MOVE_LEFT_135MM_STORAGE_FIRST;
            RCLCPP_INFO(this->get_logger(), "第一批从加工区放料完成（来自arm_control信号）");
            return;
        }

        if (!waiting_for_arm_) 
        {
            std::string color_sequence = "";
            for (const auto& color : first_batch_order_) 
            {
                color_sequence += color + ",";
            }
            if (!color_sequence.empty()) 
            {
                color_sequence.pop_back(); // 移除最后一个逗号
            }

            // 第二步：构造完整指令：颜色序列 | 动作指令
            auto cmd = std_msgs::msg::String();
            cmd.data = "target_colors:" + color_sequence + "|start_place_to_storage";
            arm_command_publisher_->publish(cmd);
            
            waiting_for_arm_ = true;
            arm_action_completed_ = false;
            state_start_time_ = this->now();
            
            RCLCPP_INFO(this->get_logger(), "发送机械臂指令: %s", cmd.data.c_str());
        }
        else if (waiting_for_arm_) 
        {
            auto elapsed = (this->now() - state_start_time_).seconds();
            if (elapsed > pick_to_) 
            {
                RCLCPP_ERROR(this->get_logger(), "取料超时，强制继续");
                waiting_for_arm_ = false;
                current_state_ = RobotState::MOVE_LEFT_135MM_STORAGE_FIRST;
            }
        }
    }
//================================================================================================================================
    void handle_move_left_135mm_storage_first_state()
    {
        RCLCPP_INFO(this->get_logger(), "向左横移135mm（存储区）");
        
        if (move_sideways(lat_shift_, "left")) 
        {
            current_state_ = RobotState::MOVE_TO_TURNING_POINT_3_FIRST;
            RCLCPP_INFO(this->get_logger(), "横向移动完成，前往转向点3");
        }
    }

//========================================================================================================================================================
    void handle_move_to_turning_point_3_first_state()
    {
        RCLCPP_INFO(this->get_logger(), "转向点3 - 顺时针旋转90度");
        
        if (move_to_position("turning_point_3")) 
        { // 顺时针90度
            current_state_ = RobotState::RETURN_TO_START_FIRST;
            RCLCPP_INFO(this->get_logger(), "转向完成，前往原料区第二批");
        }
    }
//========================================================================================================================================================
    void handle_return_to_start_first_state()
    {
        RCLCPP_INFO(this->get_logger(),"RETURN_TO_START_FIRST State - 第一次回到启停区");

        if (move_to_position("start")) 
        {
            current_state_ = RobotState::MOVE_TO_MATERIAL_SECOND;
            state_start_time_ = this->now();
            RCLCPP_INFO(this->get_logger(), "回到启停区，准备去取第二批物料");
            
        }
    }


//========================================================================================================================================================
    void handle_move_to_turning_point_3_second_state()
    {
        RCLCPP_INFO(this->get_logger(), "转向点3 - 顺时针旋转90度-第二次");
        
        if (move_to_position("turning_point_3")) 
        {
            current_state_ = RobotState::RETURN_TO_START;
            RCLCPP_INFO(this->get_logger(), "转向完成，回到启停区，任务完成");
        }
    }
//========================================================================================================================================================

    void handle_move_to_material_second_state()
    {
        RCLCPP_INFO(this->get_logger(), "MOVE_TO_MATERIAL_SECOND State - 前往原料区（第二批）");
        if (move_to_position("material_area_before")) 
        {
            current_state_ = RobotState::MOVE_RIGHT_135MM_MATERIAL_SECOND;
            state_start_time_ = this->now();
        }
    }
//========================================================================================================================================================
    void handle_move_right_135mm_material_second_state()
    {
        RCLCPP_INFO(this->get_logger(), "向右横移135mm（原料区2）");
        
        if (move_sideways(lat_shift_, "right")) 
        {
            current_state_ = RobotState::PICK_SECOND_BATCH;
            RCLCPP_INFO(this->get_logger(), "横向移动完成，开始取料");
        }
    }
//========================================================================================================================================================

    void handle_pick_second_batch_state()
    {
        RCLCPP_INFO(this->get_logger(), "PICK_SECOND_BATCH State - 第二批取料");
        // 1. 如果本批次已经完成，直接跳转
        if (arm_action_completed_)
        {
            waiting_for_arm_ = false;
            arm_action_completed_ = false;   // 清掉，防止重复触发
            current_state_ = RobotState::MOVE_LEFT_135MM_MATERIAL_SECOND;
            RCLCPP_INFO(this->get_logger(), "第二批取料完成（来自arm_control信号）");
            return;
        }
        
        if (!waiting_for_arm_) 
        {
            std::string color_sequence = "";
            for (const auto& color : second_batch_order_) 
            {
                color_sequence += color + ",";
            }
            if (!color_sequence.empty()) 
            {
                color_sequence.pop_back(); // 移除最后一个逗号
            }

            // 第二步：构造完整指令：颜色序列 | 动作指令
            auto cmd = std_msgs::msg::String();
            cmd.data = "target_colors:" + color_sequence + "|start_pick_batch";
            arm_command_publisher_->publish(cmd);
            
            waiting_for_arm_ = true;
            arm_action_completed_ = false;
            state_start_time_ = this->now();
            
            RCLCPP_INFO(this->get_logger(), "发送机械臂指令: %s", cmd.data.c_str());
        }
        else if (waiting_for_arm_) 
        {
            auto elapsed = (this->now() - state_start_time_).seconds();
            if (elapsed > pick_to_) 
            {
                RCLCPP_ERROR(this->get_logger(), "取料超时，强制继续");
                waiting_for_arm_ = false;
                current_state_ = RobotState::MOVE_LEFT_135MM_MATERIAL_SECOND;
            }
        }
    }
//========================================================================================================================================================
    void handle_move_left_135mm_material_second_state()
    {
        RCLCPP_INFO(this->get_logger(), "向左横移135mm（原料区2）");
        
        if (move_sideways(lat_shift_, "left")) 
        {
            current_state_ = RobotState::MOVE_TO_TURNING_POINT_1_SECOND;
            RCLCPP_INFO(this->get_logger(), "横向移动完成，前往转向点1");
        }
    }

//=====================================================================================================================
    void handle_move_to_turning_point_1_second_state()
    {
        RCLCPP_INFO(this->get_logger(), "转向点1（第二批） - 逆时针旋转90度");
        
        if (move_to_position("turning_point_1")) 
        { // 逆时针90度
            current_state_ = RobotState::MOVE_TO_PROCESS_SECOND;
            RCLCPP_INFO(this->get_logger(), "转向完成，前往粗加工区（第二批）");
        }
    }

//========================================================================================================================================================

    void handle_move_to_process_second_state()
    {
        RCLCPP_INFO(this->get_logger(),"MOVE_TO_PROCESS_SECOND State - 去加工了（第二回）");

        if (move_to_position("process_area_before")) 
        {
            current_state_ = RobotState::MOVE_RIGHT_135MM_PROCESS_SECOND;
            material_place_start_time_ = this->now();
        }
    }
//========================================================================================================================================================
    void handle_move_right_135mm_process_second_state()
    {
        RCLCPP_INFO(this->get_logger(), "向右横移135mm（加工区2）");
        
        if (move_sideways(lat_shift_, "right")) 
        {
            current_operation_type_ = "process_second";
            current_material_index_ = 0;
            forward_count_ = 0;
            backward_count_ = 0;
            current_state_ = RobotState::WAIT_COLOR_MATCH;
            RCLCPP_INFO(this->get_logger(), "开始第二批加工区放置流程");
        }
    }

//========================================================================================================================================================

    void handle_pick_from_process_second_state()
    {
        RCLCPP_INFO(this->get_logger(), "PICK_FROM_PROCESS_SECOND State - 从粗加工区逐件取回（进入颜色匹配）");
        current_operation_type_ = "process_pick_second";
        current_material_index_ = 0;
        forward_count_ = 0;
        backward_count_ = 0;
        current_state_ = RobotState::WAIT_COLOR_MATCH;
    }
//========================================================================================================================================================
    void handle_move_left_135mm_process_second_state()
    {
        RCLCPP_INFO(this->get_logger(), "向左横移135mm（加工区2）");
        
        if (move_sideways(lat_shift_, "left")) 
        {
            current_state_ = RobotState::MOVE_TO_TURNING_POINT_2_SECOND;
            RCLCPP_INFO(this->get_logger(), "横向移动完成，前往转向点2");
        }
    }

//========================================================================================================================================================
    void handle_move_to_turning_point_2_second_state()
    {
        RCLCPP_INFO(this->get_logger(), "转向点2（第二批） - 逆时针旋转90度");
        
        if (move_to_position("turning_point_2")) 
        { // 逆时针90度，总共180度
            current_state_ = RobotState::MOVE_TO_STORAGE_SECOND;
            RCLCPP_INFO(this->get_logger(), "转向完成，前往暂存区（第二批）");
        }
    }

//========================================================================================================================================================

    void handle_move_to_storage_second_state()
    {
        RCLCPP_INFO(this->get_logger(),"MOVE_TO_STORAGE_FIRST State - 去仓库放东西(第二轮)");

        if (move_to_position("storage_area_before")) 
        {
            current_state_ = RobotState::MOVE_RIGHT_135MM_STORAGE_SECOND;
            storage_place_start_time_ = this->now();
        }
    }

//================================================================================================================================
    void handle_move_right_135mm_storage_second_state()
    {
        RCLCPP_INFO(this->get_logger(), "向右横移135mm（存储区2）");
        
        if (move_sideways(lat_shift_, "right")) 
        {
            current_operation_type_ = "storage_second";
            current_material_index_ = 0;
            forward_count_ = 0;
            backward_count_ = 0;
            current_state_ = RobotState::WAIT_COLOR_MATCH;
            RCLCPP_INFO(this->get_logger(), "开始第二批暂存区放置流程");
        }
    }

//================================================================================================================================
    void handle_move_left_135mm_storage_second_state()
    {
        RCLCPP_INFO(this->get_logger(), "向左横移135mm（存储区2）");
        
        if (move_sideways(lat_shift_, "left")) {
            current_state_ = RobotState::MOVE_TO_TURNING_POINT_3_SECOND;
            RCLCPP_INFO(this->get_logger(), "横向移动完成，前往转向点3");
        }
    }

//========================================================================================================================================================

    void handle_return_to_start_state()
    {
        RCLCPP_INFO(this->get_logger(), "RETURN_TO_START State - 返回启停区(蓝色那里)");
        if (move_to_position("start"))
        {
            current_state_ = RobotState::FINISH;
        }
    }

//========================================================================================================================================================

    void handle_finish_state()
    {
        RCLCPP_INFO(this->get_logger(),"任务完成！");
        //让小车停下
        auto twist = geometry_msgs::msg::Twist();   //创建一个geometry_msgs::msg::Twist 类型的对象 twist，相当于新发一个全部速度都为0的话题
        //即
        //twist.linear.x = 0.0;
        //twist.linear.y = 0.0;
        //twist.angular.x = 0.0;
        //twist.angular.y = 0.0;
        //twist.angular.z = 0.0;
        //那么此时机器人停止运动

        cmd_vel_publisher_->publish(twist);
    }

//================================================================================================================================

    bool move_sideways(double distance, const std::string &direction)
    {
        if (use_time_sideways_) 
        {
        auto twist = geometry_msgs::msg::Twist();
        const int want = (direction == "right") ? 1 : -1;
        twist.linear.y = (want > 0) ? +side_v_ : -side_v_;
        twist.linear.x = 0.0;
        twist.angular.z = 0.0;
        cmd_vel_publisher_->publish(twist);

        // 依据YAML的sideways_time_for_135运行（默认用于0.135m）
        rclcpp::sleep_for(std::chrono::milliseconds(static_cast<int>(side_t_ * 1000)));

        // 停止
        twist.linear.y = 0.0;
        cmd_vel_publisher_->publish(twist);

        // 直接视作一次动作完成
        return true;
        }

        static bool   active   = false;
        static double target_y = 0.0;
        static int    dir_flag = 0; // 1: right, -1: left

        const int want = (direction == "right") ? 1 : -1;
        double current_y = current_pose_.position.y;

        // 首次或方向切换时锁定目标
        if (!active || dir_flag != want) 
        {
            target_y = current_y + (want > 0 ? distance : -distance);
            dir_flag = want;
            active   = true;
        }

        double dy = target_y - current_y;
        auto twist = geometry_msgs::msg::Twist();
        twist.linear.x = 0.0;
        twist.angular.z = 0.0;

        if (std::abs(dy) > 0.01) 
        {
            twist.linear.y = (dy > 0 ? +mid_lin_ : -mid_lin_);   // 原先 0.15
            if (std::abs(dy) < 0.05) 
            {
                twist.linear.y = (dy > 0 ? +low_lin_ : -low_lin_); // 原先 0.05
            }
            cmd_vel_publisher_->publish(twist);
            return false;
        }
        else 
        {
            twist.linear.y = 0.0;
            cmd_vel_publisher_->publish(twist);
            active = false;
            return true;
        }
    }
//=========================================================================================================================================================================

    // bool rotate_to_angle(double target_yaw)
    // {
    //     // 获取当前朝向
    //     double current_yaw = 2.0 * std::atan2(current_pose_.orientation.z, current_pose_.orientation.w);
        
    //     // 角度误差
    //     double angle_error = target_yaw - current_yaw;
        
    //     // 角度归一化到 [-π, π]
    //     while (angle_error > M_PI) angle_error -= 2.0 * M_PI;
    //     while (angle_error < -M_PI) angle_error += 2.0 * M_PI;
        
    //     auto twist = geometry_msgs::msg::Twist();

    //     twist.linear.x = 0.0;
    //     twist.linear.y = 0.0;
        
    //     // 角速度控制
    //     if (std::abs(angle_error) > 0.1) 
    //     {
    //         // 大误差时快速转向
    //         twist.angular.z = angle_error * 1.5;
    //     } 
    //     else 
    //     {
    //         // 小误差时精调
    //         twist.angular.z = angle_error * 2.0;
    //     }
            
    //     // 限制最大角速度
    //     twist.angular.z = std::max(-1.0, std::min(1.0, twist.angular.z));
    //     cmd_vel_publisher_->publish(twist);
        
    //     RCLCPP_DEBUG(this->get_logger(), "旋转控制: 目标=%.3f, 当前=%.3f, 误差=%.3f, 角速度=%.3f", target_yaw, current_yaw, angle_error, twist.angular.z);
        
    //     // 检查是否到达目标角度
    //     if (std::abs(angle_error) < 0.03) 
    //     {
    //         auto stop_twist = geometry_msgs::msg::Twist();
    //         cmd_vel_publisher_->publish(stop_twist);
    //         RCLCPP_INFO(this->get_logger(), "旋转完成");
    //         return true;
    //     }
        
    //     return false;
    // }

//=================================================================================================================================================
        // 辅助函数
    bool move_to_position(const std::string &target_name)
    {
        // 检查目标位置是否存在
        if (positions_.find(target_name) == positions_.end()) 
        {
            RCLCPP_ERROR(this->get_logger(), "未知的目标位置: %s", target_name.c_str());
            return false;
        }

        const auto &tgt = positions_[target_name];

        // 计算当前位置与目标位置的误差
        double dx = tgt[0] - current_pose_.position.x;
        double dy = tgt[1] - current_pose_.position.y;
        double dist = std::hypot(dx, dy);

        // 计算目标朝向角度
        double target_yaw = tgt[2];
        
        // 获取当前朝向（从四元数转换为欧拉角）
        double current_yaw = 2.0 * std::atan2(current_pose_.orientation.z, current_pose_.orientation.w);
        
        // 角度误差
        double angle_error = target_yaw - current_yaw;
        
        // 角度归一化到 [-π, π]
        while (angle_error > M_PI) angle_error -= 2.0 * M_PI;
        while (angle_error < -M_PI) angle_error += 2.0 * M_PI;
        
        // 简单的PD控制器
        auto twist = geometry_msgs::msg::Twist();

        // 距离控制：接近目标时减速
        if (dist > dist_s1_) 
        {
            twist.linear.x = std::min(max_lin_, dist * 0.5);  // 最大速度0.3m/s
        } 
        else if (dist > dist_s2_) 
        {
            twist.linear.x = std::min(mid_lin_, dist * 0.8); // 中速
        } 
        else 
        {
            twist.linear.x = std::min(low_lin_, dist * 1.0); // 低速精确对准
        }
        
        //  角度控制：优先对准方向
        if (std::abs(angle_error) > yaw_switch_) 
        {  // 角度误差大时先转向
            twist.linear.x = 0.0;  // 转向时停止前进
            twist.angular.z = angle_error * k_ang_L_;  // 角度P控制
        } 
        else 
        {
            // 小角度误差时同时控制前进和微调方向
            twist.angular.z = angle_error * k_ang_S_;
        }
        
        // 限制最大角速度
        twist.angular.z = std::max(-max_ang_, std::min(max_ang_, twist.angular.z));
        
        // 发布控制指令
        cmd_vel_publisher_->publish(twist);
        
        RCLCPP_DEBUG(this->get_logger(), "移动到 %s: 距离=%.3f, 线速度=%.3f", target_name.c_str(), dist, twist.linear.x);
        
        // 检查是否到达目标位置（位置和角度都满足）
        if (dist < pos_tol_) 
        {
            // 到达目标，发送停止指令
            // auto stop_twist = geometry_msgs::msg::Twist();
            // cmd_vel_publisher_->publish(stop_twist);
            
            RCLCPP_INFO(this->get_logger(), "到达目标位置: %s", target_name.c_str());
            return true;
        }
        
        return false;
    }

    // 位置检查函数
    bool is_circle_position_correct()
    {
        if (!circle_position_received_) return false;
            
        // double target_x = 320.0;  图像中心x (640/2)
        // double target_y = 200.0;  图像中心偏上20mm (240-40)
        // double tolerance = 10.0;  ±5mm对应10像素
        
        double dx = std::abs(circle_position_x_ - target_x_);
        double dy = std::abs(circle_position_y_ - target_y_);

        return (dx <= tol_px_) && (dy <= tol_px_);
    }

     // 位置微调函数
    bool adjust_circle_position()
    {
        if (!circle_position_received_) return false;
        
        double dx = circle_position_x_ - target_x_;
        double dy = circle_position_y_ - target_y_;
        
        auto twist = geometry_msgs::msg::Twist();
        
        // 检查哪个方向需要调整
        if (std::abs(dx) > tol_px_) 
        {
            // 需要横向调整
            if (dx > 0) 
            {
                // 圆心偏右，小车向左移动
                twist.linear.y = +adj_v_; // 10mm
                RCLCPP_INFO(this->get_logger(), "位置微调: 向左移动");
            } 
            else 
            {
                // 圆心偏左，小车向右移动
                twist.linear.y = -adj_v_;
                RCLCPP_INFO(this->get_logger(), "位置微调: 向右移动");
            }
        } 
        else if (std::abs(dy) > tol_px_) 
        {
            // 需要前后调整
            if (dy > 0) 
            {
                // 圆心偏下，小车向后移动
                twist.linear.x = -adj_v_;
                RCLCPP_INFO(this->get_logger(), "位置微调: 向后移动");
            } 
            else 
            {
                // 圆心偏上，小车向前移动
                twist.linear.x = adj_v_;
                RCLCPP_INFO(this->get_logger(), "位置微调: 向前移动");
            }
        } 
        else 
        {
            // 位置正确
            RCLCPP_INFO(this->get_logger(), "位置正确，可以放置");
            return true;
        }
        
        cmd_vel_publisher_->publish(twist);
        
        // 等待移动完成
        rclcpp::sleep_for(std::chrono::milliseconds(static_cast<int>(adj_t_ * 1000)));
        
        // 停止移动
        twist.linear.x = 0.0;
        twist.linear.y = 0.0;
        cmd_vel_publisher_->publish(twist);
        
        // 等待位置信息更新
        rclcpp::sleep_for(std::chrono::milliseconds(static_cast<int>(adj_t_ * 1000)));
        
        return false;
    }

    // 搜索色环函数
    void perform_color_search()
    {
        auto twist = geometry_msgs::msg::Twist();
        
        // 检查移动次数限制
        if (forward_count_ - backward_count_ >= diff_max_) 
        {
            // 已经达到向前移动上限，需要向后移动
            search_direction_ = -1;
        } 
        else if (forward_count_ - backward_count_ <= diff_min_) 
        {
            // 可以向前移动
            search_direction_ = 1;
        }
        
        if (search_direction_ == 1) 
        {
            // 向前移动150mm
            twist.linear.x = +search_v_;
            forward_count_++;
        } 
        else 
        {
            // 向后移动150mm
            twist.linear.x = -search_v_;
            backward_count_++;
        }
        
        cmd_vel_publisher_->publish(twist);
        
        // 等待移动完成
        rclcpp::sleep_for(std::chrono::milliseconds(static_cast<int>(search_t_ * 1000)));
        
        // 停止移动
        twist.linear.x = 0.0;
        cmd_vel_publisher_->publish(twist);

        // 重置计时器
        state_start_time_ = this->now();
    }

    // 获取当前目标颜色
    std::string get_target_color() 
    {
        if (current_operation_type_ == "process_first" || current_operation_type_ == "storage_first" || current_operation_type_ == "process_pick_first") 
        {
            if (current_material_index_ < first_batch_order_.size()) 
            {
                return first_batch_order_[current_material_index_];
            }
        } 
        else if (current_operation_type_ == "process_second" || current_operation_type_ == "storage_second" || current_operation_type_ == "process_pick_second") 
        {
            if (current_material_index_ < second_batch_order_.size()) 
            {
                return second_batch_order_[current_material_index_];
            }
        }
        return "";
    }

    std::vector<std::string> decode_color_sequence(const std::string& sequence) 
    {
        std::vector<std::string> colors;
        for (char c : sequence) 
        {
            switch(c) 
            {
                case '1': colors.push_back("red"); break;
                case '2': colors.push_back("green"); break;
                case '3': colors.push_back("blue"); break;
                default: colors.push_back("unknown"); break;
            }
        }
        return colors;
    }
};

int main(int argc,char** argv)
{
    rclcpp::init(argc,argv);
    rclcpp::spin(std::make_shared<StatesStepsNode>());
    rclcpp::shutdown();
    return 0;
}