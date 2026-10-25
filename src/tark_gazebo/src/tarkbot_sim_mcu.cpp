/*
 * 仿真下位机插件实现，详见 include/tark_gazebo/tarkbot_sim_mcu.h 里的分层说明
 *
 * 一个控制周期的顺序(与真机固件一致)：
 *   1. 指令超时保护：超过 cmd_timeout 没收到指令就停车、回正
 *   2. 阿克曼逆解算：δ = atan(H·ω/v)，v_L/R = v ∓ ω·W/2
 *   3. 驱动关节：前桥舵机走位置伺服(限速)，两个后轮走速度环
 *   4. 里程计：读**实测**后轮编码器速度反算 v，读**实测**前轮转角按
 *      阿克曼/单车模型反算 ω，中点法积分位姿
 */

#include "tark_gazebo/tarkbot_sim_mcu.h"

#include <algorithm>
#include <cmath>

#include <boost/bind.hpp>
#include <tf2/LinearMath/Quaternion.h>

namespace tark_gazebo
{

//线速度小于这个值就认为"原地"，阿克曼底盘没有原地转向能力
static const double kLinearDeadband = 1e-3;

//仿真刚起步或暂停恢复时会有异常大的步长，超过这个值就只驱动、不积里程计
static const double kMaxIntegrateDt = 0.5;

TarkbotSimMcu::TarkbotSimMcu()
    : publish_odom_tf_(true),
      update_rate_(50.0),
      update_period_(1.0 / 50.0),
      steer_lower_limit_(0.0),
      steer_upper_limit_(0.0),
      wheelbase_(0.148),
      wheel_separation_(0.1594),
      wheel_radius_(0.03318),
      max_wheel_speed_(40.0),
      wheel_torque_(0.5),
      steering_torque_(2.0),
      steering_max_rate_(4.0),
      steering_gain_(20.0),
      steering_tolerance_(0.003),
      cmd_timeout_(0.5),
      cmd_linear_(0.0),
      cmd_angular_(0.0),
      last_cmd_time_(0.0),
      cmd_received_(false),
      timed_out_(true),
      pos_x_(0.0),
      pos_y_(0.0),
      yaw_(0.0),
      running_(false)
{
}

TarkbotSimMcu::~TarkbotSimMcu()
{
    //先让回调队列线程退出，再回收线程，避免析构时还在访问已释放的成员
    running_ = false;
    cmd_queue_.disable();

    if(cmd_thread_.joinable())
    {
        cmd_thread_.join();
    }
}

void TarkbotSimMcu::Load(gazebo::physics::ModelPtr model, sdf::ElementPtr sdf)
{
    model_ = model;

    //插件里用 ros::NodeHandle 发话题，前提是 gazebo_ros 已经把 ROS 起起来了
    if(!ros::isInitialized())
    {
        ROS_FATAL("Tarkbot Sim Mcu: ROS is not initialized, plugin can not work. "
                  "Please start the simulation with a gazebo_ros launch file "
                  "(e.g. tark_gazebo/launch/gazebo.launch)");
        return;
    }

    //-------------------- 接口参数 --------------------
    command_topic_    = Param<std::string>(sdf, "command_topic", "drive_cmd");
    odometry_topic_   = Param<std::string>(sdf, "odometry_topic", "odom");
    odometry_frame_   = Param<std::string>(sdf, "odometry_frame", "odom");
    robot_base_frame_ = Param<std::string>(sdf, "robot_base_frame", "base_footprint");
    publish_odom_tf_  = Param<bool>(sdf, "publish_odom_tf", true);
    update_rate_      = Param<double>(sdf, "update_rate", 50.0);

    if(update_rate_ > 0.0)
    {
        update_period_ = 1.0 / update_rate_;
    }
    else
    {
        update_period_ = 0.0;   //每个物理步进都跑
    }

    //-------------------- 底盘几何 --------------------
    wheelbase_        = Param<double>(sdf, "wheelbase", wheelbase_);
    wheel_separation_ = Param<double>(sdf, "wheel_separation", wheel_separation_);
    wheel_radius_     = Param<double>(sdf, "wheel_radius", wheel_radius_);

    //-------------------- 机械与伺服参数 --------------------
    max_wheel_speed_    = Param<double>(sdf, "max_wheel_speed", max_wheel_speed_);
    wheel_torque_       = Param<double>(sdf, "wheel_torque", wheel_torque_);
    steering_torque_    = Param<double>(sdf, "steering_torque", steering_torque_);
    steering_max_rate_  = Param<double>(sdf, "steering_max_rate", steering_max_rate_);
    steering_gain_      = Param<double>(sdf, "steering_gain", steering_gain_);
    steering_tolerance_ = Param<double>(sdf, "steering_tolerance", steering_tolerance_);
    cmd_timeout_        = Param<double>(sdf, "cmd_timeout", cmd_timeout_);

    //-------------------- 关节 --------------------
    //前轮两个关节故意不在这里取：不认领 = 不受力 = 随地面自由滚动，与真机从动轮一致
    const std::string steering_joint_name = Param<std::string>(sdf, "steering_joint", "front_connect_joint");
    const std::string left_wheel_name     = Param<std::string>(sdf, "left_wheel_joint", "back_left_wheel_joint");
    const std::string right_wheel_name    = Param<std::string>(sdf, "right_wheel_joint", "back_right_wheel_joint");

    steering_joint_    = model_->GetJoint(steering_joint_name);
    left_wheel_joint_  = model_->GetJoint(left_wheel_name);
    right_wheel_joint_ = model_->GetJoint(right_wheel_name);

    if(!steering_joint_ || !left_wheel_joint_ || !right_wheel_joint_)
    {
        ROS_FATAL("Tarkbot Sim Mcu can not find joint %s / %s / %s, "
                  "model description and plugin parameters do not match",
                  steering_joint_name.c_str(), left_wheel_name.c_str(), right_wheel_name.c_str());
        return;
    }

    //前桥限位直接读关节自己的，URDF 是唯一真相源，别在插件里再抄一份角度
    steer_lower_limit_ = steering_joint_->LowerLimit(0);
    steer_upper_limit_ = steering_joint_->UpperLimit(0);

    //力矩上限，ODE 关节马达的 fmax
    left_wheel_joint_->SetParam("fmax", 0, wheel_torque_);
    right_wheel_joint_->SetParam("fmax", 0, wheel_torque_);
    steering_joint_->SetParam("fmax", 0, steering_torque_);

    //-------------------- ROS 收发 --------------------
    ros_node_.reset(new ros::NodeHandle());

    odom_pub_ = ros_node_->advertise<nav_msgs::Odometry>(odometry_topic_, 10);

    if(publish_odom_tf_)
    {
        tf_broadcaster_.reset(new tf2_ros::TransformBroadcaster());
    }

    //gazebo 不 spin 全局回调队列，指令得走插件自己的队列 + 线程
    ros::SubscribeOptions subscribe_options =
        ros::SubscribeOptions::create<geometry_msgs::Twist>(
            command_topic_, 1,
            boost::bind(&TarkbotSimMcu::CmdVelCallback, this, _1),
            ros::VoidPtr(), &cmd_queue_);

    cmd_sub_ = ros_node_->subscribe(subscribe_options);

    running_ = true;
    cmd_thread_ = std::thread([this]()
    {
        while(running_ && ros_node_->ok())
        {
            cmd_queue_.callAvailable(ros::WallDuration(0.01));
        }
    });

    //-------------------- 状态与事件 --------------------
    last_update_time_ = model_->GetWorld()->SimTime();
    update_connection_ = gazebo::event::Events::ConnectWorldUpdateBegin(
        boost::bind(&TarkbotSimMcu::OnUpdate, this));

    ROS_INFO("Tarkbot Sim Mcu is Ready, subscribes %s [geometry_msgs/Twist], publishes %s [nav_msgs/Odometry]",
             command_topic_.c_str(), odometry_topic_.c_str());
    ROS_INFO("Tarkbot Sim Mcu wheelbase %.4fm, wheel_separation %.4fm, wheel_radius %.5fm, control period %.0fHz, steering limit %.2f~%.2fdeg",
             wheelbase_, wheel_separation_, wheel_radius_, 1.0 / update_period_,
             steer_lower_limit_ * 180.0 / M_PI, steer_upper_limit_ * 180.0 / M_PI);
    ROS_INFO("Tarkbot Sim Mcu front wheels are passive, rear wheels are driven by two encoder motors, steering is done by the front servo");
}

void TarkbotSimMcu::CmdVelCallback(const geometry_msgs::Twist::ConstPtr& msg)
{
    std::lock_guard<std::mutex> lock(cmd_mutex_);

    cmd_linear_     = msg->linear.x;    //m/s
    cmd_angular_    = msg->angular.z;   //rad/s
    last_cmd_time_  = model_->GetWorld()->SimTime().Double();
    cmd_received_   = true;
    timed_out_      = false;
}

void TarkbotSimMcu::OnUpdate()
{
    const gazebo::common::Time now = model_->GetWorld()->SimTime();

    if(update_period_ > 0.0 && (now - last_update_time_).Double() < update_period_)
    {
        return;
    }

    double dt = (now - last_update_time_).Double();
    last_update_time_ = now;

    //起步第一拍或暂停恢复时 dt 会很大，这种拍只驱动、不往里程计里积
    if(dt <= 0.0 || dt > kMaxIntegrateDt)
    {
        dt = 0.0;
    }

    SpinOnce(dt);
}

void TarkbotSimMcu::SpinOnce(double dt)
{
    //-------------------- 1. 取指令 + 超时保护 --------------------
    double linear  = 0.0;
    double angular = 0.0;

    {
        std::lock_guard<std::mutex> lock(cmd_mutex_);

        //超时判断要跟驱动在同一个锁里做，避免刚判定超时就收到新指令
        if(cmd_timeout_ > 0.0 && cmd_received_ && !timed_out_ &&
           (model_->GetWorld()->SimTime().Double() - last_cmd_time_) > cmd_timeout_)
        {
            timed_out_ = true;
            ROS_WARN("Tarkbot Sim Mcu no command on %s for more than %.1fs, stop and center the steering",
                     command_topic_.c_str(), cmd_timeout_);
        }

        if(timed_out_)
        {
            cmd_linear_  = 0.0;
            cmd_angular_ = 0.0;
        }

        linear  = cmd_linear_;
        angular = cmd_angular_;
    }

    //-------------------- 2. 阿克曼逆解算 --------------------
    //这本来就在下位机固件里做：ROS 侧只给 (v, ω)，转向角和两侧轮速在这里算
    if(std::fabs(linear) < kLinearDeadband)
    {
        //原地转向保护：阿克曼底盘没有原地转向能力，v≈0 时不许转向、也不给轮速
        linear  = 0.0;
        angular = 0.0;
    }

    //前桥转角，R = v/ω 是后轴中心到瞬心的距离，tanδ = H/R
    double steer = 0.0;
    if(linear != 0.0)
    {
        steer = std::atan(wheelbase_ * angular / linear);
    }
    steer = std::max(steer_lower_limit_, std::min(steer_upper_limit_, steer));

    //后轴差速：左轮在 +y，左转时左轮走得慢，故左侧减、右侧加
    const double linear_left  = linear - angular * wheel_separation_ / 2.0;
    const double linear_right = linear + angular * wheel_separation_ / 2.0;

    //关节正值 = 车前进，故不取负号
    double speed_left  = linear_left  / wheel_radius_;
    double speed_right = linear_right / wheel_radius_;
    speed_left  = std::max(-max_wheel_speed_, std::min(max_wheel_speed_, speed_left));
    speed_right = std::max(-max_wheel_speed_, std::min(max_wheel_speed_, speed_right));

    //-------------------- 3. 驱动关节 --------------------
    left_wheel_joint_->SetParam("vel", 0, speed_left);
    right_wheel_joint_->SetParam("vel", 0, speed_right);

    //舵机：限速位置伺服(比 PID 更像真舵机)，地面反力矩通过关节力矩上限真实作用
    const double steer_error = steer - steering_joint_->Position(0);
    double steer_speed = 0.0;
    if(std::fabs(steer_error) > steering_tolerance_)
    {
        steer_speed = std::max(-steering_max_rate_,
                               std::min(steering_max_rate_, steering_gain_ * steer_error));
    }
    steering_joint_->SetParam("vel", 0, steer_speed);

    //-------------------- 4. 里程计 --------------------
    if(dt > 0.0)
    {
        //用实测轮速/转角而不是指令值：打滑、舵机没跟上都会如实体现在 odom 里，
        //与真机一样——真机 odom 也是下位机拿编码器算出来的
        const double encoder_left  = left_wheel_joint_->GetVelocity(0);
        const double encoder_right = right_wheel_joint_->GetVelocity(0);

        //阿克曼/单车模型：后轴中心速度取两后轮编码器均值，横摆角速度由
        //实测前轮转角 δ 按 ω = v·tan(δ)/H 得到，与真机下位机反馈 (v, ω) 的分层一致。
        //不能再用差速公式 (ω_R-ω_L)/W：那是差速底盘的模型，而且舵机跟随期间
        //后轮差速已经按指令 ω 给出、实际车身还没转到位，会把转向瞬态算错。
        const double measured_linear = wheel_radius_ * (encoder_left + encoder_right) / 2.0;
        const double measured_steer  = steering_joint_->Position(0);
        const double measured_angular = measured_linear * std::tan(measured_steer) / wheelbase_;

        //中点积分，与真机 tarkbot_robot.cpp 的递推一致
        const double half_yaw = yaw_ + 0.5 * measured_angular * dt;
        pos_x_ += measured_linear * std::cos(half_yaw) * dt;
        pos_y_ += measured_linear * std::sin(half_yaw) * dt;
        yaw_   += measured_angular * dt;

        PublishOdometry(measured_linear, measured_angular);
    }
}

void TarkbotSimMcu::PublishOdometry(double linear, double angular)
{
    const ros::Time stamp = ros::Time::now();

    tf2::Quaternion odom_quat;
    odom_quat.setRPY(0.0, 0.0, yaw_);

    nav_msgs::Odometry odom_msg;
    odom_msg.header.stamp    = stamp;
    odom_msg.header.frame_id = odometry_frame_;
    odom_msg.child_frame_id  = robot_base_frame_;
    odom_msg.pose.pose.position.x = pos_x_;
    odom_msg.pose.pose.position.y = pos_y_;
    odom_msg.pose.pose.position.z = 0.0;
    odom_msg.pose.pose.orientation.x = odom_quat.getX();
    odom_msg.pose.pose.orientation.y = odom_quat.getY();
    odom_msg.pose.pose.orientation.z = odom_quat.getZ();
    odom_msg.pose.pose.orientation.w = odom_quat.getW();
    odom_msg.twist.twist.linear.x  = linear;
    odom_msg.twist.twist.linear.y  = 0.0;
    odom_msg.twist.twist.angular.z = angular;

    //协方差沿用真机 tarkbot_robot.cpp：静止时编码器更可信，运动时陀螺仪更可信
    if(linear == 0.0 && angular == 0.0)
    {
        odom_msg.pose.covariance  = { 1e-9,    0,    0,    0,    0,    0,
                                        0, 1e-3, 1e-9,    0,    0,    0,
                                        0,    0,  1e6,    0,    0,    0,
                                        0,    0,    0,  1e6,    0,    0,
                                        0,    0,    0,    0,  1e6,    0,
                                        0,    0,    0,    0,    0, 1e-9 };
        odom_msg.twist.covariance = { 1e-9,    0,    0,    0,    0,    0,
                                        0, 1e-3, 1e-9,    0,    0,    0,
                                        0,    0,  1e6,    0,    0,    0,
                                        0,    0,    0,  1e6,    0,    0,
                                        0,    0,    0,    0,  1e6,    0,
                                        0,    0,    0,    0,    0, 1e-9 };
    }
    else
    {
        odom_msg.pose.covariance  = { 1e-3,    0,    0,    0,    0,    0,
                                        0, 1e-3,    0,    0,    0,    0,
                                        0,    0,  1e6,    0,    0,    0,
                                        0,    0,    0,  1e6,    0,    0,
                                        0,    0,    0,    0,  1e6,    0,
                                        0,    0,    0,    0,    0,  1e3 };
        odom_msg.twist.covariance = { 1e-3,    0,    0,    0,    0,    0,
                                        0, 1e-3,    0,    0,    0,    0,
                                        0,    0,  1e6,    0,    0,    0,
                                        0,    0,    0,  1e6,    0,    0,
                                        0,    0,    0,    0,  1e6,    0,
                                        0,    0,    0,    0,    0,  1e3 };
    }

    odom_pub_.publish(odom_msg);

    if(!tf_broadcaster_)
    {
        return;
    }

    //与真机一样只发平面变换：z 恒 0、只含 yaw
    geometry_msgs::TransformStamped transform;
    transform.header.stamp    = stamp;
    transform.header.frame_id = odometry_frame_;
    transform.child_frame_id  = robot_base_frame_;
    transform.transform.translation.x = pos_x_;
    transform.transform.translation.y = pos_y_;
    transform.transform.translation.z = 0.0;
    transform.transform.rotation.x = odom_quat.getX();
    transform.transform.rotation.y = odom_quat.getY();
    transform.transform.rotation.z = odom_quat.getZ();
    transform.transform.rotation.w = odom_quat.getW();

    tf_broadcaster_->sendTransform(transform);
}

}

//注册模型插件，URDF 里用 <plugin filename="libtarkbot_sim_mcu.so"> 引用
GZ_REGISTER_MODEL_PLUGIN(tark_gazebo::TarkbotSimMcu)
