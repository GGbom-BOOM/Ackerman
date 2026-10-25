/*
 * 仿真驱动节点：仿真里的"ROS 侧驱动"，对外行为与真机 tarkbot_robot 的指令通路一致
 *
 *   cmd_vel(geometry_msgs/Twist，linear.x 单位 m/s、angular.z 单位 rad/s)
 *     -> 按阿克曼底盘约束限幅(与真机 tarkbot_robot.cpp 的 ackermannLimit 逐行一致)
 *     -> drive_cmd(geometry_msgs/Twist，(v, ω) 原样下发)
 *
 * 真实系统里这一步之后是串口 -> 下位机固件；仿真里换成 Gazebo 插件
 * libtarkbot_sim_mcu.so(仿真下位机，见 src/tarkbot_sim_mcu.cpp)：
 * **阿克曼逆解算在下位机做，本节点不做解算、也不发 odom**，与真机分层保持一致。
 *
 * 参数名与真机 launch/robot.launch 同名同义，便于两边同一套上层代码直接切换。
 * 舵机标定参数(servo_*)是给真机打印标定信息用的，仿真里没有意义，故不保留。
 *
 * 与真机不同的只有串口协议那一小段，它只服务于串口本身，仿真里没有串口：
 *   - 真机把速度量化成 int16 的 mm/s、mrad/s 再发出去，仿真直接发浮点 Twist；
 *   - 真机发之前还有一道 ±32 的协议安全限幅(防 int16 溢出后方向反转)，
 *     那是串口协议的边界，不是底盘约束，仿真里不做。
 */

#include <cmath>
#include <string>

#include <geometry_msgs/Twist.h>
#include <ros/ros.h>

class TarkbotSimDrive
{
    public:
        TarkbotSimDrive();

    private:
        //速度消息回调函数：限幅后下发仿真下位机
        void cmdVelCallback(const geometry_msgs::Twist::ConstPtr& msg);

        //按阿克曼底盘约束对速度指令限幅，与真机 tarkbot_robot.cpp 保持一致
        void ackermannLimit(double& linear, double& angular);

        //话题
        std::string cmd_vel_topic_;
        std::string drive_topic_;

        //阿克曼底盘参数
        double wheelbase_;            //轴距H，单位m
        double max_linear_speed_;     //最大线速度，单位m/s
        double max_steering_angle_;   //最大前轮转角β_max，单位rad
        double min_turning_radius_;   //最小转弯半径R_min，单位m
        bool   enforce_ackermann_limits_;

        ros::NodeHandle nh_;
        ros::NodeHandle private_nh_;
        ros::Publisher  drive_pub_;
        ros::Subscriber cmd_vel_sub_;
};

TarkbotSimDrive::TarkbotSimDrive()
    : private_nh_("~")
{
    //话题初始化，默认值与真机 tarkbot_robot 相同
    private_nh_.param<std::string>("cmd_vel_topic", cmd_vel_topic_, "cmd_vel");
    private_nh_.param<std::string>("drive_topic", drive_topic_, "drive_cmd");

    //阿克曼底盘参数初始化，默认值参考《R5系列阿克曼底盘用户手册》
    double max_steering_angle_deg;
    private_nh_.param<double>("wheelbase", wheelbase_, 0.15);              //轴距H
    private_nh_.param<double>("max_linear_speed", max_linear_speed_, 1.2); //底盘最高速度1.2m/s
    private_nh_.param<double>("max_steering_angle", max_steering_angle_deg, 30.0); //前轮最大转角，单位deg
    private_nh_.param<double>("min_turning_radius", min_turning_radius_, 0.55);    //最小转弯半径0.55m
    private_nh_.param<bool>  ("enforce_ackermann_limits", enforce_ackermann_limits_, true);

    //角度转换，统一使用弧度计算
    max_steering_angle_ = max_steering_angle_deg * M_PI / 180.0;

    //实例化发布者对象
    drive_pub_ = nh_.advertise<geometry_msgs::Twist>(drive_topic_, 10);

    //实例化订阅者对象
    cmd_vel_sub_ = nh_.subscribe<geometry_msgs::Twist>(cmd_vel_topic_, 100,
                                                       &TarkbotSimDrive::cmdVelCallback, this);

    ROS_INFO("Tarkbot Sim Drive setup subscriber on %s [geometry_msgs/Twist]", cmd_vel_topic_.c_str());
    ROS_INFO("Tarkbot Sim Drive setup publisher  on %s [geometry_msgs/Twist]", drive_topic_.c_str());
    ROS_INFO("Tarkbot Sim Drive Ackermann limit: max_speed %.2fm/s, max_steering_angle %.1fdeg, min_turning_radius %.2fm, enable %d",
             max_linear_speed_, max_steering_angle_ * 180.0 / M_PI, min_turning_radius_, enforce_ackermann_limits_);
    ROS_INFO("Tarkbot Sim Drive Ackermann steering is solved by the sim lower board (libtarkbot_sim_mcu.so), here only limits cmd_vel");
}

/*
 * @功  能  cmd_vel 速度话题订阅回调函数，限幅后把 (v, ω) 下发给仿真下位机
 */
void TarkbotSimDrive::cmdVelCallback(const geometry_msgs::Twist::ConstPtr& msg)
{
    double linear  = msg->linear.x;
    double angular = msg->angular.z;

    //阿克曼底盘没有横移自由度，linear.y直接忽略
    if(std::fabs(msg->linear.y) > 1e-3)
    {
        ROS_WARN_THROTTLE(2.0, "Tarkbot Ackermann chassis can not move sideways, ignore linear.y = %.3f", msg->linear.y);
    }

    //按阿克曼底盘约束对速度指令限幅
    ackermannLimit(linear, angular);

    //下发仿真下位机：真机走串口，仿真走话题
    geometry_msgs::Twist cmd_msg;
    cmd_msg.linear.x  = linear;
    cmd_msg.linear.y  = 0.0;
    cmd_msg.angular.z = angular;
    drive_pub_.publish(cmd_msg);
}

/*
 * @功  能  按阿克曼底盘约束对速度指令限幅(与真机 tarkbot_robot.cpp 一致)
 *          1.线速度限制在底盘最大速度内
 *          2.转弯半径 R = Vx/Vw 不小于R_min，即 |Vw| ≤ |Vx|/R_min
 *          3.等效前轮转角 β = atan(H*Vw/Vx) 不超过最大转角β_max
 *          4.阿克曼底盘没有原地转向能力，|Vx|≈0时禁止转向
 * @参  数  linear：目标线速度，单位m/s，限幅后原地返回
 *          angular：目标角速度，单位rad/s，限幅后原地返回
 */
void TarkbotSimDrive::ackermannLimit(double& linear, double& angular)
{
    //是否使能ROS端限幅
    if(!enforce_ackermann_limits_)
    {
        return;
    }

    //线速度限幅
    if(linear >  max_linear_speed_) linear =  max_linear_speed_;
    if(linear < -max_linear_speed_) linear = -max_linear_speed_;

    //原地转向保护，阿克曼底盘转向时必须有前进/后退速度
    if(std::fabs(linear) < 1e-3)
    {
        angular = 0.0;
        return;
    }

    //角速度上限，同时受最小转弯半径和前轮最大转角约束，取较小值，参数为0时该约束不生效
    double angular_limit = 1e6;

    if(min_turning_radius_ > 0)
    {
        double angular_limit_radius = std::fabs(linear) / min_turning_radius_;   //R = Vx/Vw ≥ R_min
        if(angular_limit_radius < angular_limit) angular_limit = angular_limit_radius;
    }

    if(wheelbase_ > 0)
    {
        double angular_limit_steer = std::fabs(linear) * std::tan(max_steering_angle_) / wheelbase_;  //β = atan(H*Vw/Vx) ≤ β_max
        if(angular_limit_steer < angular_limit) angular_limit = angular_limit_steer;
    }

    //角速度限幅
    if(angular >  angular_limit) angular =  angular_limit;
    if(angular < -angular_limit) angular = -angular_limit;
}

int main(int argc, char** argv)
{
    ros::init(argc, argv, "tarkbot_sim_drive_node");

    ROS_INFO("Tarkbot Sim Drive is Starting ......  ");

    TarkbotSimDrive drive;

    ros::spin();

    return 0;
}
