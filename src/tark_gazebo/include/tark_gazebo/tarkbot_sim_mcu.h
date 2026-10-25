/*
 * 仿真下位机：在 Gazebo 里扮演真机的 OpenCTR 板
 *
 * 真机分层(见 tarkbot_robot/src/tarkbot_robot.cpp)：
 *   ROS 节点只把 (v, ω) 限幅后下发串口，**阿克曼逆解算在下位机固件里做**；
 *   编码器数据再由下位机回传，ROS 节点拿它积分出 odom 发布。
 * 仿真分层(本插件 + 本包 src/tarkbot_sim_drive.cpp 节点)：
 *   tarkbot_sim_drive  订阅 cmd_vel -> 阿克曼限幅 -> 发 drive_cmd (v, ω)
 *   本插件(下位机)      收 drive_cmd -> 逆解算 -> 驱动前桥舵机关节与两个后轮关节
 *                      -> 由后轮编码器求 v、前轮转角求 ω(阿克曼模型) 反算 odom + TF
 *
 * 机械口径(与真机一致，改之前先跟用户确认)：
 *   - 前轮两个关节是**从动轮**：本插件不认领它们，不受力、随地面自由滚动；
 *   - 后轮两个关节是**两个编码器电机驱动的主动轮**，差速前进/转向；
 *   - 转向由前桥舵机带动整根前桥(front_connect_joint，单轴整体转向)完成。
 *
 * 限幅职责划分：完整阿克曼限幅只在 ROS 节点里做(真机也是这样)；本插件只做
 * 机械钳位(前桥关节限位、轮关节角速度上限)与指令超时保护，两处限幅互不遮盖。
 */

#ifndef TARK_GAZEBO_TARKBOT_SIM_MCU_H
#define TARK_GAZEBO_TARKBOT_SIM_MCU_H

#include <atomic>
#include <memory>
#include <mutex>
#include <string>
#include <thread>

#include <gazebo/common/Events.hh>
#include <gazebo/common/Plugin.hh>
#include <gazebo/common/Time.hh>
#include <gazebo/physics/physics.hh>
#include <geometry_msgs/Twist.h>
#include <nav_msgs/Odometry.h>
#include <ros/callback_queue.h>
#include <ros/ros.h>
#include <tf2_ros/transform_broadcaster.h>

namespace tark_gazebo
{

class TarkbotSimMcu : public gazebo::ModelPlugin
{
    public:
        TarkbotSimMcu();
        virtual ~TarkbotSimMcu();

        //插件入口，SDF/URDF 里的 <plugin> 参数在这里读
        virtual void Load(gazebo::physics::ModelPtr model, sdf::ElementPtr sdf);

    private:
        //每个物理步进回调，内部按 update_rate 分频
        void OnUpdate();

        //一个控制周期：超时保护 -> 逆解算 -> 驱动关节 -> 里程计
        void SpinOnce(double dt);

        //指令回调，跑在插件自己的回调队列线程里
        void CmdVelCallback(const geometry_msgs::Twist::ConstPtr& msg);

        //发布里程计话题与 odom -> base_footprint 变换
        void PublishOdometry(double linear, double angular);

        //SDF 参数读取，缺省时用 default 值
        template <typename T>
        T Param(const sdf::ElementPtr& sdf, const std::string& name, const T& default_value)
        {
            if(sdf->HasElement(name))
            {
                return sdf->Get<T>(name);
            }

            //注意：日志文案一律用英文。rosconsole 会把格式串里的非 ASCII 字符换成 '?'
            //（printf 不受影响，纯属 rosconsole 的行为），中文只写在注释里。
            ROS_INFO("Tarkbot Sim Mcu missing parameter <%s>, using default value", name.c_str());

            return default_value;
        }

        //-------------------- 接口参数(与真机 tarkbot_robot 同名同义) --------------------
        std::string command_topic_;      //下位机指令话题，(v, ω)
        std::string odometry_topic_;     //里程计话题
        std::string odometry_frame_;     //里程计坐标系
        std::string robot_base_frame_;   //机器人坐标系
        bool        publish_odom_tf_;    //是否发布 odom -> base_footprint 变换
        double      update_rate_;        //控制周期，真机下位机数据周期 50Hz
        double      update_period_;

        //-------------------- 关节 --------------------
        gazebo::physics::JointPtr steering_joint_;       //前桥舵机
        gazebo::physics::JointPtr left_wheel_joint_;     //左后轮电机
        gazebo::physics::JointPtr right_wheel_joint_;    //右后轮电机
        double steer_lower_limit_;    //前桥关节机械限位，取自 URDF
        double steer_upper_limit_;

        //-------------------- 底盘几何 --------------------
        double wheelbase_;           //轴距H，前桥轴线到后轮轴线的x向距离
        double wheel_separation_;    //后轮接触中心距W
        double wheel_radius_;        //轮半径

        //-------------------- 机械与伺服参数 --------------------
        double max_wheel_speed_;     //轮关节角速度上限，rad/s
        double wheel_torque_;        //轮电机力矩上限，Nm
        double steering_torque_;     //舵机力矩上限，Nm
        double steering_max_rate_;   //舵机最大角速度，rad/s
        double steering_gain_;       //舵机位置环增益，rad/s per rad
        double steering_tolerance_;  //舵机到位死区，rad
        double cmd_timeout_;         //指令超时，s，超时停车回正；0表示关闭

        //-------------------- 指令状态 --------------------
        std::mutex  cmd_mutex_;      //指令回调线程与物理线程之间的锁
        double      cmd_linear_;     //目标线速度，m/s
        double      cmd_angular_;    //目标角速度，rad/s
        double      last_cmd_time_;  //最后一条指令的仿真时刻，s
        bool        cmd_received_;   //是否收到过指令
        bool        timed_out_;      //是否因超时停车，边沿触发只报一次

        //-------------------- 里程计状态 --------------------
        double pos_x_;    //里程计位置x，m
        double pos_y_;    //里程计位置y，m
        double yaw_;      //绕Z轴角位移，rad

        //-------------------- Gazebo / ROS --------------------
        gazebo::physics::ModelPtr model_;
        gazebo::event::ConnectionPtr update_connection_;
        gazebo::common::Time last_update_time_;   //上一次控制周期的仿真时刻

        std::unique_ptr<ros::NodeHandle> ros_node_;
        ros::CallbackQueue cmd_queue_;            //插件自己的回调队列，gazebo 不 spin 全局队列
        ros::Subscriber cmd_sub_;
        ros::Publisher  odom_pub_;
        std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;
        std::thread cmd_thread_;
        std::atomic<bool> running_;
};

}

#endif
