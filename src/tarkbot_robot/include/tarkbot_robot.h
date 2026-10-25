/*
 * Copyright 2022 XTARK ROBOTIS CO., LTD.
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 *
 *      http://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 */

#ifndef TARKBOT_ROBOT_H
#define TARKBOT_ROBOT_H

//C语言相关头文件
#include <memory>
#include <string>
#include <vector>
#include <math.h>
#include <iostream>
#include <termios.h>

//Boost库文件
#include <boost/asio.hpp>
#include <boost/asio/serial_port.hpp>
#include <boost/system/error_code.hpp>
#include <boost/system/system_error.hpp>
#include <boost/bind.hpp>
#include <boost/thread.hpp>

//ROS相关头文件
#include <ros/ros.h>    
#include <tf2/LinearMath/Quaternion.h>
#include <tf2_ros/transform_broadcaster.h>
#include <nav_msgs/Odometry.h>
#include <std_msgs/Int32.h>
#include <std_msgs/Int16.h>
#include <std_msgs/Int8.h>
#include <std_msgs/UInt16.h>
#include <std_msgs/Float32.h>
#include <sensor_msgs/Range.h>
#include <sensor_msgs/Imu.h>
#include <geometry_msgs/Twist.h>
#include <geometry_msgs/TransformStamped.h>

#define PI 3.1415926

//机器人通信帧头定义
#define  ID_CPR2ROS_DATA    0x10    //下位计向ROS发送的综合数据
#define  ID_ROS2CTR_VEL     0x50    //ROS向下位机发送的速度数据(阿克曼:线性X为目标速度，角Z为目标角速度)

/*
 * 阿克曼底盘说明(R5系列阿克曼底盘，前轮由舵机控制转向，后轮电子差速驱动)
 *
 * 通信协议保持不变：
 *   ID_ROS2CTR_VEL(0x50)仍为6字节，依次为linear.x、linear.y、angular.z，
 *   其中linear.y恒为0(阿克曼无横移自由度)，angular.z仍为目标角速度ω(单位:rad/s)，
 *   由下位机固件完成阿克曼逆向运动学解算(后轮差速+舵机转角映射)，ROS端不做解算。
 *
 * ROS端仅按阿克曼底盘约束对速度指令限幅：
 *   R = Vx / Vw ≥ R_min          转弯半径不小于最小转弯半径
 *   β = atan(H / R) ≤ β_max      等效前轮转角不超过舵机最大转角
 *   阿克曼底盘没有原地转向能力，Vx≈0时禁止转向
 *   手册公式来源：《R5系列阿克曼小车底盘用户手册》第6章 运动学模型
 */

//IMU加速度计量程±2g，对应数据范围±32768
//加速度计原始数据转换位m/s^2单位，32768/2g=32768/19.6=1671.84
#define ACC_RATIO 	  (2*9.8/32768)

//IMU陀螺仪量程±500°，对应数据范围±32768
//陀螺仪原始数据转换位弧度(rad)单位
#define GYRO_RATIO   ((500*PI/180)/32768)

//机器人数据处理周期,单位S
#define DATA_PERIOD   0.02f

typedef boost::shared_ptr<boost::asio::serial_port> serial_ptr;

//IMU数据结构体
struct imu_data
{
    float acc_x;
    float acc_y;
    float acc_z;    

    float gyro_x;
    float gyro_y;
    float gyro_z;
};

//IMU四元数结构体
struct imu_orientation_data
{
    float w;
    float x;
    float y;
    float z;    
};

//机器人速度数据结构体
struct velocity_data
{
    float linear_x;
    float linear_y;
    float angular_z;    
};

//机器人位置数据结构体
struct pose_data
{
    float pos_x;
    float pos_y;
    float angular_z;    
};


//机器人底盘驱动类
class TarkbotRobot
{
    public:
        TarkbotRobot();   //构造函数
        ~TarkbotRobot();  //析构函数

    private:
        //串口操作
        bool openSerialPort();
        void closeSerialPort();

        //串口发送数据，塔克X-Protocol协议
        void sendSerialPacket(uint8_t *pbuf, uint8_t len, uint8_t num);
        
        //串口多线程接收函数
        void recvCallback();
        void recvDataHandle(uint8_t* buffer_data);

        //速度消息回调函数
        void cmdVelCallback(const geometry_msgs::Twist::ConstPtr& msg);

        //阿克曼底盘运动学
        void ackermannLimit(double& linear, double& angular);   //按阿克曼约束对速度指令限幅
        double calcSteeringAngle(double linear, double angular); //由Vx、Vw求等效前轮转角β(单位:rad)
        double calcServoAngle(double linear, double angular);    //由Vx、Vw求舵机转角(单位:deg，手册拟合曲线)
        void printAckermannDebug(double linear, double angular); //打印转向标定调试信息

        //发布话题消息
        void publishOdom();     //发布里程计话题
		void publishImu();      //发布IMU传感器话题
		void publishBatVol();   //发布电池电压话题

        //发布odom里程计TF坐标变换
        void publishOdomTF();   

        //计算IMU 四元数
        void calculateImuQuaternion(struct imu_data imu_cel);

        //串口指针
        std::string     serial_port_;
        int             serial_port_baud_;
        boost::shared_ptr<boost::asio::serial_port>  serial_ptr_;
        boost::system::error_code err_code_;
        boost::asio::io_service io_service_;

        //数据定义
        struct imu_data imu_data_;    //IMU数据
        struct imu_orientation_data orient_data_;  //IMU四元数姿态数据
        struct velocity_data vel_data_;    //机器人的速度
        struct pose_data pos_data_;    //机器人的位置
        float  bat_vol_data_;    //机器人电池电压数据

        //阿克曼底盘参数
        double wheelbase_;          //轴距H，单位m
        double track_;              //轮距W，单位m
        double max_linear_speed_;   //最大线速度，单位m/s
        double max_steering_angle_; //最大前轮转角β_max，单位rad
        double min_turning_radius_; //最小转弯半径R_min，单位m
        bool   enforce_ackermann_limits_;   //是否在ROS端进行阿克曼限幅
        double servo_center_us_;    //舵机中位脉宽，单位us
        double servo_pwm_min_us_;   //舵机最小脉宽，单位us
        double servo_pwm_max_us_;   //舵机最大脉宽，单位us
        double servo_angle_range_;  //舵机行程，单位deg
        double servo_center_trim_;  //舵机中位标定偏置，单位deg

        //Frame定义
        std::string odom_frame_;    //里程计
        std::string base_frame_;  //机器人
        std::string imu_frame_;     //IMU

        //话题定义
        std::string odom_topic_;    //里程计
        std::string imu_topic_;     //IMU话题
        std::string bat_topic_;     //电池话题
        std::string cmd_vel_topic_;     //电池话题

        //消息定义
        nav_msgs::Odometry odom_msgs_;  //里程计发布消息
        sensor_msgs::Imu imu_msgs_;  //IMU发布消息
        std_msgs::Float32 bat_msgs_;  //电池电压发布消息

        //发布器定义
        ros::Publisher odom_pub_;  
        ros::Publisher bat_pub_;
        ros::Publisher imu_pub_;

        //订阅器定义
        ros::Subscriber cmd_vel_sub_;
        ros::Subscriber beep_sub_;
       
        //TF变换定义
        bool pub_odom_tf_;
        geometry_msgs::TransformStamped transform_stamped_;
        tf2_ros::TransformBroadcaster transform_broadcaster_;
};

#endif
