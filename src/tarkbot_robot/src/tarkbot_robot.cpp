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

#include "tarkbot_robot.h"

/*
 * @功  能  主函数，ROS初始化，调用构造函数初始化
 */
int main(int argc, char** argv)
{
    //ROS初始化 并设置节点名称 
    ros::init(argc,argv,"tarkbot_robot_node");

    ROS_INFO("Tarkbot Robot is Starting ......  ");
    
    //实例化一个对象
    TarkbotRobot robot;

    return 0;
} 

/*
 * @功  能  构造函数，机器人初始化
 */
TarkbotRobot::TarkbotRobot()
{
        //创建节点句柄
    ros::NodeHandle nh_;
    ros::NodeHandle private_nh_("~");

    //frame初始化
    private_nh_.param<std::string>("odom_frame", odom_frame_, "odom"); 
    private_nh_.param<std::string>("base_frame", base_frame_, "base_footprint");
    private_nh_.param<std::string>("imu_frame", imu_frame_, "imu_link");

    //话题消息初始化
    private_nh_.param<std::string>("odom_topic", odom_topic_, "odom"); 
    private_nh_.param<std::string>("imu_topic", imu_topic_, "imu");
    private_nh_.param<std::string>("battery_topic", bat_topic_, "bat_vol");
    private_nh_.param<std::string>("cmd_vel_topic", cmd_vel_topic_, "cmd_vel");

    //参数初始化
    private_nh_.param<std::string>("robot_port", serial_port_, "/dev/ttyTHS1");
    private_nh_.param<int>        ("robot_port_baud", serial_port_baud_, 230400);
    private_nh_.param<bool>       ("pub_odom_tf", pub_odom_tf_, true);

    //阿克曼底盘参数初始化，默认值参考《R5系列阿克曼小车底盘用户手册》
    double max_steering_angle_deg;
    private_nh_.param<double>("wheelbase", wheelbase_, 0.15);              //轴距H
    private_nh_.param<double>("track", track_, 0.16);                      //轮距W
    private_nh_.param<double>("max_linear_speed", max_linear_speed_, 1.2); //底盘最高速度1.2m/s
    private_nh_.param<double>("max_steering_angle", max_steering_angle_deg, 30.0); //前轮最大转角，单位deg
    private_nh_.param<double>("min_turning_radius", min_turning_radius_, 0.55);    //最小转弯半径0.55m
    private_nh_.param<bool>  ("enforce_ackermann_limits", enforce_ackermann_limits_, true);

    //舵机标定参数(S620F-180舵机，行程180°，脉宽500~2500us)，仅用于打印标定参考信息
    private_nh_.param<double>("servo_center_us", servo_center_us_, 1500.0);
    private_nh_.param<double>("servo_pwm_min_us", servo_pwm_min_us_, 500.0);
    private_nh_.param<double>("servo_pwm_max_us", servo_pwm_max_us_, 2500.0);
    private_nh_.param<double>("servo_angle_range", servo_angle_range_, 180.0);
    private_nh_.param<double>("servo_center_trim", servo_center_trim_, 0.0);

    //角度转换，统一使用弧度计算
    max_steering_angle_ = max_steering_angle_deg * PI / 180.0;

    //实例化发布者对象
    odom_pub_ = nh_.advertise<nav_msgs::Odometry>(odom_topic_, 50);
    imu_pub_  = nh_.advertise<sensor_msgs::Imu>(imu_topic_, 50);    
    bat_pub_  = nh_.advertise<std_msgs::Float32>(bat_topic_, 10);

    //实例化订阅者对象
    cmd_vel_sub_ = nh_.subscribe<geometry_msgs::Twist>(cmd_vel_topic_, 100, &TarkbotRobot::cmdVelCallback, this);

    //数据初始化
    memset(&pos_data_, 0, sizeof(pos_data_));

    //提示信息，串口端口号和波特率
    ROS_INFO("Tarkbot Robot Set serial %s at %d baud", serial_port_.c_str(), serial_port_baud_);

    //初始化串口
    if(openSerialPort())
    {
        try
        {
            //启动串口接收线程
            boost::thread recvSerial_thread(boost::bind(&TarkbotRobot::recvCallback,this));
        }
        catch(...)
        {
            ROS_ERROR("Tarkbot Robot can not open recvSerial_thread, Please check the serial port cable ");

            //关闭节点
            ros::shutdown();
            return;
        }

        ROS_INFO("Tarkbot Robot is Connected to OpenCTR board ");
    }
    else
    {
        ROS_ERROR("Tarkbot Robot can not open serial port %s, Please check the serial port cable ", serial_port_.c_str());

        //关闭节点
        ros::shutdown();
        return;
    }

    //提示信息，发布订阅的话题消息
    ROS_INFO("Tarkbot Robot setup publisher  on odom [nav_msgs/Odometry]");
    ROS_INFO("Tarkbot Robot setup publisher  on imu [sensor_msgs/Imu]");
    ROS_INFO("Tarkbot Robot setup publisher  on bat_vol [float]");
    ROS_INFO("Tarkbot Robot setup subscriber on cmd_vel [geometry_msgs/Twist]");

    //提示信息，阿克曼底盘参数
    ROS_INFO("Tarkbot Robot Ackermann chassis: wheelbase %.3fm, track %.3fm", wheelbase_, track_);
    ROS_INFO("Tarkbot Robot Ackermann limit: max_speed %.2fm/s, max_steering_angle %.1fdeg, min_turning_radius %.2fm, enable %d",
             max_linear_speed_, max_steering_angle_*180.0/PI, min_turning_radius_, enforce_ackermann_limits_);
    ROS_INFO("Tarkbot Robot Ackermann steering is solved by the OpenCTR board, ROS only limits cmd_vel");

    //机器人启动完成提示信息
    ROS_INFO("Tarkbot Robot initialization completed, is Running!");

    //进入循环处理回调函数
    ros::spin();
}



/*
 * @功  能  析构函数，对象生命周期结束时系统会调用这个函数
 */
TarkbotRobot::~TarkbotRobot()
{
    static uint8_t vel_data[11];
    static uint8_t beep_data[1];

    //发送静止指令
    vel_data[0] = 0;
    vel_data[1] = 0;
    vel_data[2] = 0;
    vel_data[3] = 0;
    vel_data[4] = 0;
    vel_data[5] = 0;
    sendSerialPacket(vel_data, 6, ID_ROS2CTR_VEL);

    //数据转换
    beep_data[0] = 0;

    //关闭串口
    closeSerialPort();

    //提示信息
    ROS_INFO("Tarkbot Robot shutting down.");
}

/*
 * @功  能  初始化串口
 */
bool TarkbotRobot::openSerialPort()
{
    //检查串口是否已经被打开
    if(serial_ptr_)
    {
        ROS_INFO("The SerialPort is already opened!\r\n");
        return false;
    }

    //开打串口
    serial_ptr_ = serial_ptr(new boost::asio::serial_port(io_service_));
    serial_ptr_->open(serial_port_,err_code_);

    //串口是否正常打开
    if(err_code_)
    {
        ROS_ERROR("Open Port: %s Failed! Aboart!",serial_port_.c_str());
        return false;
    }

    //初始化串口参数
    serial_ptr_->set_option(boost::asio::serial_port_base::baud_rate(serial_port_baud_));
    serial_ptr_->set_option(boost::asio::serial_port_base::character_size(8));
    serial_ptr_->set_option(boost::asio::serial_port_base::stop_bits(boost::asio::serial_port_base::stop_bits::one));
    serial_ptr_->set_option(boost::asio::serial_port_base::parity(boost::asio::serial_port_base::parity::none));
    serial_ptr_->set_option(boost::asio::serial_port_base::flow_control(boost::asio::serial_port_base::flow_control::none));

    return true;
}

/*
 * @功  能  关闭串口
 */
void TarkbotRobot::closeSerialPort()
{
    //如果串口被打开，则关闭串口
    if(serial_ptr_)
    {
        serial_ptr_->cancel();
        serial_ptr_->close();
        serial_ptr_.reset();
    }

    //
    io_service_.stop();
    io_service_.reset();
}


//协议解析变量
uint8_t rx_con = 0;  //接收计数器
uint8_t rx_checksum; //帧头部分校验和
uint8_t rx_buf[60];  //接收缓冲
/*
 * @功  能  串口接收回调函数，接收塔克X-Protocol
 */
void TarkbotRobot::recvCallback()
{
    //接收数据
	uint8_t res;

    while(1)
    {
        //读取串口数据
        boost::asio::read(*serial_ptr_.get(), boost::asio::buffer(&res, 1), err_code_);

        //塔克X-Protocol协议解析数据
        if(rx_con < 3)    //=========接收帧头 + 长度
        {
            if(rx_con == 0)  //接收帧头1 0xAA
            {
                if(res == 0xAA)
                {
                    rx_buf[0] = res;
                    rx_con = 1;					
                }
                else
                {
                    
                }
            }else if(rx_con == 1) //接收帧头2 0x55
            {
                if(res == 0x55)
                {
                    rx_buf[1] = res;
                    rx_con = 2;
                }
                else
                {
                    rx_con = 0;						
                }				
            }
            else  //接收数据长度
            {
                rx_buf[2] = res;
                rx_con = 3;
                rx_checksum = (0xAA+0x55) + res;	//计算校验和
            }
        }
        else    //=========接收数据
        {
            if(rx_con < (rx_buf[2]-1) )
            {
                rx_buf[rx_con] = res;
                rx_con++;
                rx_checksum = rx_checksum + res;					
            }
            else    //判断最后1位
            {
                //接收完成，恢复初始状态
                rx_con = 0;					
                
                //数据校验
                if( res == rx_checksum )  //校验正确
                {	
                    //调用串口数据处理函数
                    recvDataHandle(rx_buf);
                }	
            }
        }         
    }
}

/*
 * @功  能  串口接收数据处理
 */
void TarkbotRobot::recvDataHandle(uint8_t* buffer_data)
{
    //机器人数据
    if(buffer_data[3] == ID_CPR2ROS_DATA)
    {
        //解析IMU加速度数据
        imu_data_.acc_x =  ((double)((int16_t)(buffer_data[4]*256+buffer_data[5]))*ACC_RATIO);
        imu_data_.acc_y =  ((double)((int16_t)(buffer_data[6]*256+buffer_data[7]))*ACC_RATIO);
        imu_data_.acc_z =  ((double)((int16_t)(buffer_data[8]*256+buffer_data[9]))*ACC_RATIO);

        //解析IMU陀螺仪数据
        imu_data_.gyro_x  = ((double)((int16_t)(buffer_data[10]*256+buffer_data[11]))*GYRO_RATIO);
        imu_data_.gyro_y  = ((double)((int16_t)(buffer_data[12]*256+buffer_data[13]))*GYRO_RATIO);
        imu_data_.gyro_z  = ((double)((int16_t)(buffer_data[14]*256+buffer_data[15]))*GYRO_RATIO);

        //解析机器人速度(阿克曼底盘：linear_y无意义，后轮差速只产生前进和转向)
        vel_data_.linear_x = ((double)((int16_t)(buffer_data[16]*256+buffer_data[17]))/1000);
        vel_data_.linear_y = 0;
        vel_data_.angular_z = ((double)((int16_t)(buffer_data[20]*256+buffer_data[21]))/1000);

        //解析电压值
        bat_vol_data_ = (double)(((buffer_data[22]<<8)+buffer_data[23]))/100;

        //计算里程计数据(阿克曼/单车模型：沿车头方向前进，yaw由下位机反馈的角速度积分)
        //采用中点积分，转弯时直线近似误差更小
        pos_data_.pos_x += vel_data_.linear_x * cos(pos_data_.angular_z + 0.5*vel_data_.angular_z*DATA_PERIOD) * DATA_PERIOD;
        pos_data_.pos_y += vel_data_.linear_x * sin(pos_data_.angular_z + 0.5*vel_data_.angular_z*DATA_PERIOD) * DATA_PERIOD;
        pos_data_.angular_z += vel_data_.angular_z * DATA_PERIOD;   //绕Z轴的角位移，单位：rad

        //计算IMU四元数数据
        calculateImuQuaternion(imu_data_);

        //发布话题消息
        publishOdom();     //发布里程计话题
		publishImu();      //发布IMU传感器话题
		publishBatVol();   //发布电池电压话题

        //发布odom里程计TF坐标变换（odom --> base_footprint）
        publishOdomTF();
    }
}

/*
 * @功  能  发布IMU话题消息
 */
void TarkbotRobot::publishImu()
{
    //获取数据
    imu_msgs_.header.stamp = ros::Time::now();
    imu_msgs_.header.frame_id = imu_frame_;
    imu_msgs_.angular_velocity.x = imu_data_.gyro_x;
    imu_msgs_.angular_velocity.y = imu_data_.gyro_y;
    imu_msgs_.angular_velocity.z = imu_data_.gyro_z;
    imu_msgs_.linear_acceleration.x = imu_data_.acc_x;
    imu_msgs_.linear_acceleration.y = imu_data_.acc_y;
    imu_msgs_.linear_acceleration.z = imu_data_.acc_z;
    imu_msgs_.orientation.x = orient_data_.x; 
    imu_msgs_.orientation.y = orient_data_.y; 
    imu_msgs_.orientation.z = orient_data_.z;
    imu_msgs_.orientation.w = orient_data_.w;

    //不使用姿态角度
    imu_msgs_.orientation.x = 0; 
    imu_msgs_.orientation.y = 0; 

    //协防差矩阵
    imu_msgs_.orientation_covariance = {  1e6,    0,    0,
                                            0,  1e6,    0,
                                            0,    0, 1e-6};
    imu_msgs_.angular_velocity_covariance = { 1e6,    0,    0,
                                                0,  1e6,    0,
                                                0,    0, 1e-6};
    imu_msgs_.linear_acceleration_covariance = {    0,    0,    0,
                                                    0,    0,    0,
                                                    0,    0,    0};

    //发布
    imu_pub_.publish(imu_msgs_);
}

/*
 * @功  能  发布odom里程计话题消息
 */
void TarkbotRobot::publishOdom()
{
    //计算里程计四元数
    tf2::Quaternion odom_quat;
    odom_quat.setRPY(0,0,pos_data_.angular_z);       

    //获取数据
    odom_msgs_.header.stamp    = ros::Time::now();
    odom_msgs_.header.frame_id = odom_frame_;
    odom_msgs_.child_frame_id  = base_frame_;
    odom_msgs_.pose.pose.position.x = pos_data_.pos_x;
    odom_msgs_.pose.pose.position.y = pos_data_.pos_y;
    odom_msgs_.pose.pose.position.z = 0;  //高度为0
    odom_msgs_.pose.pose.orientation.x = odom_quat.getX();
    odom_msgs_.pose.pose.orientation.y = odom_quat.getY();
    odom_msgs_.pose.pose.orientation.z = odom_quat.getZ();
    odom_msgs_.pose.pose.orientation.w = odom_quat.getW();
    odom_msgs_.twist.twist.linear.x = vel_data_.linear_x;
    odom_msgs_.twist.twist.linear.y = vel_data_.linear_y;
    odom_msgs_.twist.twist.angular.z = vel_data_.angular_z;

    //里程计协防差矩阵，用于robt_pose_ekf功能包，静止和运动使用不同的参数
    if(vel_data_.linear_x==0 && vel_data_.linear_y==0 && vel_data_.angular_z==0)
    {
        //机器人静止时，IMU水平陀螺仪会存在零飘，编码器没有误差，编码器数据权重增加
        odom_msgs_.pose.covariance = {   1e-9,    0,    0,    0,    0,    0, 
                                            0, 1e-3, 1e-9,    0,    0,    0,
                                            0,    0,  1e6,    0,    0,    0,
                                            0,    0,    0,  1e6,    0,    0,
                                            0,    0,    0,    0,  1e6,    0,
                                            0,    0,    0,    0,    0, 1e-9 };

        odom_msgs_.twist.covariance = {  1e-9,    0,    0,    0,    0,    0, 
                                            0, 1e-3, 1e-9,    0,    0,    0,
                                            0,    0,  1e6,    0,    0,    0,
                                            0,    0,    0,  1e6,    0,    0,
                                            0,    0,    0,    0,  1e6,    0,
                                            0,    0,    0,    0,    0, 1e-9 };
    }
    else
    {
        //机器人运动时，轮子滑动编码器误差增加，IMU陀螺仪数据更加准确，IMU数据权重增加
        odom_msgs_.pose.covariance = {   1e-3,    0,    0,    0,    0,    0, 
                                            0, 1e-3,    0,    0,    0,    0,
                                            0,    0,  1e6,    0,    0,    0,
                                            0,    0,    0,  1e6,    0,    0,
                                            0,    0,    0,    0,  1e6,    0,
                                            0,    0,    0,    0,    0,  1e3 };

        odom_msgs_.twist.covariance = {  1e-3,    0,    0,    0,    0,    0, 
                                            0, 1e-3,    0,    0,    0,    0,
                                            0,    0,  1e6,    0,    0,    0,
                                            0,    0,    0,  1e6,    0,    0,
                                            0,    0,    0,    0,  1e6,    0,
                                            0,    0,    0,    0,    0,  1e3 };
    }

    //发布
    odom_pub_.publish(odom_msgs_);
}

/*
 * @功  能  发布电池电压话题消息
 */
void TarkbotRobot::publishBatVol()
{
    //获取数据
    bat_msgs_.data = bat_vol_data_;

    //发布
    bat_pub_.publish(bat_msgs_);
}

/*
 * @功  能  发布里程计到base_footprint的TF坐标变换
 */
void TarkbotRobot::publishOdomTF()
{
    //发布里程计到footprint坐标变换
    if(pub_odom_tf_ == true)
    {
        //计算里程计TF四元数
        tf2::Quaternion q;
        q.setRPY(0,0,pos_data_.angular_z);

        //填充数据
        transform_stamped_.header.stamp    = ros::Time::now();
        transform_stamped_.header.frame_id = odom_frame_;
        transform_stamped_.child_frame_id  = base_frame_;

        transform_stamped_.transform.translation.x = pos_data_.pos_x;
        transform_stamped_.transform.translation.y = pos_data_.pos_y;
        transform_stamped_.transform.translation.z = 0.0;

        transform_stamped_.transform.rotation.x = q.x();
        transform_stamped_.transform.rotation.y = q.y();
        transform_stamped_.transform.rotation.z = q.z();
        transform_stamped_.transform.rotation.w = q.w();

        //发布TF坐标变换
        transform_broadcaster_.sendTransform(transform_stamped_);
    }
}

/*
 * @功  能  cmd_vel 速度话题订阅回调函数，根据订阅的指令通过串口发指令控制下位机
 *          阿克曼底盘由下位机解算：linear.x为目标速度，angular.z为目标角速度
 */
void TarkbotRobot::cmdVelCallback(const geometry_msgs::Twist::ConstPtr& msg)
{
    static uint8_t vel_data[11];

    double linear  = msg->linear.x;
    double angular = msg->angular.z;

    //阿克曼底盘没有横移自由度，linear.y直接忽略
    if(fabs(msg->linear.y) > 1e-3)
    {
        ROS_WARN_THROTTLE(2.0, "Tarkbot Ackermann chassis can not move sideways, ignore linear.y = %.3f", msg->linear.y);
    }

    //按阿克曼底盘约束对速度指令限幅
    ackermannLimit(linear, angular);

    //打印转向标定调试信息
    printAckermannDebug(linear, angular);

    //协议安全限幅，速度指令为int16整数(mm/s、mrad/s)，避免超范围数值溢出后方向反转
    if(linear >  32.0) linear =  32.0;
    if(linear < -32.0) linear = -32.0;
    if(angular >  32.0) angular =  32.0;
    if(angular < -32.0) angular = -32.0;

    //数据转换，linear.y恒为0
    int16_t linear_int  = (int16_t)(linear*1000);    //单位：mm/s
    int16_t angular_int = (int16_t)(angular*1000);   //单位：mrad/s

    vel_data[0] = (uint8_t)(linear_int>>8);
    vel_data[1] = (uint8_t)(linear_int);
    vel_data[2] = 0;
    vel_data[3] = 0;
    vel_data[4] = (uint8_t)(angular_int>>8);
    vel_data[5] = (uint8_t)(angular_int);

    //发送串口数据
    sendSerialPacket(vel_data, 6, ID_ROS2CTR_VEL);
}

/*
 * @功  能  按阿克曼底盘约束对速度指令限幅
 *          1.线速度限制在底盘最大速度内
 *          2.转弯半径 R = Vx/Vw 不小于R_min，即 |Vw| ≤ |Vx|/R_min
 *          3.等效前轮转角 β = atan(H*Vw/Vx) 不超过最大转角β_max
 *          4.阿克曼底盘没有原地转向能力，|Vx|≈0时禁止转向
 * @参  数  linear：目标线速度，单位m/s，限幅后原地返回
 *          angular：目标角速度，单位rad/s，限幅后原地返回
 */
void TarkbotRobot::ackermannLimit(double& linear, double& angular)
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
    if(fabs(linear) < 1e-3)
    {
        angular = 0.0;
        return;
    }

    //角速度上限，同时受最小转弯半径和前轮最大转角约束，取较小值，参数为0时该约束不生效
    double angular_limit = 1e6;

    if(min_turning_radius_ > 0)
    {
        double angular_limit_radius = fabs(linear) / min_turning_radius_;   //R = Vx/Vw ≥ R_min
        if(angular_limit_radius < angular_limit) angular_limit = angular_limit_radius;
    }

    if(wheelbase_ > 0)
    {
        double angular_limit_steer = fabs(linear) * tan(max_steering_angle_) / wheelbase_;  //β = atan(H*Vw/Vx) ≤ β_max
        if(angular_limit_steer < angular_limit) angular_limit = angular_limit_steer;
    }

    //角速度限幅
    if(angular >  angular_limit) angular =  angular_limit;
    if(angular < -angular_limit) angular = -angular_limit;
}

/*
 * @功  能  由目标速度求等效前轮转角β，手册公式：β = atan(H/R)，R = Vx/Vw
 *          输入Vx、Vw，返回β，单位rad，左转为正
 */
double TarkbotRobot::calcSteeringAngle(double linear, double angular)
{
    //直行或原地不转向
    if(fabs(linear) < 1e-3)
    {
        return 0.0;
    }

    return atan(wheelbase_ * angular / linear);
}

/*
 * @功  能  由目标速度求舵机转角，用于转向标定参考(下位机固件中完成实际舵机控制)
 *          手册公式：右前轮转角 θ = atan(H/(R+W/2))，舵机角度 = -0.0041θ² + 1.205θ
 *          拟合曲线由实测标定得到，此处仅作参考，可通过servo_center_trim参数修正中位
 * @返回值  舵机转角，单位deg，相对中位角度，左转为正
 */
double TarkbotRobot::calcServoAngle(double linear, double angular)
{
    //直行或原地不转向
    if(fabs(linear) < 1e-3 || fabs(angular) < 1e-6)
    {
        return 0.0;
    }

    //转弯半径，带符号
    double radius = linear / angular;

    //右前轮转角，单位deg
    double theta = atan(wheelbase_ / (radius + track_/2.0)) * 180.0 / PI;

    //手册最小二乘拟合曲线，舵机角度与右前轮转角关系
    double servo_angle = -0.0041*theta*theta + 1.205*theta;

    return servo_angle + servo_center_trim_;
}

/*
 * @功  能  打印阿克曼转向标定调试信息
 *          输出目标速度、等效前轮转角、参考舵机角度和对应PWM脉宽，
 *          便于与实际底盘转向效果对比标定，需要开启debug日志级别查看
 */
void TarkbotRobot::printAckermannDebug(double linear, double angular)
{
    //计算等效前轮转角和舵机转角
    double steering_angle = calcSteeringAngle(linear, angular) * 180.0 / PI;   //单位deg
    double servo_angle = calcServoAngle(linear, angular);                      //单位deg

    //舵机角度换算为PWM脉宽(舵机中位servo_center_us，行程servo_angle_range)
    double servo_pwm = servo_center_us_ + servo_angle * (servo_pwm_max_us_ - servo_pwm_min_us_) / servo_angle_range_;

    ROS_DEBUG_THROTTLE(1.0, "Tarkbot Ackermann cmd: Vx=%.3fm/s Vw=%.3frad/s steering=%.1fdeg servo=%.1fdeg pwm=%.0fus",
                       linear, angular, steering_angle, servo_angle, servo_pwm);
}

/*
 * @功  能  发送串口数据包，塔克X-Protocol协议
 * @参  数  *pbuf：发送数据指针
 *          len：发送数据长度个数，长度小于64字节
 *          num：帧号，帧编码
 * @返回值	 无
 */
void TarkbotRobot::sendSerialPacket(uint8_t *pbuf, uint8_t len, uint8_t num)
{
	uint8_t i,cnt;	
    uint8_t tx_checksum = 0;//发送校验和
    uint8_t tx_buf[64];

    //判断是否超出长度
	if(len <= 64)
	{
		//获取数据
		tx_buf[0] = 0xAA;    //帧头
		tx_buf[1] = 0x55;    //
		tx_buf[2] = len+5;  //根据输出长度计算帧长度
		tx_buf[3] = num;    //帧编码
		
		for(i=0; i<len; i++)
		{
			tx_buf[4+i] = *(pbuf+i);
		}
		
		//计算校验和	
		cnt = 4+len;
		for(i=0; i<cnt; i++)
		{
			tx_checksum = tx_checksum + tx_buf[i];
		}
		tx_buf[i] = tx_checksum;

        //计算帧长度
        cnt = len+5;
		
        //发送数据
        boost::asio::write(*serial_ptr_.get(),boost::asio::buffer(tx_buf,cnt),err_code_);
	}
}



/***************四元数计算**************************************************/
volatile float twoKp = 1.0f;     // 2 * proportional gain (Kp)
volatile float twoKi = 0.0f;     // 2 * integral gain (Ki)
 // quaternion of sensor frame relative to auxiliary frame
volatile float q0 = 1.0f, q1 = 0.0f, q2 = 0.0f, q3 = 0.0f;         
 // integral error terms scaled by Ki
volatile float integralFBx = 0.0f,  integralFBy = 0.0f, integralFBz = 0.0f;
volatile const float sampling_period  = DATA_PERIOD;

float invSqrt(float number);

/*
 * @功  能  计算IMU四元数
 */
void TarkbotRobot::calculateImuQuaternion(struct imu_data imu_cel)
{
    float recipNorm;
    float halfvx, halfvy, halfvz;
    float halfex, halfey, halfez;
    float qa, qb, qc;
    float roll,pitch,yaw ;

    //首先把加速度计采集到的值(三维向量)转化为单位向量，即向量除以模
    recipNorm = invSqrt(imu_cel.acc_x * imu_cel.acc_x + imu_cel.acc_y * imu_cel.acc_y + imu_cel.acc_z * imu_cel.acc_z);

    imu_cel.acc_x *= recipNorm;
    imu_cel.acc_y *= recipNorm;
    imu_cel.acc_z *= recipNorm;      

    // 把四元数换算成方向余弦中的第三行的三个元素
    halfvx = q1 * q3 - q0 * q2;
    halfvy = q0 * q1 + q2 * q3;
    halfvz = q0 * q0 - 0.5f + q3 * q3;

    //误差是估计的重力方向和测量的重力方向的交叉乘积之和
    halfex = (imu_cel.acc_y * halfvz - imu_cel.acc_z * halfvy);
    halfey = (imu_cel.acc_z * halfvx - imu_cel.acc_x * halfvz);
    halfez = (imu_cel.acc_x * halfvy - imu_cel.acc_y * halfvx);

    // 计算并应用积分反馈（如果启用）
    if(twoKi > 0.0f) 
    {
        integralFBx += twoKi * halfex * sampling_period;  // integral error scaled by Ki
        integralFBy += twoKi * halfey * sampling_period;
        integralFBz += twoKi * halfez * sampling_period;
        imu_cel.gyro_x += integralFBx;        // apply integral feedback
        imu_cel.gyro_y += integralFBy;
        imu_cel.gyro_z += integralFBz;
    }
    else 
    {
        integralFBx = 0.0f;       // prevent integral windup
        integralFBy = 0.0f;
        integralFBz = 0.0f;
    }
    // Apply proportional feedback
    imu_cel.gyro_x += twoKp * halfex;
    imu_cel.gyro_y += twoKp * halfey;
    imu_cel.gyro_z += twoKp * halfez;        

    // Integrate rate of change of quaternion
    imu_cel.gyro_x *= (0.5f * sampling_period);   // pre-multiply common factors
    imu_cel.gyro_y *= (0.5f * sampling_period);
    imu_cel.gyro_z *= (0.5f * sampling_period);

    qa = q0;
    qb = q1;
    qc = q2;

    q0 += (-qb * imu_cel.gyro_x - qc * imu_cel.gyro_y - q3 * imu_cel.gyro_z);
    q1 += (qa * imu_cel.gyro_x + qc * imu_cel.gyro_z - q3 * imu_cel.gyro_y);
    q2 += (qa * imu_cel.gyro_y - qb * imu_cel.gyro_z + q3 * imu_cel.gyro_x);
    q3 += (qa * imu_cel.gyro_z + qb * imu_cel.gyro_y - qc * imu_cel.gyro_x); 

    // Normalise quaternion
    recipNorm = invSqrt(q0 * q0 + q1 * q1 + q2 * q2 + q3 * q3);

    q0 *= recipNorm;
    q1 *= recipNorm;
    q2 *= recipNorm;
    q3 *= recipNorm;

    //计算结果赋值到
    orient_data_.w = q0;
    orient_data_.x = q1;
    orient_data_.y = q2;
    orient_data_.z = q3;

    //计算欧拉角
    // roll = atan2f(q0*q1 + q2*q3, 0.5f - q1*q1 - q2*q2);
	// pitch = asinf(-2.0f * (q1*q3 - q0*q2));
	// yaw = atan2f(q1*q2 + q0*q3, 0.5f - q2*q2 - q3*q3);
    // ROS_INFO("IMU:%f  %f  %f ",roll,pitch,yaw);

}

/*
 * @功  能  平方根倒数 求四元数
 */
float invSqrt(float x)
{
    volatile long i;
    volatile float halfx, y;
    volatile const float f = 1.5F;

    halfx = x * 0.5F;
    y = x;
    i = * (( long * ) &y);
    
    i = 0x5f375a86 - ( i >> 1 );
    y = * (( float * ) &i);
    y = y * ( f - ( halfx * y * y ) );

    return y;
}