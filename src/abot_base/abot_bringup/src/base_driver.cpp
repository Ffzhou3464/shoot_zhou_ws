#include "base_driver.h"
#include "data_holder.h"

#include <std_msgs/Float32MultiArray.h>
#include "serial_transport.h"
#include "simple_dataframe_master.h"
#include <boost/assign/list_of.hpp>
#include <cmath>

BaseDriver* BaseDriver::instance = NULL;

BaseDriver::BaseDriver() : pn("~"), bdg(pn)
{
    //init config
    bdg.init(&Data_holder::get()->parameter);

    trans = boost::make_shared<Serial_transport>(bdg.port, bdg.buadrate);
    frame = boost::make_shared<Simple_dataframe>(trans.get());


    last_odom_time = ros::Time::now();
    last_cmd_time = ros::Time::now();
    target_cmd_vx = 0.0f;
    target_cmd_vy = 0.0f;
    target_cmd_vz = 0.0f;
    prev_cmd_vx = 0.0f;
    prev_cmd_vy = 0.0f;
    prev_cmd_vz = 0.0f;
    max_accel_x = 150.0f;
    max_accel_y = 150.0f;
    max_accel_z = 300.0f;
    max_decel_x = 200.0f;
    max_decel_y = 200.0f;
    max_decel_z = 350.0f;
    last_ramp_time = ros::Time::now();
    vx_tracking_loss_count = 0;
    vz_tracking_loss_count = 0;

    ROS_INFO("BaseDriver startup");
    if (trans->init())
    {
        ROS_INFO("connected to main board");
    } else
    {
        ROS_ERROR("oops!!! can't connect to main board");
        return;
    }

    ros::Duration(2).sleep(); //wait for device
    ROS_INFO("end sleep");
    
    frame->init();

    frame->interact(ID_GET_VERSION);

    ROS_INFO("robot version:%s build time:%s", Data_holder::get()->firmware_info.version,
                                        Data_holder::get()->firmware_info.time);
    
    init_cmd_odom();

    init_pid_debug();

    read_param();

    init_imu();
}

BaseDriver::~BaseDriver()
{
if (instance != NULL)
    delete instance;
}

void BaseDriver::init_cmd_odom()
{
    frame->interact(ID_INIT_ODOM);

    ROS_INFO_STREAM("subscribe cmd topic on [" << bdg.cmd_vel_topic << "]");
    cmd_vel_sub = nh.subscribe(bdg.cmd_vel_topic, 1000, &BaseDriver::cmd_vel_callback, this);

    ROS_INFO_STREAM("advertise odom topic on [" << bdg.odom_topic << "]");
    odom_pub = nh.advertise<nav_msgs::Odometry>(bdg.odom_topic, 50);

    //init odom_trans
    odom_trans.header.frame_id = bdg.odom_frame;  
    odom_trans.child_frame_id = bdg.base_frame;  

    odom_trans.transform.translation.z = 0;  

    //init odom
    odom.header.frame_id = bdg.odom_frame;  
    odom.pose.pose.position.z = 0.0;
    odom.child_frame_id = bdg.base_frame;  
    odom.twist.twist.linear.y = 0;  

    if (!bdg.publish_tf){
        // 梯度1：轻微降低信任度（x/y=2e-3，旋转=2e3）
        odom.pose.covariance =  boost::assign::list_of(2e-3) (0) (0)  (0)  (0)  (0)
                                                    (0) (2e-3)  (0)  (0)  (0)  (0)
                                                    (0)   (0)  (1e6) (0)  (0)  (0)
                                                    (0)   (0)   (0) (1e6) (0)  (0)
                                                    (0)   (0)   (0)  (0) (1e6) (0)
                                                    (0)   (0)   (0)  (0)  (0)  (2e3) ;
    
        odom.twist.covariance =  boost::assign::list_of(2e-3) (0)   (0)  (0)  (0)  (0)
                                                    (0) (2e-3)  (0)  (0)  (0)  (0)
                                                    (0)   (0)  (1e6) (0)  (0)  (0)
                                                    (0)   (0)   (0) (1e6) (0)  (0)
                                                    (0)   (0)   (0)  (0) (1e6) (0)
                                                    (0)   (0)   (0)  (0)  (0)  (2e3) ; 
    }

    need_update_speed = false;

    //ROS_INFO_STREAM("subscribe cmd topic on [correct_pos]");
    //correct_pos_sub = nh.subscribe("correct_pos", 1000, &BaseDriver::correct_pos_callback, this);
}

void BaseDriver::init_pid_debug()
{
    if (bdg.out_pid_debug_enable)
    {
        const char* input_topic_name[MAX_MOTOR_COUNT]={"motor1_input", "motor2_input", "motor3_input", "motor4_input"};
        const char* output_topic_name[MAX_MOTOR_COUNT]={"motor1_output", "motor2_output", "motor3_output", "motor4_output"};
        for (size_t i = 0; i < MAX_MOTOR_COUNT; i++)
        {
            pid_debug_pub_input[i] = nh.advertise<std_msgs::Int32>(input_topic_name[i], 1000);
            pid_debug_pub_output[i] = nh.advertise<std_msgs::Int32>(output_topic_name[i], 1000);
        }
    }
}

void BaseDriver::init_imu()
{
    raw_imu_pub = nh.advertise<abot_imu::RawImu>("raw_imu", 50);
    raw_imu_msgs.header.frame_id = "base_imu";
    raw_imu_msgs.accelerometer = true;
    raw_imu_msgs.gyroscope = true;
    raw_imu_msgs.magnetometer = true;
}

void BaseDriver::read_param()
{
    Robot_parameter* param = &Data_holder::get()->parameter;
    memset(param,0, sizeof(Robot_parameter));

    frame->interact(ID_GET_ROBOT_PARAMTER);
    int wheel_diameter;
    int wheel_track;
    int encoder_resolution;
    int imu_type;
    int do_pid_interval;
    int kp;
    int ki;
    int kd;
    int ko;
    int cmd_last_time;
    int max_v_liner_x;
    int max_v_liner_y;
    int max_v_angular_z;
    pn.param<int>("wheel_diameter", wheel_diameter, 97);
    pn.param<int>("wheel_track", wheel_track, 225);
    pn.param<int>("encoder_resolution", encoder_resolution, 3960);
    pn.param<int>("imu_type", imu_type, 69);
    pn.param<int>("do_pid_interval", do_pid_interval, 10);
    pn.param<int>("kp", kp, 280);
    pn.param<int>("ki", ki, 2200);
    pn.param<int>("kd", kd, 5);
    pn.param<int>("ko", ko, 10);
    pn.param<int>("cmd_last_time", cmd_last_time, 250);
    pn.param<int>("max_v_liner_x", max_v_liner_x, 250);
    pn.param<int>("max_v_liner_y", max_v_liner_y, 250);
    pn.param<int>("max_v_angular_z", max_v_angular_z, 600);
    param->wheel_diameter = wheel_diameter;
    param->wheel_track = wheel_track;
    param->encoder_resolution = encoder_resolution;
    param->imu_type = imu_type;
    param->do_pid_interval = do_pid_interval;
    param->kp = kp;
    param->ki = ki;
    param->kd = kd;
    param->ko = ko;
    param->cmd_last_time = cmd_last_time;
    param->max_v_liner_x = max_v_liner_x;
    param->max_v_liner_y = max_v_liner_y;
    param->max_v_angular_z = max_v_angular_z;

    pn.param<float>("max_accel_x", max_accel_x, 150.0f);
    pn.param<float>("max_accel_y", max_accel_y, 150.0f);
    pn.param<float>("max_accel_z", max_accel_z, 300.0f);
    pn.param<float>("max_decel_x", max_decel_x, 200.0f);
    pn.param<float>("max_decel_y", max_decel_y, 200.0f);
    pn.param<float>("max_decel_z", max_decel_z, 350.0f);
  
    ROS_INFO("RobotParameters: %d %d %d %d %d %d %d %d %d %d %d %d %d", 
        param->wheel_diameter, param->wheel_track,  param->encoder_resolution, 
        param->do_pid_interval, param->kp, param->ki, param->kd, param->ko, 
        param->cmd_last_time, param->max_v_liner_x, param->max_v_liner_y, param->max_v_angular_z,
        param->imu_type);

    bdg.SetRobotParameters();
}

void BaseDriver::cmd_vel_callback(const geometry_msgs::Twist& vel_cmd)
{
    ROS_DEBUG_STREAM("cmd_vel:[" << vel_cmd.linear.x << " " << vel_cmd.linear.y << " " << vel_cmd.angular.z << "]");
    target_cmd_vx = vel_cmd.linear.x * 100.0f;
    target_cmd_vy = vel_cmd.linear.y * 100.0f;
    target_cmd_vz = vel_cmd.angular.z * 100.0f;
    last_cmd_time = ros::Time::now();
}

void BaseDriver::step_velocity_ramp()
{
    ros::Time now = ros::Time::now();
    float dt = (now - last_ramp_time).toSec();
    if (dt < 0.02f)
        return;
    if (dt > 0.1f)
        dt = 0.1f;
    last_ramp_time = now;

    float step_x = (std::fabs(target_cmd_vx) < std::fabs(prev_cmd_vx) || target_cmd_vx * prev_cmd_vx < 0.0f)
        ? max_decel_x * dt : max_accel_x * dt;
    float step_y = (std::fabs(target_cmd_vy) < std::fabs(prev_cmd_vy) || target_cmd_vy * prev_cmd_vy < 0.0f)
        ? max_decel_y * dt : max_accel_y * dt;
    float step_z = (std::fabs(target_cmd_vz) < std::fabs(prev_cmd_vz) || target_cmd_vz * prev_cmd_vz < 0.0f)
        ? max_decel_z * dt : max_accel_z * dt;

    float diff_x = target_cmd_vx - prev_cmd_vx;
    float diff_y = target_cmd_vy - prev_cmd_vy;
    float diff_z = target_cmd_vz - prev_cmd_vz;
    prev_cmd_vx = std::fabs(diff_x) <= step_x ? target_cmd_vx : prev_cmd_vx + (diff_x > 0.0f ? step_x : -step_x);
    prev_cmd_vy = std::fabs(diff_y) <= step_y ? target_cmd_vy : prev_cmd_vy + (diff_y > 0.0f ? step_y : -step_y);
    prev_cmd_vz = std::fabs(diff_z) <= step_z ? target_cmd_vz : prev_cmd_vz + (diff_z > 0.0f ? step_z : -step_z);

    Robot_velocity& velocity = Data_holder::get()->velocity;
    if (prev_cmd_vx != velocity.v_liner_x || prev_cmd_vy != velocity.v_liner_y ||
        prev_cmd_vz != velocity.v_angular_z || prev_cmd_vx != 0.0f ||
        prev_cmd_vy != 0.0f || prev_cmd_vz != 0.0f)
    {
        velocity.v_liner_x = prev_cmd_vx;
        velocity.v_liner_y = prev_cmd_vy;
        velocity.v_angular_z = prev_cmd_vz;
        need_update_speed = true;
    }
}

void BaseDriver::work_loop()
{
    ros::Rate loop(1000);
    while (ros::ok())
    {
        step_velocity_ramp();
        update_param();
        update_odom();
        update_pid_debug();
        update_speed();

        check_serial_health();
        check_velocity_tracking();

        if (Data_holder::get()->parameter.imu_type == 'E')
            update_imu();

        loop.sleep();
        ros::spinOnce();
    }
}

void BaseDriver::update_param()
{
#ifdef USE_DYNAMIC_RECONFIG
    if (bdg.get_param_update_flag())
    {
        frame->interact(ID_SET_ROBOT_PARAMTER);
        ros::Rate loop(5);
        loop.sleep();
    }
#endif
}

void BaseDriver::update_odom()
{
    frame->interact(ID_GET_ODOM);
    
    ros::Time current_time = ros::Time::now(); 

    float x = Data_holder::get()->odom.x*0.01;
    float y = Data_holder::get()->odom.y*0.01;
    float th = Data_holder::get()->odom.yaw*0.01;

    float vx = Data_holder::get()->odom.v_liner_x*0.01;
    float vy = Data_holder::get()->odom.v_liner_y*0.01;
    float vth = Data_holder::get()->odom.v_angular_z*0.01;

    //ROS_INFO("odom: x=%.2f y=%.2f th=%.2f vxy=%.2f vth=%.2f", x, y ,th, vxy,vth);
    
    geometry_msgs::Quaternion odom_quat = tf::createQuaternionMsgFromYaw(th);

    //publish_tf
    if (bdg.publish_tf){
        odom_trans.header.stamp = current_time;  
        odom_trans.transform.translation.x = x;  
        odom_trans.transform.translation.y = y;  
        odom_trans.transform.rotation = odom_quat; 
        odom_broadcaster.sendTransform(odom_trans);  
    }

    last_odom_time = current_time;

    //publish the message
    odom.header.stamp = current_time;
    odom.pose.pose.position.x = x;
    odom.pose.pose.position.y = y;
    odom.pose.pose.orientation = odom_quat;
    odom.twist.twist.linear.x = vx;
    odom.twist.twist.linear.y = vy;
    odom.twist.twist.angular.z = vth;

    odom_pub.publish(odom);
}

void BaseDriver::update_speed()
{
    if (need_update_speed)
    {
        ROS_DEBUG_STREAM("update_speed");
        need_update_speed = !(frame->interact(ID_SET_VELOCITY));
    }
}

void BaseDriver::update_pid_debug()
{
    if (bdg.out_pid_debug_enable)
    {
        frame->interact(ID_GET_PID_DATA);
        
        for (size_t i = 0; i < MAX_MOTOR_COUNT; i++)
        {
            pid_debug_msg_input[i].data = Data_holder::get()->pid_data.input[i];
            pid_debug_msg_output[i].data = Data_holder::get()->pid_data.output[i];

            pid_debug_pub_input[i].publish(pid_debug_msg_input[i]);
            pid_debug_pub_output[i].publish(pid_debug_msg_output[i]);
        }
    }
}

void BaseDriver::update_imu()
{
    frame->interact(ID_GET_IMU_DATA);
    raw_imu_msgs.header.stamp = ros::Time::now();
    raw_imu_msgs.raw_linear_acceleration.x = Data_holder::get()->imu_data[0];
    raw_imu_msgs.raw_linear_acceleration.y = Data_holder::get()->imu_data[1];
    raw_imu_msgs.raw_linear_acceleration.z= Data_holder::get()->imu_data[2];
    raw_imu_msgs.raw_angular_velocity.x = Data_holder::get()->imu_data[3];
    raw_imu_msgs.raw_angular_velocity.y = Data_holder::get()->imu_data[4];
    raw_imu_msgs.raw_angular_velocity.z = Data_holder::get()->imu_data[5];
    raw_imu_msgs.raw_magnetic_field.x = Data_holder::get()->imu_data[6];
    raw_imu_msgs.raw_magnetic_field.y = Data_holder::get()->imu_data[7];
    raw_imu_msgs.raw_magnetic_field.z = Data_holder::get()->imu_data[8];
    raw_imu_pub.publish(raw_imu_msgs);
}

void BaseDriver::check_velocity_tracking()
{
    // 闭环速度跟踪检测：对比指令速度与里程计实际速度
    // 若长时间偏差过大，说明电机堵转、打滑或编码器故障
    float cmd_vx = fabs(Data_holder::get()->velocity.v_liner_x * 0.01);
    float cmd_vz = fabs(Data_holder::get()->velocity.v_angular_z * 0.01);
    float actual_vx = fabs(Data_holder::get()->odom.v_liner_x * 0.01);
    float actual_vz = fabs(Data_holder::get()->odom.v_angular_z * 0.01);

    float vx_error = fabs(cmd_vx - actual_vx);
    float vz_error = fabs(cmd_vz - actual_vz);

    // 线速度跟踪检测：指令>0.05m/s 但实际偏差>0.08m/s 持续50ms
    if (cmd_vx > 0.05 && vx_error > 0.08) {
        vx_tracking_loss_count++;
        if (vx_tracking_loss_count > 50)
            ROS_WARN_THROTTLE(1.0, "底盘闭环异常: 线速度指令=%.3f 实际=%.3f 偏差=%.3f (可能堵转/打滑)",
                              cmd_vx, actual_vx, vx_error);
    } else {
        vx_tracking_loss_count = 0;
    }

    // 角速度跟踪检测
    if (cmd_vz > 0.05 && vz_error > 0.1) {
        vz_tracking_loss_count++;
        if (vz_tracking_loss_count > 50)
            ROS_WARN_THROTTLE(1.0, "底盘闭环异常: 角速度指令=%.3f 实际=%.3f 偏差=%.3f",
                              cmd_vz, actual_vz, vz_error);
    } else {
        vz_tracking_loss_count = 0;
    }
}

void BaseDriver::check_serial_health()
{
    // 串口通信看门狗：超过500ms未收到里程计数据则认为通信中断
    ros::Duration odom_timeout = ros::Time::now() - last_odom_time;
    if (odom_timeout.toSec() > 0.5)
    {
        ROS_ERROR_THROTTLE(1.0, "串口通信超时: %.2fs 无里程计数据，执行紧急停止!",
                          odom_timeout.toSec());
        // 紧急停止：清零速度指令
        Data_holder::get()->velocity.v_liner_x = 0;
        Data_holder::get()->velocity.v_liner_y = 0;
        Data_holder::get()->velocity.v_angular_z = 0;
        target_cmd_vx = 0.0f;
        target_cmd_vy = 0.0f;
        target_cmd_vz = 0.0f;
        prev_cmd_vx = 0;
        prev_cmd_vy = 0;
        prev_cmd_vz = 0;
        need_update_speed = true;
    }
}
