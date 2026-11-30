#ifndef _ABOT_IMU_H_
#define _ABOT_IMU_H_

#include <ros/ros.h>
#include <std_srvs/Empty.h>
#include <sensor_msgs/Imu.h>
#include <sensor_msgs/MagneticField.h>
#include <geometry_msgs/Vector3Stamped.h>
#include <abot_imu/RawImu.h>
#include <boost/array.hpp>
#include <cstddef>
#include <map>
#include <string>

class AbotIMU
{
  private:
    ros::NodeHandle nh_, pnh_;

    bool use_accelerometer_, use_gyroscope_, use_magnetometer_;
    bool use_mag_msg_;

    static constexpr double GRAVITY = -9.81;  // [m/s/s]
    bool perform_calibration_, is_calibrated_, calibration_active_;
    std::size_t calibration_sample_count_;
    double calibration_duration_s_, cutoff_hz_;
    std::string calibration_file_;
    ros::WallTime calibration_start_time_;
    std::map<std::string,double> acceleration_bias_, gyroscope_bias_;
    boost::array<double, 3> acceleration_calibration_mean_;
    boost::array<double, 3> acceleration_calibration_m2_;
    boost::array<double, 3> gyroscope_calibration_mean_;
    boost::array<double, 3> gyroscope_calibration_m2_;

    // Filter state for bias-corrected linear acceleration and angular velocity.
    bool filter_initialized_;
    ros::Time last_filter_stamp_;
    boost::array<double, 3> filtered_linear_acceleration_;
    boost::array<double, 3> filtered_angular_velocity_;

    // Covariance
    double linear_acc_stdev_, angular_vel_stdev_, magnetic_field_stdev_;
    boost::array<double, 9> linear_acc_covar_;
    boost::array<double, 9> angular_vel_covar_;
    boost::array<double, 9> magnetic_field_covar_;

    // Used for mag scaling
    double mag_x_min_, mag_x_max_;  //  [T]
    double mag_y_min_, mag_y_max_;
    double mag_z_min_, mag_z_max_;
    static constexpr double MILIGAUSS_TO_TESLA_SCALE = 0.0000001;  // From Milligauss [mG] to Tesla [T]

    // ROS pub/sub
    ros::Publisher imu_pub_;
    ros::Publisher mag_pub_;
    ros::Subscriber raw_sub_;

    // ROS services
    ros::ServiceServer imu_cal_srv_;

    // ROS member functions
    void rawCallback(const abot_imu::RawImuConstPtr& raw_msg);
    bool calibrateCallback(std_srvs::Empty::Request& request, std_srvs::Empty::Response& response);
    // Non-ROS member functions
    void fillRowMajor(boost::array<double, 9> & covar, double stdev);
    void beginCalibration();
    bool saveCalibration(const std::map<std::string, double>& acceleration_bias,
                         const std::map<std::string, double>& gyroscope_bias,
                         double linear_acc_stdev, double angular_vel_stdev);

  public:
    AbotIMU(ros::NodeHandle nh, ros::NodeHandle pnh);
    virtual ~AbotIMU(void){};
};

#endif  // _RAW_IMU_BRIDGE_H_
