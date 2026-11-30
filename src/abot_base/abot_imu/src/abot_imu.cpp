#include "abot_imu/abot_imu.h"

#include <algorithm>
#include <cmath>
#include <fstream>
#include <iomanip>

AbotIMU::AbotIMU(ros::NodeHandle nh, ros::NodeHandle pnh):
  nh_(nh),
  pnh_(pnh),
  use_accelerometer_(true),
  use_gyroscope_(true),
  use_magnetometer_(true),
  use_mag_msg_(false),
  perform_calibration_(true),
  is_calibrated_(false),
  calibration_active_(false),
  calibration_sample_count_(0),
  calibration_duration_s_(60.0),
  cutoff_hz_(25.0),
  filter_initialized_(false),
  linear_acc_stdev_(0.0),
  angular_vel_stdev_(0.0),
  magnetic_field_stdev_(0.0)
{
  acceleration_bias_["x"] = 0.0;
  acceleration_bias_["y"] = 0.0;
  acceleration_bias_["z"] = 0.0;
  gyroscope_bias_["x"] = 0.0;
  gyroscope_bias_["y"] = 0.0;
  gyroscope_bias_["z"] = 0.0;

  pnh_.param<bool>("imu/use_accelerometer", use_accelerometer_, use_accelerometer_);
  pnh_.param<bool>("imu/use_gyroscope", use_gyroscope_, use_gyroscope_);
  pnh_.param<bool>("imu/use_magnetometer", use_magnetometer_, use_magnetometer_);
  pnh_.param<bool>("imu/perform_calibration", perform_calibration_, perform_calibration_);
  pnh_.param<double>("imu/calibration_duration_s", calibration_duration_s_, calibration_duration_s_);
  pnh_.param<std::string>("imu/calibration_file", calibration_file_, "");
  pnh_.param<double>("imu/cutoff_hz", cutoff_hz_, cutoff_hz_);

  const bool have_acceleration_bias = pnh_.getParam("imu/accelerometer_bias", acceleration_bias_);
  const bool have_gyroscope_bias = pnh_.getParam("imu/gyroscope_bias", gyroscope_bias_);
  is_calibrated_ = have_acceleration_bias && have_gyroscope_bias;

  pnh_.param<double>("imu/linear_acc_stdev", linear_acc_stdev_, 0.0);
  pnh_.param<double>("imu/angular_vel_stdev", angular_vel_stdev_, 0.0);
  fillRowMajor(linear_acc_covar_, linear_acc_stdev_);
  fillRowMajor(angular_vel_covar_, angular_vel_stdev_);

  if (!is_calibrated_)
  {
    ROS_WARN("IMU calibration not found; starting static calibration.");
  }

  if (use_accelerometer_ || use_gyroscope_)
  {
    imu_pub_ = nh_.advertise<sensor_msgs::Imu>("imu/data_raw", 1000);
  }

  if (use_magnetometer_)
  {
    pnh_.param<double>("mag/x/min", mag_x_min_, -0.000078936);
    pnh_.param<double>("mag/x/max", mag_x_max_,  0.000077924);
    pnh_.param<double>("mag/y/min", mag_y_min_, -0.000075532);
    pnh_.param<double>("mag/y/max", mag_y_max_,  0.000076360);
    pnh_.param<double>("mag/z/min", mag_z_min_, -0.000079948);
    pnh_.param<double>("mag/z/max", mag_z_max_,  0.000064216);
    pnh_.param<bool>("imu/use_mag_msg", use_mag_msg_, use_mag_msg_);

    if (use_mag_msg_)
    {
      mag_pub_ = nh_.advertise<sensor_msgs::MagneticField>("imu/mag", 5);
      pnh_.param<double>("imu/magnetic_field_stdev", magnetic_field_stdev_, 0.0);
      fillRowMajor(magnetic_field_covar_, magnetic_field_stdev_);
    }
    else
    {
      mag_pub_ = nh_.advertise<geometry_msgs::Vector3Stamped>("imu/mag", 5);
    }
  }

  raw_sub_ = nh_.subscribe("raw_imu", 5, &AbotIMU::rawCallback, this);
  imu_cal_srv_ = nh_.advertiseService("imu/calibrate_imu", &AbotIMU::calibrateCallback, this);

  if (perform_calibration_ || !is_calibrated_)
  {
    beginCalibration();
  }

  ROS_INFO("Starting Raw Imu Bridge.");
}

void AbotIMU::rawCallback(const abot_imu::RawImuConstPtr& raw_msg)
{
  if (!raw_msg->accelerometer && use_accelerometer_)
  {
    ROS_ERROR_ONCE("Accelerometer not found!");
  }
  if (!raw_msg->gyroscope && use_gyroscope_)
  {
    ROS_ERROR_ONCE("Gyroscope not found!");
  }
  if (!raw_msg->magnetometer && use_magnetometer_)
  {
    ROS_ERROR_ONCE("Magnetometer not found!");
  }

  if (calibration_active_)
  {
    const double acceleration[3] = {
      raw_msg->raw_linear_acceleration.x,
      raw_msg->raw_linear_acceleration.y,
      raw_msg->raw_linear_acceleration.z
    };
    const double angular_velocity[3] = {
      raw_msg->raw_angular_velocity.x,
      raw_msg->raw_angular_velocity.y,
      raw_msg->raw_angular_velocity.z
    };
    const char* axis[3] = {"x", "y", "z"};
    bool motion_detected = !raw_msg->accelerometer || !raw_msg->gyroscope;

    for (std::size_t i = 0; i < 3; ++i)
    {
      const double existing_gyro_bias = is_calibrated_ ? gyroscope_bias_[axis[i]] : 0.0;
      if (std::fabs(angular_velocity[i] - existing_gyro_bias) > 0.15)
      {
        motion_detected = true;
      }
      if (calibration_sample_count_ > 0 &&
          std::fabs(angular_velocity[i] - gyroscope_calibration_mean_[i]) > 0.15)
      {
        motion_detected = true;
      }
      if (calibration_sample_count_ > 0 &&
          std::fabs(acceleration[i] - acceleration_calibration_mean_[i]) > 1.0)
      {
        motion_detected = true;
      }
    }

    if (motion_detected)
    {
      calibration_active_ = false;
      perform_calibration_ = false;
      pnh_.setParam("imu/perform_calibration", false);
      ROS_ERROR("IMU calibration aborted: motion detected or required sensor data unavailable; previous biases and covariances were kept.");
    }
    else
    {
      const std::size_t next_count = calibration_sample_count_ + 1;
      for (std::size_t i = 0; i < 3; ++i)
      {
        const double acceleration_delta = acceleration[i] - acceleration_calibration_mean_[i];
        acceleration_calibration_mean_[i] += acceleration_delta / static_cast<double>(next_count);
        acceleration_calibration_m2_[i] += acceleration_delta *
          (acceleration[i] - acceleration_calibration_mean_[i]);

        const double angular_velocity_delta = angular_velocity[i] - gyroscope_calibration_mean_[i];
        gyroscope_calibration_mean_[i] += angular_velocity_delta / static_cast<double>(next_count);
        gyroscope_calibration_m2_[i] += angular_velocity_delta *
          (angular_velocity[i] - gyroscope_calibration_mean_[i]);
      }
      calibration_sample_count_ = next_count;

      if (calibration_sample_count_ >= 20)
      {
        bool variance_too_large = false;
        for (std::size_t i = 0; i < 3; ++i)
        {
          const double acceleration_variance = acceleration_calibration_m2_[i] /
            static_cast<double>(calibration_sample_count_ - 1);
          const double angular_velocity_variance = gyroscope_calibration_m2_[i] /
            static_cast<double>(calibration_sample_count_ - 1);
          if (acceleration_variance > 0.04 || angular_velocity_variance > 0.0025)
          {
            variance_too_large = true;
          }
        }

        if (variance_too_large)
        {
          calibration_active_ = false;
          perform_calibration_ = false;
          pnh_.setParam("imu/perform_calibration", false);
          ROS_ERROR("IMU calibration aborted: sample variance exceeds the static limits; previous biases and covariances were kept.");
        }
      }

      if (calibration_active_ &&
          (ros::WallTime::now() - calibration_start_time_).toSec() >= calibration_duration_s_)
      {
        if (calibration_sample_count_ < 100)
        {
          calibration_active_ = false;
          perform_calibration_ = false;
          pnh_.setParam("imu/perform_calibration", false);
          ROS_ERROR("IMU calibration aborted: fewer than 100 samples were collected; previous biases and covariances were kept.");
        }
        else
        {
          double linear_acc_variance = 0.0;
          double angular_vel_variance = 0.0;
          for (std::size_t i = 0; i < 3; ++i)
          {
            const double acceleration_variance = acceleration_calibration_m2_[i] /
              static_cast<double>(calibration_sample_count_ - 1);
            const double angular_velocity_variance = gyroscope_calibration_m2_[i] /
              static_cast<double>(calibration_sample_count_ - 1);
            linear_acc_variance = std::max(linear_acc_variance, acceleration_variance);
            angular_vel_variance = std::max(angular_vel_variance, angular_velocity_variance);
          }

          const double measured_linear_acc_stdev = std::max(0.005, std::sqrt(linear_acc_variance));
          const double measured_angular_vel_stdev = std::max(0.005, std::sqrt(angular_vel_variance));
          std::map<std::string, double> new_acceleration_bias;
          std::map<std::string, double> new_gyroscope_bias;
          new_acceleration_bias["x"] = acceleration_calibration_mean_[0];
          new_acceleration_bias["y"] = acceleration_calibration_mean_[1];
          new_acceleration_bias["z"] = acceleration_calibration_mean_[2] + GRAVITY;
          new_gyroscope_bias["x"] = gyroscope_calibration_mean_[0];
          new_gyroscope_bias["y"] = gyroscope_calibration_mean_[1];
          new_gyroscope_bias["z"] = gyroscope_calibration_mean_[2];

          if (!saveCalibration(new_acceleration_bias, new_gyroscope_bias,
                               measured_linear_acc_stdev, measured_angular_vel_stdev))
          {
            calibration_active_ = false;
            perform_calibration_ = false;
            pnh_.setParam("imu/perform_calibration", false);
            ROS_ERROR("IMU calibration completed but could not save %s; previous biases and covariances were kept.",
                      calibration_file_.c_str());
          }
          else
          {
            acceleration_bias_ = new_acceleration_bias;
            gyroscope_bias_ = new_gyroscope_bias;
            linear_acc_stdev_ = measured_linear_acc_stdev;
            angular_vel_stdev_ = measured_angular_vel_stdev;
            fillRowMajor(linear_acc_covar_, linear_acc_stdev_);
            fillRowMajor(angular_vel_covar_, angular_vel_stdev_);
            pnh_.setParam("imu/accelerometer_bias", acceleration_bias_);
            pnh_.setParam("imu/gyroscope_bias", gyroscope_bias_);
            pnh_.setParam("imu/linear_acc_stdev", linear_acc_stdev_);
            pnh_.setParam("imu/angular_vel_stdev", angular_vel_stdev_);
            pnh_.setParam("imu/perform_calibration", false);
            is_calibrated_ = true;
            perform_calibration_ = false;
            calibration_active_ = false;
            filter_initialized_ = false;

            ROS_INFO("60 second static IMU calibration complete (%lu samples).",
                     static_cast<unsigned long>(calibration_sample_count_));
            ROS_INFO("Accelerometer bias: x=%f, y=%f, z=%f; stdev=%f",
                     acceleration_bias_["x"], acceleration_bias_["y"],
                     acceleration_bias_["z"], linear_acc_stdev_);
            ROS_INFO("Gyroscope bias: x=%f, y=%f, z=%f; stdev=%f",
                     gyroscope_bias_["x"], gyroscope_bias_["y"],
                     gyroscope_bias_["z"], angular_vel_stdev_);
          }
        }
      }
    }
  }

  if (!calibration_active_ && is_calibrated_ && (use_accelerometer_ || use_gyroscope_))
  {
    const double corrected_angular_velocity[3] = {
      raw_msg->raw_angular_velocity.x - gyroscope_bias_["x"],
      raw_msg->raw_angular_velocity.y - gyroscope_bias_["y"],
      raw_msg->raw_angular_velocity.z - gyroscope_bias_["z"]
    };
    const double corrected_linear_acceleration[3] = {
      raw_msg->raw_linear_acceleration.x - acceleration_bias_["x"],
      raw_msg->raw_linear_acceleration.y - acceleration_bias_["y"],
      raw_msg->raw_linear_acceleration.z - acceleration_bias_["z"]
    };

    sensor_msgs::ImuPtr imu_msg = boost::make_shared<sensor_msgs::Imu>();
    imu_msg->header = raw_msg->header;

    if (cutoff_hz_ > 0.0)
    {
      if (!filter_initialized_)
      {
        for (std::size_t i = 0; i < 3; ++i)
        {
          filtered_angular_velocity_[i] = corrected_angular_velocity[i];
          filtered_linear_acceleration_[i] = corrected_linear_acceleration[i];
        }
        filter_initialized_ = true;
      }
      else
      {
        double dt = (raw_msg->header.stamp - last_filter_stamp_).toSec();
        dt = std::max(0.001, std::min(0.1, dt));
        const double omega = 2.0 * M_PI * cutoff_hz_;
        const double alpha = (omega * dt) / (1.0 + omega * dt);
        for (std::size_t i = 0; i < 3; ++i)
        {
          filtered_angular_velocity_[i] += alpha *
            (corrected_angular_velocity[i] - filtered_angular_velocity_[i]);
          filtered_linear_acceleration_[i] += alpha *
            (corrected_linear_acceleration[i] - filtered_linear_acceleration_[i]);
        }
      }
      last_filter_stamp_ = raw_msg->header.stamp;
      imu_msg->angular_velocity.x = filtered_angular_velocity_[0];
      imu_msg->angular_velocity.y = filtered_angular_velocity_[1];
      imu_msg->angular_velocity.z = filtered_angular_velocity_[2];
      imu_msg->linear_acceleration.x = filtered_linear_acceleration_[0];
      imu_msg->linear_acceleration.y = filtered_linear_acceleration_[1];
      imu_msg->linear_acceleration.z = filtered_linear_acceleration_[2];
    }
    else
    {
      imu_msg->angular_velocity.x = corrected_angular_velocity[0];
      imu_msg->angular_velocity.y = corrected_angular_velocity[1];
      imu_msg->angular_velocity.z = corrected_angular_velocity[2];
      imu_msg->linear_acceleration.x = corrected_linear_acceleration[0];
      imu_msg->linear_acceleration.y = corrected_linear_acceleration[1];
      imu_msg->linear_acceleration.z = corrected_linear_acceleration[2];
    }

    imu_msg->angular_velocity_covariance = angular_vel_covar_;
    imu_msg->linear_acceleration_covariance = linear_acc_covar_;
    imu_pub_.publish(imu_msg);
  }

  if (use_magnetometer_)
  {
    if (use_mag_msg_)
    {
      sensor_msgs::MagneticFieldPtr mag_msg = boost::make_shared<sensor_msgs::MagneticField>();
      mag_msg->header = raw_msg->header;
      mag_msg->magnetic_field.x = (raw_msg->raw_magnetic_field.x * MILIGAUSS_TO_TESLA_SCALE -
        (mag_x_max_ - mag_x_min_) / 2 - mag_x_min_);
      mag_msg->magnetic_field.y = (raw_msg->raw_magnetic_field.y * MILIGAUSS_TO_TESLA_SCALE -
        (mag_y_max_ - mag_y_min_) / 2 - mag_y_min_);
      mag_msg->magnetic_field.z = (raw_msg->raw_magnetic_field.z * MILIGAUSS_TO_TESLA_SCALE -
        (mag_z_max_ - mag_z_min_) / 2 - mag_z_min_);
      mag_msg->magnetic_field_covariance = magnetic_field_covar_;
      mag_pub_.publish(mag_msg);
    }
    else
    {
      geometry_msgs::Vector3StampedPtr mag_msg = boost::make_shared<geometry_msgs::Vector3Stamped>();
      mag_msg->header = raw_msg->header;
      mag_msg->vector.x = (raw_msg->raw_magnetic_field.x - (mag_x_max_ - mag_x_min_) / 2 -
        mag_x_min_) * MILIGAUSS_TO_TESLA_SCALE;
      mag_msg->vector.y = (raw_msg->raw_magnetic_field.y - (mag_y_max_ - mag_y_min_) / 2 -
        mag_y_min_) * MILIGAUSS_TO_TESLA_SCALE;
      mag_msg->vector.z = (raw_msg->raw_magnetic_field.z - (mag_z_max_ - mag_z_min_) / 2 -
        mag_z_min_) * MILIGAUSS_TO_TESLA_SCALE;
      mag_pub_.publish(mag_msg);
    }
  }
}

bool AbotIMU::calibrateCallback(std_srvs::Empty::Request& request,
                               std_srvs::Empty::Response& response)
{
  (void)request;
  (void)response;
  beginCalibration();
  ROS_WARN("Starting 60 second static IMU calibration; keep the robot stationary and level.");
  return true;
}

void AbotIMU::beginCalibration()
{
  calibration_sample_count_ = 0;
  for (std::size_t i = 0; i < 3; ++i)
  {
    acceleration_calibration_mean_[i] = 0.0;
    acceleration_calibration_m2_[i] = 0.0;
    gyroscope_calibration_mean_[i] = 0.0;
    gyroscope_calibration_m2_[i] = 0.0;
    filtered_linear_acceleration_[i] = 0.0;
    filtered_angular_velocity_[i] = 0.0;
  }
  calibration_start_time_ = ros::WallTime::now();
  calibration_active_ = true;
  perform_calibration_ = true;
  filter_initialized_ = false;
  pnh_.setParam("imu/perform_calibration", true);
}

bool AbotIMU::saveCalibration(const std::map<std::string, double>& acceleration_bias,
                              const std::map<std::string, double>& gyroscope_bias,
                              double linear_acc_stdev, double angular_vel_stdev)
{
  if (calibration_file_.empty())
  {
    return false;
  }

  std::ofstream file(calibration_file_.c_str(), std::ios::out | std::ios::trunc);
  if (!file.is_open())
  {
    return false;
  }

  file << std::fixed << std::setprecision(9)
       << "imu:\n"
       << "  accelerometer_bias: {x: " << acceleration_bias.find("x")->second
       << ", y: " << acceleration_bias.find("y")->second
       << ", z: " << acceleration_bias.find("z")->second << "}\n"
       << "  gyroscope_bias: {x: " << gyroscope_bias.find("x")->second
       << ", y: " << gyroscope_bias.find("y")->second
       << ", z: " << gyroscope_bias.find("z")->second << "}\n"
       << "  linear_acc_stdev: " << linear_acc_stdev << "\n"
       << "  angular_vel_stdev: " << angular_vel_stdev << "\n";
  file.flush();
  const bool write_succeeded = file.good();
  file.close();
  return write_succeeded;
}

void AbotIMU::fillRowMajor(boost::array<double, 9> & covar, double stdev)
{
  std::fill(covar.begin(), covar.end(), 0.0);
  covar[0] = std::pow(stdev, 2);
  covar[4] = std::pow(stdev, 2);
  covar[8] = std::pow(stdev, 2);
}
