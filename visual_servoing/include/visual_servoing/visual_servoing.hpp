

// This includes are mandatory
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "geometry_msgs/msg/twist_stamped.hpp"
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/bool.hpp"
#include "std_msgs/msg/string.hpp"
#include <Eigen/Core>
#include <Eigen/Geometry>

#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"
#include "tf2_ros/static_transform_broadcaster.h"

// 
#include "extender_msgs/msg/shared_control_goal.hpp"
#include "extender_msgs/msg/shared_control_goal_array.hpp"

// for YAML
#include <cv_bridge/cv_bridge.hpp>
#include <opencv2/opencv.hpp>
#include <fstream>

// Add all includes your project needs here
struct TransformHelper{
  Eigen::Vector3d position;
  Eigen::Matrix3d orientation;
};

struct ApriltagSave{
    double tag_id = 0.0;
    std::string label = "";
    std::string frame = "";
    std::string saved_transform = "";
    Eigen::Vector3d position;
    Eigen::Quaterniond orientation;
};

class VisualServoing : public rclcpp::Node
{
public:
  VisualServoing();

private:
  /// -------------------------------------------------------------------- Functions
  /**
   * @brief Template function to declare and get parameters with default values.
   * @tparam T Type of the parameter.
   * @param lambda Parameter name.
   * @param robot_type
   * @param camera_type
   * @param tolerance_linear
   * @param tolerance_angular
   * @param topic_visual_servoing_on
   * @param topic_visual_servoing_save
   * @param topic_visual_servoing_clear
   */
  template <typename T>
  
  void declare_and_get_parameters(const std::string &name, T &variable, const T &default_value)
  {
    if (!this->has_parameter(name))
    {
      this->declare_parameter(name, default_value);
    }
    variable = this->get_parameter(name).get_value<T>();
    RCLCPP_INFO(this->get_logger(), "lambda : '%lf'", lambda_);
    RCLCPP_INFO(this->get_logger(), "robot_type : '%s'", robot_type_);
    RCLCPP_INFO(this->get_logger(), "camera_type : '%s'", camera_type_);
    RCLCPP_INFO(this->get_logger(), "tolerance_linear : '%lf'", tolerance_linear_);
    RCLCPP_INFO(this->get_logger(), "tolerance_angular : '%lf'", tolerance_angular_);
  }

  // Initialization
  void setupPublishers();
  void setupSubscribers();
  void getParameters();
  void initVariables();

  // Callback to receive Twist commands from the teleop node
  void visualServoingOnCallback(const std_msgs::msg::Bool msg);
  void visualServoingSaveCallback(const std_msgs::msg::String msg);
  void visualServoingClearCallback(const std_msgs::msg::String msg);
  void tagCallback(const extender_msgs::msg::SharedControlGoalArray msg);

  void timer_callback();

  void readYamlApriltags();
  bool writeYamlApriltags(
    std::string yaml_path,
    double tag_id,
    const std::string label,
    const Eigen::Vector3d position,
    const Eigen::Quaterniond orientation);
  bool clearYamlApriltags(
    std::string yaml_path,
    double tag_id,
    std::list<ApriltagSave> listApriltagSave);
  void readYamlTransformEEtoCAM();

  void sat (
    Eigen::Vector3d& v_c,
    Eigen::Vector3d& omega_c,
    float v_max_max,
    float omega_max_max);

  Eigen::Vector3d quatToThetaU(Eigen::Quaterniond quaternion);

  ///------------------------------------------------- Variables
  std_msgs::msg::Bool latest_visual_servoing_on_;
  extender_msgs::msg::SharedControlGoalArray latest_tag_detected_;

  rclcpp::Publisher<geometry_msgs::msg::TwistStamped>::SharedPtr visual_servoing_velocity_pub_;

  rclcpp::Subscription<extender_msgs::msg::SharedControlGoalArray>::SharedPtr apriltag_sub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr visual_servoing_on_sub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr visual_servoing_save_sub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr visual_servoing_clear_sub_;

  // Input Param
  std::string robot_type_;     // param for yaml path file
  std::string camera_type_;    // param for yaml path file
  double lambda_;              // param #1 - gain
  double tolerance_linear_;    // param - tolerance for linear error
  double tolerance_angular_;   // param - tolerance for angular error
  std::string topic_visual_servoing_on_;
  std::string topic_visual_servoing_save_;
  std::string topic_visual_servoing_clear_;
  std::string topic_visual_servoing_command_;
  std::string ee_frame_;
  std::string camera_frame_;
  Eigen::Quaterniond r_EEtoCAM_;
  TransformHelper EEtoCAM_;      // param #2 - calibration saved on yaml file
  TransformHelper CAMtoTAGd_;  // param #3 - Apriltag saved on yaml file
  TransformHelper CAMtoTAG_;   // param #4 - streaming
  TransformHelper BtoEE_;      // param #5 - streaming

  // Subscriber
  std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
  std::shared_ptr<tf2_ros::StaticTransformBroadcaster> tf_static_broadcaster_;

  // Timer
  rclcpp::TimerBase::SharedPtr timer_;

  // read saving apriltags position in Yaml
  std::string yaml_path_saved_tag_goals_;
  std::string yaml_path_transform_EEtoCAM_;
  std::string csv_path_;
  ApriltagSave apriltagSave_;
  ApriltagSave apriltag_;
  std::list<ApriltagSave> listApriltagSave_;
  int number_of_position_saved_;
  int position_saved_step_;
  int position_current_step_;

  // get qontrol_controller v_max param
  double command_max_linear_velocity_;
  double command_max_angular_velocity_;
  
  geometry_msgs::msg::TwistStamped vel_to_pub_;
  Eigen::Vector3d velocity_of_ee_in_b_;
  Eigen::Vector3d omega_of_ee_in_b_;
  Eigen::Vector3d old_velocity_of_ee_in_b_;
  Eigen::Vector3d old_omega_of_ee_in_b_;
  
};