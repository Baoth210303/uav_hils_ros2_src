#include <array>
#include <chrono>
#include <cmath>
#include <mutex>
#include <stdexcept>
#include <string>

#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/float32_multi_array.hpp>

#include <gz/transport/Node.hh>
#include <gz/msgs/actuators.pb.h>

using namespace std::chrono_literals;

class GazeboMotorBridge : public rclcpp::Node
{
public:
  GazeboMotorBridge()
  : Node("gazebo_motor_bridge_cpp"),
    latest_cmd_{0.0f, 0.0f, 0.0f, 0.0f},
    last_published_cmd_{NAN, NAN, NAN, NAN},
    have_cmd_(false),
    zero_sent_since_stale_(false)
  {
    motor_cmd_topic_ = this->declare_parameter<std::string>(
      "motor_cmd_topic", "/motor_cmd");
    gz_motor_topic_ = this->declare_parameter<std::string>(
      "gz_motor_topic", "/x500_0/command/motor_speed");
    motor_publish_rate_hz_ = this->declare_parameter<double>(
      "motor_publish_rate_hz", 200.0);
    motor_command_stale_sec_ = this->declare_parameter<double>(
      "motor_command_stale_sec", 0.03);
    min_change_threshold_ = this->declare_parameter<double>(
      "min_change_threshold", 0.0);
    send_zero_on_stale_ = this->declare_parameter<bool>(
      "send_zero_on_stale", true);
    publish_log_every_ = this->declare_parameter<int>(
      "publish_log_every", 20);

    sub_ = this->create_subscription<std_msgs::msg::Float32MultiArray>(
      motor_cmd_topic_,
      10,
      std::bind(&GazeboMotorBridge::motorCmdCallback, this, std::placeholders::_1));

    pub_ = gz_node_.Advertise<gz::msgs::Actuators>(gz_motor_topic_);
    if (!pub_)
    {
      RCLCPP_FATAL(
        this->get_logger(),
        "Failed to advertise Gazebo topic: %s",
        gz_motor_topic_.c_str());
      throw std::runtime_error("Failed to advertise Gazebo transport publisher");
    }

    const auto period =
      std::chrono::duration<double>(1.0 / motor_publish_rate_hz_);
    timer_ = this->create_wall_timer(
      std::chrono::duration_cast<std::chrono::nanoseconds>(period),
      std::bind(&GazeboMotorBridge::publishTimerCallback, this));

    RCLCPP_INFO(
      this->get_logger(),
      "Gazebo motor bridge started. ROS topic: %s | Gazebo topic: %s",
      motor_cmd_topic_.c_str(),
      gz_motor_topic_.c_str());
  }

private:
  void motorCmdCallback(const std_msgs::msg::Float32MultiArray::SharedPtr msg)
  {
    if (msg->data.size() < 4)
    {
      RCLCPP_WARN(this->get_logger(), "Received /motor_cmd with less than 4 values");
      return;
    }

    std::lock_guard<std::mutex> lock(cmd_mutex_);

    latest_cmd_[0] = static_cast<float>(msg->data[0]);
    latest_cmd_[1] = static_cast<float>(msg->data[1]);
    latest_cmd_[2] = static_cast<float>(msg->data[2]);
    latest_cmd_[3] = static_cast<float>(msg->data[3]);

    latest_update_time_ = this->now();
    have_cmd_ = true;
    zero_sent_since_stale_ = false;
  }

  bool commandChangedEnough(
    const std::array<float, 4> & old_cmd,
    const std::array<float, 4> & new_cmd) const
  {
    for (size_t i = 0; i < 4; ++i)
    {
      if (std::isnan(old_cmd[i]) ||
          std::fabs(static_cast<double>(new_cmd[i] - old_cmd[i])) > min_change_threshold_)
      {
        return true;
      }
    }
    return false;
  }

  void publishGazeboActuators(const std::array<float, 4> & cmd)
  {
    gz::msgs::Actuators msg;
    msg.add_velocity(cmd[0]);
    msg.add_velocity(cmd[1]);
    msg.add_velocity(cmd[2]);
    msg.add_velocity(cmd[3]);

    pub_.Publish(msg);

    ++publish_count_;
    last_published_cmd_ = cmd;

    if (publish_count_ % publish_log_every_ == 0)
    {
      RCLCPP_INFO(
        this->get_logger(),
        "Published motor speeds to Gazebo: [%.1f, %.1f, %.1f, %.1f]",
        cmd[0], cmd[1], cmd[2], cmd[3]);
    }
  }

  void publishTimerCallback()
  {
    std::array<float, 4> cmd_copy{};
    rclcpp::Time last_update;
    bool have_cmd = false;
    bool zero_sent_since_stale = false;

    {
      std::lock_guard<std::mutex> lock(cmd_mutex_);
      cmd_copy = latest_cmd_;
      last_update = latest_update_time_;
      have_cmd = have_cmd_;
      zero_sent_since_stale = zero_sent_since_stale_;
    }

    if (!have_cmd)
    {
      return;
    }

    const double age = (this->now() - last_update).seconds();

    if (age <= motor_command_stale_sec_)
    {
      if (commandChangedEnough(last_published_cmd_, cmd_copy))
      {
        publishGazeboActuators(cmd_copy);
      }
    }
    else
    {
      if (send_zero_on_stale_ && !zero_sent_since_stale)
      {
        const std::array<float, 4> zero_cmd{0.0f, 0.0f, 0.0f, 0.0f};
        publishGazeboActuators(zero_cmd);

        std::lock_guard<std::mutex> lock(cmd_mutex_);
        zero_sent_since_stale_ = true;
      }
    }
  }

private:
  // ROS
  rclcpp::Subscription<std_msgs::msg::Float32MultiArray>::SharedPtr sub_;
  rclcpp::TimerBase::SharedPtr timer_;

  // Gazebo transport
  gz::transport::Node gz_node_;
  gz::transport::Node::Publisher pub_;

  // Params
  std::string motor_cmd_topic_;
  std::string gz_motor_topic_;
  double motor_publish_rate_hz_{20.0};
  double motor_command_stale_sec_{0.20};
  double min_change_threshold_{2.0};
  bool send_zero_on_stale_{true};
  int publish_log_every_{20};

  // State
  std::mutex cmd_mutex_;
  std::array<float, 4> latest_cmd_;
  std::array<float, 4> last_published_cmd_;
  rclcpp::Time latest_update_time_{0, 0, RCL_ROS_TIME};
  bool have_cmd_;
  bool zero_sent_since_stale_;
  int publish_count_{0};
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);

  try
  {
    auto node = std::make_shared<GazeboMotorBridge>();
    rclcpp::spin(node);
  }
  catch (const std::exception & e)
  {
    fprintf(stderr, "gazebo_motor_bridge_cpp failed: %s\n", e.what());
  }

  rclcpp::shutdown();
  return 0;
}