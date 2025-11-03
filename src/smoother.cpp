#include <geometry_msgs/msg/detail/twist__struct.hpp>
#include <rclcpp/publisher.hpp>
#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <cmath>
#include <rclcpp/subscription.hpp>
#include <rclcpp/timer.hpp>

class VelocitySmoother : public rclcpp::Node {
public:
    VelocitySmoother() : Node("velocity_smoother") {
        // Parameters
        this->declare_parameter<double>("max_acceleration_linear", 0.5);
        this->declare_parameter<double>("max_deceleration_linear", 0.5);
        this->declare_parameter<double>("max_acceleration_angular", 0.5);
        this->declare_parameter<double>("max_deceleration_angular", 0.5);
        this->declare_parameter<double>("control_rate", 10.0);
        this->declare_parameter<double>("timeout", 0.5);
        max_acceleration_linear_ = this->get_parameter("max_acceleration_linear").as_double();
        min_deceleration_linear_ = this->get_parameter("max_deceleration_linear").as_double();
        max_acceleration_angular_ = this->get_parameter("max_acceleration_angular").as_double();
        min_deceleration_angular_ = this->get_parameter("max_deceleration_angular").as_double();
        control_rate_ = this->get_parameter("control_rate").as_double();    
        timeout_ = this->get_parameter("timeout").as_double();

        // Initialize state
        last_cmd_vel_moment_ = this->now().seconds();
        current_velocity_ = geometry_msgs::msg::Twist();
        last_cmd_vel_ = geometry_msgs::msg::Twist();
        zero_speed_count_ = 0;

        // Print parameters to the logger
        RCLCPP_INFO(this->get_logger(), "VelocitySmoother parameters:");
        RCLCPP_INFO(this->get_logger(), "  max_acceleration_linear: %.6f", max_acceleration_linear_);
        RCLCPP_INFO(this->get_logger(), "  max_deceleration_linear: %.6f", min_deceleration_linear_);
        RCLCPP_INFO(this->get_logger(), "  max_acceleration_angular: %.6f", max_acceleration_angular_);
        RCLCPP_INFO(this->get_logger(), "  max_deceleration_angular: %.6f", min_deceleration_angular_);
        RCLCPP_INFO(this->get_logger(), "  control_rate: %.6f Hz", control_rate_);
        RCLCPP_INFO(this->get_logger(), "  timeout: %.6f s", timeout_);

        velocity_subscriber_ = this->create_subscription<geometry_msgs::msg::Twist>(
            "cmd_vel_unsmooth", 10,
            std::bind(&VelocitySmoother::velocityCallback, this, std::placeholders::_1)
        );
        velocity_publisher_ = this->create_publisher<geometry_msgs::msg::Twist>("cmd_vel", 10);
        timer_ = this->create_wall_timer(
            std::chrono::milliseconds(static_cast<int>(1000.0 / control_rate_)),
            std::bind(&VelocitySmoother::timerCallback, this)
        );
    }
private:
    double max_acceleration_linear_, max_acceleration_angular_;
    double min_deceleration_linear_, min_deceleration_angular_;
    double control_rate_;
    rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr velocity_subscriber_;
    rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr velocity_publisher_;
    rclcpp::TimerBase::SharedPtr timer_;
    double last_cmd_vel_moment_;
    geometry_msgs::msg::Twist current_velocity_;
    double timeout_;
    geometry_msgs::msg::Twist last_cmd_vel_;
    int zero_speed_count_ = 0;

    void velocityCallback(const geometry_msgs::msg::Twist::SharedPtr msg) {
       last_cmd_vel_moment_ = this->now().seconds();
       last_cmd_vel_ = *msg;
    }

    void timerCallback() {
        double dt = this->now().seconds() - last_cmd_vel_moment_;
        double control_period = 1.0 / control_rate_;
        if (dt < timeout_) {
            // Determine acceleration or deceleration based on current state
            double linear_acceleration_x = (last_cmd_vel_.linear.x - current_velocity_.linear.x)/control_period;
            double linear_acceleration_y = (last_cmd_vel_.linear.y - current_velocity_.linear.y)/control_period;
            double linear_acceleration_z = (last_cmd_vel_.linear.z - current_velocity_.linear.z)/control_period;
            double angular_acceleration_x = (last_cmd_vel_.angular.x - current_velocity_.angular.x)/control_period;
            double angular_acceleration_y = (last_cmd_vel_.angular.y - current_velocity_.angular.y)/control_period;
            double angular_acceleration_z = (last_cmd_vel_.angular.z - current_velocity_.angular.z)/control_period;

            // RCLCPP_INFO(this->get_logger(),
            //     "Accelerations before clamp: linear(x=%.6lf, y=%.6lf, z=%.6lf) angular(x=%.6lf, y=%.6lf, z=%.6lf) dt=%.6lf",
            //     linear_acceleration_x, linear_acceleration_y, linear_acceleration_z,
            //     angular_acceleration_x, angular_acceleration_y, angular_acceleration_z,
            //     dt);

            // Linear X
            if (current_velocity_.linear.x * last_cmd_vel_.linear.x > 0) {
                // Same direction - use acceleration limit
                linear_acceleration_x = std::clamp(linear_acceleration_x, -max_acceleration_linear_, max_acceleration_linear_);
            } else {
                // Different directions - use deceleration limit
                linear_acceleration_x = std::clamp(linear_acceleration_x, -min_deceleration_linear_, min_deceleration_linear_);
            }

            // Linear Y
            if (current_velocity_.linear.y * last_cmd_vel_.linear.y > 0) {
                linear_acceleration_y = std::clamp(linear_acceleration_y, -max_acceleration_linear_, max_acceleration_linear_);
            } else {
                linear_acceleration_y = std::clamp(linear_acceleration_y, -min_deceleration_linear_, min_deceleration_linear_);
            }

            // Linear Z
            if (current_velocity_.linear.z * last_cmd_vel_.linear.z > 0) {
                linear_acceleration_z = std::clamp(linear_acceleration_z, -max_acceleration_linear_, max_acceleration_linear_);
            } else {
                linear_acceleration_z = std::clamp(linear_acceleration_z, -min_deceleration_linear_, min_deceleration_linear_);
            }

            // Angular X
            if (current_velocity_.angular.x * last_cmd_vel_.angular.x >= 0) {
                angular_acceleration_x = std::clamp(angular_acceleration_x, -max_acceleration_angular_, max_acceleration_angular_);
            } else {
                angular_acceleration_x = std::clamp(angular_acceleration_x, -min_deceleration_angular_, min_deceleration_angular_);
            }

            // Angular Y
            if (current_velocity_.angular.y * last_cmd_vel_.angular.y >= 0) {
                angular_acceleration_y = std::clamp(angular_acceleration_y, -max_acceleration_angular_, max_acceleration_angular_);
            } else {
                angular_acceleration_y = std::clamp(angular_acceleration_y, -min_deceleration_angular_, min_deceleration_angular_);
            }

            // Angular Z
            if (current_velocity_.angular.z * last_cmd_vel_.angular.z >= 0) {
                angular_acceleration_z = std::clamp(angular_acceleration_z, -max_acceleration_angular_, max_acceleration_angular_);
            } else {
                angular_acceleration_z = std::clamp(angular_acceleration_z, -min_deceleration_angular_, min_deceleration_angular_);
            }

            // Update current velocities
            current_velocity_.linear.x += linear_acceleration_x * control_period;
            current_velocity_.linear.y += linear_acceleration_y * control_period;
            current_velocity_.linear.z += linear_acceleration_z * control_period;
            current_velocity_.angular.x += angular_acceleration_x * control_period;
            current_velocity_.angular.y += angular_acceleration_y * control_period;
            current_velocity_.angular.z += angular_acceleration_z * control_period;

            // RCLCPP_INFO(this->get_logger(),
            //     "Current velocities: linear(x=%.6lf, y=%.6lf, z=%.6lf) angular(x=%.6lf, y=%.6lf, z=%.6lf)",
            //     current_velocity_.linear.x, current_velocity_.linear.y, current_velocity_.linear.z,
            //     current_velocity_.angular.x, current_velocity_.angular.y, current_velocity_.angular.z);

            // Ensure smoothed velocities do not exceed the commanded speeds (no overshoot)
            auto clamp_to_target = [](double &cur, double target) {
                if (std::abs(cur) > std::abs(target) && target != 0) {
                    cur = target;
                }
            };

            clamp_to_target(current_velocity_.linear.x, last_cmd_vel_.linear.x);
            clamp_to_target(current_velocity_.linear.y, last_cmd_vel_.linear.y);
            clamp_to_target(current_velocity_.linear.z, last_cmd_vel_.linear.z);
            clamp_to_target(current_velocity_.angular.x, last_cmd_vel_.angular.x);
            clamp_to_target(current_velocity_.angular.y, last_cmd_vel_.angular.y);
            clamp_to_target(current_velocity_.angular.z, last_cmd_vel_.angular.z);

            // Publish the smoothed velocity
            // Assuming you have a publisher set up for the smoothed velocity
            zero_speed_count_ = 0;
            velocity_publisher_->publish(current_velocity_);

        } else {
            // Timeout: decelerate to stop
            // Apply deceleration to all velocities until they reach zero
            
            current_velocity_.linear.x = std::copysign(std::max(0.0, std::abs(current_velocity_.linear.x) - min_deceleration_linear_ * control_period), current_velocity_.linear.x);
            current_velocity_.linear.y = std::copysign(std::max(0.0, std::abs(current_velocity_.linear.y) - min_deceleration_linear_ * control_period), current_velocity_.linear.y);
            current_velocity_.linear.z = std::copysign(std::max(0.0, std::abs(current_velocity_.linear.z) - min_deceleration_linear_ * control_period), current_velocity_.linear.z);
            current_velocity_.angular.x = std::copysign(std::max(0.0, std::abs(current_velocity_.angular.x) - min_deceleration_angular_ * control_period), current_velocity_.angular.x);
            current_velocity_.angular.y = std::copysign(std::max(0.0, std::abs(current_velocity_.angular.y) - min_deceleration_angular_ * control_period), current_velocity_.angular.y);
            current_velocity_.angular.z = std::copysign(std::max(0.0, std::abs(current_velocity_.angular.z) - min_deceleration_angular_ * control_period), current_velocity_.angular.z);

            if(std::abs(current_velocity_.linear.x) < 1e-4 &&
               std::abs(current_velocity_.linear.y) < 1e-4 &&
               std::abs(current_velocity_.linear.z) < 1e-4 &&
               std::abs(current_velocity_.angular.x) < 1e-4 &&
               std::abs(current_velocity_.angular.y) < 1e-4 &&
               std::abs(current_velocity_.angular.z) < 1e-4) {
                
                if (zero_speed_count_ < 5) {
                    // If stopped for more than 1 second, ensure all velocities are zero
                    current_velocity_.linear.x = 0.0;
                    current_velocity_.linear.y = 0.0;
                    current_velocity_.linear.z = 0.0;
                    current_velocity_.angular.x = 0.0;
                    current_velocity_.angular.y = 0.0;
                    current_velocity_.angular.z = 0.0;
                    zero_speed_count_ ++;
                    velocity_publisher_->publish(current_velocity_);
                }else{
                    zero_speed_count_ = 100; // prevent overflow
                }
                
            } else {
                velocity_publisher_->publish(current_velocity_);
                zero_speed_count_ = 0;
            }
        }
    }
};

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    auto node = std::make_shared<VelocitySmoother>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}