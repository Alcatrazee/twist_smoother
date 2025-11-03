# AI Agent Instructions for smooth_teleop_twist

## Project Overview
The `smooth_teleop_twist` package is a ROS2 package that provides velocity smoothing capabilities for teleop-controlled robots. It consists of two main components:
1. A velocity smoother node (C++)
2. A keyboard teleoperation node (Python)

## Architecture

### Core Components

1. **VelocitySmoother Node** (`src/smoother.cpp`)
   - Main class: `VelocitySmoother` (inherits from `rclcpp::Node`)
   - Purpose: Smooths velocity commands by applying acceleration and deceleration limits
   - Subscribes to: `cmd_vel` topic
   - Parameters:
     - `max_acceleration_linear` (default: 0.5)
     - `max_deceleration_linear` (default: 0.5)
     - `max_acceleration_angular` (default: 0.5)
     - `max_deceleration_angular` (default: 0.5)
     - `control_rate` (default: 10.0)
     - `timeout` (default: 0.5)

2. **Keyboard Teleop Node** (`src/twist_keyboard_smooth.py`)
   - Node name: `teleop_twist_keyboard`
   - Purpose: Provides keyboard control interface
   - Publishes to: `cmd_vel` topic
   - Control mappings:
     - Arrow keys for basic movement
     - Shift + keys for holonomic movement
     - Speed control via q/z, w/x, e/c keys

## Development Guidelines

### Code Style and Conventions

1. **C++ Code**
   - Use modern C++ features (C++14 and above)
   - Follow ROS2 coding standards
   - Class names: PascalCase (e.g., `VelocitySmoother`)
   - Member variables: snake_case with trailing underscore (e.g., `control_rate_`)
   - Parameters: snake_case

2. **Python Code**
   - Follow PEP 8 guidelines
   - Use snake_case for functions and variables
   - Include shebang line: `#!/usr/bin/env python`

### Integration Points

1. **Message Types**
   ```cpp
   #include <geometry_msgs/msg/twist.hpp>
   ```
   - Use standard ROS2 message types when possible
   - Primary message type: `geometry_msgs::msg::Twist`

2. **Node Parameters**
   - Declare all parameters in the constructor
   - Use descriptive names that indicate units/purpose
   - Provide default values
   Example:
   ```cpp
   this->declare_parameter<double>("max_acceleration_linear", 0.5);
   ```

3. **Topics**
   - Main topics:
     - `cmd_vel`: Velocity commands (both raw and smoothed)
   - Use standard QoS profiles unless specific requirements exist

### Common Workflows

1. **Adding New Parameters**
   ```cpp
   // 1. Declare in constructor
   this->declare_parameter<double>("new_param", default_value);
   
   // 2. Get value
   new_param_ = this->get_parameter("new_param").as_double();
   ```

2. **Modifying Velocity Smoothing**
   - Update relevant acceleration/deceleration limits
   - Modify the smoothing algorithm in `timerCallback()`
   - Consider both linear and angular components

3. **Extending Keyboard Controls**
   - Add new bindings to `moveBindings` or `speedBindings` dictionaries
   - Follow existing pattern for consistent behavior

## Build and Test Instructions

1. **Dependencies**
   - ROS2 base
   - `rclcpp`
   - `rclpy`
   - `geometry_msgs`

2. **Build Commands**
   ```bash
   colcon build --packages-select smooth_teleop_twist
   ```

## Error Handling

1. **C++ Components**
   - Use ROS2 logging macros (`RCLCPP_INFO`, `RCLCPP_ERROR`, etc.)
   - Handle timeouts gracefully
   - Check parameter validity

2. **Python Components**
   - Use try-except blocks for keyboard input
   - Clean up on exit (reset terminal settings)
   - Validate user input

## Best Practices

1. **Parameter Management**
   - Always declare parameters with default values
   - Document units in parameter names or descriptions
   - Use appropriate data types

2. **Topic Communication**
   - Use appropriate QoS settings
   - Handle message timing appropriately
   - Consider latency in smoothing calculations

3. **Code Organization**
   - Keep methods focused and single-purpose
   - Separate control logic from I/O
   - Use clear, descriptive naming

## Examples

1. **Adding a New Parameter with Validation**
   ```cpp
   // In constructor
   this->declare_parameter<double>("max_jerk_linear", 1.0);
   double max_jerk = this->get_parameter("max_jerk_linear").as_double();
   if (max_jerk <= 0) {
       RCLCPP_ERROR(this->get_logger(), "max_jerk_linear must be positive");
       throw std::runtime_error("Invalid parameter value");
   }
   ```

2. **Extending Keyboard Controls**
   ```python
   # Adding new movement binding
   moveBindings['k'] = (0, 0, 0, 0)  # Stop movement
   
   # Adding new speed binding
   speedBindings['r'] = (1.5, 1.0)  # Rapid acceleration mode
   ```

3. **Modifying Smoothing Behavior**
   ```cpp
   // In timerCallback()
   if (std::abs(linear_acceleration_x) > max_jerk_ * control_period) {
       linear_acceleration_x = std::copysign(max_jerk_ * control_period, 
                                          linear_acceleration_x);
   }
   ```