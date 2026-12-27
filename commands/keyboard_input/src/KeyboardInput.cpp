//
// Created by biao on 24-9-11.
//

#include <keyboard_input/KeyboardInput.h>

KeyboardInput::KeyboardInput() : Node("keyboard_input_node") {
    publisher_ = create_publisher<control_input_msgs::msg::Inputs>("control_input", 10);
    timer_ = create_wall_timer(std::chrono::microseconds(100), std::bind(&KeyboardInput::timer_callback, this));
    inputs_ = control_input_msgs::msg::Inputs();

    tcgetattr(STDIN_FILENO, &old_tio_);
    new_tio_ = old_tio_;
    new_tio_.c_lflag &= (~ICANON & ~ECHO);
    tcsetattr(STDIN_FILENO, TCSANOW, &new_tio_);
    RCLCPP_INFO(get_logger(), "Keyboard input node started.");
    RCLCPP_INFO(get_logger(), "Press 1-0 to switch between different modes");
    RCLCPP_INFO(get_logger(), "Use W/S/A/D and I/K/J/L to move the robot.");
    RCLCPP_INFO(get_logger(), "Please input keys, press Ctrl+C to quit.");
}

void KeyboardInput::timer_callback() {
    inputs_.header.stamp = now();
    inputs_.header.frame_id = "base";
    if (kbhit()) {
        char key = getchar();
        check_command(key);
        if (inputs_.command == 0)
            check_value(key);
        else {
            inputs_.twist = control_input_msgs::msg::Inputs{}.twist;
            reset_count_ = 100;
        }
        publisher_->publish(inputs_);
        just_published_ = true;
    } else {
        if (just_published_) {
            reset_count_ -= 1;
            if (reset_count_ == 0) {
                just_published_ = false;
                if (inputs_.command != 0) {
                    inputs_.command = 0;
                    publisher_->publish(inputs_);
                }
            }
        }
    }
}

void KeyboardInput::check_command(const char key) {
    switch (key) {
        case '1':
            inputs_.command = 1;  // L2_B
            break;
        case '2':
            inputs_.command = 2;  // L2_A
            break;
        case '3':
            inputs_.command = 3;  // L2_X
            break;
        case '4':
            inputs_.command = 4;  // L2_Y
            break;
        case '5':
            inputs_.command = 5;  // L1_A
            break;
        case '6':
            inputs_.command = 6;  // L1_B
            break;
        case '7':
            inputs_.command = 7;  // L1_X
            break;
        case '8':
            inputs_.command = 8;  // L1_Y
            break;
        case '9':
            inputs_.command = 9;
            break;
        case '0':
            inputs_.command = 10;
            break;
        case ' ':
            inputs_.twist = control_input_msgs::msg::Inputs{}.twist;
            inputs_.command = 0;
            break;
        default:
            inputs_.command = 0;
            break;
    }
}

void KeyboardInput::check_value(char key) {
    // Standard body frame: W/S vx (and FreeStand pitch target), A/D vy (and
    // FreeStand roll target), J/L rz (J left/CCW, L right/CW), I/K height.
    auto& twist = inputs_.twist;
    switch (key) {
        case 'w':
        case 'W':
            twist.linear.x = min<float>(twist.linear.x + sensitivity_left_, 1.0);
            twist.angular.y = min<float>(twist.angular.y + sensitivity_left_, 1.0);
            break;
        case 's':
        case 'S':
            twist.linear.x = max<float>(twist.linear.x - sensitivity_left_, -1.0);
            twist.angular.y = max<float>(twist.angular.y - sensitivity_left_, -1.0);
            break;
        case 'd':
        case 'D':
            twist.linear.y = max<float>(twist.linear.y - sensitivity_left_, -1.0);
            twist.angular.x = min<float>(twist.angular.x + sensitivity_left_, 1.0);
            break;
        case 'a':
        case 'A':
            twist.linear.y = min<float>(twist.linear.y + sensitivity_left_, 1.0);
            twist.angular.x = max<float>(twist.angular.x - sensitivity_left_, -1.0);
            break;

        case 'i':
        case 'I':
            twist.linear.z = min<float>(twist.linear.z + sensitivity_right_, 1.0);
            break;
        case 'k':
        case 'K':
            twist.linear.z = max<float>(twist.linear.z - sensitivity_right_, -1.0);
            break;
        case 'l':
        case 'L':
            twist.angular.z = max<float>(twist.angular.z - sensitivity_right_, -1.0);
            break;
        case 'j':
        case 'J':
            twist.angular.z = min<float>(twist.angular.z + sensitivity_right_, 1.0);
            break;
        default:
            break;
    }
}

bool KeyboardInput::kbhit() {
    timeval tv = {0L, 0L};
    fd_set fds;
    FD_ZERO(&fds);
    FD_SET(STDIN_FILENO, &fds);
    return select(STDIN_FILENO + 1, &fds, NULL, NULL, &tv);
}

int main(int argc, char* argv[]) {
    rclcpp::init(argc, argv);
    auto node = std::make_shared<KeyboardInput>();
    spin(node);
    rclcpp::shutdown();
    return 0;
}
