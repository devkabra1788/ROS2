#include "rclcpp/rclcpp.hpp"
#include "my_car_pkg/msg/car_state.hpp"
#include "my_car_pkg/msg/control_command.hpp"
#include <random>
#include <iostream>
#include <chrono>

class CarController : public rclcpp::Node
{
    public:
        CarController() :Node("car_controller_node"), target_speed_(30.0), Kp(1.50), Kd(0.01), Ki(0.005), prev_error_(0.0)

        {
            subscription_ = this->create_subscription<my_car_pkg::msg::CarState>("car_state", 10,
                std::bind(&CarController::car_state_callback, this, std::placeholders::_1)
            );

            publisher_ = this->create_publisher<my_car_pkg::msg::ControlCommand>("control_command", 10);

            dt_ = 0.1;

            timer_ = this->create_wall_timer(
                std::chrono::milliseconds(500), // runs every 0.5s
                std::bind(&CarController::timer_callback, this)
            );

            disturbance_ = this->create_wall_timer(
                std::chrono::milliseconds(20000),
                std::bind(&CarController::target_change, this)
            );

            RCLCPP_INFO(this-> get_logger(), "PID Controller has started with target speed of %.2f m/s", target_speed_);
        }

    private:

        rclcpp::Subscription<my_car_pkg::msg::CarState>::SharedPtr subscription_;
        rclcpp::Publisher<my_car_pkg::msg::ControlCommand>::SharedPtr publisher_;
        rclcpp::TimerBase::SharedPtr timer_;
        rclcpp::TimerBase::SharedPtr disturbance_;
        double dt_;

        double target_speed_;
        double prev_error_;
        double Kp, Kd, Ki;
        double current_speed_;
        

        void car_state_callback(const my_car_pkg::msg::CarState::SharedPtr msg)
        {
            current_speed_ = msg->speed;
        }
        
        void timer_callback()
        {
            double speed_error = target_speed_ - current_speed_;
            
            double integral_ = speed_error * dt_;
            double derivative_ = (speed_error - prev_error_)/dt_;

            double control_output = Kp * speed_error + Ki * integral_ + Kd * derivative_;

            double throttle = std::max(-4.0, std::min(control_output, 10.0));

            my_car_pkg::msg::ControlCommand command;
            command.target_speed = target_speed_;
            command.throttle = throttle; //simple proportional controller

            RCLCPP_INFO(this -> get_logger(), "Publishing: speed=%.2f m/s, target speed= %.2f m/s, error: %.2f m/s, throttle: %.2f m/s",  
            current_speed_, target_speed_, speed_error, throttle);

            publisher_ -> publish(command);

            prev_error_ = speed_error;           
        }

        void target_change()
        {
            static std::mt19937 gen(std::random_device{}());
            std::uniform_int_distribution<> dist(10,50);

            target_speed_ = dist(gen);
            RCLCPP_INFO(this -> get_logger(), "Target Speed Changed to %.2f m/s", target_speed_);
        }
};

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);

    auto node = std::make_shared<CarController>();
    rclcpp::spin(node);

    rclcpp::shutdown();
}