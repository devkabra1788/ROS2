#include "rclcpp/rclcpp.hpp"
#include "my_car_pkg/msg/car_state.hpp"
#include "my_car_pkg/msg/control_command.hpp"
#include <iostream>
#include <random>
#include <chrono>

class CarPublisher : public rclcpp::Node
{
    public:
        CarPublisher() : Node("car_publisher_node"), speed_(0.0), acceleration_(0.0)
        {
            publisher_ = this->create_publisher<my_car_pkg::msg::CarState>("car_state", 10);

            subscription_ = this->create_subscription<my_car_pkg::msg::ControlCommand>("control_command", 10, 
                std::bind(&CarPublisher::control_callback, this, std::placeholders::_1)
            );

            timer_ = this->create_wall_timer(
                std::chrono::milliseconds(100),std::bind(&CarPublisher::timer_callback, this)
            );

            disturbance_ = this->create_wall_timer(
                std::chrono::milliseconds(10000), std::bind(&CarPublisher::speed_disturbance, this)
            );
        }

    private:
        void control_callback(const my_car_pkg::msg::ControlCommand::SharedPtr msg)
        {
            acceleration_ = msg->throttle;
        }

        void timer_callback()
        {
            auto message = my_car_pkg::msg::CarState();
            message.speed = speed_;
            message.acceleration = acceleration_;


            if(std::abs(speed_) > 0) {
                if( std::abs(acceleration_) <= (rolling_friction_ + (0.6*A_*Cd_*std::pow(speed_, 2)/mass_))){
                    acceleration_ = 0.0;
                } else {
                    acceleration_ -= (std::copysign(rolling_friction_, speed_) + (0.6*A_*Cd_*std::pow(speed_, 2)/mass_));
                }
            }
            
            else{
                acceleration_ -= std::copysign(rolling_friction_, speed_);
            }
                 
            
            speed_ += acceleration_ * 0.1 ;  // update speed every 0.1 seconds
            
            RCLCPP_INFO(this -> get_logger(), "Publishing: speed=%.2f m/s, acceleration= %.2f m/s2", 
            message.speed, message.acceleration);

            publisher_ -> publish(message);
        }

        void speed_disturbance()
        {
            static std::mt19937 gen(std::random_device{}());
            std::uniform_int_distribution<> dist(1,speed_);

            int dist_ = dist(gen);
            speed_ -= dist_;
            RCLCPP_INFO(this -> get_logger(), "Disturbance of %d m/s", dist_);
        }

        rclcpp::Publisher<my_car_pkg::msg::CarState>::SharedPtr publisher_;
        rclcpp::Subscription<my_car_pkg::msg::ControlCommand>::SharedPtr subscription_;
        rclcpp::TimerBase::SharedPtr timer_;
        rclcpp::TimerBase::SharedPtr disturbance_;

        double speed_;
        double acceleration_;
        double rolling_friction_ = 0.3; //m/s^2
        double rho_ = 1.2; //kg/m3
        double Cd_ = 0.3;
        double A_ = 2.2; //m2
        double mass_ = 1500; //kg

}; 

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);

    auto node = std::make_shared<CarPublisher>();
    rclcpp::spin(node);

    rclcpp::shutdown();
    return 0;
}