import rclpy
from rclpy.node import Node
from my_car_pkg.msg import CarState, ControlCommand
import matplotlib.pyplot as plt
from matplotlib.animation import FuncAnimation
from collections import deque

# Store last 50 points
speed_data = deque(maxlen=50)
accel_data = deque(maxlen=50)
throttle_data = deque(maxlen=50)
time_data = deque(maxlen=50)

class PlotNode(Node):
    def __init__(self):
        super().__init__('plot_node')

        self.create_subscription(CarState, 'car_state', self.car_state_cb, 10)
        self.create_subscription(ControlCommand, 'control_command', self.control_cb, 10)
        self.time = 0.0

        plt.ion()
        self.fig, self.ax = plt.subplots()
        self.line1, = self.ax.plot([], [], label='Speed')
        self.line2, = self.ax.plot([], [], label='Acceleration')
        self.line3, = self.ax.plot([], [], label='Throttle')
        self.ax.legend()

        self.ani = FuncAnimation(self.fig, self.update_plot, interval=500)
        plt.show()

    def car_state_cb(self, msg):
        global speed_data, accel_data, time_data
        self.time += 0.5
        time_data.append(self.time)
        speed_data.append(msg.speed)
        accel_data.append(msg.acceleration)

    def control_cb(self, msg):
        global throttle_data
        throttle_data.append(msg.throttle)

    def update_plot(self, frame):
        self.line1.set_data(time_data, speed_data)
        self.line2.set_data(time_data, accel_data)
        self.line3.set_data(time_data, throttle_data)
        self.ax.relim()
        self.ax.autoscale_view()
        return self.line1, self.line2, self.line3

def main(args=None):
    rclpy.init(args=args)
    node = PlotNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
