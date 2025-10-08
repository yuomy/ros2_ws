# pid_heart_drawer.py

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from turtlesim.msg import Pose
import math
import time


# --- PID控制器实现 ---
class PID:
    """一个简单的PID控制器"""

    def __init__(self, Kp, Ki, Kd, setpoint, output_limits=(-math.inf, math.inf)):
        self.Kp = Kp
        self.Ki = Ki
        self.Kd = Kd
        self.setpoint = setpoint
        self.output_limits = output_limits

        self.last_error = 0.0
        self.integral = 0.0
        self.last_time = None

    def update(self, current_value):
        """根据当前值计算PID输出"""
        current_time = time.time()
        if self.last_time is None:
            dt = 0.0
        else:
            dt = current_time - self.last_time
        self.last_time = current_time

        # 如果时间间隔为0，则不进行计算
        if dt == 0:
            return 0.0

        error = self.setpoint - current_value

        # 比例项
        p_term = self.Kp * error

        # 积分项 (带抗饱和)
        self.integral += error * dt
        # 限制积分项，防止积分饱和
        self.integral = max(
            min(self.integral, self.output_limits[1]), self.output_limits[0]
        )
        i_term = self.Ki * self.integral

        # 微分项
        derivative = (error - self.last_error) / dt
        d_term = self.Kd * derivative

        self.last_error = error

        # 计算总输出并限制范围
        output = p_term + i_term + d_term
        output = max(min(output, self.output_limits[1]), self.output_limits[0])

        return output

    def reset(self):
        """重置PID控制器状态"""
        self.last_error = 0.0
        self.integral = 0.0
        self.last_time = None


# --- ROS2节点实现 ---
# --- 请用下面的代码完整替换你文件中的 HeartDrawer 类 ---

class HeartDrawer(Node):
    def __init__(self):
        super().__init__('heart_drawer')
        
        self.publisher_ = self.create_publisher(Twist, '/turtle1/cmd_vel', 10)
        self.subscription = self.create_subscription(
            Pose, '/turtle1/pose', self.pose_callback, 10)
        
        self.current_pose = None
        
        # PID控制器保持不变
        self.linear_pid = PID(Kp=1.5, Ki=0.01, Kd=0.1, setpoint=0, output_limits=(-1.5, 1.5))
        self.angular_pid = PID(Kp=6.0, Ki=0.05, Kd=0.5, setpoint=0, output_limits=(-4.0, 4.0))

        # --- 逻辑修改 ---
        self.waypoints = []
        self.current_waypoint_index = 0
        self.rotation_angle = 0.0
        self.hearts_drawn = 0
        
        # 1. 新增变量：用于存储四叶草的公共中心点
        self.clover_center_x = None
        self.clover_center_y = None
        
        # 2. 新增标志位：用于确保路径只在获取到初始位置后生成一次
        self.path_generated = False

        # 3. 不再在__init__中生成路径
        # self.generate_heart_waypoints() # <--- 删除这一行

        self.timer = self.create_timer(0.02, self.control_loop)

    def pose_callback(self, msg):
        self.current_pose = msg

    # 4. 修改 generate_heart_waypoints 函数，使其接受中心点作为参数
    # --- 请用这个修正后的函数替换你代码中的 generate_heart_waypoints ---

# --- 请用这个全新的函数完整替换你文件中的 generate_heart_waypoints ---

    def generate_heart_waypoints(self, center_x, center_y):
        """
        通过几何构造（V形+两个半圆）生成路径点，确保V字尖端是一个锐角，
        从而在旋转后能完美汇聚于一点，消除中心空洞。
        """
        self.get_logger().info(f"生成第 {self.hearts_drawn + 1} 个爱心 (锐角版), 旋转: {math.degrees(self.rotation_angle):.0f}°")

        # 1. 在局部坐标系(0,0)中定义爱心的几何形状
        #    这样更容易计算，最后再进行旋转和平移
        local_waypoints = []
        scale = 2.5  # 可以调整整个爱心的大小
        
        # 定义V形的尺寸和半圆的半径
        v_height = 1.0 * scale
        v_half_width = 1.0 * scale
        circle_radius = v_half_width / 2
        
        # 定义路径点密度
        points_per_line = 50
        points_per_arc = 100

        # 路径顺序：尖端 -> 左上 -> 左半圆 -> 右半圆 -> 右上 -> 尖端

        # Part 1: 从尖端(0,0)到左上角(-v_half_width, v_height)的直线
        for i in range(points_per_line + 1):
            t = i / points_per_line
            x = -v_half_width * t
            y = v_height * t
            local_waypoints.append((x, y))

        # Part 2: 左侧半圆
        # 圆心在(-circle_radius, v_height)，从角度pi画到0
        left_circle_center_x = -circle_radius
        for i in range(points_per_arc + 1):
            angle = math.pi - (i / points_per_arc) * math.pi
            x = left_circle_center_x + circle_radius * math.cos(angle)
            y = v_height + circle_radius * math.sin(angle)
            local_waypoints.append((x, y))

        # Part 3: 右侧半圆
        # 圆心在(circle_radius, v_height)，从角度pi画到0
        right_circle_center_x = circle_radius
        for i in range(points_per_arc + 1):
            angle = math.pi - (i / points_per_arc) * math.pi
            x = right_circle_center_x + circle_radius * math.cos(angle)
            y = v_height + circle_radius * math.sin(angle)
            local_waypoints.append((x, y))

        # Part 4: 从右上角(v_half_width, v_height)回到尖端(0,0)的直线
        for i in range(points_per_line + 1):
            t = i / points_per_line
            x = v_half_width * (1.0 - t)
            y = v_height * (1.0 - t)
            local_waypoints.append((x, y))

        # 2. 将局部坐标系中的点进行旋转和平移，生成最终的世界坐标系路径点
        self.waypoints = []
        for lx, ly in local_waypoints:
            # 先旋转
            rotated_x = lx * math.cos(self.rotation_angle) - ly * math.sin(self.rotation_angle)
            rotated_y = lx * math.sin(self.rotation_angle) + ly * math.cos(self.rotation_angle)
            
            # 再平移到指定的中心点
            final_x = center_x + rotated_x
            final_y = center_y + rotated_y
            
            self.waypoints.append((final_x, final_y))
        
        self.current_waypoint_index = 0

    def control_loop(self):
        # 5. 在控制循环中动态生成第一条路径
        if not self.path_generated and self.current_pose is not None:
            # 使用乌龟的当前位置作为整个四叶草的中心
            self.clover_center_x = self.current_pose.x
            self.clover_center_y = self.current_pose.y
            
            # 生成第一个爱心的路径
            self.generate_heart_waypoints(self.clover_center_x, self.clover_center_y)
            self.path_generated = True
            self.get_logger().info(f"四叶草中心点已设定: ({self.clover_center_x:.2f}, {self.clover_center_y:.2f})")

        # 如果路径还没生成，就什么都不做
        if not self.path_generated:
            return

        # --- 后面的逻辑基本不变，除了生成新路径时的调用 ---
        if self.hearts_drawn >= 4:
            self.get_logger().info("四叶草绘制完成！")
            self.publisher_.publish(Twist())
            self.timer.cancel()
            return

        target_x, target_y = self.waypoints[self.current_waypoint_index]
        dx = target_x - self.current_pose.x
        dy = target_y - self.current_pose.y
        distance_error = math.sqrt(dx**2 + dy**2)
        angle_to_target = math.atan2(dy, dx)
        angle_error = angle_to_target - self.current_pose.theta
        
        if angle_error > math.pi: angle_error -= 2 * math.pi
        elif angle_error < -math.pi: angle_error += 2 * math.pi

        linear_velocity = self.linear_pid.update(-distance_error)
        angular_velocity = self.angular_pid.update(-angle_error)
        
        twist = Twist()
        twist.linear.x = linear_velocity
        twist.angular.z = angular_velocity
        self.publisher_.publish(twist)

        arrival_threshold = 0.1
        if distance_error < arrival_threshold:
            self.current_waypoint_index += 1
            if self.current_waypoint_index >= len(self.waypoints):
                self.hearts_drawn += 1
                if self.hearts_drawn < 4:
                    self.rotation_angle -= math.pi / 2
                    # 6. 生成下一个爱心时，复用已保存的公共中心点
                    self.generate_heart_waypoints(self.clover_center_x, self.clover_center_y)
                self.linear_pid.reset()
                self.angular_pid.reset()
def main(args=None):
    rclpy.init(args=args)
    heart_drawer_node = HeartDrawer()
    rclpy.spin(heart_drawer_node)
    heart_drawer_node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
