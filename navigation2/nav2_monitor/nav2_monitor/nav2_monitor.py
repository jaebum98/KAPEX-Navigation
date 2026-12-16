import copy
import math
import time
import rclpy
from collections import deque
from rclpy.node import Node
from rclpy.action import ActionClient
from nav2_msgs.action import NavigateToPose
from action_msgs.msg import GoalStatus
from nav_msgs.msg import Odometry
from std_msgs.msg import Bool, String
from geometry_msgs.msg import PoseStamped
from tf_transformations import euler_from_quaternion

class Nav2Monitor(Node):
    def __init__(self):
        super().__init__('nav2_monitor')

        # cur pose relay # => 이거는 parameter 에서 설정하도록 수정하기 (pose_pub 필요 여부, topic 명 등)
        self._cur_pose_sub = self.create_subscription(
            Odometry,
            '/liorf_localization/mapping/odometry',
            self.pose_callback,
            10
        )
        self._cur_pose_pub = self.create_publisher(Odometry, '/liorf_odometry', 10)

        # nav2 action client and status publisher/subscriber #
        self._nav_action_client = ActionClient(self, NavigateToPose, '/navigate_to_pose')
        self._nav_goal_sub = self.create_subscription(
            PoseStamped,
            '/goal_pose',
            self.goal_callback,
            10
        )
        self._nav_state_pub = self.create_publisher(String, '/nav_status', 10)
        self._goal_state_pub = self.create_publisher(String, '/goal_status', 10)
        
        # for real-robot experiment: nav stop subscriber #
        self._nav_stop_sub = self.create_subscription(
            Bool,
            '/nav_stop',
            self.stop_callback,
            10
        )

        # for navigation monitor #
        self._goal_queue = deque()
        self._current_goal_handle = None
        self._goal_accepted = False
        self._receiving_feedback = False
        self._navigation_finished = True

        # for navigation states #
        self._last_feedback_time = 0.0
        self._prev_pose = None
        self._linear_threshold = 0.02  # 2cm
        self._angular_threshold = 0.05 # 0.05rad(약 3°)
        self._navigation_status = "IDLE"
        self._goal_status = "NONE"

    def send_goal_to_server(self, goal_msg):
        self.get_logger().info("Sending goal to nav2 action server")
        self._nav_action_client.wait_for_server()
        send_future = self._nav_action_client.send_goal_async(
            goal_msg,
            feedback_callback=self.feedback_callback
        )
        send_future.add_done_callback(self.goal_response_callback)

    def pose_callback(self, msg: Odometry):
        odom_msg = copy.deepcopy(msg)
        self._cur_pose_pub.publish(odom_msg)

    def goal_callback(self, msg: PoseStamped):
        self.get_logger().info("Received goal pose")
        goal_msg = NavigateToPose.Goal()
        goal_msg.pose = copy.deepcopy(msg)

        # 현재 네비게이션 중이라면 큐에 저장
        if self._goal_accepted or self._navigation_finished is False:
            self.get_logger().info("Navigation in progress. Goal stored in queue.")
            self._goal_queue.append(goal_msg)
            return
        
        self.send_goal_to_server(goal_msg)

    def goal_response_callback(self, future):
        goal_handle = future.result()
        self._current_goal_handle = goal_handle
        
        if not goal_handle.accepted:
            self.get_logger().warn("Goal rejected")
            self._goal_accepted = False
            self._navigation_finished = True
            self._goal_status = "REJECTED"
            self._navigation_status = "IDLE"
            return
        
        self.get_logger().info("Goal accepted")
        self._goal_accepted = True
        self._goal_status = "ACCEPTED"
        self._navigation_status = "START"

        result_future = goal_handle.get_result_async()
        result_future.add_done_callback(self.result_callback)

    def feedback_callback(self, feedback_msg):
        self._receiving_feedback = True
        self._navigation_finished = False

        if self._navigation_status == "START" or self._prev_pose is None:  # 제일 처음 피드백 수신 시 planning 상태로 전환
            self._navigation_status = "PLANNING"
            self._last_feedback_time = time.time()
            self._prev_pose = feedback_msg.feedback.current_pose.pose
    
        # 일정 시간 피드백 수신 시 pose 변화량 기반으로 이동 중인지 계획 중인지 판단
        delta_time = time.time() - self._last_feedback_time
        if delta_time > 0.5:
            current_pose = feedback_msg.feedback.current_pose.pose
            dx = current_pose.position.x - self._prev_pose.position.x
            dy = current_pose.position.y - self._prev_pose.position.y
            linear_movement = math.sqrt(dx**2 + dy**2)

            q1 = (
                self._prev_pose.orientation.x,
                self._prev_pose.orientation.y,
                self._prev_pose.orientation.z,
                self._prev_pose.orientation.w,
            )
            q2 = (
                current_pose.orientation.x,
                current_pose.orientation.y,
                current_pose.orientation.z,
                current_pose.orientation.w,
            )
            _, _, yaw1 = euler_from_quaternion(q1)
            _, _, yaw2 = euler_from_quaternion(q2)
            angular_movement = abs(yaw2 - yaw1)
            
            if linear_movement > self._linear_threshold or angular_movement > self._angular_threshold:
                self._navigation_status = "MOVE"
            else:
                self._navigation_status = "PLANNING"
        
            self._last_feedback_time = time.time()
            self._prev_pose = feedback_msg.feedback.current_pose.pose

    def result_callback(self, future):
        self.get_logger().info("Navigation completed")
        result = future.result()
        status = result.status
        
        if status == GoalStatus.STATUS_SUCCEEDED:
            self._navigation_status = "FINISHED"
            self.get_logger().info("Navigation succeeded")
        elif status == GoalStatus.STATUS_CANCELED:
            self._navigation_status = "CANCELED"
            self.get_logger().info("Navigation canceled by user")
        elif status == GoalStatus.STATUS_ABORTED:
            self._navigation_status = "FAILED"
            # 실패 사유 로그 출력
            if hasattr(result.result, "error_message"):
                self.get_logger().error(f"Navigation failed: {result.result.error_message}")
            else:
                self.get_logger().error("Navigation failed: unknown reason")
        else:
            self._navigation_status = "FAILED"
            self.get_logger().error(f"Navigation failed: status={status}")
        
        self._goal_accepted = False
        self._receiving_feedback = False
        self._navigation_finished = True
        self._goal_status = "NONE"

        if self._goal_queue:
            next_goal = self._goal_queue.popleft()
            self.get_logger().info("Sending next goal from queue")
            self.send_goal_to_server(next_goal)
    
    def publish_navigation_state(self):
        # STOP, FINISHED, CANCELED, FAILED 상태를 IDLE 상태로 변환 #
        time_since_feedback = time.time() - self._last_feedback_time
        if self._navigation_finished and time_since_feedback > 5.0:
            self._navigation_status = "IDLE"
        
        self.get_logger().info("================================")
        self.get_logger().info(f"Goal state : {self._goal_status}")
        self.get_logger().info(f" NAV state : {self._navigation_status}")
        self.get_logger().info("================================")

        nav_msg = String()
        nav_msg.data = self._navigation_status
        self._nav_state_pub.publish(nav_msg)

        goal_msg = String()
        goal_msg.data = self._goal_status
        self._goal_state_pub.publish(goal_msg)

    ## for real-robot experiment: nav stop callback ##
    def stop_callback(self, msg: Bool):
        if self._current_goal_handle is not None or self._goal_accepted:
            self.get_logger().info("Stop signal received! Cancelling current goal...")
            cancel_future = self._current_goal_handle.cancel_goal_async()
            cancel_future.add_done_callback(self.cancel_done_callback)
        else:
            self.get_logger().warn("No active goal to cancel.")
	            
    def cancel_done_callback(self, future):
        cancel_response = future.result()
        self.get_logger().info(f'cancel_response : \n {cancel_response}')
        if cancel_response.return_code == 0:  # 0 = ACCEPTED
            self.get_logger().info("Goal successfully canceled.")
            self._navigation_status = "CANCELED"
            self._navigation_finished = True
            self._goal_accepted = False
            self._receiving_feedback = False
        else:
            self.get_logger().warn("Failed to cancel goal.")
    
def main():
    rclpy.init()
    node = Nav2Monitor()
    try:
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.1)
            node.publish_navigation_state()
    except KeyboardInterrupt:
        pass

    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()

'''
ros2 topic pub '/goal_pose' geometry_msgs/msg/PoseStamped "{header: {frame_id: 'map'}, pose: {position: {x: 1.0, y: 1.0, z: 0.0}, orientation: {x: 0.0, y: 0.0, z: 0.0, w: 1.0}}}" -1

ros2 topic pub '/goal_pose' geometry_msgs/msg/PoseStamped "{header: {frame_id: 'map'}, pose: {position: {x: -1.0, y: -1.0, z: 0.0}, orientation: {x: 0.0, y: 0.0, z: 0.0, w: 1.0}}}" -1

ros2 topic pub '/goal_pose' geometry_msgs/msg/PoseStamped "{header: {frame_id: 'map'}, pose: {position: {x: 0.0, y: 1.3, z: 0.0}, orientation: {x: 0.0, y: 0.0, z: 0.0, w: 1.0}}}" -1

ros2 topic pub '/goal_pose' geometry_msgs/msg/PoseStamped "{header: {frame_id: 'map'}, pose: {position: {x: 1.3, y: 0.0, z: 0.0}, orientation: {x: 0.0, y: 0.0, z: 0.0, w: 1.0}}}" -1

ros2 topic pub '/nav_stop' std_msgs/msg/Bool "{data: true}" -1
'''