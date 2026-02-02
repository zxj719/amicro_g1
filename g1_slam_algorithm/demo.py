import time
import sys

#from example.g1.high_level.msg_data import Msg
from unitree_sdk2py.core.channel import ChannelPublisher, ChannelFactoryInitialize
from unitree_sdk2py.core.channel import ChannelSubscriber, ChannelFactoryInitialize
from unitree_sdk2py.idl.default import unitree_hg_msg_dds__LowCmd_
from unitree_sdk2py.idl.default import unitree_hg_msg_dds__LowState_
from unitree_sdk2py.idl.unitree_hg.msg.dds_ import LowCmd_
from unitree_sdk2py.idl.unitree_hg.msg.dds_ import LowState_
from unitree_sdk2py.utils.crc import CRC
from unitree_sdk2py.utils.thread import RecurrentThread
from unitree_sdk2py.comm.motion_switcher.motion_switcher_client import MotionSwitcherClient
import numpy as np
from unitree_sdk2py.idl.std_msgs.msg.dds_ import String_
from unitree_sdk2py.g1.audio.g1_audio_client import AudioClient

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped, PoseArray
from nav2_msgs.action import NavigateToPose
from action_msgs.msg import GoalStatus
from rclpy.action import ActionClient
import tf_transformations
from rclpy.task import Future

import yaml

kPi = 3.141592654
kPi_2 = 1.57079632

class G1JointIndex:
    # Left leg
    LeftHipPitch = 0
    LeftHipRoll = 1
    LeftHipYaw = 2
    LeftKnee = 3
    LeftAnklePitch = 4
    LeftAnkleB = 4
    LeftAnkleRoll = 5
    LeftAnkleA = 5

    # Right leg
    RightHipPitch = 6
    RightHipRoll = 7
    RightHipYaw = 8
    RightKnee = 9
    RightAnklePitch = 10
    RightAnkleB = 10
    RightAnkleRoll = 11
    RightAnkleA = 11

    WaistYaw = 12
    WaistRoll = 13        # NOTE: INVALID for g1 23dof/29dof with waist locked
    WaistA = 13           # NOTE: INVALID for g1 23dof/29dof with waist locked
    WaistPitch = 14       # NOTE: INVALID for g1 23dof/29dof with waist locked
    WaistB = 14           # NOTE: INVALID for g1 23dof/29dof with waist locked

    # Left arm
    LeftShoulderPitch = 15
    LeftShoulderRoll = 16
    LeftShoulderYaw = 17
    LeftElbow = 18
    LeftWristRoll = 19
    LeftWristPitch = 20   # NOTE: INVALID for g1 23dof
    LeftWristYaw = 21     # NOTE: INVALID for g1 23dof

    # Right arm
    RightShoulderPitch = 22
    RightShoulderRoll = 23
    RightShoulderYaw = 24
    RightElbow = 25
    RightWristRoll = 26
    RightWristPitch = 27  # NOTE: INVALID for g1 23dof
    RightWristYaw = 28    # NOTE: INVALID for g1 23dof

    kNotUsedJoint = 29 # NOTE: Weight

class NavGoalPublisher(Node):
    def __init__(self):
        super().__init__('nav_goal_publisher')
        self._goal_complete = False  # 标记目标是否完成
        # 创建发布单个导航点的发布者
        self.goal_publisher = self.create_publisher(
            PoseStamped,
            '/goal_pose',
            10
        )
        
        # 创建Nav2动作客户端
        self.nav_to_pose_client = ActionClient(self, NavigateToPose, 'navigate_to_pose')
        
        self.get_logger().info("导航点发布器已初始化")

    def publish_single_goal(self, x, y, z, w):
        """发布单个导航点"""
        goal_msg = PoseStamped()
        goal_msg.header.frame_id = 'map'
        goal_msg.header.stamp = self.get_clock().now().to_msg()
        
        goal_msg.pose.position.x = x
        goal_msg.pose.position.y = y
        goal_msg.pose.position.z = 0.0
        
        #q = tf_transformations.quaternion_from_euler(0, 0, theta)
        goal_msg.pose.orientation.x = 0.0
        goal_msg.pose.orientation.y = 0.0
        goal_msg.pose.orientation.z = z
        goal_msg.pose.orientation.w = w
        
        #self.goal_publisher.publish(goal_msg)
        self.get_logger().info(f"已发布单个导航点: x={x}, y={y}, θ={z}")
        
        return goal_msg

    def send_goal_to_nav2(self, x, y, z, w):
        """通过Nav2的动作接口发送目标"""
        goal_msg = self.publish_single_goal(x, y, z, w)
        self._goal_complete = False  # 标记目标是否完成
        
        while not self.nav_to_pose_client.wait_for_server(timeout_sec=2.0):
            self.get_logger().info("等待导航动作服务器...")
        
        goal = NavigateToPose.Goal()
        goal.pose = goal_msg   
        self.get_logger().info(f"通过动作服务器发送导航目标: x={x}, y={y}, z={z}")
        
        send_goal_future = self.nav_to_pose_client.send_goal_async(goal)
        send_goal_future.add_done_callback(self._goal_response_callback)
        
        # 返回一个Future，外部可以等待它完成
        self._result_future = Future()
        return self._result_future

    def _goal_response_callback(self, future):
        """目标被接受或拒绝的回调"""
        goal_handle = future.result()
        if not goal_handle.accepted:
            self.get_logger().error("目标被拒绝！")
            self._result_future.set_result(False)
            return

        self.get_logger().info("目标已接受，机器人开始移动...")
        result_future = goal_handle.get_result_async()
        result_future.add_done_callback(self._goal_result_callback)

    def _goal_result_callback(self, future):
        """导航结果回调"""
        result = future.result().result
        status = future.result().status
        
        if status == GoalStatus.STATUS_SUCCEEDED:
            self.get_logger().info("✅ 成功到达目标！")
            self._result_future.set_result(True)
        else:
            self.get_logger().error(f"❌ 导航失败！状态码: {status}")
            self._result_future.set_result(False)
    
class Custom:
    def __init__(self,nav_goal_publisher):
        self.nav = nav_goal_publisher  # 依赖注入 NavGoalPublisher
        self.time_ = 0.0
        self.control_dt_ = 0.02  
        self.duration_ = 3.0   
        self.counter_ = 0
        self.weight = 0.
        self.weight_rate = 0.2
        self.kp = 60.
        self.kd = 1.5
        self.dq = 0.
        self.tau_ff = 0.
        self.mode_machine_ = 0
        self.low_cmd = unitree_hg_msg_dds__LowCmd_()  
        self.low_state = None 
        self.first_update_low_state = False
        self.crc = CRC()
        self.done = False 
        self.num = 0
        self.num1 = 0

        self.x=0
        self.y=0
        self.z=0
        self.w=1
        
        self.semantic_db = self.load_semantic_data()

        self.target_position = None

        self.target_pos = [
            0., 0.,  0., -0.15, -kPi_2, 0., 0.,
            0., 0., 0., -0.15, kPi_2, 0., 0., 
            0, 0, 0
        ]

        self.target_pos1 = [
            0., kPi_2,  0., kPi_2, 0., 0., 0.,
            0., -kPi_2, 0., kPi_2, 0., 0., 0., 
            0, 0, 0
        ]

        self.arm_joints = [
          G1JointIndex.LeftShoulderPitch,  G1JointIndex.LeftShoulderRoll,
          G1JointIndex.LeftShoulderYaw,    G1JointIndex.LeftElbow,
          G1JointIndex.LeftWristRoll,      G1JointIndex.LeftWristPitch,
          G1JointIndex.LeftWristYaw,
          G1JointIndex.RightShoulderPitch, G1JointIndex.RightShoulderRoll,
          G1JointIndex.RightShoulderYaw,   G1JointIndex.RightElbow,
          G1JointIndex.RightWristRoll,     G1JointIndex.RightWristPitch,
          G1JointIndex.RightWristYaw,
          G1JointIndex.WaistYaw,
          G1JointIndex.WaistRoll,
          G1JointIndex.WaistPitch
        ]
    def load_semantic_data(self):
            """加载语义坐标数据库"""
            with open('/home/unitree/unitree_ros2/unitree_g1_ros2_function_pkg/src/g1_nav/semantic/semantic_markers.yaml', 'r', encoding='utf-8') as file:
                data = yaml.safe_load(file)
                return {item['name']: (item['x'], item['y'], item['z'], item['w']) for item in data['labels']}
            
            
    def Init(self):
        # create publisher #
        self.arm_sdk_publisher = ChannelPublisher("rt/arm_sdk", LowCmd_)
        self.arm_sdk_publisher.Init()

        # self.voice_publisher = ChannelPublisher("voice_back", String_)
        # self.voice_publisher.Init()

        # self.move_publisher = ChannelPublisher("move_back", String_)
        # self.move_publisher.Init()

        self.hand_publisher = ChannelPublisher("hand_command", String_)
        self.hand_publisher.Init()

        # create subscriber # 
        self.lowstate_subscriber = ChannelSubscriber("rt/lowstate", LowState_)
        self.lowstate_subscriber.Init(self.LowStateHandler, 10)

        self.voice_subscriber = ChannelSubscriber("voice_command", String_)
        self.voice_subscriber.Init(self.voicecommunication, 10)

        # self.move_subscriber = ChannelSubscriber("move_command", String_)
        # self.move_subscriber.Init(self.movecommunication, 10)

        self.hand_subscriber = ChannelSubscriber("hand_back", String_)
        self.hand_subscriber.Init(self.handcommunication, 10)

        self.audio_client = AudioClient()
        self.audio_client.SetTimeout(10.0)
        self.audio_client.Init()

    def handupwrite(self):
        self.time_ = 0.0
        self.time_ += self.control_dt_
        while self.time_ < self.duration_ :
            # [Stage 1]: set robot to zero posture
            self.low_cmd.motor_cmd[G1JointIndex.kNotUsedJoint].q =  1 # 1:Enable arm_sdk, 0:Disable arm_sdk
            for i,joint in enumerate(self.arm_joints):
                ratio = np.clip(self.time_ / self.duration_, 0.0, 1.0)
                self.low_cmd.motor_cmd[joint].tau = 0. 
                self.low_cmd.motor_cmd[joint].q = (1.0 - ratio) * self.low_state.motor_state[joint].q 
                self.low_cmd.motor_cmd[joint].dq = 0. 
                self.low_cmd.motor_cmd[joint].kp = self.kp 
                self.low_cmd.motor_cmd[joint].kd = self.kd
            self.low_cmd.crc = self.crc.Crc(self.low_cmd)
            self.arm_sdk_publisher.Write(self.low_cmd)
            self.time_ += self.control_dt_
            time.sleep(0.02)

        while self.time_ < self.duration_ * 4 :
            # [Stage 2]: lift arms up
            for i,joint in enumerate(self.arm_joints):
                ratio = np.clip((self.time_ - self.duration_) / (self.duration_ * 3), 0.0, 1.0)
                self.low_cmd.motor_cmd[joint].tau = 0. 
                self.low_cmd.motor_cmd[joint].q = ratio * self.target_pos[i] + (1.0 - ratio) * self.low_state.motor_state[joint].q 
                self.low_cmd.motor_cmd[joint].dq = 0. 
                self.low_cmd.motor_cmd[joint].kp = self.kp 
                self.low_cmd.motor_cmd[joint].kd = self.kd
            self.low_cmd.crc = self.crc.Crc(self.low_cmd)
            self.arm_sdk_publisher.Write(self.low_cmd)
            self.time_ += self.control_dt_
            time.sleep(0.02)
    
    def handdownwrite(self):
        self.time_ = 0.0
        self.time_ += self.control_dt_
        while self.time_ < self.duration_ * 3 :
            # [Stage 3]: set robot back to zero posture
            for i,joint in enumerate(self.arm_joints):
                ratio = np.clip((self.time_) / (self.duration_ * 3), 0.0, 1.0)
                self.low_cmd.motor_cmd[joint].tau = 0. 
                self.low_cmd.motor_cmd[joint].q = (1.0 - ratio) * self.low_state.motor_state[joint].q
                self.low_cmd.motor_cmd[joint].dq = 0. 
                self.low_cmd.motor_cmd[joint].kp = self.kp 
                self.low_cmd.motor_cmd[joint].kd = self.kd
            self.low_cmd.crc = self.crc.Crc(self.low_cmd)
            self.arm_sdk_publisher.Write(self.low_cmd)
            self.time_ += self.control_dt_
            time.sleep(0.02)

        while self.time_ < self.duration_ * 4 :
            # [Stage 4]: release arm_sdk
            for i,joint in enumerate(self.arm_joints):
                ratio = np.clip((self.time_ - self.duration_*3) / (self.duration_), 0.0, 1.0)
                self.low_cmd.motor_cmd[G1JointIndex.kNotUsedJoint].q =  (1 - ratio) # 1:Enable arm_sdk, 0:Disable arm_sdk
            self.low_cmd.crc = self.crc.Crc(self.low_cmd)
            self.arm_sdk_publisher.Write(self.low_cmd)
            self.time_ += self.control_dt_
            time.sleep(0.02)

    def Start(self):
        while True :
            if self.num == 0:
                time.sleep(0.2)
                print("等待命令.")
            elif self.num == 1:
                time.sleep(0.2)
                print("启动开始运动.")
                #启动开始运动
                try:
                    future = self.nav.send_goal_to_nav2(1.5818402767181396, 5.079916477203369, 0.7624734928238457, 0.647019453139552)
                    # 非阻塞等待（spin_until_future_complete会保持ROS2上下文活跃）
                    rclpy.spin_until_future_complete(self.nav, future)
                    # 检查是否成功
                    if future.result():
                        print("机器人已到达目标，继续执行后续代码...")
                        # 在这里添加你的后续逻辑
                        #驱动机械臂到抓取位姿
                        print("到达目标位置，开始抓取.")
                        self.handupwrite()
                        time.sleep(0.2)
                        #发布放置命令
                        self.audio_client.TtsMaker("你好, 请递给我快递",0)
                        # voicemsg = String_("请递给我快递")
                        # self.voice_publisher.Write(voicemsg)
                        time.sleep(1.0)
                        #调整抓取或手指位姿
                        handmsg = String_("手指闭合")
                        self.hand_publisher.Write(handmsg)
                        time.sleep(0.5)
                        self.num = 0
                    else:
                        print("导航失败，处理错误...")
                except KeyboardInterrupt:
                    pass

            elif self.num == 2: #and self.num1 == 5:
                time.sleep(0.2)
                print("启动返程运动.")
                #启动返程运动
                try:
                    future = self.nav.send_goal_to_nav2(self.x, self.y, self.z, self.w)
                    # 非阻塞等待（spin_until_future_complete会保持ROS2上下文活跃）
                    rclpy.spin_until_future_complete(self.nav, future)
                    # 检查是否成功
                    if future.result():
                        print("机器人已到达目标，继续执行后续代码...")
                        # 在这里添加你的后续逻辑
                        #驱动机械臂到抓取位姿
                        self.audio_client.TtsMaker("你好, 请拿走快递",0)
                        time.sleep(2)
                        #驱动机械臂到放置位姿
                        self.handdownwrite()
                        #调整抓取或手指位姿
                        handmsg = String_("手指打开")
                        self.hand_publisher.Write(handmsg)
                        self.num = 0
                        self.num1 = 0
                    else:
                        print("导航失败，处理错误...")
                except KeyboardInterrupt:
                    pass
            elif self.num == 6:
                time.sleep(0.2)
                print("恢复初始位姿.")
                #机械臂恢复初始位姿
                self.handintwrite()
                self.num = 0
        
        # self.lowCmdWriteThreadPtr = RecurrentThread(
        #     interval=self.control_dt_, target=self.LowCmdWrite, name="control"
        # )
        # while self.first_update_low_state == False:
        #     time.sleep(1)

        # if self.first_update_low_state == True:
        #     self.lowCmdWriteThreadPtr.Start()

    def LowStateHandler(self, msg: LowState_):
        self.low_state = msg

        if self.first_update_low_state == False:
            self.first_update_low_state = True

    def voicecommunication(self, msg: String_):
        voicemsg1 =msg.data.lower() 
        print(f"收到语音指令: {voicemsg1}")

        if '拿快递' in voicemsg1:
            self.num = 1
            print("任务类型: 取快递")
        elif '送快递' in voicemsg1:
            self.num = 2
            print("任务类型: 送快递")
        matched_name = next((name for name in self.semantic_db if name in voicemsg1), None)
        
        if matched_name:
            self.target_position = self.semantic_db[matched_name]
            print(f"匹配到目标人物: {matched_name}")
            print(f"坐标信息: X={self.target_position[0]}, Y={self.target_position[1]}, "
                  f"Z={self.target_position[2]}, W={self.target_position[3]}")
            self.x = self.target_position[0]
            self.y = self.target_position[1]
            self.z = self.target_position[2]
            self.w = self.target_position[3]
            self.num = 2


        else:
            print("未识别到有效目标人物")
            # self.num = 0
            self.target_position = None
    def handcommunication(self, msg: String_):
        handmsg1 = msg.data

        if handmsg1 == "手指闭合完成":
            self.num1 = 5
        if handmsg1 == "手指打开完成":
            self.num1 = 6

    def LowCmdWrite(self):
        self.time_ += self.control_dt_

        if self.time_ < self.duration_ :
          # [Stage 1]: set robot to zero posture
          self.low_cmd.motor_cmd[G1JointIndex.kNotUsedJoint].q =  1 # 1:Enable arm_sdk, 0:Disable arm_sdk
          for i,joint in enumerate(self.arm_joints):
            ratio = np.clip(self.time_ / self.duration_, 0.0, 1.0)
            self.low_cmd.motor_cmd[joint].tau = 0. 
            self.low_cmd.motor_cmd[joint].q = (1.0 - ratio) * self.low_state.motor_state[joint].q 
            self.low_cmd.motor_cmd[joint].dq = 0. 
            self.low_cmd.motor_cmd[joint].kp = self.kp 
            self.low_cmd.motor_cmd[joint].kd = self.kd

        elif self.time_ < self.duration_ * 3 :
          # [Stage 2]: lift arms up
          for i,joint in enumerate(self.arm_joints):
              ratio = np.clip((self.time_ - self.duration_) / (self.duration_ * 2), 0.0, 1.0)
              self.low_cmd.motor_cmd[joint].tau = 0. 
              self.low_cmd.motor_cmd[joint].q = ratio * self.target_pos[i] + (1.0 - ratio) * self.low_state.motor_state[joint].q 
              self.low_cmd.motor_cmd[joint].dq = 0. 
              self.low_cmd.motor_cmd[joint].kp = self.kp 
              self.low_cmd.motor_cmd[joint].kd = self.kd

        elif self.time_ < self.duration_ * 6 :
          # [Stage 3]: set robot back to zero posture
          for i,joint in enumerate(self.arm_joints):
              ratio = np.clip((self.time_ - self.duration_*3) / (self.duration_ * 3), 0.0, 1.0)
              self.low_cmd.motor_cmd[joint].tau = 0. 
              self.low_cmd.motor_cmd[joint].q = (1.0 - ratio) * self.low_state.motor_state[joint].q
              self.low_cmd.motor_cmd[joint].dq = 0. 
              self.low_cmd.motor_cmd[joint].kp = self.kp 
              self.low_cmd.motor_cmd[joint].kd = self.kd

        elif self.time_ < self.duration_ * 7 :
          # [Stage 4]: release arm_sdk
          for i,joint in enumerate(self.arm_joints):
              ratio = np.clip((self.time_ - self.duration_*6) / (self.duration_), 0.0, 1.0)
              self.low_cmd.motor_cmd[G1JointIndex.kNotUsedJoint].q =  (1 - ratio) # 1:Enable arm_sdk, 0:Disable arm_sdk
        
        else:
            self.done = True
  
        self.low_cmd.crc = self.crc.Crc(self.low_cmd)
        self.arm_sdk_publisher.Write(self.low_cmd)

def main():
    print("WARNING: Please ensure there are no obstacles around the robot while running this example.")
    input("Press Enter to continue...")

    if len(sys.argv)>1:
        ChannelFactoryInitialize(0, sys.argv[1])
    else:
        ChannelFactoryInitialize(0)

    rclpy.init()
    nav_goal_publisher = NavGoalPublisher()
    #custom = Custom()  
    custom = Custom(nav_goal_publisher) 
    custom.Init()
    custom.Start()

    # while True:        
    #     time.sleep(1)
    #     if custom.done: 
    #        print("Done!")
    #        sys.exit(-1) 


if __name__ == '__main__':
    main()

    # print("WARNING: Please ensure there are no obstacles around the robot while running this example.")
    # input("Press Enter to continue...")

    # if len(sys.argv)>1:
    #     ChannelFactoryInitialize(0, sys.argv[1])
    # else:
    #     ChannelFactoryInitialize(0)

    # rclpy.init()
    # nav_goal_publisher = NavGoalPublisher()
    # #custom = Custom()  
    # custom = Custom(nav_goal_publisher) 
    # custom.Init()
    # custom.Start()

    # while True:        
    #     time.sleep(1)
    #     if custom.done: 
    #        print("Done!")
    #        sys.exit(-1)    
