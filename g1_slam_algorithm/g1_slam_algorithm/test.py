# 添加必要的模块导入
from unitree_sdk2py.core.channel import ChannelFactoryInitialize, ChannelPublisher
from unitree_sdk2py.idl.std_msgs.msg.dds_ import String_
import time

def main():
    # 初始化DDS通道
    ChannelFactoryInitialize(0)  # 使用默认域ID 0

    # 创建发布者
    voice_pub = ChannelPublisher("voice_command", String_)
    voice_pub.Init()

    # 构造消息
    msg = String_()
    msg.data = "请去测试区沙发拿快递"  # 中文消息需确认编码格式

    # 发送消息
    while True:
        for _ in range(10):  # 发送10次确保接收
            voice_pub.Write(msg)
            print(f"[DEBUG] 已发送指令：{msg.data}")
            time.sleep(0.2)
        break  # 发送完成后退出循环

if __name__ == "__main__":
    main()