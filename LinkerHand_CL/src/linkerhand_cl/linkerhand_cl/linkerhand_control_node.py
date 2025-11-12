"""
LinkerHand控制节点

订阅EXHand发布的映射数据话题，用于控制灵巧手。
当前版本仅实现话题订阅功能，具体控制逻辑待后续实现。
"""

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from std_msgs.msg import Float32MultiArray


class LinkerHandControlNode(Node):
    """LinkerHand控制节点类"""

    def __init__(self):
        """初始化节点"""
        super().__init__('linkerhand_control_node')
        
        # 声明参数
        self.declare_parameter('mapping_topic', 'exhand/mapping_data')
        
        # 获取参数
        mapping_topic = self.get_parameter('mapping_topic').get_parameter_value().string_value
        
        # 创建QoS配置（与发布者保持一致）
        qos_profile = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            depth=10
        )
        
        # 创建订阅者，订阅映射数据话题
        self.mapping_sub = self.create_subscription(
            Float32MultiArray,
            mapping_topic,
            self.mapping_data_callback,
            qos_profile
        )
        
        self.get_logger().info(f'LinkerHand控制节点已启动，订阅话题: {mapping_topic}')
    
    def mapping_data_callback(self, msg: Float32MultiArray):
        """
        映射数据回调函数
        
        Args:
            msg: Float32MultiArray消息，包含30个浮点数
                 前15个为右手映射数据，后15个为左手映射数据
        """
        # 获取映射数据
        mapping_data = msg.data
        
        # 检查数据长度
        if len(mapping_data) != 30:
            self.get_logger().warn(f'收到异常长度的映射数据: {len(mapping_data)}，期望30个数据')
            return
        
        # 分离左右手数据
        right_hand_data = mapping_data[:15]  # 右手数据（前15个）
        left_hand_data = mapping_data[15:]   # 左手数据（后15个）
        
        # 打印接收到的数据（用于调试）
        self.get_logger().debug(
            f'收到映射数据 - 右手: {right_hand_data[:3]}... (共{len(right_hand_data)}个), '
            f'左手: {left_hand_data[:3]}... (共{len(left_hand_data)}个)'
        )
        
        # TODO: 在此处实现具体的控制逻辑
        # 当前仅订阅话题，不进行实际控制


def main(args=None):
    """主函数"""
    rclpy.init(args=args)
    node = None
    
    try:
        node = LinkerHandControlNode()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    except Exception as e:
        if node:
            node.get_logger().error(f'节点运行错误: {e}')
        else:
            print(f'节点运行错误: {e}')
    finally:
        if node is not None:
            try:
                node.destroy_node()
            except Exception as e:
                print(f'销毁节点时出错: {e}')
        try:
            rclpy.shutdown()
        except Exception:
            # 如果已经关闭，忽略错误
            pass


if __name__ == '__main__':
    main()

