"""
手部控制器 ROS2 节点

实现手部控制器的 ROS2 接口，发布传感器数据和映射数据，提供控制服务。
"""

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from std_msgs.msg import Float32MultiArray, UInt16MultiArray, UInt8
import threading
import time
import serial
from typing import Optional

from exhand_read.uart_frame_command import UartFrameCommand


class ExHandNode(Node):
    """手部控制器 ROS2 节点类"""

    def __init__(self):
        """初始化节点"""
        super().__init__('exhand_node')
        
        # 声明参数
        self.declare_parameter('port', '/dev/ttyUSB0')
        self.declare_parameter('baudrate', 115200)
        self.declare_parameter('timeout', 1.0)
        self.declare_parameter('publish_rate', 20.0)  # 发布频率（Hz）
        self.declare_parameter('auto_enable', True)  # 是否自动启用
        self.declare_parameter('protocol', 0)  # 协议类型（0=L20, 1=L10, 2=L21）
        self.declare_parameter('enable_can', False)  # 是否启用CAN总线控制
        
        # 获取参数
        port = self.get_parameter('port').get_parameter_value().string_value
        baudrate = self.get_parameter('baudrate').get_parameter_value().integer_value
        timeout = self.get_parameter('timeout').get_parameter_value().double_value
        self.publish_rate = self.get_parameter('publish_rate').get_parameter_value().double_value
        auto_enable = self.get_parameter('auto_enable').get_parameter_value().bool_value
        protocol = self.get_parameter('protocol').get_parameter_value().integer_value
        enable_can = self.get_parameter('enable_can').get_parameter_value().bool_value
        
        # 初始化 SDK
        try:
            self.sdk = UartFrameCommand(port, baudrate, timeout)
            self.get_logger().info(f'已连接到串口: {port} @ {baudrate}')
        except Exception as e:
            self.get_logger().error(f'无法连接串口: {e}')
            raise
        
        # 创建发布者
        qos_profile = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            depth=10
        )
        
        # 传感器数据发布者（原始 uint16 值）
        self.sensor_pub = self.create_publisher(
            UInt16MultiArray,
            'exhand/sensor_data',
            qos_profile
        )
        
        # 映射数据发布者（float 值）
        self.mapping_pub = self.create_publisher(
            Float32MultiArray,
            'exhand/mapping_data',
            qos_profile
        )
        
        # 状态发布者
        self.status_pub = self.create_publisher(
            UInt8,
            'exhand/status',
            qos_profile
        )
        
        # 数据缓存：缓存左右手的数据，右手=0，左手=1
        self.data_lock = threading.Lock()
        # 传感器数据缓存：右手15个 + 左手15个 = 30个
        self.sensor_data_cache = {
            0: [0] * 15,  # 右手传感器数据
            1: [0] * 15   # 左手传感器数据
        }
        # 映射数据缓存：右手15个 + 左手15个 = 30个
        self.mapping_data_cache = {
            0: [0.0] * 15,  # 右手映射数据
            1: [0.0] * 15   # 左手映射数据
        }
        
        # 运行标志
        self.running = False
        self.data_thread = None
        
        # 等待设备复位完成
        time.sleep(2.0)
        
        # 如果自动启用，则启用数据帧模式、传感器数据推送和映射数据推送
        if auto_enable:
            self.get_logger().info('自动启用数据帧模式、传感器数据推送和映射数据推送...')
            try:
                # 等待串口完全初始化并清空缓冲区
                time.sleep(0.8)  # 增加等待时间，确保 SDK 初始化完成
                # 再次清空缓冲区（确保没有残留数据）
                try:
                    waiting = self.sdk.ser.in_waiting
                    if waiting > 0:
                        self.get_logger().info(f'清空缓冲区中的 {waiting} 字节数据')
                        self.sdk.ser.read(waiting)
                        time.sleep(0.1)
                except Exception as e:
                    self.get_logger().warn(f'清空缓冲区失败: {e}')
                
                # 启用数据帧模式
                self.get_logger().info('正在启用数据帧模式...')
                resp = self.sdk.enable()
                if resp:
                    self.get_logger().info(f'启用数据帧模式响应: {resp}')
                else:
                    self.get_logger().warn('启用数据帧模式没有响应（这是正常的，因为使用字符串命令）')
                time.sleep(0.5)
                
                # 清空可能收到的响应数据
                try:
                    if self.sdk.ser.in_waiting > 0:
                        self.sdk.ser.read(self.sdk.ser.in_waiting)
                except Exception:
                    pass
                
                # 启用传感器数据推送
                self.get_logger().info('正在启用传感器数据推送...')
                resp = self.sdk.sensor_enable()
                if resp:
                    self.get_logger().info(f'启用传感器数据推送响应: result={resp.get("result", "N/A")}')
                    if resp.get('result') != 0:
                        self.get_logger().error(f'启用传感器数据推送失败，结果码: {resp.get("result")}')
                else:
                    self.get_logger().warn('启用传感器数据推送没有响应')
                time.sleep(0.5)
                
                # 清空可能收到的响应数据
                try:
                    if self.sdk.ser.in_waiting > 0:
                        self.sdk.ser.read(self.sdk.ser.in_waiting)
                except Exception:
                    pass
                
                # 启用映射数据推送
                self.get_logger().info('正在启用映射数据推送...')
                resp = self.sdk.mapping_enable()
                if resp:
                    self.get_logger().info(f'启用映射数据推送响应: result={resp.get("result", "N/A")}')
                    if resp.get('result') != 0:
                        self.get_logger().error(f'启用映射数据推送失败，结果码: {resp.get("result")}')
                else:
                    self.get_logger().warn('启用映射数据推送没有响应')
                time.sleep(0.5)
                
                # 最后清空缓冲区，准备接收数据
                try:
                    if self.sdk.ser.in_waiting > 0:
                        self.sdk.ser.read(self.sdk.ser.in_waiting)
                        time.sleep(0.1)
                except Exception:
                    pass
                
                self.get_logger().info('✓ 已完成启用数据帧模式、传感器数据推送和映射数据推送')
                
                # 清空缓冲区，为后续命令做准备
                try:
                    if self.sdk.ser.in_waiting > 0:
                        self.sdk.ser.read(self.sdk.ser.in_waiting)
                    time.sleep(0.2)
                except Exception:
                    pass
                
                # 设置协议类型
                protocol_names = {0: 'L20', 1: 'L10', 2: 'L21'}
                if protocol in protocol_names:
                    self.get_logger().info(f'正在设置协议为 {protocol_names[protocol]}...')
                    try:
                        resp = self.sdk.set_protocol(protocol)
                        if resp and resp.get('result') == 0:
                            self.get_logger().info(f'✓ 协议设置成功: {protocol_names[protocol]}')
                        else:
                            self.get_logger().error(f'✗ 协议设置失败: {resp}')
                        time.sleep(0.3)
                    except Exception as e:
                        self.get_logger().error(f'设置协议时出错: {e}')
                else:
                    self.get_logger().warn(f'无效的协议ID: {protocol}，跳过协议设置')
                
                # 启用/禁用CAN总线控制
                if enable_can:
                    self.get_logger().info('正在启用CAN总线控制...')
                    try:
                        resp = self.sdk.can_enable()
                        if resp and resp.get('result') == 0:
                            self.get_logger().info('✓ CAN总线控制已启用')
                        else:
                            self.get_logger().error(f'✗ CAN总线控制启用失败: {resp}')
                        time.sleep(0.3)
                    except Exception as e:
                        self.get_logger().error(f'启用CAN总线时出错: {e}')
                else:
                    self.get_logger().info('正在禁用CAN总线控制...')
                    try:
                        resp = self.sdk.can_disable()
                        if resp and resp.get('result') == 0:
                            self.get_logger().info('✓ CAN总线控制已禁用')
                        else:
                            self.get_logger().error(f'✗ CAN总线控制禁用失败: {resp}')
                        time.sleep(0.3)
                    except Exception as e:
                        self.get_logger().error(f'禁用CAN总线时出错: {e}')
                
                # 最后清空缓冲区
                try:
                    if self.sdk.ser.in_waiting > 0:
                        self.sdk.ser.read(self.sdk.ser.in_waiting)
                except Exception:
                    pass
                
            except Exception as e:
                self.get_logger().error(f'自动启用失败: {e}')
                import traceback
                self.get_logger().error(f'详细错误: {traceback.format_exc()}')
        
        # 创建定时器用于定期查询状态
        self.status_timer = self.create_timer(1.0, self.publish_status)
        
        # 启动数据接收线程
        self.start_data_thread()
        
        self.get_logger().info('手部控制器节点已启动')
    
    def start_data_thread(self):
        """启动数据接收线程"""
        if self.data_thread is None or not self.data_thread.is_alive():
            self.running = True
            self.data_thread = threading.Thread(target=self.data_receive_loop, daemon=True)
            self.data_thread.start()
            self.get_logger().info('数据接收线程已启动')
    
    def data_receive_loop(self):
        """数据接收循环（在独立线程中运行）"""
        period = 1.0 / self.publish_rate if self.publish_rate > 0 else 0.05
        last_time = time.time()
        error_count = 0
        max_silent_errors = 10  # 连续错误次数阈值
        sensor_count = 0
        mapping_count = 0
        last_log_time = time.time()
        
        while self.running and rclpy.ok():
            try:
                # 检查串口是否仍然打开
                if not self.sdk.ser.is_open:
                    self.get_logger().warn('串口已关闭，退出数据接收循环')
                    break
                
                # 尝试接收传感器数据（使用较短的超时，避免阻塞太久）
                sensor_data = self.sdk.receive_sensor_data(timeout=0.05)
                if sensor_data:
                    self.publish_sensor_data(sensor_data)
                    error_count = 0  # 重置错误计数
                    sensor_count += 1
                
                # 尝试接收映射数据（使用短超时，而不是非阻塞）
                mapping_data = self.sdk.receive_mapping_data(timeout=0.05)
                if mapping_data:
                    self.publish_mapping_data(mapping_data)
                    error_count = 0  # 重置错误计数
                    mapping_count += 1
                
                # 每5秒输出一次统计信息
                current_log_time = time.time()
                if current_log_time - last_log_time >= 5.0:
                    self.get_logger().info(f'数据接收统计: 传感器={sensor_count}, 映射={mapping_count}')
                    last_log_time = current_log_time
                
                # 控制发布频率
                current_time = time.time()
                elapsed = current_time - last_time
                if elapsed < period:
                    time.sleep(period - elapsed)
                last_time = time.time()
                
            except serial.SerialTimeoutException:
                # 超时是正常情况，不记录为错误
                error_count = 0
                time.sleep(0.01)
            except serial.SerialException as e:
                # 串口异常处理
                error_str = str(e).lower()
                # Linux 上常见的正常情况，不应该记录为错误
                if 'readiness to read but returned no data' in error_str or 'device disconnected' in error_str:
                    # 这是 Linux 上的正常情况，静默处理
                    error_count = 0
                    time.sleep(0.01)
                else:
                    # 真正的串口异常（如设备断开）
                    error_count += 1
                    if error_count <= max_silent_errors:
                        self.get_logger().warn(f'串口异常: {e} (错误计数: {error_count})')
                    elif error_count == max_silent_errors + 1:
                        self.get_logger().error(f'串口异常持续发生，后续错误将静默处理')
                    time.sleep(0.5)  # 串口异常时等待更长时间
            except Exception as e:
                # 其他异常
                error_count += 1
                if error_count <= max_silent_errors:
                    self.get_logger().error(f'数据接收错误: {e} (错误计数: {error_count})')
                elif error_count == max_silent_errors + 1:
                    self.get_logger().error(f'数据接收错误持续发生，后续错误将静默处理')
                time.sleep(0.1)
    
    def publish_sensor_data(self, sensor_data: dict):
        """
        发布传感器数据（合并左右手数据）
        
        Args:
            sensor_data: 传感器数据字典，包含 hand 和 sensor_data 字段
                        hand: 0=右手, 1=左手
                        sensor_data: 15个传感器数据
        """
        hand = sensor_data['hand']
        data = sensor_data['sensor_data']
        
        # 更新对应手的缓存
        with self.data_lock:
            self.sensor_data_cache[hand] = data
            
            # 合并数据：右手15个 + 左手15个 = 30个
            merged_data = self.sensor_data_cache[0] + self.sensor_data_cache[1]
        
        # 发布合并后的传感器数据（30个数据）
        msg = UInt16MultiArray()
        msg.data = merged_data
        self.sensor_pub.publish(msg)
    
    def publish_mapping_data(self, mapping_data: dict):
        """
        发布映射数据（合并左右手数据）
        
        Args:
            mapping_data: 映射数据字典，包含 hand 和 mapping_data 字段
                         hand: 0=右手, 1=左手
                         mapping_data: 15个映射数据
        """
        hand = mapping_data['hand']
        data = mapping_data['mapping_data']
        
        # 更新对应手的缓存
        with self.data_lock:
            self.mapping_data_cache[hand] = data
            
            # 合并数据：右手15个 + 左手15个 = 30个
            merged_data = self.mapping_data_cache[0] + self.mapping_data_cache[1]
        
        # 发布合并后的映射数据（30个数据）
        msg = Float32MultiArray()
        msg.data = merged_data
        self.mapping_pub.publish(msg)
    
    def publish_status(self):
        """定期发布系统状态"""
        try:
            status = self.sdk.status()
            if status:
                # 可以发布状态信息（这里简化处理）
                pass
        except Exception as e:
            self.get_logger().debug(f'状态查询失败: {e}')
    
    def destroy_node(self):
        """销毁节点"""
        self.get_logger().info('正在关闭节点...')
        self.running = False
        
        if self.data_thread and self.data_thread.is_alive():
            self.data_thread.join(timeout=2.0)
        
        if self.sdk:
            try:
                # 先禁用数据推送
                try:
                    self.sdk.mapping_disable()
                    time.sleep(0.1)
                except Exception:
                    pass
                try:
                    self.sdk.sensor_disable()
                    time.sleep(0.1)
                except Exception:
                    pass
                try:
                    self.sdk.disable()
                    time.sleep(0.1)
                except Exception:
                    pass
                # 最后关闭串口
                self.sdk.close()
                # 等待串口完全关闭
                time.sleep(0.2)
            except Exception as e:
                self.get_logger().warn(f'关闭串口时出错: {e}')
        
        super().destroy_node()


def main(args=None):
    """主函数"""
    rclpy.init(args=args)
    node = None
    
    try:
        node = ExHandNode()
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

