"""
手部控制器串口通信 SDK

提供与手部控制器进行串口通信的接口，支持命令发送和数据接收。
"""

import serial
import serial.tools.list_ports
import struct
import time
import sys
import platform
from typing import Optional, List, Dict

# 根据操作系统选择键盘输入模块
if platform.system() == 'Windows':
    import msvcrt
else:
    import select
    import tty
    import termios


class UartFrameCommand:
    """串口数据帧命令客户端类"""

    # 帧格式常量
    FRAME_HEADER = 0xAA
    FRAME_TAIL = 0x55
    MIN_FRAME_LEN = 5  # 最小帧长度：头1+类型1+长度1+校验1+尾1

    # 命令类型
    CMD_ENABLE = 0x01
    CMD_DISABLE = 0x02
    CMD_QUICK_START = 0x03
    CMD_QUICK_FINISH = 0x04
    CMD_ANCHOR_START = 0x05
    CMD_RECORD = 0x06
    CMD_APPLY = 0x07
    CMD_SAVE = 0x08
    CMD_LOAD = 0x09
    CMD_CLEAR = 0x0A
    CMD_STATUS = 0x0B
    CMD_RESET = 0x0C
    CMD_CAN_ENABLE = 0x0D
    CMD_CAN_DISABLE = 0x0E
    CMD_SENSOR_ENABLE = 0x0F
    CMD_SENSOR_DISABLE = 0x10
    CMD_MAPPING_ENABLE = 0x11
    CMD_MAPPING_DISABLE = 0x12
    CMD_SET_PROTOCOL = 0x13

    # 传感器数据通知类型
    CMD_SENSOR_DATA = 0x20
    CMD_MAPPING_DATA = 0x21  # 映射数据通知
    
    # 协议类型
    PROTOCOL_L20 = 0
    PROTOCOL_L10 = 1
    PROTOCOL_L21 = 2

    # 结果码
    RESULT_SUCCESS = 0x00
    RESULT_FAIL = 0x01
    RESULT_UNKNOWN_CMD = 0xFD
    RESULT_NOT_ENABLED = 0xFE
    RESULT_CHECKSUM_ERROR = 0xFF

    # 关节名称列表（15个关节）
    JOINT_NAMES = [
        "Thumb-Yaw",
        "Thumb-Pitch",
        "Thumb-Tip",
        "Index-Yaw",
        "Index-Pitch",
        "Index-Tip",
        "Middle-Yaw",
        "Middle-Pitch",
        "Middle-Tip",
        "Ring-Yaw",
        "Ring-Pitch",
        "Ring-Tip",
        "Little-Yaw",
        "Little-Pitch",
        "Little-Tip"
    ]

    def __init__(self, port: str, baudrate: int = 115200, timeout: float = 1.0):
        """
        初始化串口连接

        Args:
            port: 串口名称（如 'COM3' 或 '/dev/ttyUSB0'）
            baudrate: 波特率（默认115200）
            timeout: 超时时间（秒）
        
        Raises:
            serial.SerialException: 串口不存在或被占用
        """
        # 检测串口是否存在
        available_ports = [p.device for p in serial.tools.list_ports.comports()]
        if port not in available_ports:
            print(f"错误：串口 {port} 不存在！")
            print(f"可用串口列表：{', '.join(available_ports) if available_ports else '无'}")
            raise serial.SerialException(f"串口 {port} 不存在")
        
        # 尝试打开串口
        try:
            # 先尝试配置串口参数（Linux 特定）
            self.ser = serial.Serial()
            self.ser.port = port
            self.ser.baudrate = baudrate
            self.ser.timeout = timeout
            # 设置 DTR 和 RTS 为 False，可以帮助重置设备状态
            self.ser.dtr = False
            self.ser.rts = False
            # 打开串口
            self.ser.open()
            
            self.timeout = timeout
            
            # 等待串口稳定
            time.sleep(0.3)
            
            # 重置 DTR 和 RTS（触发设备复位）
            self.ser.dtr = True
            self.ser.rts = True
            # 等待设备复位完成（复位后设备应该处于初始状态）
            time.sleep(2.0)
            
            # 清空输入和输出缓冲区（清除复位过程中可能产生的数据）
            for _ in range(3):
                try:
                    self.ser.reset_input_buffer()
                    self.ser.reset_output_buffer()
                    time.sleep(0.05)
                except Exception:
                    pass
            
            # 持续清空缓冲区，直到稳定
            # 设备复位后可能会输出一些启动信息，需要清空这些数据
            stable_count = 0
            max_wait_time = 1.5  # 最多等待1.5秒
            start_wait = time.time()
            
            while time.time() - start_wait < max_wait_time:
                try:
                    waiting = self.ser.in_waiting
                    if waiting > 0:
                        # 有数据，读取并丢弃（可能是设备启动信息）
                        self.ser.read(waiting)
                        stable_count = 0  # 重置稳定计数
                        time.sleep(0.05)
                    else:
                        # 没有数据，增加稳定计数
                        stable_count += 1
                        if stable_count >= 5:  # 连续5次缓冲区为空才认为稳定
                            break
                        time.sleep(0.05)
                except Exception:
                    break
            
            # 最后一次清空缓冲区，确保完全清空
            try:
                self.ser.reset_input_buffer()
                self.ser.reset_output_buffer()
            except Exception:
                pass
            
            print(f"已连接到串口: {port} @ {baudrate}")
        except serial.SerialException as e:
            if "Access is denied" in str(e) or "Permission denied" in str(e):
                print(f"错误：串口 {port} 被占用！请关闭其他使用该串口的程序。")
            else:
                print(f"错误：无法打开串口 {port}: {e}")
            raise

    def calc_checksum(self, cmd_type: int, data_len: int, data: Optional[List[int]] = None) -> int:
        """
        计算校验和（补码累加和）

        Args:
            cmd_type: 命令类型
            data_len: 数据长度
            data: 数据列表（可选）

        Returns:
            校验和值（0-255）
        """
        sum_val = cmd_type + data_len
        if data:
            sum_val += sum(data)
        return (~sum_val + 1) & 0xFF

    def send_command(self, cmd_type: int, data: Optional[List[int]] = None,
                     wait_response: bool = True) -> Optional[Dict]:
        """
        发送命令帧并接收响应

        Args:
            cmd_type: 命令类型
            data: 数据列表（可选）
            wait_response: 是否等待响应（默认True）

        Returns:
            响应字典，包含 cmd_type, result, data 字段；如果失败返回None
        """
        if data is None:
            data = []
        data_len = len(data)

        # 构造帧
        frame = bytearray()
        frame.append(self.FRAME_HEADER)  # 帧头
        frame.append(cmd_type)  # 命令类型
        frame.append(data_len)  # 数据长度
        frame.extend(data)  # 数据内容

        # 计算校验和
        checksum = self.calc_checksum(cmd_type, data_len, data)
        frame.append(checksum)  # 校验和
        frame.append(self.FRAME_TAIL)  # 帧尾

        # 发送帧
        self.ser.write(frame)

        if wait_response:
            return self.receive_response()
        return None

    def receive_response(self, timeout: Optional[float] = None) -> Optional[Dict]:
        """
        接收响应帧

        Args:
            timeout: 超时时间（秒），None表示使用默认超时

        Returns:
            响应字典，包含 cmd_type, result, data 字段；如果失败返回None
        """
        if timeout is not None:
            self.ser.timeout = timeout
        else:
            self.ser.timeout = self.timeout

        buffer = bytearray()
        start_time = time.time()

        # 查找帧头
        while True:
            if time.time() - start_time > self.ser.timeout:
                # 超时是正常情况，静默返回
                return None

            byte = self.ser.read(1)
            if not byte:
                continue

            if byte[0] == self.FRAME_HEADER:
                buffer = bytearray([self.FRAME_HEADER])
                break

        # 先接收命令类型和数据长度（至少3个字节：头+类型+长度）
        while len(buffer) < 3:
            if time.time() - start_time > self.ser.timeout:
                # 超时是正常情况，静默返回
                return None

            byte = self.ser.read(1)
            if not byte:
                continue

            buffer.append(byte[0])

        # 解析数据长度
        cmd_type = buffer[1]
        data_len = buffer[2]

        # 计算完整帧长度：头1+类型1+长度1+数据N+校验1+尾1 = 5 + data_len
        expected_len = 5 + data_len

        # 接收完整帧直到帧尾
        while len(buffer) < expected_len:
            if time.time() - start_time > self.ser.timeout:
                # 超时是正常情况，静默返回
                return None

            byte = self.ser.read(1)
            if not byte:
                continue

            buffer.append(byte[0])

        # 验证帧尾
        if buffer[-1] != self.FRAME_TAIL:
            # 帧尾错误，静默返回
            return None

        # 验证帧长度
        if len(buffer) != expected_len:
            # 帧长度不匹配，静默返回
            return None

        # 提取数据和校验和
        data_start = 3
        data_end = 3 + data_len
        response_data = list(buffer[data_start:data_end])
        checksum = buffer[data_end]

        # 验证校验和
        calc_checksum = self.calc_checksum(cmd_type, data_len, response_data)
        if checksum != calc_checksum:
            # 校验和错误，静默返回
            return None

        # 解析响应数据
        result = response_data[0] if len(response_data) > 0 else 0x00
        extra_data = response_data[1:] if len(response_data) > 1 else []

        return {
            'cmd_type': cmd_type,
            'result': result,
            'data': extra_data
        }

    def receive_sensor_data(self, timeout: Optional[float] = None) -> Optional[Dict]:
        """
        接收传感器数据帧（通知类型，命令类型0x20）

        Args:
            timeout: 超时时间（秒）

        Returns:
            传感器数据字典，包含 hand, sensor_data 字段；如果失败返回None
        """
        if timeout is not None:
            original_timeout = self.ser.timeout
            self.ser.timeout = timeout
        else:
            original_timeout = self.ser.timeout
            self.ser.timeout = self.timeout

        try:
            # 传感器数据帧固定长度：头1+类型1+长度1+手侧1+数据30+校验1+尾1=36
            expected_len = 36
            
            # 查找有效帧（可能需要跳过无效数据）
            max_attempts = 10  # 最多尝试10次找到有效帧
            start_time = time.time()
            
            for attempt in range(max_attempts):
                # 查找帧头
                while True:
                    if time.time() - start_time > self.ser.timeout:
                        return None
                    
                    byte = self.ser.read(1)
                    if not byte:
                        # Linux 上可能立即返回空，需要短暂等待
                        time.sleep(0.001)
                        continue
                    
                    if byte[0] == self.FRAME_HEADER:
                        buffer = bytearray([self.FRAME_HEADER])
                        break
                
                # 先读取命令类型和数据长度（2字节）
                header_bytes = self.ser.read(2)
                if len(header_bytes) < 2:
                    # 数据不完整，继续查找下一个帧头
                    continue
                
                buffer.extend(header_bytes)
                cmd_type = buffer[1]
                data_len = buffer[2]
                
                # 检查命令类型，如果不是传感器数据，跳过整个帧
                if cmd_type != self.CMD_SENSOR_DATA:
                    # 计算需要跳过的字节数：数据+校验+尾 = data_len + 2
                    skip_bytes = data_len + 2
                    self.ser.read(skip_bytes)  # 读取并丢弃
                    continue
                
                # 是传感器数据帧，读取剩余字节
                remaining_len = expected_len - 3  # 已读取3字节（头+类型+长度）
                remaining = self.ser.read(remaining_len)
                if len(remaining) < remaining_len:
                    # 数据不完整，继续查找下一个帧头
                    continue
                
                buffer.extend(remaining)
                
                # 验证帧长度
                if len(buffer) != expected_len:
                    continue
                
                # 验证帧尾
                if buffer[-1] != self.FRAME_TAIL:
                    continue
                
                # 验证数据长度
                data_len = buffer[2]
                if data_len != 31:  # 手侧1字节 + 传感器数据30字节
                    continue
                
                # 解析手侧
                hand = buffer[3]
                
                # 解析传感器数据（15个uint16，小端序）
                sensor_data = []
                for i in range(15):
                    idx = 4 + i * 2
                    if idx + 1 >= len(buffer):
                        break
                    value = buffer[idx] | (buffer[idx + 1] << 8)
                    sensor_data.append(value)
                
                if len(sensor_data) != 15:
                    continue
                
                # 验证校验和
                data_start = 3
                data_end = 3 + data_len
                frame_data = list(buffer[data_start:data_end])
                checksum = buffer[data_end]
                calc_checksum = self.calc_checksum(cmd_type, data_len, frame_data)
                if checksum != calc_checksum:
                    # 校验和错误，继续查找下一个帧
                    continue
                
                # 所有验证通过，返回有效数据
                return {
                    'hand': hand,  # 0=右手, 1=左手
                    'sensor_data': sensor_data
                }
            
            # 尝试多次后仍未找到有效帧
            return None
        finally:
            # 恢复原始超时设置
            self.ser.timeout = original_timeout

    def receive_mapping_data(self, timeout: Optional[float] = None) -> Optional[Dict]:
        """
        接收映射数据帧（通知类型，命令类型0x21）

        Args:
            timeout: 超时时间（秒），0.0 表示非阻塞

        Returns:
            映射数据字典，包含 hand, mapping_data 字段；如果失败返回None
        """
        if timeout is not None:
            original_timeout = self.ser.timeout
            self.ser.timeout = timeout if timeout > 0 else 0.0
        else:
            original_timeout = self.ser.timeout
            self.ser.timeout = self.timeout

        try:
            # 映射数据帧固定长度：头1+类型1+长度1+数据61+校验1+尾1=66
            expected_len = 66
            
            # 非阻塞模式：检查是否有数据可读
            if timeout == 0.0:
                if self.ser.in_waiting == 0:
                    return None
                # 设置一个很短的超时
                self.ser.timeout = 0.01
                max_attempts = 3  # 非阻塞模式只尝试几次
            else:
                max_attempts = 10  # 阻塞模式可以多尝试几次
            
            # 查找有效帧（可能需要跳过无效数据）
            start_time = time.time()
            
            for attempt in range(max_attempts):
                # 查找帧头
                frame_start_time = time.time()
                while True:
                    if timeout == 0.0 and time.time() - frame_start_time > 0.01:
                        return None
                    elif timeout > 0.0 and time.time() - start_time > self.ser.timeout:
                        return None
                    
                    byte = self.ser.read(1)
                    if not byte:
                        # Linux 上可能立即返回空，需要短暂等待
                        if timeout == 0.0:
                            return None
                        time.sleep(0.001)
                        continue
                    
                    if byte[0] == self.FRAME_HEADER:
                        buffer = bytearray([self.FRAME_HEADER])
                        break
                
                # 先读取命令类型和数据长度（2字节）
                header_bytes = self.ser.read(2)
                if len(header_bytes) < 2:
                    # 数据不完整，继续查找下一个帧头
                    continue
                
                buffer.extend(header_bytes)
                cmd_type = buffer[1]
                data_len = buffer[2]
                
                # 检查命令类型，如果不是映射数据，跳过整个帧
                if cmd_type != self.CMD_MAPPING_DATA:
                    # 计算需要跳过的字节数：数据+校验+尾 = data_len + 2
                    skip_bytes = data_len + 2
                    self.ser.read(skip_bytes)  # 读取并丢弃
                    continue
                
                # 是映射数据帧，读取剩余字节
                remaining_len = expected_len - 3  # 已读取3字节（头+类型+长度）
                remaining = self.ser.read(remaining_len)
                if len(remaining) < remaining_len:
                    # 数据不完整，继续查找下一个帧头
                    continue
                
                buffer.extend(remaining)
                
                # 验证帧长度
                if len(buffer) != expected_len:
                    continue
                
                # 验证帧尾
                if buffer[-1] != self.FRAME_TAIL:
                    continue
                
                # 验证数据长度
                data_len = buffer[2]
                if data_len != 0x3D:  # 61字节
                    continue
                
                # 解析手侧
                hand = buffer[3]
                
                # 解析映射数据（15个float，IEEE 754单精度，小端序）
                mapping_data = []
                for i in range(15):
                    idx = 4 + i * 4  # 手侧1字节 + 每个float 4字节
                    if idx + 4 > len(buffer):
                        break
                    float_bytes = buffer[idx:idx + 4]
                    value = struct.unpack('<f', float_bytes)[0]  # '<f' 表示小端序单精度浮点数
                    mapping_data.append(value)
                
                if len(mapping_data) != 15:
                    continue
                
                # 验证校验和
                data_start = 3
                data_end = 3 + data_len
                frame_data = list(buffer[data_start:data_end])
                checksum = buffer[data_end]
                calc_checksum = self.calc_checksum(cmd_type, data_len, frame_data)
                if checksum != calc_checksum:
                    # 校验和错误，继续查找下一个帧
                    continue
                
                # 所有验证通过，返回有效数据
                return {
                    'hand': hand,  # 0=右手, 1=左手
                    'mapping_data': mapping_data  # 15个float值
                }
            
            # 尝试多次后仍未找到有效帧
            return None
        finally:
            # 恢复原始超时设置
            self.ser.timeout = original_timeout

    # 系统控制命令
    def enable(self) -> Optional[Dict]:
        """
        启用数据帧模式
        发送字符串命令 "frame_enable\n"
        """
        command_str = "frame_enable\n"
        self.ser.write(command_str.encode('utf-8'))
        # 字符串命令可能不需要帧格式响应，返回成功标志
        return {'cmd_type': 0, 'result': self.RESULT_SUCCESS, 'data': []}

    def disable(self) -> Optional[Dict]:
        """禁用数据帧模式"""
        return self.send_command(self.CMD_DISABLE)

    # 校准命令
    def quick_start(self) -> Optional[Dict]:
        """开始快速校准"""
        return self.send_command(self.CMD_QUICK_START)

    def quick_finish(self) -> Optional[Dict]:
        """完成快速校准"""
        return self.send_command(self.CMD_QUICK_FINISH)

    def anchor_start(self, hand: int, fingers: List[int]) -> Optional[Dict]:
        """
        开始锚定点标定

        Args:
            hand: 手侧（0=右手, 1=左手）
            fingers: 手指列表（1=食指, 2=中指, 3=无名指, 4=小指）
        """
        data = [hand, len(fingers)] + fingers
        return self.send_command(self.CMD_ANCHOR_START, data)

    def record(self) -> Optional[Dict]:
        """记录锚定点"""
        return self.send_command(self.CMD_RECORD)

    def apply(self) -> Optional[Dict]:
        """应用锚定点"""
        return self.send_command(self.CMD_APPLY)

    def save(self) -> Optional[Dict]:
        """保存校准数据到NVS"""
        return self.send_command(self.CMD_SAVE)

    def load(self) -> Optional[Dict]:
        """从NVS加载校准数据"""
        return self.send_command(self.CMD_LOAD)

    def clear(self) -> Optional[Dict]:
        """清除NVS中的校准数据"""
        return self.send_command(self.CMD_CLEAR)

    def reset(self) -> Optional[Dict]:
        """重置所有校准状态"""
        return self.send_command(self.CMD_RESET)

    # 查询命令
    def status(self) -> Optional[Dict]:
        """
        查询系统状态

        Returns:
            状态字典，包含：
            - quick_state: 快速校准状态（0=空闲, 1=进行中, 2=完成）
            - anchor_state: 锚定点标定状态（0=空闲, 1=等待传感器, 2=等待机械手, 3=完成）
            - frame_enabled: 数据帧模式状态（0=关闭, 1=开启）
            - sensor_print: 传感器打印状态（0=关闭, 1=开启）
            - can_enabled: CAN控制状态（0=关闭, 1=开启）
            - sensor_send: 传感器数据发送状态（0=关闭, 1=开启）
        """
        resp = self.send_command(self.CMD_STATUS)
        if resp and resp['result'] == self.RESULT_SUCCESS and len(resp['data']) >= 6:
            return {
                'quick_state': resp['data'][0],
                'anchor_state': resp['data'][1],
                'frame_enabled': resp['data'][2],
                'sensor_print': resp['data'][3],
                'can_enabled': resp['data'][4],
                'sensor_send': resp['data'][5]
            }
        return None

    # 控制命令
    def can_enable(self) -> Optional[Dict]:
        """启用CAN总线控制"""
        return self.send_command(self.CMD_CAN_ENABLE)

    def can_disable(self) -> Optional[Dict]:
        """禁用CAN总线控制"""
        return self.send_command(self.CMD_CAN_DISABLE)

    def sensor_enable(self) -> Optional[Dict]:
        """启用传感器数据推送（20Hz）"""
        return self.send_command(self.CMD_SENSOR_ENABLE)

    def sensor_disable(self) -> Optional[Dict]:
        """禁用传感器数据推送"""
        return self.send_command(self.CMD_SENSOR_DISABLE)

    def mapping_enable(self) -> Optional[Dict]:
        """启用映射数据推送"""
        return self.send_command(self.CMD_MAPPING_ENABLE)

    def mapping_disable(self) -> Optional[Dict]:
        """禁用映射数据推送"""
        return self.send_command(self.CMD_MAPPING_DISABLE)
    
    def set_protocol(self, protocol_id: int) -> Optional[Dict]:
        """
        设置协议类型
        
        Args:
            protocol_id: 协议ID（0=L20, 1=L10, 2=L21）
        
        Returns:
            响应字典，包含 cmd_type, result, data 字段；如果失败返回None
        """
        if protocol_id not in [self.PROTOCOL_L20, self.PROTOCOL_L10, self.PROTOCOL_L21]:
            raise ValueError(f"无效的协议ID: {protocol_id}，有效值为 0(L20), 1(L10), 2(L21)")
        return self.send_command(self.CMD_SET_PROTOCOL, [protocol_id])

    def close(self):
        """关闭串口连接"""
        if self.ser.is_open:
            try:
                # 先尝试禁用所有数据推送
                try:
                    self.send_command(self.CMD_MAPPING_DISABLE, wait_response=False)
                    time.sleep(0.05)
                    self.send_command(self.CMD_SENSOR_DISABLE, wait_response=False)
                    time.sleep(0.05)
                    self.send_command(self.CMD_DISABLE, wait_response=False)
                    time.sleep(0.1)
                except Exception:
                    pass
                
                # 清空输入和输出缓冲区
                try:
                    self.ser.reset_input_buffer()
                    self.ser.reset_output_buffer()
                except Exception:
                    pass
                
                # 等待一小段时间确保缓冲区清空
                time.sleep(0.2)
                
                # 再次清空缓冲区
                try:
                    self.ser.reset_input_buffer()
                    self.ser.reset_output_buffer()
                except Exception:
                    pass
                
                # 重置 DTR 和 RTS，帮助释放资源
                try:
                    self.ser.dtr = False
                    self.ser.rts = False
                except Exception:
                    pass
                
                # 等待更长时间确保设备状态稳定
                time.sleep(0.3)
                
            except Exception as e:
                # 忽略关闭过程中的错误，但打印警告
                print(f"关闭串口时出现警告: {e}")
            finally:
                try:
                    self.ser.close()
                    # 等待串口完全释放（Linux 系统重要）
                    time.sleep(0.5)
                    print("串口已关闭")
                except Exception as e:
                    print(f"关闭串口失败: {e}")

