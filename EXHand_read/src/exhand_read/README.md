# EXHand Read - 手部控制器 ROS2 功能包

这是一个用于手部控制器的 ROS2 功能包，提供串口通信 SDK 和 ROS2 节点，用于读取和发布手部控制器的传感器数据和映射数据。

## 功能特性

- ✅ 串口通信 SDK，支持完整的命令协议
- ✅ ROS2 节点，自动发布传感器数据和映射数据
- ✅ 可配置的参数（串口、波特率等）
- ✅ Launch 文件支持，方便启动

## 系统要求

- ROS2 (Humble/Iron/Jazzy)
- Python 3.8+
- pyserial 库

## 安装依赖

```bash
# 安装 Python 依赖
pip3 install pyserial

# 或者使用 apt (Ubuntu/Debian)
sudo apt install python3-serial
```

## 编译

```bash
cd /home/ywt/Ros2_WS/EXHand_read
colcon build --packages-select exhand_read
source install/setup.bash
```

## 使用方法

### 方法 1: 使用 Launch 文件（推荐）

```bash
# 使用默认参数启动
ros2 launch exhand_read exhand.launch.py

# 指定串口设备
ros2 launch exhand_read exhand.launch.py port:=/dev/ttyUSB0

# 指定所有参数
ros2 launch exhand_read exhand.launch.py \
    port:=/dev/ttyUSB0 \
    baudrate:=115200 \
    publish_rate:=20.0 \
    protocol:=0 \
    enable_can:=false \
    auto_enable:=true

# 使用 L10 协议并启用 CAN 控制
ros2 launch exhand_read exhand.launch.py \
    protocol:=1 \
    enable_can:=true
```

### 方法 2: 直接运行节点

```bash
# 使用默认参数
ros2 run exhand_read exhand_node

# 指定参数
ros2 run exhand_read exhand_node --ros-args \
    -p port:=/dev/ttyUSB0 \
    -p baudrate:=115200 \
    -p timeout:=1.0 \
    -p publish_rate:=20.0 \
    -p auto_enable:=true
```

## 节点参数

| 参数名 | 类型 | 默认值 | 说明 |
|--------|------|--------|------|
| `port` | string | `/dev/ttyUSB0` | 串口设备路径（Linux: `/dev/ttyUSB0`, Windows: `COM3`） |
| `baudrate` | int | `115200` | 串口波特率 |
| `timeout` | float | `1.0` | 串口超时时间（秒） |
| `publish_rate` | float | `20.0` | 数据发布频率（Hz） |
| `auto_enable` | bool | `true` | 是否自动启用数据帧模式和传感器/映射数据推送 |
| `protocol` | int | `0` | 协议类型（0=L20, 1=L10, 2=L21） |
| `enable_can` | bool | `false` | 是否启用CAN总线控制 |

## 发布的话题

| 话题名 | 消息类型 | 说明 |
|--------|----------|------|
| `/exhand/sensor_data` | `std_msgs/UInt16MultiArray` | 原始传感器数据（30个 uint16 值：右手15个 + 左手15个） |
| `/exhand/mapping_data` | `std_msgs/Float32MultiArray` | 映射后的数据（30个 float 值：右手15个 + 左手15个） |
| `/exhand/status` | `std_msgs/UInt8` | 系统状态信息 |

### 数据格式说明

传感器数据和映射数据都包含 **30 个值**，排列顺序为：
- **前 15 个值**：右手数据（索引 0-14）
- **后 15 个值**：左手数据（索引 15-29）

每只手的 15 个关节顺序为：
1. Thumb-Yaw（拇指偏摆）
2. Thumb-Pitch（拇指俯仰）
3. Thumb-Tip（拇指尖端）
4. Index-Yaw（食指偏摆）
5. Index-Pitch（食指俯仰）
6. Index-Tip（食指尖端）
7. Middle-Yaw（中指偏摆）
8. Middle-Pitch（中指俯仰）
9. Middle-Tip（中指尖端）
10. Ring-Yaw（无名指偏摆）
11. Ring-Pitch（无名指俯仰）
12. Ring-Tip（无名指尖端）
13. Little-Yaw（小指偏摆）
14. Little-Pitch（小指俯仰）
15. Little-Tip（小指尖端）

### 查看话题数据

```bash
# 查看传感器数据
ros2 topic echo /exhand/sensor_data

# 查看映射数据
ros2 topic echo /exhand/mapping_data

# 查看话题列表
ros2 topic list

# 查看话题信息
ros2 topic info /exhand/sensor_data
```

## 数据顺序说明

传感器数据和映射数据包含 15 个值，按以下顺序排列（用于理解数据含义）：

1. Thumb-Yaw (拇指-偏航)
2. Thumb-Pitch (拇指-俯仰)
3. Thumb-Tip (拇指-指尖)
4. Index-Yaw (食指-偏航)
5. Index-Pitch (食指-俯仰)
6. Index-Tip (食指-指尖)
7. Middle-Yaw (中指-偏航)
8. Middle-Pitch (中指-俯仰)
9. Middle-Tip (中指-指尖)
10. Ring-Yaw (无名指-偏航)
11. Ring-Pitch (无名指-俯仰)
12. Ring-Tip (无名指-指尖)
13. Little-Yaw (小指-偏航)
14. Little-Pitch (小指-俯仰)
15. Little-Tip (小指-指尖)

## SDK 使用示例

如果需要直接使用 SDK（不通过 ROS2 节点），可以参考以下代码：

```python
from exhand_read.uart_frame_command import UartFrameCommand

# 创建 SDK 实例
sdk = UartFrameCommand('/dev/ttyUSB0', baudrate=115200)

# 启用数据帧模式
sdk.enable()

# 启用传感器数据推送
sdk.sensor_enable()

# 启用映射数据推送
sdk.mapping_enable()

# 接收传感器数据
sensor_data = sdk.receive_sensor_data()
if sensor_data:
    print(f"手侧: {sensor_data['hand']}")
    print(f"传感器数据: {sensor_data['sensor_data']}")

# 接收映射数据
mapping_data = sdk.receive_mapping_data()
if mapping_data:
    print(f"映射数据: {mapping_data['mapping_data']}")

# 查询系统状态
status = sdk.status()
if status:
    print(f"状态: {status}")

# 关闭连接
sdk.close()
```

## 常见问题

### 1. 串口权限问题

如果遇到权限错误，需要将用户添加到 dialout 组：

```bash
sudo usermod -a -G dialout $USER
# 然后重新登录
```

### 2. 串口被占用

确保没有其他程序正在使用该串口。可以使用以下命令检查：

```bash
# Linux
lsof /dev/ttyUSB0

# 或者
sudo fuser /dev/ttyUSB0
```

### 3. 找不到串口设备

列出所有可用串口：

```bash
# Linux
ls /dev/ttyUSB* /dev/ttyACM*

# 或者使用 Python
python3 -c "import serial.tools.list_ports; [print(p.device) for p in serial.tools.list_ports.comports()]"
```

## 文件结构

```
exhand_read/
├── exhand_read/
│   ├── __init__.py
│   ├── uart_frame_command.py    # 串口通信 SDK
│   └── exhand_node.py            # ROS2 节点
├── launch/
│   └── exhand.launch.py          # Launch 文件
├── package.xml                    # 包配置文件
├── setup.py                       # Python 安装脚本
└── README.md                      # 本文档
```

## 许可证

TODO: License declaration

## 维护者

ywt <ywt@todo.todo>

