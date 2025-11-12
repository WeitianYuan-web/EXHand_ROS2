# LinkerHand_CL

LinkerHand控制功能包，用于订阅EXHand发布的映射数据话题来控制灵巧手。

## 功能说明

本功能包提供了一个ROS2节点 `linkerhand_control_node`，用于订阅 `exhand/mapping_data` 话题（映射数据话题）。

### 订阅的话题

- **话题名称**: `exhand/mapping_data` (可通过参数 `mapping_topic` 配置)
- **消息类型**: `std_msgs/Float32MultiArray`
- **数据格式**: 包含30个浮点数
  - 前15个数据：右手映射数据
  - 后15个数据：左手映射数据

## 构建和运行

### 构建功能包

```bash
cd /home/ywt/Ros2_WS/LinkerHand_CL
colcon build --packages-select linkerhand_cl
source install/setup.bash
```

### 运行节点

```bash
ros2 run linkerhand_cl linkerhand_control_node
//打印
ros2 run linkerhand_cl linkerhand_control_node --ros-args --log-level debug
```

### 使用自定义话题名称

```bash
ros2 run linkerhand_cl linkerhand_control_node --ros-args -p mapping_topic:=your_topic_name
```

## 节点参数

- `mapping_topic` (string, 默认: `exhand/mapping_data`): 要订阅的映射数据话题名称

## 当前状态

当前版本仅实现了话题订阅功能，具体的控制逻辑待后续实现。节点会接收映射数据并在回调函数中处理，但不会执行实际的灵巧手控制操作。

