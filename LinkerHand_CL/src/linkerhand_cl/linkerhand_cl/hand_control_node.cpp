/**
 * @file hand_control_node.cpp
 * @brief LinkerHand控制ROS2节点
 * 
 * 订阅EXHand发布的映射数据话题，控制灵巧手
 */

#include <rclcpp/rclcpp.hpp>
#include <rclcpp/qos.hpp>
#include <std_msgs/msg/float32_multi_array.hpp>
#include "linkerhand_cl/hand_control.hpp"
#include "linkerhand_cl/can_sender.hpp"
#include <memory>
#include <chrono>

using namespace std::chrono_literals;

namespace linkerhand_cl
{

/**
 * @brief LinkerHand控制节点类
 */
class HandControlNode : public rclcpp::Node
{
public:
    /**
     * @brief 构造函数
     */
    HandControlNode()
        : Node("hand_control_node")
        , hand_control_()
        , can_sender_(nullptr)
    {
        // 声明参数
        this->declare_parameter<std::string>("mapping_topic_right", "exhand/mapping_data_right");
        this->declare_parameter<std::string>("mapping_topic_left", "exhand/mapping_data_left");
        this->declare_parameter<int>("right_hand_id", static_cast<int>(HAND_ID_RIGHT));
        this->declare_parameter<int>("left_hand_id", static_cast<int>(HAND_ID_LEFT));
        this->declare_parameter<int>("protocol", static_cast<int>(HandProtocol::HAND_PROTO_L10));
        this->declare_parameter<bool>("enable_can", false);
        this->declare_parameter<std::string>("can_interface", "can0");
        this->declare_parameter<int>("can_bitrate", 1000000);  // CAN比特率（bps），默认1Mbps
        
        // 获取参数
        std::string mapping_topic_right = this->get_parameter("mapping_topic_right").as_string();
        std::string mapping_topic_left = this->get_parameter("mapping_topic_left").as_string();
        right_hand_id_ = static_cast<uint32_t>(this->get_parameter("right_hand_id").as_int());
        left_hand_id_ = static_cast<uint32_t>(this->get_parameter("left_hand_id").as_int());
        int protocol_id = this->get_parameter("protocol").as_int();
        bool enable_can = this->get_parameter("enable_can").as_bool();
        std::string can_interface = this->get_parameter("can_interface").as_string();
        uint32_t can_bitrate = static_cast<uint32_t>(this->get_parameter("can_bitrate").as_int());
        
        // 设置协议
        if (protocol_id >= 0 && protocol_id <= 2) {
            hand_control_.setProtocol(static_cast<HandProtocol>(protocol_id));
            RCLCPP_INFO(this->get_logger(), "协议设置为: %d", protocol_id);
        }
        
        // 初始化设备
        if (hand_control_.initDevice(right_hand_id_) == 0) {
            RCLCPP_INFO(this->get_logger(), "右手设备初始化成功: 0x%02X", right_hand_id_);
        }
        if (hand_control_.initDevice(left_hand_id_) == 0) {
            RCLCPP_INFO(this->get_logger(), "左手设备初始化成功: 0x%02X", left_hand_id_);
        }
        
        // 初始化CAN发送器（如果启用）
        if (enable_can) {
            can_sender_ = std::make_unique<CanSender>(can_interface, can_bitrate);
            if (can_sender_->isOpen()) {
                RCLCPP_INFO(this->get_logger(), "CAN发送已启用，接口: %s，比特率: %u bps", 
                           can_interface.c_str(), can_bitrate);
            } else {
                RCLCPP_ERROR(this->get_logger(), "CAN接口打开失败: %s，比特率: %u bps", 
                            can_interface.c_str(), can_bitrate);
                can_sender_.reset();
            }
        } else {
            RCLCPP_INFO(this->get_logger(), "CAN发送未启用（仅模拟模式）");
        }
        
        // 创建订阅者，使用BEST_EFFORT QoS以匹配发布者
        rclcpp::QoS qos_profile(10);
        qos_profile.reliability(rclcpp::ReliabilityPolicy::BestEffort);
        
        // 订阅右手映射数据话题
        mapping_sub_right_ = this->create_subscription<std_msgs::msg::Float32MultiArray>(
            mapping_topic_right,
            qos_profile,
            std::bind(&HandControlNode::rightHandMappingCallback, this, std::placeholders::_1)
        );
        
        // 订阅左手映射数据话题
        mapping_sub_left_ = this->create_subscription<std_msgs::msg::Float32MultiArray>(
            mapping_topic_left,
            qos_profile,
            std::bind(&HandControlNode::leftHandMappingCallback, this, std::placeholders::_1)
        );
        
        RCLCPP_INFO(this->get_logger(), 
                   "LinkerHand控制节点已启动，订阅话题: %s, %s", 
                   mapping_topic_right.c_str(), mapping_topic_left.c_str());
    }
    
    /**
     * @brief 析构函数
     */
    ~HandControlNode()
    {
    }

private:
    /**
     * @brief 右手映射数据回调函数
     * @param msg 映射数据消息（15个数据）
     */
    void rightHandMappingCallback(const std_msgs::msg::Float32MultiArray::SharedPtr msg)
    {
        /**
         * @brief 右手映射数据回调函数
         * 
         * 当收到一帧右手数据时，立即处理并发送右手CAN数据
         */
        
        // 获取映射数据
        const auto& mapping_data = msg->data;
        
        // 检查数据长度
        if (mapping_data.size() != 15) {
            RCLCPP_WARN(this->get_logger(), 
                       "收到异常长度的右手映射数据: %zu，期望15个数据", mapping_data.size());
            return;
        }
        
        // 将映射数据转换为手部控制命令并发送
        // 假设映射数据对应15个关节（每个手指3个关节：Yaw, Pitch, Tip）
        // 拇指: 0, 1, 2
        // 食指: 3, 4, 5
        // 中指: 6, 7, 8
        // 无名指: 9, 10, 11
        // 小指: 12, 13, 14
        
        // 控制右手
        setHandControlFromMapping(right_hand_id_, mapping_data, FingerIndex::FINGER_THUMB);
        sendHandControl(right_hand_id_, mapping_data);
        
        RCLCPP_DEBUG(this->get_logger(), 
                    "收到右手映射数据: [%.3f, %.3f, %.3f]...",
                    mapping_data[0], mapping_data[1], mapping_data[2]);
    }
    
    /**
     * @brief 左手映射数据回调函数
     * @param msg 映射数据消息（15个数据）
     */
    void leftHandMappingCallback(const std_msgs::msg::Float32MultiArray::SharedPtr msg)
    {
        /**
         * @brief 左手映射数据回调函数
         * 
         * 当收到一帧左手数据时，立即处理并发送左手CAN数据
         */
        
        // 获取映射数据
        const auto& mapping_data = msg->data;
        
        // 检查数据长度
        if (mapping_data.size() != 15) {
            RCLCPP_WARN(this->get_logger(), 
                       "收到异常长度的左手映射数据: %zu，期望15个数据", mapping_data.size());
            return;
        }
        
        // 将映射数据转换为手部控制命令并发送
        // 假设映射数据对应15个关节（每个手指3个关节：Yaw, Pitch, Tip）
        // 拇指: 0, 1, 2
        // 食指: 3, 4, 5
        // 中指: 6, 7, 8
        // 无名指: 9, 10, 11
        // 小指: 12, 13, 14
        
        // 控制左手
        setHandControlFromMapping(left_hand_id_, mapping_data, FingerIndex::FINGER_THUMB);
        sendHandControl(left_hand_id_, mapping_data);
        
        RCLCPP_DEBUG(this->get_logger(), 
                    "收到左手映射数据: [%.3f, %.3f, %.3f]...",
                    mapping_data[0], mapping_data[1], mapping_data[2]);
    }
    
    /**
     * @brief 从映射数据设置手部控制
     * @param device_id 设备ID
     * @param mapping_data 映射数据（15个值）
     * @param start_finger 起始手指索引
     */
    void setHandControlFromMapping(uint32_t device_id, 
                                    const std::vector<float>& mapping_data,
                                    FingerIndex /* start_finger */)
    {
        // 映射数据索引到手指和关节
        // 每个手指有3个关节：Yaw(0), Pitch(1), Tip(2)
        for (size_t finger_idx = 0; finger_idx < HAND_NUM_FINGERS; finger_idx++) {
            size_t base_idx = finger_idx * 3;
            if (base_idx + 2 >= mapping_data.size()) {
                break;
            }
            
            float yaw = mapping_data[base_idx];
            float pitch = mapping_data[base_idx + 1];
            float tip = mapping_data[base_idx + 2];
            
            // 设置手指参数
            hand_control_.setFingerYawEx(device_id, 
                                        static_cast<FingerIndex>(finger_idx), 
                                        yaw);
            hand_control_.setFingerPitchEx(device_id, 
                                          static_cast<FingerIndex>(finger_idx), 
                                          pitch);
            hand_control_.setFingerTipEx(device_id, 
                                        static_cast<FingerIndex>(finger_idx), 
                                        tip);
        }
    }
    
    void sendHandControl(uint32_t device_id, const std::vector<float>&)
    {
        /**
         * @brief 发送手部控制数据
         * 
         * 将当前的手部控制数据转换为CAN帧并发送
         */
        if (!can_sender_) {
            return;
        }
        
        // 转换并发送控制数据
        HandControlRequest request{};
        hand_control_.convertUserControlToSendData(device_id, request);
        
        // 不应用默认值，直接发送实际数据
        // 因为数据已经在setHandControlFromMapping中设置好了
        can_sender_->send(hand_control_.getProtocol(), device_id, request);
    }
    
    HandControl hand_control_;                    /* 手部控制对象 */
    std::unique_ptr<CanSender> can_sender_;       /* CAN发送器 */
    rclcpp::Subscription<std_msgs::msg::Float32MultiArray>::SharedPtr mapping_sub_right_;  /* 右手映射数据订阅者 */
    rclcpp::Subscription<std_msgs::msg::Float32MultiArray>::SharedPtr mapping_sub_left_;   /* 左手映射数据订阅者 */
    uint32_t right_hand_id_;                       /* 右手设备ID */
    uint32_t left_hand_id_;                        /* 左手设备ID */
};

}  // namespace linkerhand_cl

/**
 * @brief 主函数
 */
int main(int argc, char** argv)
{
    rclcpp::init(argc, argv);
    
    auto node = std::make_shared<linkerhand_cl::HandControlNode>();
    
    rclcpp::spin(node);
    
    rclcpp::shutdown();
    return 0;
}

