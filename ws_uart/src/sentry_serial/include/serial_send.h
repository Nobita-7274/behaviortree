#ifndef SERIAL_SEND_H
#define SERIAL_SEND_H

// C++ 标准库
#include <iostream>
#include <string>
#include <vector>
#include <cmath>
#include <cstring>
#include <cstdint>
#include <functional>
#include <thread>
#include <mutex>
#include <atomic>

// ROS 2 相关库
#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <std_msgs/msg/float64.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/u_int8.hpp>

// 串口库
#include <serial/serial.h>

// ==========================================
// 协议常量
// ==========================================
// TX 发送帧常量 (NUC → MCU)
constexpr uint8_t FRAME_HEAD      = 0xAA;
constexpr uint8_t FRAME_TAIL      = 0xDD;
constexpr uint8_t FRAME_TYPE_TX   = 0x01;  // NUC → MCU
constexpr size_t  FRAME_LEN       = 15;

// RX 接收帧常量 (MCU → NUC)
constexpr uint8_t RX_FRAME_HEAD   = 0xBB;
constexpr uint8_t RX_FRAME_TAIL   = 0xDD;
constexpr size_t  RX_FRAME_LEN    = 9;     // 1(帧头) + 7(数据) + 1(帧尾)

// ==========================================
// 1. TX 发送帧 (NUC → MCU, 15 字节, 原有 Serial_Package)
// ==========================================
#pragma pack(push, 1)
union Serial_Package
{
    uint8_t buffer[FRAME_LEN];

    struct
    {
        uint8_t head;       // [0]  帧头 0xAA
        uint8_t frame_type; // [1]  帧类型 0x01
        uint8_t move_mode;  // [2]  运动模式 (0:stop, 1:fast, 2:slow)
        uint8_t vx_high;    // [3]  X轴速度 高字节
        uint8_t vx_low;     // [4]  X轴速度 低字节
        uint8_t vy_high;    // [5]  Y轴速度 高字节
        uint8_t vy_low;     // [6]  Y轴速度 低字节
        uint8_t theta_high; // [7]  角速度 高字节
        uint8_t theta_low;  // [8]  角速度 低字节
        uint8_t gone;       // [9]  到达标志
        uint8_t yaw_b_high; // [10] 堡垒 yaw 高字节
        uint8_t yaw_b_low;  // [11] 堡垒 yaw 低字节
        uint8_t buy_ctrl_h; // [12] 增益控制 高8位
        uint8_t buy_ctrl_l; // [13] 增益控制 低8位
        uint8_t tail;       // [14] 帧尾 0xDD
    } data;

    Serial_Package() {
        std::memset(buffer, 0, sizeof(buffer));
        data.head = FRAME_HEAD;
        data.frame_type = FRAME_TYPE_TX;
        data.move_mode = 1;
        data.tail = FRAME_TAIL;
    }

    // 浮点数压缩: float → 2 字节 (原有算法, 未修改)
    void setCompressedFloat(float val, uint8_t& high_ref, uint8_t& low_ref) {
        double integer_part;
        double fraction_part = std::modf(static_cast<double>(val), &integer_part);

        double int_abs = (std::abs(integer_part) > 63.0) ? 63.0 : std::abs(integer_part);
        uint8_t int_val = static_cast<uint8_t>(int_abs);

        if (val < 0) {
            high_ref = 0x40 + int_val;
        } else {
            high_ref = int_val;
        }

        double frac_abs = std::round(std::abs(fraction_part * 100.0));
        low_ref = static_cast<uint8_t>(frac_abs);
    }
};
#pragma pack(pop)

// ==========================================
// 2. RX 接收帧 (MCU → NUC, 9 字节)
// ==========================================
#pragma pack(push, 1)
struct Rx_Frame
{
    uint8_t head;            // [0] 帧头 0xBB
    uint8_t game_progress;   // [1] 比赛阶段
    uint8_t game_time_low;   // [2] 比赛时间 低字节
    uint8_t game_time_high;  // [3] 比赛时间 高字节
    uint8_t hp_low;          // [4] 机器人血量 低字节
    uint8_t hp_high;         // [5] 机器人血量 高字节
    uint8_t rfid_zx;         // [6] RFID 增效
    uint8_t rfid_bj;         // [7] RFID 补给
    uint8_t tail;            // [8] 帧尾 0xDD
};
#pragma pack(pop)

static_assert(sizeof(Serial_Package) == FRAME_LEN, "TX frame must be 15 bytes");
static_assert(sizeof(Rx_Frame)       == RX_FRAME_LEN, "RX frame must be 9 bytes");

// ==========================================
// 3. 辅助函数
// ==========================================

// 高低字节拼接为 uint16_t
inline uint16_t mergeU16(uint8_t high, uint8_t low)
{
    return (static_cast<uint16_t>(high) << 8) | static_cast<uint16_t>(low);
}

// ==========================================
// 4. ROS 2 节点类定义 (TX + RX)
// ==========================================
class Serial_Node : public rclcpp::Node
{
public:
    Serial_Node(const std::string& cli_port = "", float cli_scale = 1.0f)
    : Node("Serial_Node")
    {
        // ---- 参数声明 ----
        std::string cmd_vel_topic = this->declare_parameter<std::string>("cmd_vel_topic", "cmd_vel");
        std::string default_port = cli_port.empty() ? "/dev/ttyUSB1" : cli_port;
        std::string port_name = this->declare_parameter<std::string>("port_name", default_port);
        speed_scale_ = this->declare_parameter<float>("speed_scale", cli_scale);
        int baud_rate = this->declare_parameter<int>("baud_rate", 500000);

        RCLCPP_INFO(this->get_logger(), "Init Config -> Port: %s, Speed Scale: %.2f",
            port_name.c_str(), speed_scale_);

        // ---- 串口初始化 ----
        try {
            serial_port_.setPort(port_name);
            serial_port_.setBaudrate(baud_rate);
            serial::Timeout timeout = serial::Timeout::simpleTimeout(1000);
            serial_port_.setTimeout(timeout);
            serial_port_.open();
        } catch (serial::IOException& e) {
            RCLCPP_ERROR(this->get_logger(), "Unable to open port: %s", e.what());
        }

        if (serial_port_.isOpen()) {
            RCLCPP_INFO(this->get_logger(), "Serial Port Initialized Successfully.");
        }

        // ---- TX: 订阅 /cmd_vel ----
        sub_ = this->create_subscription<geometry_msgs::msg::Twist>(
            cmd_vel_topic, 10,
            std::bind(&Serial_Node::callback, this, std::placeholders::_1));

        // ---- TX: 订阅 /move_mode (行为树发布运动模式指令) ----
        auto move_mode_qos = rclcpp::QoS(1).reliable().transient_local();
        move_mode_sub_ = this->create_subscription<std_msgs::msg::UInt8>(
            "/move_mode", move_mode_qos,
            [this](const std_msgs::msg::UInt8::SharedPtr msg) {
                current_move_mode_.store(msg->data);
                RCLCPP_INFO(this->get_logger(), "[TX] move_mode updated to %u", msg->data);
            });

        // ---- RX: 创建发布者 ----
        gs_pub_      = this->create_publisher<std_msgs::msg::UInt8>("/referee/game_status", 10);
        time_pub_    = this->create_publisher<std_msgs::msg::Float64>("/referee/game_time", 10);
        hp_pub_      = this->create_publisher<std_msgs::msg::Float64>("/referee/hp", 10);
        rfid_zx_pub_ = this->create_publisher<std_msgs::msg::Bool>("/referee/rfid_zx", 10);
        rfid_bj_pub_ = this->create_publisher<std_msgs::msg::Bool>("/referee/rfid_bj", 10);

        // ---- RX: 启动接收线程 ----
        rx_running_.store(true);
        rx_thread_ = std::thread(&Serial_Node::rxThreadFunc, this);

        RCLCPP_INFO(this->get_logger(), "RX receive thread started.");

        // ---- 测试模式: 从终端输入 HP 值, 并默认发送比赛开始信号 ----
        test_mode_ = this->declare_parameter<bool>("test_mode", false);
        if (test_mode_) {
            // 默认发布 game_status=4 (比赛开始) 和 HP=400 (满血)
            std_msgs::msg::UInt8 gs_msg;
            gs_msg.data = 4;
            gs_pub_->publish(gs_msg);

            std_msgs::msg::Float64 hp_msg;
            hp_msg.data = 400.0;
            hp_pub_->publish(hp_msg);

            test_thread_ = std::thread(&Serial_Node::testInputFunc, this);
            RCLCPP_WARN(this->get_logger(),
                "[TEST] 测试模式已开启, 已发送 game_status=4, HP=400");
            RCLCPP_WARN(this->get_logger(),
                "[TEST] 在终端输入 HP 值 (0-400) 按回车发送, 输入 q 退出");
        }
    }

    ~Serial_Node()
    {
        // 通知线程退出
        rx_running_.store(false);
        if (rx_thread_.joinable()) {
            rx_thread_.join();
        }
        if (test_thread_.joinable()) {
            test_thread_.join();
        }

        if (serial_port_.isOpen()) {
            serial_port_.close();
        }
    }

private:
    serial::Serial serial_port_;
    float speed_scale_;

    // ========================= TX =========================
    rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr sub_;
    rclcpp::Subscription<std_msgs::msg::UInt8>::SharedPtr move_mode_sub_;
    std::atomic<uint8_t> current_move_mode_{1};  // 默认 1=正常, 0=小陀螺

    void callback(const geometry_msgs::msg::Twist::SharedPtr cmd_vel)
    {
        if (!serial_port_.isOpen()) return;

        Serial_Package pkg;

        float vx_scaled = cmd_vel->linear.x * speed_scale_;
        float vy_scaled = cmd_vel->linear.y * speed_scale_;
        float wz_scaled = cmd_vel->angular.z * speed_scale_;

        pkg.setCompressedFloat(vx_scaled, pkg.data.vx_high, pkg.data.vx_low);
        pkg.setCompressedFloat(vy_scaled, pkg.data.vy_high, pkg.data.vy_low);
        pkg.setCompressedFloat(wz_scaled, pkg.data.theta_high, pkg.data.theta_low);

        pkg.data.move_mode = current_move_mode_.load();
        pkg.data.gone = 0;
        pkg.setCompressedFloat(0.0f, pkg.data.yaw_b_high, pkg.data.yaw_b_low);

        uint16_t buy_control_val = 0;
        pkg.data.buy_ctrl_h = static_cast<uint8_t>(buy_control_val >> 8);
        pkg.data.buy_ctrl_l = static_cast<uint8_t>(buy_control_val & 0xFF);

        try {
            serial_port_.write(pkg.buffer, sizeof(pkg.buffer));

            RCLCPP_DEBUG(this->get_logger(),
                "Send [Scale:%.1f] -> Vx[raw:%.2f -> send:%.2f], Vy[raw:%.2f -> send:%.2f]",
                speed_scale_, cmd_vel->linear.x, vx_scaled, cmd_vel->linear.y, vy_scaled);

        } catch (serial::IOException& e) {
            RCLCPP_ERROR(this->get_logger(), "Serial write failed: %s", e.what());
        }
    }

    // ========================= RX =========================
    std::thread rx_thread_;
    std::atomic<bool> rx_running_{false};

    // ROS 2 发布者
    rclcpp::Publisher<std_msgs::msg::UInt8>::SharedPtr   gs_pub_;
    rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr time_pub_;
    rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr hp_pub_;
    rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr    rfid_zx_pub_;
    rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr    rfid_bj_pub_;

    /**
     * @brief RX 接收线程主函数
     *
     * 解包流程 (在独立线程中循环执行):
     *   1. 逐字节扫描, 寻找帧头 0xBB
     *   2. 找到帧头后, 读取剩余 8 字节凑满 9 字节帧
     *   3. 校验帧尾 0xDD → 失败则丢弃, 继续扫描
     *   4. 逐字段解析:
     *      - [1]   game_progress: 比赛阶段
     *      - [2-3] game_time:     小端拼接为 uint16
     *      - [4-5] hp:            小端拼接为 uint16
     *      - [6]   rfid_zx:       RFID 增效
     *      - [7]   rfid_bj:       RFID 补给
     *   5. 发布至 ROS 2 话题
     */
    void rxThreadFunc()
    {
        uint8_t buf[RX_FRAME_LEN];

        while (rx_running_.load())
        {
            // 串口未就绪时等待
            if (!serial_port_.isOpen()) {
                std::this_thread::sleep_for(std::chrono::milliseconds(100));
                continue;
            }

            try {
                // ---- 步骤 1: 逐字节扫描, 寻找帧头 0xBB ----
                if (serial_port_.available() == 0) {
                    std::this_thread::sleep_for(std::chrono::milliseconds(1));
                    continue;
                }

                uint8_t byte;
                serial_port_.read(&byte, 1);
                if (byte != RX_FRAME_HEAD) {
                    continue;  // 不是帧头, 丢弃继续扫描
                }
                buf[0] = byte;

                // ---- 步骤 2: 读取剩余 8 字节 ----
                size_t remaining = RX_FRAME_LEN - 1;
                size_t read_cnt = serial_port_.read(buf + 1, remaining);
                if (read_cnt != remaining) {
                    RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 2000,
                        "[RX] Incomplete frame: got %zu / %zu bytes", read_cnt, remaining);
                    continue;
                }

                // ---- 步骤 3: 校验帧尾 0xDD ----
                if (buf[RX_FRAME_LEN - 1] != RX_FRAME_TAIL) {
                    RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 2000,
                        "[RX] Tail mismatch: 0x%02X (expected 0xDD)", buf[RX_FRAME_LEN - 1]);
                    continue;
                }

                // ---- 步骤 4: 解析各字段 ----
                const auto* rx = reinterpret_cast<const Rx_Frame*>(buf);

                uint8_t  game_progress = rx->game_progress;                       // [1]
                uint16_t game_time = mergeU16(rx->game_time_high, rx->game_time_low); // [2-3] 小端
                uint16_t hp        = mergeU16(rx->hp_high, rx->hp_low);                // [4-5] 小端
                uint8_t  rfid_zx   = rx->rfid_zx;                                     // [6]
                uint8_t  rfid_bj   = rx->rfid_bj;                                     // [7]

                // ---- 步骤 5: 发布至 ROS 2 话题 ----
                // 测试模式下 game_status 和 HP 由测试线程控制, 跳过串口数据
                if (!test_mode_) {
                    std_msgs::msg::UInt8 gs_msg;
                    gs_msg.data = game_progress;
                    gs_pub_->publish(gs_msg);
                }

                std_msgs::msg::Float64 time_msg;
                time_msg.data = static_cast<double>(game_time);
                time_pub_->publish(time_msg);

                // 测试模式下 HP 由终端输入线程发布, 跳过串口 HP
                if (!test_mode_) {
                    std_msgs::msg::Float64 hp_msg;
                    hp_msg.data = static_cast<double>(hp);
                    hp_pub_->publish(hp_msg);
                }

                std_msgs::msg::Bool rfid_zx_msg;
                rfid_zx_msg.data = (rfid_zx != 0);
                rfid_zx_pub_->publish(rfid_zx_msg);

                std_msgs::msg::Bool rfid_bj_msg;
                rfid_bj_msg.data = (rfid_bj != 0);
                rfid_bj_pub_->publish(rfid_bj_msg);

                RCLCPP_DEBUG_THROTTLE(this->get_logger(), *this->get_clock(), 1000,
                    "[RX] progress=%u time=%u hp=%u rfid_zx=%u rfid_bj=%u",
                    game_progress, game_time, hp, rfid_zx, rfid_bj);

            } catch (serial::IOException& e) {
                RCLCPP_ERROR_THROTTLE(this->get_logger(), *this->get_clock(), 5000,
                    "[RX] Serial read error: %s", e.what());
                std::this_thread::sleep_for(std::chrono::milliseconds(100));
            }
        }

        RCLCPP_INFO(this->get_logger(), "[RX] Receive thread stopped.");
    }

    // ========================= TEST =========================
    bool test_mode_{false};
    std::thread test_thread_;

    /**
     * @brief 测试模式终端输入线程
     *
     * 从 stdin 读取 HP 值并发布到 /referee/hp, 用于调试行为树撤退逻辑.
     * 输入 q 或 Ctrl+D 退出.
     */
    void testInputFunc()
    {
        std::string line;
        while (rx_running_.load()) {
            std::cout << "[TEST] 输入 HP 值 > " << std::flush;
            if (!std::getline(std::cin, line)) {
                break;  // EOF (Ctrl+D)
            }
            if (line == "q" || line == "Q" || line == "quit") {
                RCLCPP_INFO(this->get_logger(), "[TEST] 退出测试输入");
                break;
            }
            try {
                double hp_val = std::stod(line);
                std_msgs::msg::Float64 hp_msg;
                hp_msg.data = hp_val;
                hp_pub_->publish(hp_msg);
                RCLCPP_INFO(this->get_logger(), "[TEST] 已发布 HP=%.0f", hp_val);
            } catch (const std::exception&) {
                std::cout << "[TEST] 无效输入, 请输入数字 (0-400) 或 q 退出" << std::endl;
            }
        }
    }
};

#endif // SERIAL_SEND_H
