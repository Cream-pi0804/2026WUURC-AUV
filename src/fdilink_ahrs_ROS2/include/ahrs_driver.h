/**
 * @file ahrs_driver.h
 * @brief FDILink AHRS/IMU/GNSS 组合导航传感器 ROS 2 驱动节点头文件
 * @author 奶油糖派
 * @date 2026
 *
 * 概述：
 * 本驱动针对 FDILink 系列 AHRS (Attitude and Heading Reference System) 传感器，
 * 通过串口 (UART/USB) 接收传感器原始二进制数据帧，按照 FDILink 私有通信协议进行
 * 解析、CRC 校验、丢包检测，并将数据转换为 ROS 2 标准消息类型发布。
 *
 * 支持的传感器数据类型：
 * - TYPE_IMU (0x40):  惯性测量单元数据 — 三轴陀螺仪、加速度计、磁力计、温度、气压
 * - TYPE_AHRS (0x41): 姿态航向参考数据 — 欧拉角 (Roll/Pitch/Yaw)、四元数
 * - TYPE_INSGPS (0x48): 组合导航数据 — NED 位置/速度/加速度、机体速度
 * - TYPE_GEODETIC_POS (0x5c): 大地测量位置 — 经纬度、海拔高度
 *
 * 通信协议帧结构 (FDILink 私有协议):
 * ┌──────────┬──────────┬──────────┬──────────┬─────────┬───────────┬───────────┬──────────────┬──────────┐
 * │ 帧头     │ 数据类型 │ 数据长度 │ 序列号   │ CRC8    │ CRC16_H   │ CRC16_L   │ 数据载荷     │ 帧尾     │
 * │ 0xFC     │ 1 byte   │ 1 byte   │ 1 byte   │ 1 byte  │ 1 byte    │ 1 byte    │ N bytes      │ 0xFD     │
 * └──────────┴──────────┴──────────┴──────────┴─────────┴───────────┴───────────┴──────────────┴──────────┘
 *
 * 依赖项：
 * - serial: ROS 2 串口通信库 (http://wjwwood.io/serial/)
 * - Eigen3: 线性代数库，用于四元数旋转与坐标系变换
 * - tf2_ros: TF 坐标变换库
 * - sensor_msgs/geometry_msgs/nav_msgs: ROS 2 标准消息类型
 */

#ifndef BASE_DRIVER_H_
#define BASE_DRIVER_H_

// ==================== 标准库与系统头文件 ====================
#include <inttypes.h>    // 固定宽度整数类型 (uint8_t, uint16_t 等)
#include <memory>        // 智能指针 (std::shared_ptr)
#include <rclcpp/rclcpp.hpp>            // ROS 2 客户端库核心
#include <tf2_ros/transform_broadcaster.h>  // TF2 坐标变换广播器
#include <iostream>      // 标准输入输出流 (调试用)
#include <unistd.h>      // POSIX 系统调用 (usleep 等)
#include <serial/serial.h>  // ROS 串口通信库 http://wjwwood.io/serial/doc/1.1.0/index.html
#include <math.h>        // 数学函数 (sin, cos, atan2 等)
#include <fstream>       // 文件流 (日志记录)
#include <fdilink_data_struct.h>  // FDILink 通信协议数据结构定义

// ==================== ROS 2 消息类型头文件 ====================
#include <sensor_msgs/msg/imu.hpp>            // IMU 消息 (四元数、角速度、线加速度)
#include <sensor_msgs/msg/nav_sat_fix.hpp>    // GPS/GNSS 卫星定位消息
#include <geometry_msgs/msg/pose2_d.hpp>      // 2D 姿态消息 (x, y, theta)
#include <geometry_msgs/msg/twist.hpp>        // 速度消息 (线速度 + 角速度)
#include <nav_msgs/msg/odometry.hpp>          // 里程计消息 (位置 + 速度)

// ==================== ROS 2 工具与自定义模块 ====================
#include <string>
#include <ament_index_cpp/get_package_prefix.hpp>  // 获取功能包安装路径
#include <crc_table.h>     // CRC 查表法校验函数
#include <Eigen/Eigen>     // Eigen 线性代数库核心
#include <Eigen/Geometry>  // Eigen 几何模块 (四元数、旋转矩阵)
#include <Eigen/Core>      // Eigen 核心模块 (矩阵运算)

using namespace std;
using namespace Eigen;

namespace FDILink
{

// ==================== FDILink 通信协议常量定义 ====================

#define FRAME_HEAD 0xfc  ///< 数据帧起始标识字节 (Frame Header)
#define FRAME_END  0xfd  ///< 数据帧结束标识字节 (Frame End)

// ---- 传感器数据类型标识 ----
#define TYPE_IMU          0x40  ///< IMU 惯性测量单元数据包 (陀螺仪 + 加速度计 + 磁力计)
#define TYPE_AHRS         0x41  ///< AHRS 姿态航向参考数据包 (欧拉角 + 四元数)
#define TYPE_INSGPS       0x42  ///< INS+GPS 组合导航数据包 (NED 位置/速度)
#define TYPE_GEODETIC_POS 0x5c  ///< 大地测量坐标数据包 (经纬度 + 海拔)
#define TYPE_GROUND       0xf0  ///< 地面站/系统状态数据包 (无实际传感器数据，直接丢弃)

// ---- 各类型数据载荷长度 (不含帧头7字节和帧尾1字节) ----
#define IMU_LEN           0x38  ///< IMU 数据载荷长度: 56 字节
#define AHRS_LEN          0x30  ///< AHRS 数据载荷长度: 48 字节
#define INSGPS_LEN        0x48  ///< INSGPS 数据载荷长度: 72 字节 (实际协议为80字节含帧尾)
#define GEODETIC_POS_LEN  0x20  ///< 大地测量坐标数据载荷长度: 32 字节

// ---- 数学常量 ----
#define PI         3.141592653589793    ///< 圆周率 π
#define DEG_TO_RAD 0.017453292519943295 ///< 角度转弧度系数 (π/180)

/**
 * @class ahrsBringup
 * @brief FDILink AHRS 传感器 ROS 2 驱动主类
 *
 * 继承自 rclcpp::Node，实现以下核心功能：
 * - 通过串口接收 FDILink 传感器原始二进制数据流
 * - 使用状态机逐字节解析通信协议帧 (帧头识别 → 类型判断 → 长度校验 → CRC 校验 → 数据解包)
 * - 将解析出的传感器数据转换为 ROS 2 标准消息并发布到对应话题
 * - 统计并上报丢包率与 CRC 错误率，用于评估通信质量
 * - 通过 Eigen 库完成传感器坐标系到 ROS 标准 ENU 坐标系的变换
 */
class ahrsBringup : public rclcpp::Node
{
public:
    /**
     * @brief 构造函数
     * @details 完成节点初始化: 加载参数 → 创建发布者 → 打开串口 → 进入数据解析主循环
     * @note 构造函数内部调用 processLoop() 进入阻塞式死循环，
     *       因此 main() 中实例化本类后不需要再调用 rclcpp::spin()
     */
    ahrsBringup();

    /**
     * @brief 析构函数
     * @details 安全关闭串口连接，释放硬件资源
     */
    ~ahrsBringup();

    /**
     * @brief 数据处理主循环 (核心函数)
     * @details 使用状态机逻辑逐字节/逐块读取串口数据流，寻找帧头，校验 CRC，最终解包发布。
     *
     * 协议解析状态机流程:
     * 1. 寻找帧头 (0xFC)
     * 2. 读取并验证数据类型 (TYPE_IMU/AHRS/INSGPS/GEODETIC_POS)
     * 3. 验证数据载荷长度是否与类型匹配
     * 4. 读取序列号 (SN) 并检测丢包
     * 5. CRC8 校验帧头 + CRC16 校验数据载荷
     * 6. 验证帧尾 (0xFD)
     * 7. 构造 ROS 2 消息并发布
     *
     * @note 这是一个无限循环函数，只要 ROS 2 系统正常运行 (rclcpp::ok()) 就不会退出
     */
    void processLoop();

    /**
     * @brief CRC8 帧头校验 (已弃用，CRC8 校验直接在 processLoop 中内联完成)
     * @param len 待校验的数据长度
     * @return true 校验通过, false 校验失败
     */
    bool checkCS8(int len);

    /**
     * @brief CRC16 数据载荷校验 (已弃用，CRC16 校验直接在 processLoop 中内联完成)
     * @param len 待校验的数据长度
     * @return true 校验通过, false 校验失败
     */
    bool checkCS16(int len);

    /**
     * @brief 包序列号检测函数
     * @param type 传感器数据类型 (TYPE_IMU / TYPE_AHRS / TYPE_INSGPS / TYPE_GEODETIC_POS)
     * @details 通过对比期望序列号 (read_sn_ + 1) 与实际收到的序列号，
     *          计算因硬件卡顿、电磁干扰或串口缓冲区溢出导致的丢包数量。
     *          能够正确处理 8 位无符号整数溢出回绕的情况 (255 → 0)。
     */
    void checkSN(int type);

    /**
     * @brief 磁力计航向角解算辅助函数
     * @param roll   滚转角 (弧度制)
     * @param pitch  俯仰角 (弧度制)
     * @param magyaw [输出] 解算得到的磁航向角 (弧度制, 范围 0~2π)
     * @param magx   磁力计 X 轴原始值
     * @param magy   磁力计 Y 轴原始值
     * @param magz   磁力计 Z 轴原始值
     * @details 利用当前姿态角 (roll, pitch) 对磁力计原始数据进行倾斜补偿，
     *          消除载体倾斜对磁航向测量的影响，然后通过 atan2 计算水平面内的地磁航向角。
     *
     *          倾斜补偿公式:
     *          temp1 = magY * cos(roll) + magZ * sin(roll)
     *          temp2 = magX * cos(pitch) + magY * sin(pitch) * sin(roll) - magZ * sin(pitch) * cos(roll)
     *          yaw = atan2(-temp1, temp2)
     */
    void magCalculateYaw(double roll, double pitch, double &magyaw, double magx, double magy, double magz);

private:
    // ==================== 调试与状态变量 ====================
    bool if_debug_;          ///< 是否开启调试模式 (终端打印十六进制原始数据)

    // ---- 通信质量统计 ----
    int sn_lost_ = 0;        ///< 累计丢包计数
    int crc_error_ = 0;      ///< 累计 CRC 校验错误计数
    uint8_t read_sn_ = 0;    ///< 期望的下一个数据包序列号
    bool frist_sn_;          ///< 是否已收到第一包数据 (用于初始化序列号期望值)
    int device_type_ = 1;    ///< 设备坐标系类型 (0: 原始数据, 1: ENU 坐标系变换后数据)

    // ==================== 串口通信变量 ====================
    serial::Serial serial_;        ///< ROS 串口对象 (封装了 Linux 串口 API)
    std::string serial_port_;      ///< 串口设备路径 (如 /dev/ttyUSB0 或 /dev/fdilink_ahrs)
    int serial_baud_;              ///< 串口波特率 (默认 921600)
    int serial_timeout_;           ///< 串口读写超时时间 (毫秒)

    // ==================== 传感器数据帧存储 ====================
    // 使用 union 联合体实现内存复用: 既可以通过结构体字段访问，也可以通过字节数组访问
    FDILink::imu_frame_read  imu_frame_;              ///< IMU 数据帧缓冲区 (64 字节)
    FDILink::ahrs_frame_read ahrs_frame_;             ///< AHRS 数据帧缓冲区 (56 字节)
    FDILink::insgps_frame_read insgps_frame_;         ///< INSGPS 数据帧缓冲区 (80 字节)
    FDILink::Geodetic_Position_frame_read Geodetic_Position_frame_;  ///< 大地坐标数据帧缓冲区 (40 字节)

    // ==================== TF 坐标系 ID ====================
    std::string imu_frame_id_;       ///< IMU 数据的 TF 坐标系 ID (默认: gyro_link)
    std::string insgps_frame_id_;    ///< INSGPS 数据的 TF 坐标系 ID
    std::string latlon_frame_id_;    ///< 经纬度数据的 TF 坐标系 ID

    // ==================== ROS 2 话题名称 ====================
    std::string imu_topic = "/imu";                    ///< IMU 数据发布话题
    std::string mag_pose_2d_topic = "/mag_pose_2d";   ///< 磁航向 2D 姿态发布话题
    std::string latlon_topic = "latlon";               ///< 经纬度发布话题 (保留)
    std::string Euler_angles_topic = "/Euler_angles";   ///< 欧拉角发布话题
    std::string Magnetic_topic = "/Magnetic";           ///< 磁力计原始数据发布话题
    std::string gps_topic = "/gps/fix";                ///< GPS 定位数据发布话题
    std::string twist_topic = "/system_speed";          ///< 机体速度发布话题
    std::string NED_odom_topic = "/NED_odometry";      ///< NED 坐标系里程计发布话题

    // ==================== ROS 2 发布者 (Publisher) ====================
    rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr imu_pub_;                ///< IMU 数据发布者
    rclcpp::Publisher<geometry_msgs::msg::Pose2D>::SharedPtr mag_pose_pub_;     ///< 2D 磁航向发布者
    rclcpp::Publisher<sensor_msgs::msg::NavSatFix>::SharedPtr gps_pub_;         ///< GPS 定位发布者
    rclcpp::Publisher<geometry_msgs::msg::Vector3>::SharedPtr Euler_angles_pub_; ///< 欧拉角发布者
    rclcpp::Publisher<geometry_msgs::msg::Vector3>::SharedPtr Magnetic_pub_;    ///< 磁力计数据发布者
    rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr twist_pub_;         ///< 机体速度发布者
    rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr NED_odom_pub_;        ///< NED 里程计发布者

}; // class ahrsBringup

} // namespace FDILink

#endif // BASE_DRIVER_H_
