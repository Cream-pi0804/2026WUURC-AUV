/**
 * @file fdilink_data_struct.h
 * @brief FDILink 通信协议数据结构定义
 * @author 奶油糖派
 * @date 2026
 *
 * 概述:
 * 本头文件定义了 FDILink AHRS/IMU/GNSS 组合导航传感器私有通信协议的所有数据结构。
 * 使用 C 语言风格的结构体 (struct) 和联合体 (union) 配合 #pragma pack(1) 实现
 * 紧凑的内存布局，确保与传感器串口发送的二进制数据帧精确对齐。
 *
 * 设计思想:
 * - **零拷贝解析**: 使用 union 联合体直接在串口接收缓冲区上叠加结构体视图，
 *   避免了逐字段 memcpy 的开销。例如: imu_frame_read 联合体既能通过 read_buf
 *   成员按字节读取，又能通过 frame 成员按字段访问。
 * - **紧凑对齐**: #pragma pack(1) 强制单字节对齐，消除编译器填充字节，
 *   保证结构体大小与协议规定的帧长度严格一致。
 * - **分层嵌套**: 帧 = 帧头 (fdilink_header) + 数据载荷 (union data) + 帧尾 (frame_end)，
 *   清晰反映了协议的层级结构。
 *
 * 内存布局示意 (以 IMU 帧为例, 共 64 字节):
 * ┌──────────────────────┬──────────────────────┬──────────┐
 * │  fdilink_header (7B) │  union data (56B)    │ frame_end│
 * │  header_start:  1B   │  gyroscope_x:   4B   │  0xFD    │
 * │  data_type:     1B   │  gyroscope_y:   4B   │  (1B)    │
 * │  data_size:     1B   │  ...                 │          │
 * │  serial_num:    1B   │  Timestamp:     8B   │          │
 * │  header_crc8:   1B   │                      │          │
 * │  header_crc16_h:1B   │                      │          │
 * │  header_crc16_l:1B   │                      │          │
 * └──────────────────────┴──────────────────────┴──────────┘
 */

#ifndef FDILINK_DATA_STRUCT_H_
#define FDILINK_DATA_STRUCT_H_

#include <iostream>

namespace FDILink{

// ==================== 协议帧头结构体 ====================

/**
 * @struct fdilink_header
 * @brief FDILink 协议通用帧头 (7 字节)
 *
 * 每一帧数据都以这个固定的 7 字节帧头开始，包含帧标识、数据类型、
 * 载荷长度、序列号和两级 CRC 校验码。
 *
 * 帧头字段说明:
 * | 偏移 | 字段            | 大小 | 说明                                    |
 * |------|-----------------|------|-----------------------------------------|
 * | 0    | header_start    | 1B   | 帧起始标识，固定为 0xFC                  |
 * | 1    | data_type       | 1B   | 数据类型 (0x40=IMU, 0x41=AHRS, ...)      |
 * | 2    | data_size       | 1B   | 数据载荷的字节长度                        |
 * | 3    | serial_num      | 1B   | 帧序列号 (0~255 循环，用于检测丢包)       |
 * | 4    | header_crc8     | 1B   | 帧头前 4 字节的 CRC8 校验值               |
 * | 5    | header_crc16_h  | 1B   | 数据载荷 CRC16 校验值的高 8 位            |
 * | 6    | header_crc16_l  | 1B   | 数据载荷 CRC16 校验值的低 8 位            |
 */
#pragma pack(1)
struct fdilink_header
{
    uint8_t  header_start;      ///< 帧头标识 (固定 0xFC)
    uint8_t  data_type;         ///< 数据类型 (详见 TYPE_xxx 宏定义)
    uint8_t  data_size;         ///< 数据载荷字节数
    uint8_t  serial_num;        ///< 帧序列号 (0~255 递增)
    uint8_t  header_crc8;       ///< 帧头 CRC8 校验码
    uint8_t  header_crc16_h;    ///< 数据载荷 CRC16 校验码 (高字节)
    uint8_t  header_crc16_l;    ///< 数据载荷 CRC16 校验码 (低字节)
};
#pragma pack()

// ==================== 传感器数据载荷结构体 ====================

/**
 * @struct IMUData_Packet_t
 * @brief IMU 惯性测量单元数据包 (56 字节)
 *
 * 包含陀螺仪、加速度计、磁力计的三轴原始数据，以及温度、气压和时间戳。
 *
 * 坐标系约定 (右手法则):
 * - X 轴: 前向 (Forward)
 * - Y 轴: 左向 (Left)
 * - Z 轴: 上向 (Up)
 *
 * @note 角速度单位为 rad/s，线加速度单位为 m/s²，
 *       磁力计单位为 mG (毫高斯)，温度单位为 ℃，
 *       气压单位为 Pa，时间戳单位为 μs。
 */
#pragma pack(1)
struct IMUData_Packet_t
{
    float gyroscope_x;          ///< 陀螺仪 X 轴角速度     (unit: rad/s)
    float gyroscope_y;          ///< 陀螺仪 Y 轴角速度     (unit: rad/s)
    float gyroscope_z;          ///< 陀螺仪 Z 轴角速度     (unit: rad/s)
    float accelerometer_x;      ///< 加速度计 X 轴线加速度  (unit: m/s²)
    float accelerometer_y;      ///< 加速度计 Y 轴线加速度  (unit: m/s²)
    float accelerometer_z;      ///< 加速度计 Z 轴线加速度  (unit: m/s²)
    float magnetometer_x;       ///< 磁力计 X 轴磁场强度    (unit: mG, 毫高斯)
    float magnetometer_y;       ///< 磁力计 Y 轴磁场强度    (unit: mG)
    float magnetometer_z;       ///< 磁力计 Z 轴磁场强度    (unit: mG)
    float imu_temperature;      ///< IMU 芯片温度           (unit: ℃)
    float Pressure;             ///< 气压计测量值           (unit: Pa, 帕斯卡)
    float pressure_temperature; ///< 气压计芯片温度          (unit: ℃)
    int64_t Timestamp;          ///< 传感器时间戳           (unit: μs, 微秒)
};
#pragma pack()

/**
 * @struct AHRSData_Packet_t
 * @brief AHRS 姿态航向参考数据包 (48 字节)
 *
 * 包含经过传感器内部融合算法解算后的姿态数据:
 * 欧拉角 (Roll/Pitch/Heading)、角速度、四元数。
 *
 * 欧拉角转序: Z-Y-X (Heading → Pitch → Roll)
 * - Roll:  绕 X 轴旋转 (横滚)
 * - Pitch: 绕 Y 轴旋转 (俯仰)
 * - Heading: 绕 Z 轴旋转 (航向/偏航)
 *
 * @note 所有角度单位均为 rad (弧度)，时间戳单位为 μs。
 *       四元数 q = Qw + Qx·i + Qy·j + Qz·k
 */
struct AHRSData_Packet_t
{
    float RollSpeed;       ///< 横滚角速度     (unit: rad/s)
    float PitchSpeed;      ///< 俯仰角速度     (unit: rad/s)
    float HeadingSpeed;    ///< 航向角速度     (unit: rad/s)
    float Roll;            ///< 横滚角         (unit: rad)
    float Pitch;           ///< 俯仰角         (unit: rad)
    float Heading;         ///< 航向角 (Yaw)   (unit: rad)
    float Qw;              ///< 四元数标量分量 w
    float Qx;              ///< 四元数矢量分量 x
    float Qy;              ///< 四元数矢量分量 y
    float Qz;              ///< 四元数矢量分量 z
    int64_t Timestamp;     ///< 传感器时间戳    (unit: μs, 微秒)
};

/**
 * @struct INSGPSData_Packet_t
 * @brief INS+GPS 组合导航数据包 (72 字节)
 *
 * 包含 GNSS/INS 融合后的绝对导航信息，采用 NED (North-East-Down) 坐标系。
 *
 * NED 坐标系约定:
 * - North (X): 正北方向
 * - East  (Y): 正东方向
 * - Down  (Z): 垂直向下
 *
 * 机体坐标系 (Body Frame):
 * - X: 前向
 * - Y: 右向
 * - Z: 下向
 */
#pragma pack(1)
struct INSGPSData_Packet_t
{
    float BodyVelocity_X;          ///< 机体 X 轴线速度      (unit: m/s)
    float BodyVelocity_Y;          ///< 机体 Y 轴线速度      (unit: m/s)
    float BodyVelocity_Z;          ///< 机体 Z 轴线速度      (unit: m/s)
    float BodyAcceleration_X;      ///< 机体 X 轴加速度      (unit: m/s²)
    float BodyAcceleration_Y;      ///< 机体 Y 轴加速度      (unit: m/s²)
    float BodyAcceleration_Z;      ///< 机体 Z 轴加速度      (unit: m/s²)
    float Location_North;          ///< NED 北向位置          (unit: m)
    float Location_East;           ///< NED 东向位置          (unit: m)
    float Location_Down;           ///< NED 地向位置          (unit: m)
    float Velocity_North;          ///< NED 北向速度          (unit: m/s)
    float Velocity_East;           ///< NED 东向速度          (unit: m/s)
    float Velocity_Down;           ///< NED 地向速度          (unit: m/s)
    float Acceleration_North;      ///< NED 北向加速度        (unit: m/s²)
    float Acceleration_East;       ///< NED 东向加速度        (unit: m/s²)
    float Acceleration_Down;       ///< NED 地向加速度        (unit: m/s²)
    float Pressure_Altitude;       ///< 气压高度              (unit: m)
    int64_t Timestamp;             ///< 传感器时间戳          (unit: μs)
};
#pragma pack()

/**
 * @struct Geodetic_Position_Packet_t
 * @brief 大地测量位置数据包 (40 字节)
 *
 * 包含 GNSS 接收机解算出的 WGS84 大地坐标 (经纬度 + 海拔)
 * 以及水平/垂直定位精度估计。
 *
 * 经纬度采用度 (degree) 为单位 (非弧度)。
 * 海拔高度以 WGS84 椭球面为参考面。
 */
#pragma pack(1)
struct Geodetic_Position_Packet_t
{
    double Latitude;       ///< 纬度     (unit: degree, WGS84)
    double Longitude;      ///< 经度     (unit: degree, WGS84)
    double Height;         ///< 椭球高度  (unit: m)
    float hAcc;           ///< 水平定位精度估计 (unit: m)
    float vAcc;           ///< 垂直定位精度估计 (unit: m)
};
#pragma pack()

// ==================== 完整数据帧结构体 (帧头 + 载荷 + 帧尾) ====================

// ==================== for IMU (共 64 字节) ====================
/**
 * @name IMU 数据帧 (TYPE_IMU = 0x40)
 * 帧大小: 7 (header) + 56 (data) + 1 (frame_end) = 64 字节
 * @{
 */
#pragma pack(1)

/**
 * @struct read_imu_struct
 * @brief IMU 帧的结构化视图 (用于按字段访问)
 */
struct read_imu_struct{
    fdilink_header     header;             ///< 7 字节帧头
    union data
    {
        IMUData_Packet_t   data_pack;      ///< 按传感器字段访问 (56 字节)
        uint8_t            data_buff[56];  ///< 按原始字节访问 (56 字节)
    }data;
    uint8_t            frame_end;          ///< 帧尾标识 (应为 0xFD)
};

/**
 * @struct read_imu_tmp
 * @brief IMU 帧的原始字节视图 (用于串口直接读取)
 * @details 分为 7 字节帧头 + 57 字节 (56 载荷 + 1 帧尾) 两部分读取
 */
struct read_imu_tmp{
    uint8_t frame_header[7];   ///< 帧头原始字节 (7 字节)
    uint8_t read_msg[57];      ///< 载荷 + 帧尾原始字节 (56 + 1 字节)
};

/**
 * @union imu_frame_read
 * @brief IMU 帧的联合体视图 (零拷贝解析的关键)
 *
 * 三种访问方式共享同一块 64 字节内存:
 * - frame:   按结构体字段访问 (类型安全，方便取值)
 * - read_buf: 按帧头 + 消息体分段访问 (方便分步读取)
 * - read_tmp: 按原始字节数组访问 (方便整体拷贝)
 */
union imu_frame_read{
    struct read_imu_struct frame;   ///< 结构化视图
    read_imu_tmp read_buf;          ///< 分段读取视图
    uint8_t read_tmp[64];           ///< 原始字节数组 (64 = 7 + 56 + 1)
};
#pragma pack()
/** @} */ // end of IMU frame

// ==================== for AHRS (共 56 字节) ====================
/**
 * @name AHRS 数据帧 (TYPE_AHRS = 0x41)
 * 帧大小: 7 (header) + 48 (data) + 1 (frame_end) = 56 字节
 * @{
 */
#pragma pack(1)

struct read_ahrs_struct{
    fdilink_header     header;             ///< 7 字节帧头
    union data
    {
        AHRSData_Packet_t  data_pack;      ///< 按传感器字段访问 (48 字节)
        uint8_t            data_buff[48];  ///< 按原始字节访问 (48 字节)
    }data;
    uint8_t            frame_end;          ///< 帧尾标识 (应为 0xFD)
};

struct read_ahrs_tmp{
    uint8_t frame_header[7];   ///< 帧头原始字节 (7 字节)
    uint8_t read_msg[49];      ///< 载荷 + 帧尾原始字节 (48 + 1 字节)
};

union ahrs_frame_read{
    struct read_ahrs_struct frame;   ///< 结构化视图
    read_ahrs_tmp read_buf;          ///< 分段读取视图
    uint8_t read_tmp[56];            ///< 原始字节数组 (56 = 7 + 48 + 1)
};
#pragma pack()
/** @} */ // end of AHRS frame

// ==================== for INSGPS (共 80 字节) ====================
/**
 * @name INSGPS 数据帧 (TYPE_INSGPS = 0x42)
 * 帧大小: 7 (header) + 72 (data) + 1 (frame_end) = 80 字节
 * @{
 */
#pragma pack(1)

struct read_insgps_struct{
    fdilink_header     header;               ///< 7 字节帧头
    union data
    {
        INSGPSData_Packet_t  data_pack;      ///< 按传感器字段访问 (72 字节)
        uint8_t              data_buff[72];  ///< 按原始字节访问 (72 字节)
    }data;
    uint8_t            frame_end;            ///< 帧尾标识 (应为 0xFD)
};

struct read_insgps_tmp{
    uint8_t frame_header[7];   ///< 帧头原始字节 (7 字节)
    uint8_t read_msg[73];      ///< 载荷 + 帧尾原始字节 (72 + 1 字节)
};

union insgps_frame_read{
    struct read_insgps_struct frame;   ///< 结构化视图
    read_insgps_tmp read_buf;          ///< 分段读取视图
    uint8_t read_tmp[80];              ///< 原始字节数组 (80 = 7 + 72 + 1)
};
#pragma pack()
/** @} */ // end of INSGPS frame

// ==================== for Geodetic_Position (共 40 字节) ====================
/**
 * @name 大地测量位置数据帧 (TYPE_GEODETIC_POS = 0x5c)
 * 帧大小: 7 (header) + 32 (data) + 1 (frame_end) = 40 字节
 * @{
 */
#pragma pack(1)

struct read_Geodetic_Position_struct{
    fdilink_header     header;                     ///< 7 字节帧头
    union data
    {
        Geodetic_Position_Packet_t  data_pack;      ///< 按传感器字段访问 (40 字节)
        uint8_t                     data_buff[32];  ///< 按原始字节访问 (32 字节)
    }data;
    uint8_t            frame_end;                  ///< 帧尾标识 (应为 0xFD)
};

struct read_Geodetic_Position_tmp{
    uint8_t frame_header[7];   ///< 帧头原始字节 (7 字节)
    uint8_t read_msg[33];      ///< 载荷 + 帧尾原始字节 (32 + 1 字节)
};

union Geodetic_Position_frame_read{
    struct read_Geodetic_Position_struct frame;   ///< 结构化视图
    read_Geodetic_Position_tmp read_buf;           ///< 分段读取视图
    uint8_t read_tmp[40];                          ///< 原始字节数组 (40 = 7 + 32 + 1)
};

#pragma pack()
/** @} */ // end of Geodetic_Position frame

} // namespace FDILink

#endif // FDILINK_DATA_STRUCT_H_
