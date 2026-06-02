/**
 * @file imu_tf.cpp
 * @brief IMU 数据到 TF 坐标变换广播节点
 * @author 奶油糖派
 * @date 2026
 *
 * 核心功能：
 * 1. 订阅 IMU 话题 (/imu)，获取传感器发布的四元数姿态数据。
 * 2. 将四元数姿态封装成 TransformStamped 消息，通过 tf2_ros::TransformBroadcaster 广播。
 * 3. 建立 "world" (父坐标系) 到 "imu" (子坐标系) 的静态平移 + 动态旋转 TF 变换。
 * 4. 支持通过 ROS 2 参数动态配置 IMU 话题名、坐标系 ID 以及平移偏移量。
 *
 * 应用场景：
 * - 在机器人系统中，将 IMU 传感器的姿态信息发布为 TF 树中的动态变换，
 *   使其他节点 (如 robot_localization EKF、导航堆栈) 能够通过 TF 获取 IMU 姿态。
 * - 配合 FDILink AHRS 驱动节点使用，实现传感器数据的可视化与融合。
 *
 * 参考文档：
 * - ROS 2 TF2 教程: https://docs.ros.org/en/rolling/Tutorials/Intermediate/Tf2/Tf2-Main.html
 * - ROS Wiki (ROS 1 版本): http://wiki.ros.org/tf/Tutorials/Writing%20a%20tf%20broadcaster%20%28C%2B%2B%29
 */

#include <memory>
#include <inttypes.h>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <tf2_ros/transform_broadcaster.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.h>
#include <tf2/LinearMath/Transform.h>
#include <tf2/LinearMath/Quaternion.h>
#include <string>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <rclcpp/time.hpp>

using std::placeholders::_1;
using namespace std;

/* 参考ROS wiki
 * http://wiki.ros.org/tf/Tutorials/Writing%20a%20tf%20broadcaster%20%28C%2B%2B%29
 * ROS 2 版本的实现参考上述链接中的 ROS 1 教程，主要区别在于：
 * - ROS 2 使用 tf2_ros::TransformBroadcaster 替代 tf::TransformBroadcaster
 * - 消息类型从 tf::StampedTransform 变为 geometry_msgs::msg::TransformStamped
 * - 使用 rclcpp::Node::now() 获取时间戳，替代 ros::Time::now()
 */

// ==================== 全局变量定义 ====================

// IMU 传感器在机器人本体上的安装位置偏移量 (单位: 米)
// 当 IMU 不安装在机器人的几何中心时，通过这三轴平移量描述其空间位置
int position_x ;  ///< IMU 安装位置 X 方向偏移 (前向为正)
int position_y ;  ///< IMU 安装位置 Y 方向偏移 (左向为正)
int position_z ;  ///< IMU 安装位置 Z 方向偏移 (上向为正)

// ROS 2 话题与坐标系名称
std::string imu_topic;       ///< 订阅的 IMU 话题名称 (默认: /imu)
std::string imu_frame_id;    ///< IMU 传感器自身的 TF 坐标系 ID (默认: imu)
std::string world_frame_id;  ///< 世界参考坐标系的 TF ID (默认: world)

// 全局 TF 广播器共享指针 (声明为 static，确保整个进程共享同一个广播器实例)
static std::shared_ptr<tf2_ros::TransformBroadcaster> br;

// 全局 ROS 2 节点共享指针 (保留用于可能的全局函数调用)
rclcpp::Node::SharedPtr nh_=nullptr;

/**
 * @class imu_data_to_tf
 * @brief IMU 数据转 TF 广播节点类
 *
 * 继承自 rclcpp::Node，负责：
 * - 从参数服务器加载配置 (话题名、坐标系 ID、安装位置偏移)
 * - 订阅 IMU 话题，在回调中将四元数姿态封装为 TF 变换并广播
 * - 创建 TransformBroadcaster 实例用于发布 /tf 话题
 */
class imu_data_to_tf : public rclcpp::Node
{
    public:
        /**
         * @brief 构造函数：完成 ROS 2 节点的初始化工作
         *
         * 初始化流程：
         * 1. 声明并获取 ROS 2 参数 (world_frame_id, imu_frame_id, imu_topic, position_x/y/z)
         * 2. 创建 tf2_ros::TransformBroadcaster 实例
         * 3. 创建 sensor_msgs::msg::Imu 话题的订阅者，绑定回调函数 ImuCallback
         */
        imu_data_to_tf():Node("imu_data_to_tf")
        {

            // ==================== 1. 声明并获取 ROS 2 参数 ====================
            // 以下为 ROS 1 (roscpp) 时代的参数获取方式，现已被注释保留供参考
            // node.param("/imu_tf/imu_topic", imu_topic, std::string("/imu"));
            // node.param("/imu_tf/position_x", position_x, 0);
            // node.param("/imu_tf/position_y", position_y, 0);
            // node.param("/imu_tf/position_z", position_z, 0);

            // 世界参考坐标系 ID (父坐标系)，通常为 "world" 或 "odom"
            this->declare_parameter<std::string>("world_frame_id","/world");
            this->get_parameter("world_frame_id",  world_frame_id);

            // IMU 传感器坐标系 ID (子坐标系)，通常为 "imu" 或 "gyro_link"
            this->declare_parameter<std::string>("imu_frame_id","/imu");
            this->get_parameter("imu_frame_id",  imu_frame_id);

            // 订阅的 IMU 话题名称
            this->declare_parameter<std::string>("imu_topic","/imu");
            this->get_parameter("imu_topic",  imu_topic);

            // IMU 安装位置在 X/Y/Z 轴上的平移偏移量 (单位: 米)
            this->declare_parameter<std::int16_t>("position_x",1);
            this->get_parameter("position_x",   position_x);

            this->declare_parameter<std::int16_t>("position_y",1);
            this->get_parameter("position_y", position_y);

            this->declare_parameter<std::int16_t>("position_z",1);
            this->get_parameter("position_z", position_z);

            // ==================== 2. 创建 TF 广播器 ====================
            // TransformBroadcaster 负责将 TransformStamped 消息发布到 /tf 话题
            // 其他节点 (如 robot_state_publisher, EKF) 通过监听 /tf 话题获取坐标变换
            br = std::make_shared<tf2_ros::TransformBroadcaster>(this);

            // ==================== 3. 创建 IMU 话题订阅者 ====================
            // 队列长度设为 10，使用 std::bind 将 ImuCallback 成员函数绑定为回调
            sub_ = this->create_subscription<sensor_msgs::msg::Imu>(
                imu_topic.c_str(),
                10,
                std::bind(&imu_data_to_tf::ImuCallback, this, _1)
            );

        }
    private:
        /// IMU 话题的订阅者共享指针
        rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr sub_;

        // 以下为 ROS 1 时代的订阅方式，保留供参考
        // rclcpp::Subscriber sub = node.subscribe(imu_topic.c_str(), 10, &ImuCallback);

        /**
         * @brief IMU 数据回调函数
         * @param imu_data 从 /imu 话题接收到的 IMU 消息共享指针
         *
         * 功能说明：
         * 1. 从 IMU 消息中提取四元数姿态 (orientation.x/y/z/w)
         * 2. 构造 tf2::Quaternion 并归一化
         * 3. 组装 TransformStamped 消息 (包含时间戳、父/子坐标系 ID、平移、旋转)
         * 4. 通过 TransformBroadcaster 发布到 /tf 话题
         *
         * 注意：
         * - TF 树要求所有变换构成一个连通的树状结构，不允许有孤立节点
         * - world → imu 这条边将 IMU 姿态挂载到世界坐标系下
         */
        void ImuCallback(const sensor_msgs::msg::Imu::SharedPtr imu_data) {

            // 以下为 ROS 1 时代的 TF 广播实现，保留供参考
            // static tf2_ros::TransformBroadcaster br;  // 广播器
            // tf2::Transform transform;
            // transform.setOrigin(tf2::Vector3(position_x, position_y, position_z));  // 设置平移部分
            // transform.setRotation(q);  // 设置旋转部分
            // br.sendTransform(tf::StampedTransform(transform, ros::Time::now(), "world", "imu"));

            // ==================== 1. 从 IMU 消息中提取四元数姿态 ====================
            tf2::Quaternion q;
            q.setX(imu_data->orientation.x);  // 四元数 X 分量
            q.setY(imu_data->orientation.y);  // 四元数 Y 分量
            q.setZ(imu_data->orientation.z);  // 四元数 Z 分量
            q.setW(imu_data->orientation.w);  // 四元数 W 分量 (标量部分)
            q.normalized();  // 归一化：确保四元数的模长为 1，防止累积误差导致旋转畸变

            // ==================== 2. 组装 TransformStamped 消息 ====================
            geometry_msgs::msg::TransformStamped tfs;

            // 时间戳：使用当前节点的系统时间
            tfs.header.stamp = rclcpp::Node::now();

            // 父坐标系 ID：世界参考系 (world)
            tfs.header.frame_id = "world";

            // 子坐标系 ID：IMU 传感器坐标系 (imu)
            tfs.child_frame_id = "imu";

            // 平移部分：描述 IMU 传感器在机器人本体上的安装位置
            tfs.transform.translation.x = position_x;
            tfs.transform.translation.y = position_y;
            tfs.transform.translation.z = position_z;

            // 旋转部分：描述 IMU 传感器当前的三维空间姿态
            tfs.transform.rotation.x = q.getX();
            tfs.transform.rotation.y = q.getY();
            tfs.transform.rotation.z = q.getZ();
            tfs.transform.rotation.w = q.getW();

            // ==================== 3. 广播 TF 变换 ====================
            // sendTransform() 将变换消息发布到 /tf 话题
            // TF2 库会自动维护一个缓存，供其他节点通过 lookupTransform() 查询
            br->sendTransform(tfs);
        }
};

/**
 * @brief 主程序入口点
 * @param argc 命令行参数个数
 * @param argv 命令行参数数组
 * @return int 程序退出码 (0 表示正常退出)
 *
 * 执行流程：
 * 1. 初始化 ROS 2 客户端库 (rclcpp::init)
 * 2. 创建 imu_data_to_tf 节点实例并通过 rclcpp::spin() 进入事件循环
 * 3. 程序退出时调用 rclcpp::shutdown() 清理资源
 */
int main (int argc, char ** argv) {
    // 初始化 ROS 2 系统
    rclcpp::init(argc, argv);

    // ROS 1 时代的启动方式，保留供参考
    // ros::NodeHandle node;
    // auto node = std::make_shared<imu_data_to_tf>();

    // 创建节点实例并进入 spin 循环
    // spin() 会阻塞当前线程，不断处理订阅者的回调，直到节点被关闭 (如 Ctrl+C)
    rclcpp::spin(std::make_shared<imu_data_to_tf>());

    // 关闭 ROS 2 系统，释放资源
    rclcpp::shutdown();
    return 0;
}
