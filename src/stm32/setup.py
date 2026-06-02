"""
@file setup.py
@brief STM32 串口通信 ROS 2 功能包安装配置
@author 奶油糖派
@date 2026

本文件定义了 stm32 功能包的安装信息，包括:
- 包名、版本、维护者等元数据
- Python 包发现规则 (自动找到 stm32/ 目录下的 Python 模块)
- 数据文件安装规则 (launch 文件、package.xml、资源索引)
- 可执行入口点 (console_scripts)，将 Python 函数注册为 ROS 2 可执行节点
- 测试依赖声明 (pytest)

ROS 2 Python 包构建流程:
1. colcon build 读取 setup.py
2. 根据 packages 参数发现 Python 源文件
3. 根据 data_files 安装 launch 文件和配置
4. 根据 entry_points 生成可执行脚本到 install/<pkg>/lib/<pkg>/
"""

from setuptools import find_packages, setup
from glob import glob
import os

# 功能包名称，需与 package.xml 中的 <name> 标签一致
package_name = 'stm32'

setup(
    # ==================== 包元数据 ====================
    name=package_name,                    # 包名
    version='0.0.0',                      # 版本号 (遵循语义化版本规范)
    packages=find_packages(exclude=['test']),  # 自动发现 Python 包 (排除测试目录)

    # ==================== 数据文件安装 ====================
    # data_files 定义了需要安装到 ROS 2 工作空间的非 Python 文件
    data_files=[
        # AMENT 资源索引: 标记此包已安装 (ROS 2 内部使用)
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),

        # package.xml: 包的元信息文件
        ('share/' + package_name, ['package.xml']),

        # EKF 配置文件 (如需安装 config 目录下的 yaml，取消下面一行的注释)
        # (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),

        # launch 文件: 安装所有 .launch.py 启动文件到 share 目录
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
    ],

    # ==================== 构建配置 ====================
    install_requires=['setuptools'],       # 安装依赖 (仅构建时需要)
    zip_safe=True,                         # 是否允许将包打包为 .egg zip 文件

    # ==================== 维护者信息 ====================
    maintainer='ni',
    maintainer_email='3310056144@qq.com',
    description='STM32 串口通信 ROS 2 节点: 接收传感器数据并发布 EKF 融合所需的标准消息',
    license='TODO: License declaration',

    # ==================== 测试依赖 ====================
    extras_require={
        'test': [
            'pytest',                      # Python 单元测试框架
        ],
    },

    # ==================== 可执行入口点 ====================
    # 将 Python 函数注册为 ROS 2 命令行可执行节点
    # 格式: '可执行文件名 = Python模块.函数名'
    # 运行方式: ros2 run stm32 serial
    entry_points={
        'console_scripts': [
            'serial = stm32.serial:main'   # serial 节点入口 → stm32/serial.py 中的 main()
        ],
    },
)
