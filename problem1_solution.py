#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
2025 APMCM 问题A - 问题1：机器人关节角度和位置的计算
机器人性能优化 - 左手臂运动轨迹计算

作者：数学建模团队
日期：2025年11月20日
"""

import numpy as np
import matplotlib.pyplot as plt
from mpl_toolkits.mplot3d import Axes3D

# 设置中文字体
plt.rcParams['font.sans-serif'] = ['黑体', 'SimHei', 'WenQuanYi Micro Hei', 'DejaVu Sans']  # 设置字体为 SimHei
plt.rcParams['axes.unicode_minus'] = False  # 解决负号显示问题

class RobotArmCalculator:
    """机器人手臂运动计算类"""
    
    def __init__(self, arm_length=338):  # 单位：mm
        """
        初始化机器人手臂参数
        
        参数:
        arm_length: 手臂长度 (mm)
        """
        self.arm_length = arm_length  # 手臂长度 338mm
        
    def calculate_end_position(self, elevation_angle, azimuth_angle):
        """
        计算手臂端点的三维坐标位置
        
        参数:
        elevation_angle: 仰角（与身体的夹角），单位：度
        azimuth_angle: 方位角（向左旋转角度），单位：度
        
        返回:
        tuple: (x, y, z) 坐标位置 (mm)
        """
        # 将角度转换为弧度
        elevation_rad = np.radians(elevation_angle)
        azimuth_rad = np.radians(azimuth_angle)
        
        # 根据球坐标系转换为笛卡尔坐标系
        # 考虑到机器人的坐标系定义：
        # - x轴：指向舞台前方
        # - y轴：水平向左
        # - z轴：垂直向上
        
        # 计算三维坐标
        x = self.arm_length * np.cos(elevation_rad) * np.cos(azimuth_rad)
        y = self.arm_length * np.cos(elevation_rad) * np.sin(azimuth_rad)  
        z = self.arm_length * np.sin(elevation_rad)
        
        return (x, y, z)
    
    def check_motor_safety(self, elevation_angle, azimuth_angle):
        """
        检查电机安全性
        
        参数:
        elevation_angle: 仰角，单位：度
        azimuth_angle: 方位角，单位：度
        
        返回:
        dict: 安全检查结果
        """
        safety_results = {
            'elevation_safe': False,
            'azimuth_safe': False,
            'overall_safe': False,
            'warnings': []
        }
        
        # 典型人形机器人关节角度限制（基于工程经验）
        # 肩部仰角限制：-30° 到 +180°
        elevation_min, elevation_max = -30, 180
        # 肩部旋转限制：-90° 到 +90°
        azimuth_min, azimuth_max = -90, 90
        
        # 检查仰角安全性
        if elevation_min <= elevation_angle <= elevation_max:
            safety_results['elevation_safe'] = True
        else:
            safety_results['warnings'].append(
                f"仰角 {elevation_angle}° 超出安全范围 [{elevation_min}°, {elevation_max}°]"
            )
        
        # 检查方位角安全性
        if azimuth_min <= azimuth_angle <= azimuth_max:
            safety_results['azimuth_safe'] = True
        else:
            safety_results['warnings'].append(
                f"方位角 {azimuth_angle}° 超出安全范围 [{azimuth_min}°, {azimuth_max}°]"
            )
        
        # 整体安全性评估
        safety_results['overall_safe'] = (
            safety_results['elevation_safe'] and 
            safety_results['azimuth_safe']
        )
        
        return safety_results
    
    def visualize_arm_position(self, elevation_angle, azimuth_angle):
        """
        可视化手臂位置
        
        参数:
        elevation_angle: 仰角，单位：度
        azimuth_angle: 方位角，单位：度
        """
        # 计算端点位置
        x, y, z = self.calculate_end_position(elevation_angle, azimuth_angle)
        
        # 创建3D图形
        fig = plt.figure(figsize=(12, 8))
        ax = fig.add_subplot(111, projection='3d')
        
        # 绘制坐标原点（肩部）
        ax.scatter([0], [0], [0], color='red', s=100, label='Shoulder Origin')
        
        # 绘制手臂
        ax.plot([0, x], [0, y], [0, z], 'b-', linewidth=3, label='Arm')
        
        # 绘制端点
        ax.scatter([x], [y], [z], color='green', s=100, label='Hand Endpoint')
        
        # 绘制坐标轴
        axis_length = 200
        ax.plot([0, axis_length], [0, 0], [0, 0], 'r--', alpha=0.5, label='X-axis (Forward)')
        ax.plot([0, 0], [0, axis_length], [0, 0], 'g--', alpha=0.5, label='Y-axis (Left)')
        ax.plot([0, 0], [0, 0], [0, axis_length], 'b--', alpha=0.5, label='Z-axis (Up)')
        
        # 设置图形属性
        ax.set_xlabel('X (mm) - Forward')
        ax.set_ylabel('Y (mm) - Left')
        ax.set_zlabel('Z (mm) - Upward')
        ax.set_title(f'Robot Left Arm Position\nElevation: {elevation_angle}°, Azimuth: {azimuth_angle}°')
        ax.legend()
        
        # 设置坐标轴范围
        max_range = self.arm_length * 1.2
        ax.set_xlim([-max_range/2, max_range])
        ax.set_ylim([-max_range/2, max_range])
        ax.set_zlim([0, max_range])
        
        plt.tight_layout()
        plt.show()
        
        return fig

def main():
    """主函数 - 解决问题1"""
    print("="*60)
    print("2025 APMCM 问题A - 问题1：机器人关节角度和位置的计算")
    print("="*60)
    
    # 创建机器人手臂计算器
    robot_arm = RobotArmCalculator(arm_length=338)  # 338mm
    
    # 问题参数
    elevation_angle = 60  # 与身体形成60°角
    azimuth_angle = 30   # 向左旋转30°
    
    print(f"\n问题参数:")
    print(f"- 手臂长度: {robot_arm.arm_length} mm")
    print(f"- 仰角（与身体夹角）: {elevation_angle}°")
    print(f"- 方位角（向左旋转）: {azimuth_angle}°")
    
    # 计算端点坐标
    x, y, z = robot_arm.calculate_end_position(elevation_angle, azimuth_angle)
    
    print(f"\n计算结果:")
    print(f"- 左手端点坐标: ({x:.2f}, {y:.2f}, {z:.2f}) mm")
    print(f"- 转换为米: ({x/1000:.4f}, {y/1000:.4f}, {z/1000:.4f}) m")
    
    # 验证计算结果
    distance = np.sqrt(x**2 + y**2 + z**2)
    print(f"- 验证：端点到原点距离 = {distance:.2f} mm (应等于手臂长度 {robot_arm.arm_length} mm)")
    
    # 安全性检查
    print(f"\n电机安全性检查:")
    safety_results = robot_arm.check_motor_safety(elevation_angle, azimuth_angle)
    
    print(f"- 仰角安全性: {'✓ 安全' if safety_results['elevation_safe'] else '✗ 不安全'}")
    print(f"- 方位角安全性: {'✓ 安全' if safety_results['azimuth_safe'] else '✗ 不安全'}")
    print(f"- 整体安全性: {'✓ 安全' if safety_results['overall_safe'] else '✗ 不安全'}")
    
    if safety_results['warnings']:
        print(f"\n警告信息:")
        for warning in safety_results['warnings']:
            print(f"- {warning}")
    
    # 数学模型说明
    print(f"\n数学模型:")
    print(f"基于球坐标系到笛卡尔坐标系的转换:")
    print(f"x = L × cos(θ) × cos(φ)")
    print(f"y = L × cos(θ) × sin(φ)")  
    print(f"z = L × sin(θ)")
    print(f"其中：")
    print(f"- L = {robot_arm.arm_length} mm (手臂长度)")
    print(f"- θ = {elevation_angle}° (仰角)")
    print(f"- φ = {azimuth_angle}° (方位角)")
    
    # 可视化（可选）
    try:
        print(f"\n正在生成3D可视化图...")
        print(f"注意：如果系统中没有安装SimHei字体，图表中的中文可能显示为方框")
        robot_arm.visualize_arm_position(elevation_angle, azimuth_angle)
    except Exception as e:
        print(f"可视化生成失败: {e}")
        print(f"这不影响计算结果的准确性")
    
    print(f"\n问题1求解完成！")
    return x, y, z, safety_results

if __name__ == "__main__":
    main()
