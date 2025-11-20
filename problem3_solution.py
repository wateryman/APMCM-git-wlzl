#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
2025 APMCM 问题A - 问题3：机器人多关节协同运动规划
机器人性能优化 - 多关节协同运动建模

作者：数学建模团队
日期：2025年11月20日
"""

import numpy as np
import matplotlib.pyplot as plt
from mpl_toolkits.mplot3d import Axes3D
import math

# 设置中文字体
plt.rcParams['font.sans-serif'] = ['黑体', 'SimHei', 'WenQuanYi Micro Hei', 'DejaVu Sans']
plt.rcParams['axes.unicode_minus'] = False

class MultiJointCoordination:
    """机器人多关节协同运动规划类"""
    
    def __init__(self):
        """
        初始化机器人参数
        """
        # 机器人几何参数 (单位: m)
        self.shoulder_width = 0.4      # 肩宽
        self.arm_length = 0.338        # 手臂长度 (从问题1)
        self.torso_height = 0.6        # 躯干高度
        self.leg_length = 0.8          # 腿长
        self.foot_width = 0.3          # 脚宽
        
        # 运动参数
        self.total_time = 4.0          # 总时间 4秒
        self.body_rotation_angle = 45.0  # 身体旋转角度 45°
        self.arm_circle_radius = 0.3   # 手臂圆周半径 300mm
        self.arm_circle_period = 4.0   # 圆周运动周期 4秒
        
        # 初始姿态 (所有关节零度)
        self.initial_pose = {
            'body_yaw': 0.0,           # 身体偏航角
            'left_shoulder': 0.0,      # 左肩关节
            'left_elbow': 0.0,         # 左肘关节
            'right_shoulder': 0.0,     # 右肩关节
            'right_elbow': 0.0,        # 右肘关节
            'left_hip': 0.0,           # 左髋关节
            'left_knee': 0.0,          # 左膝关节
            'left_ankle': 0.0,         # 左踝关节
            'right_hip': 0.0,          # 右髋关节
            'right_knee': 0.0,         # 右膝关节
            'right_ankle': 0.0         # 右踝关节
        }
    
    def body_rotation_model(self, t):
        """
        身体旋转模型 - 向左旋转45°
        
        参数:
        t: 时间 (0 ≤ t ≤ 4)
        
        返回:
        float: 身体偏航角 (弧度)
        """
        if t < 0:
            t = 0
        elif t > self.total_time:
            t = self.total_time
        
        # 使用平滑的S型曲线 (sigmoid函数的变形)
        # 确保在t=0和t=4时速度为0
        target_angle = np.radians(self.body_rotation_angle)
        
        # 使用三次多项式实现平滑旋转
        # θ(t) = at³ + bt² + ct + d
        # 边界条件: θ(0)=0, θ(4)=45°, θ'(0)=0, θ'(4)=0
        T = self.total_time
        a = -2 * target_angle / (T**3)
        b = 3 * target_angle / (T**2)
        c = 0
        d = 0
        
        body_yaw = a * t**3 + b * t**2 + c * t + d
        return body_yaw
    
    def arm_circular_motion_model(self, t, arm='left'):
        """
        手臂圆周运动模型
        
        参数:
        t: 时间
        arm: 'left' 或 'right'
        
        返回:
        dict: {'shoulder_pitch': 肩关节俯仰角, 'shoulder_roll': 肩关节侧摆角, 'elbow': 肘关节角}
        """
        if t < 0:
            t = 0
        elif t > self.total_time:
            t = self.total_time
        
        # 圆周运动的角频率
        omega = 2 * np.pi / self.arm_circle_period
        
        # 左右臂相反方向运动
        if arm == 'left':
            phase = omega * t
        else:  # right arm
            phase = -omega * t  # 相反方向
        
        # 圆周运动的参数方程
        # 在肩关节坐标系中，手臂末端的位置
        x = self.arm_circle_radius * np.cos(phase)
        y = self.arm_circle_radius * np.sin(phase)
        z = 0  # 水平圆周运动
        
        # 逆运动学求解肩关节和肘关节角度
        # 简化模型：假设手臂在水平面内运动
        
        # 肩关节俯仰角 (前后摆动)
        shoulder_pitch = np.arctan2(x, self.arm_length)
        
        # 肩关节侧摆角 (左右摆动)
        shoulder_roll = np.arctan2(y, self.arm_length)
        
        # 肘关节角度 (保持手臂伸直进行圆周运动)
        # 根据圆周半径和手臂长度计算肘关节弯曲程度
        arm_extension = np.sqrt(x**2 + y**2)
        if arm_extension > self.arm_length:
            arm_extension = self.arm_length * 0.95  # 限制在可达范围内
        
        # 肘关节角度 (0表示伸直，正值表示弯曲)
        elbow_angle = np.arccos(arm_extension / self.arm_length)
        
        return {
            'shoulder_pitch': shoulder_pitch,
            'shoulder_roll': shoulder_roll,
            'elbow': elbow_angle
        }
    
    def leg_balance_model(self, t):
        """
        腿部平衡调整模型
        
        参数:
        t: 时间
        
        返回:
        dict: 左右腿各关节角度
        """
        # 获取当前身体旋转角度
        body_yaw = self.body_rotation_model(t)
        
        # 计算重心偏移
        # 由于身体旋转和手臂运动，需要调整腿部姿态保持平衡
        
        # 身体旋转导致的重心偏移
        body_offset_x = 0.05 * np.sin(body_yaw)  # 前后方向偏移
        body_offset_y = 0.05 * (1 - np.cos(body_yaw))  # 左右方向偏移
        
        # 手臂运动导致的重心偏移
        left_arm = self.arm_circular_motion_model(t, 'left')
        right_arm = self.arm_circular_motion_model(t, 'right')
        
        # 手臂重量对重心的影响 (简化模型)
        arm_mass_ratio = 0.1  # 手臂质量占总质量的比例
        arm_offset_x = arm_mass_ratio * (
            left_arm['shoulder_pitch'] + right_arm['shoulder_pitch']
        ) / 2
        arm_offset_y = arm_mass_ratio * (
            left_arm['shoulder_roll'] + right_arm['shoulder_roll']
        ) / 2
        
        # 总重心偏移
        total_offset_x = body_offset_x + arm_offset_x
        total_offset_y = body_offset_y + arm_offset_y
        
        # 腿部补偿角度计算
        # 髋关节角度调整
        left_hip_pitch = -total_offset_x * 0.5   # 前后平衡
        right_hip_pitch = -total_offset_x * 0.5
        
        left_hip_roll = total_offset_y * 0.8     # 左右平衡
        right_hip_roll = -total_offset_y * 0.8
        
        # 膝关节角度调整 (轻微弯曲以保持稳定)
        knee_base_angle = 0.1  # 基础弯曲角度
        left_knee = knee_base_angle + abs(total_offset_x) * 0.3
        right_knee = knee_base_angle + abs(total_offset_x) * 0.3
        
        # 踝关节角度调整
        left_ankle = -left_hip_pitch * 0.5
        right_ankle = -right_hip_pitch * 0.5
        
        return {
            'left_hip_pitch': left_hip_pitch,
            'left_hip_roll': left_hip_roll,
            'left_knee': left_knee,
            'left_ankle': left_ankle,
            'right_hip_pitch': right_hip_pitch,
            'right_hip_roll': right_hip_roll,
            'right_knee': right_knee,
            'right_ankle': right_ankle
        }
    
    def joint_angles_vs_time(self, t):
        """
        计算所有关节角度随时间的变化
        
        参数:
        t: 时间 (0 ≤ t ≤ 4)
        
        返回:
        dict: 所有关节角度
        """
        # 身体旋转
        body_yaw = self.body_rotation_model(t)
        
        # 手臂运动
        left_arm = self.arm_circular_motion_model(t, 'left')
        right_arm = self.arm_circular_motion_model(t, 'right')
        
        # 腿部平衡
        legs = self.leg_balance_model(t)
        
        return {
            # 身体
            'body_yaw': body_yaw,
            
            # 左臂
            'left_shoulder_pitch': left_arm['shoulder_pitch'],
            'left_shoulder_roll': left_arm['shoulder_roll'],
            'left_elbow': left_arm['elbow'],
            
            # 右臂
            'right_shoulder_pitch': right_arm['shoulder_pitch'],
            'right_shoulder_roll': right_arm['shoulder_roll'],
            'right_elbow': right_arm['elbow'],
            
            # 左腿
            'left_hip_pitch': legs['left_hip_pitch'],
            'left_hip_roll': legs['left_hip_roll'],
            'left_knee': legs['left_knee'],
            'left_ankle': legs['left_ankle'],
            
            # 右腿
            'right_hip_pitch': legs['right_hip_pitch'],
            'right_hip_roll': legs['right_hip_roll'],
            'right_knee': legs['right_knee'],
            'right_ankle': legs['right_ankle']
        }
    
    def calculate_arm_endpoint(self, t, arm='left'):
        """
        计算手臂端点位置
        
        参数:
        t: 时间
        arm: 'left' 或 'right'
        
        返回:
        tuple: (x, y, z) 手臂端点位置
        """
        angles = self.joint_angles_vs_time(t)
        body_yaw = angles['body_yaw']
        
        if arm == 'left':
            shoulder_pitch = angles['left_shoulder_pitch']
            shoulder_roll = angles['left_shoulder_roll']
            shoulder_pos = np.array([-self.shoulder_width/2, 0, self.torso_height])
        else:
            shoulder_pitch = angles['right_shoulder_pitch']
            shoulder_roll = angles['right_shoulder_roll']
            shoulder_pos = np.array([self.shoulder_width/2, 0, self.torso_height])
        
        # 手臂端点相对于肩关节的位置
        arm_x = self.arm_length * np.sin(shoulder_pitch)
        arm_y = self.arm_length * np.sin(shoulder_roll)
        arm_z = -self.arm_length * np.cos(shoulder_pitch) * np.cos(shoulder_roll)
        
        arm_relative = np.array([arm_x, arm_y, arm_z])
        
        # 考虑身体旋转
        rotation_matrix = np.array([
            [np.cos(body_yaw), -np.sin(body_yaw), 0],
            [np.sin(body_yaw), np.cos(body_yaw), 0],
            [0, 0, 1]
        ])
        
        # 旋转肩关节位置和手臂相对位置
        shoulder_rotated = rotation_matrix @ shoulder_pos
        arm_rotated = rotation_matrix @ arm_relative
        
        # 最终手臂端点位置
        endpoint = shoulder_rotated + arm_rotated
        
        return endpoint
    
    def plot_motion_analysis(self):
        """
        绘制运动分析图
        """
        t_array = np.linspace(0, self.total_time, 200)
        
        # 创建子图
        fig, axes = plt.subplots(3, 2, figsize=(15, 18))
        
        # 1. 身体旋转角度
        body_angles = [np.degrees(self.body_rotation_model(t)) for t in t_array]
        axes[0, 0].plot(t_array, body_angles, 'b-', linewidth=2)
        axes[0, 0].set_xlabel('Time (s)')
        axes[0, 0].set_ylabel('Angle (degrees)')
        axes[0, 0].set_title('Body Rotation Angle')
        axes[0, 0].grid(True)
        axes[0, 0].axhline(y=45, color='r', linestyle='--', label='Target Angle 45°')
        axes[0, 0].legend()
        
        # 2. 手臂圆周运动轨迹
        left_endpoints = [self.calculate_arm_endpoint(t, 'left') for t in t_array]
        right_endpoints = [self.calculate_arm_endpoint(t, 'right') for t in t_array]
        
        left_x = [p[0] for p in left_endpoints]
        left_y = [p[1] for p in left_endpoints]
        right_x = [p[0] for p in right_endpoints]
        right_y = [p[1] for p in right_endpoints]
        
        axes[0, 1].plot(left_x, left_y, 'b-', linewidth=2, label='Left Arm Trajectory')
        axes[0, 1].plot(right_x, right_y, 'r-', linewidth=2, label='Right Arm Trajectory')
        axes[0, 1].set_xlabel('X (m)')
        axes[0, 1].set_ylabel('Y (m)')
        axes[0, 1].set_title('Arm Endpoint Trajectories (Top View)')
        axes[0, 1].grid(True)
        axes[0, 1].legend()
        axes[0, 1].axis('equal')
        
        # 3. 左臂关节角度
        left_shoulder_pitch = []
        left_shoulder_roll = []
        left_elbow = []
        
        for t in t_array:
            angles = self.joint_angles_vs_time(t)
            left_shoulder_pitch.append(np.degrees(angles['left_shoulder_pitch']))
            left_shoulder_roll.append(np.degrees(angles['left_shoulder_roll']))
            left_elbow.append(np.degrees(angles['left_elbow']))
        
        axes[1, 0].plot(t_array, left_shoulder_pitch, 'b-', label='Shoulder Pitch')
        axes[1, 0].plot(t_array, left_shoulder_roll, 'r-', label='Shoulder Roll')
        axes[1, 0].plot(t_array, left_elbow, 'g-', label='Elbow')
        axes[1, 0].set_xlabel('Time (s)')
        axes[1, 0].set_ylabel('Angle (degrees)')
        axes[1, 0].set_title('Left Arm Joint Angles')
        axes[1, 0].grid(True)
        axes[1, 0].legend()
        
        # 4. 右臂关节角度
        right_shoulder_pitch = []
        right_shoulder_roll = []
        right_elbow = []
        
        for t in t_array:
            angles = self.joint_angles_vs_time(t)
            right_shoulder_pitch.append(np.degrees(angles['right_shoulder_pitch']))
            right_shoulder_roll.append(np.degrees(angles['right_shoulder_roll']))
            right_elbow.append(np.degrees(angles['right_elbow']))
        
        axes[1, 1].plot(t_array, right_shoulder_pitch, 'b-', label='Shoulder Pitch')
        axes[1, 1].plot(t_array, right_shoulder_roll, 'r-', label='Shoulder Roll')
        axes[1, 1].plot(t_array, right_elbow, 'g-', label='Elbow')
        axes[1, 1].set_xlabel('Time (s)')
        axes[1, 1].set_ylabel('Angle (degrees)')
        axes[1, 1].set_title('Right Arm Joint Angles')
        axes[1, 1].grid(True)
        axes[1, 1].legend()
        
        # 5. 左腿关节角度
        left_hip_pitch = []
        left_knee = []
        left_ankle = []
        
        for t in t_array:
            angles = self.joint_angles_vs_time(t)
            left_hip_pitch.append(np.degrees(angles['left_hip_pitch']))
            left_knee.append(np.degrees(angles['left_knee']))
            left_ankle.append(np.degrees(angles['left_ankle']))
        
        axes[2, 0].plot(t_array, left_hip_pitch, 'b-', label='Hip Joint')
        axes[2, 0].plot(t_array, left_knee, 'r-', label='Knee Joint')
        axes[2, 0].plot(t_array, left_ankle, 'g-', label='Ankle Joint')
        axes[2, 0].set_xlabel('Time (s)')
        axes[2, 0].set_ylabel('Angle (degrees)')
        axes[2, 0].set_title('Left Leg Joint Angles')
        axes[2, 0].grid(True)
        axes[2, 0].legend()
        
        # 6. 右腿关节角度
        right_hip_pitch = []
        right_knee = []
        right_ankle = []
        
        for t in t_array:
            angles = self.joint_angles_vs_time(t)
            right_hip_pitch.append(np.degrees(angles['right_hip_pitch']))
            right_knee.append(np.degrees(angles['right_knee']))
            right_ankle.append(np.degrees(angles['right_ankle']))
        
        axes[2, 1].plot(t_array, right_hip_pitch, 'b-', label='Hip Joint')
        axes[2, 1].plot(t_array, right_knee, 'r-', label='Knee Joint')
        axes[2, 1].plot(t_array, right_ankle, 'g-', label='Ankle Joint')
        axes[2, 1].set_xlabel('Time (s)')
        axes[2, 1].set_ylabel('Angle (degrees)')
        axes[2, 1].set_title('Right Leg Joint Angles')
        axes[2, 1].grid(True)
        axes[2, 1].legend()
        
        plt.tight_layout()
        plt.show()
        
        return fig
    
    def plot_3d_motion(self):
        """
        绘制3D运动可视化
        """
        fig = plt.figure(figsize=(12, 10))
        ax = fig.add_subplot(111, projection='3d')
        
        # 时间采样
        t_samples = np.linspace(0, self.total_time, 50)
        
        # 绘制手臂轨迹
        for i, t in enumerate(t_samples):
            left_pos = self.calculate_arm_endpoint(t, 'left')
            right_pos = self.calculate_arm_endpoint(t, 'right')
            
            # 颜色渐变表示时间
            color_intensity = i / len(t_samples)
            
            ax.scatter(left_pos[0], left_pos[1], left_pos[2], 
                      c=plt.cm.Blues(color_intensity), s=20, alpha=0.6)
            ax.scatter(right_pos[0], right_pos[1], right_pos[2], 
                      c=plt.cm.Reds(color_intensity), s=20, alpha=0.6)
        
        # 绘制完整轨迹线
        left_trajectory = [self.calculate_arm_endpoint(t, 'left') for t in t_samples]
        right_trajectory = [self.calculate_arm_endpoint(t, 'right') for t in t_samples]
        
        left_x = [p[0] for p in left_trajectory]
        left_y = [p[1] for p in left_trajectory]
        left_z = [p[2] for p in left_trajectory]
        
        right_x = [p[0] for p in right_trajectory]
        right_y = [p[1] for p in right_trajectory]
        right_z = [p[2] for p in right_trajectory]
        
        ax.plot(left_x, left_y, left_z, 'b-', linewidth=2, label='Left Arm Trajectory', alpha=0.7)
        ax.plot(right_x, right_y, right_z, 'r-', linewidth=2, label='Right Arm Trajectory', alpha=0.7)
        
        # 设置图形属性
        ax.set_xlabel('X (m)')
        ax.set_ylabel('Y (m)')
        ax.set_zlabel('Z (m)')
        ax.set_title('Robot Arm 3D Motion Trajectories')
        ax.legend()
        
        # 设置坐标轴范围
        ax.set_xlim([-0.8, 0.8])
        ax.set_ylim([-0.8, 0.8])
        ax.set_zlim([0, 1.2])
        
        plt.show()
        
        return fig

def main():
    """主函数 - 解决问题3"""
    print("="*60)
    print("2025 APMCM 问题A - 问题3：机器人多关节协同运动规划")
    print("="*60)
    
    # 创建多关节协同运动模型
    robot = MultiJointCoordination()
    
    print(f"\n运动参数:")
    print(f"- 总时间: {robot.total_time} s")
    print(f"- 身体旋转角度: {robot.body_rotation_angle}°")
    print(f"- 手臂圆周半径: {robot.arm_circle_radius*1000} mm")
    print(f"- 圆周运动周期: {robot.arm_circle_period} s")
    
    # 数学模型说明
    print(f"\n数学模型:")
    print(f"1. 身体旋转模型:")
    print(f"   θ_body(t) = -2θ_target/T³ × t³ + 3θ_target/T² × t²")
    print(f"   其中 θ_target = 45°, T = 4s")
    
    print(f"\n2. 手臂圆周运动模型:")
    print(f"   左臂: φ_left(t) = ωt")
    print(f"   右臂: φ_right(t) = -ωt (相反方向)")
    print(f"   其中 ω = 2π/T = π/2 rad/s")
    
    print(f"\n3. 腿部平衡模型:")
    print(f"   根据身体旋转和手臂运动的重心偏移")
    print(f"   动态调整髋、膝、踝关节角度")
    
    # 显示关键时间点的关节角度
    print(f"\n关键时间点的关节角度:")
    key_times = [0, 1, 2, 3, 4]
    
    for t in key_times:
        angles = robot.joint_angles_vs_time(t)
        print(f"\nt = {t}s:")
        print(f"  身体偏航: {np.degrees(angles['body_yaw']):.1f}°")
        print(f"  左肩俯仰: {np.degrees(angles['left_shoulder_pitch']):.1f}°")
        print(f"  左肩侧摆: {np.degrees(angles['left_shoulder_roll']):.1f}°")
        print(f"  右肩俯仰: {np.degrees(angles['right_shoulder_pitch']):.1f}°")
        print(f"  右肩侧摆: {np.degrees(angles['right_shoulder_roll']):.1f}°")
        print(f"  左髋俯仰: {np.degrees(angles['left_hip_pitch']):.1f}°")
        print(f"  右髋俯仰: {np.degrees(angles['right_hip_pitch']):.1f}°")
    
    # 验证圆周运动
    print(f"\n圆周运动验证:")
    t_test = 1.0  # 1秒时刻
    left_endpoint = robot.calculate_arm_endpoint(t_test, 'left')
    right_endpoint = robot.calculate_arm_endpoint(t_test, 'right')
    
    print(f"t = {t_test}s时:")
    print(f"  左臂端点: ({left_endpoint[0]:.3f}, {left_endpoint[1]:.3f}, {left_endpoint[2]:.3f}) m")
    print(f"  右臂端点: ({right_endpoint[0]:.3f}, {right_endpoint[1]:.3f}, {right_endpoint[2]:.3f}) m")
    
    # 计算实际圆周半径
    shoulder_height = robot.torso_height
    left_radius = np.sqrt((left_endpoint[0] + robot.shoulder_width/2)**2 + 
                         left_endpoint[1]**2)
    right_radius = np.sqrt((right_endpoint[0] - robot.shoulder_width/2)**2 + 
                          right_endpoint[1]**2)
    
    print(f"  左臂实际半径: {left_radius:.3f} m")
    print(f"  右臂实际半径: {right_radius:.3f} m")
    print(f"  目标半径: {robot.arm_circle_radius:.3f} m")
    
    # 生成可视化图表
    try:
        print(f"\n正在生成运动分析图...")
        robot.plot_motion_analysis()
        
        print(f"\n正在生成3D运动轨迹图...")
        robot.plot_3d_motion()
    except Exception as e:
        print(f"可视化生成失败: {e}")
        print(f"这不影响计算结果的准确性")
    
    print(f"\n问题3求解完成！")
    print(f"已建立完整的多关节协同运动数学模型")
    
    return robot

if __name__ == "__main__":
    main()
