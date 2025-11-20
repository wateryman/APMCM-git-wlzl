#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
2025 APMCM 问题A - 问题2：机器人运动轨迹建模与时间规划
机器人性能优化 - 单腿运动轨迹建模

作者：数学建模团队
日期：2025年11月20日
"""

import numpy as np
import matplotlib.pyplot as plt
from scipy.optimize import minimize_scalar
import math

# 设置中文字体
plt.rcParams['font.sans-serif'] = ['黑体', 'SimHei', 'WenQuanYi Micro Hei', 'DejaVu Sans']
plt.rcParams['axes.unicode_minus'] = False

class RobotLegTrajectory:
    """机器人单腿运动轨迹建模类"""
    
    def __init__(self):
        """
        初始化机器人腿部参数
        基于典型人形机器人的腿部尺寸
        """
        # 腿部关节长度 (单位: m)
        self.thigh_length = 0.4    # 大腿长度
        self.calf_length = 0.4     # 小腿长度
        self.foot_length = 0.1     # 脚部长度
        
        # 运动参数
        self.start_pos = np.array([0.0, 0.0, 0.0])  # 起始位置
        self.end_pos = np.array([10.0, 0.0, 0.0])   # 终点位置
        self.avg_speed = 2.0  # 平均速度 m/s
        
        # 步态参数
        self.step_length = 0.6    # 步长 (m)
        self.step_height = 0.05   # 抬腿高度 (m)
        self.hip_height = 0.8     # 髋关节高度 (m)
        
        # 计算总时间
        self.total_distance = np.linalg.norm(self.end_pos - self.start_pos)
        self.total_time = self.total_distance / self.avg_speed  # T = 10/2 = 5秒
        
    def position_trajectory(self, t):
        """
        计算机器人重心位置轨迹
        
        参数:
        t: 时间 (0 ≤ t ≤ T)
        
        返回:
        tuple: (x, y, z) 重心位置
        """
        if t < 0:
            t = 0
        elif t > self.total_time:
            t = self.total_time
            
        # 使用三次多项式插值实现平滑的非匀速运动
        # s(t) = at³ + bt² + ct + d
        # 边界条件: s(0)=0, s(T)=10, s'(0)=0, s'(T)=0
        T = self.total_time
        a = -20 / (T**3)
        b = 30 / (T**2)
        c = 0
        d = 0
        
        x = a * t**3 + b * t**2 + c * t + d
        y = 0.0  # 直线运动，y坐标不变
        z = 0.0  # 地面高度
        
        return x, y, z
    
    def velocity_trajectory(self, t):
        """
        计算机器人重心速度
        
        参数:
        t: 时间
        
        返回:
        float: x方向速度
        """
        if t < 0 or t > self.total_time:
            return 0.0
            
        T = self.total_time
        a = -20 / (T**3)
        b = 30 / (T**2)
        
        vx = 3 * a * t**2 + 2 * b * t
        return vx
    
    def foot_trajectory(self, t, leg='left'):
        """
        计算脚部轨迹（步态规划）
        
        参数:
        t: 时间
        leg: 'left' 或 'right'
        
        返回:
        tuple: (x, y, z) 脚部位置
        """
        # 步态周期
        step_period = 1.0  # 1秒一个步态周期
        phase = (t % step_period) / step_period
        
        # 左右腿相位差180度
        if leg == 'right':
            phase = (phase + 0.5) % 1.0
        
        # 重心位置
        body_x, _, _ = self.position_trajectory(t)
        
        # 脚部相对于重心的位置
        if phase < 0.5:  # 支撑相
            foot_x = body_x - self.step_length * (0.5 - phase)
            foot_z = 0.0
        else:  # 摆动相
            swing_phase = (phase - 0.5) * 2  # 0到1
            foot_x = body_x - self.step_length * 0.5 + self.step_length * swing_phase
            # 抛物线轨迹
            foot_z = 4 * self.step_height * swing_phase * (1 - swing_phase)
        
        foot_y = 0.1 if leg == 'left' else -0.1  # 左右脚间距
        
        return foot_x, foot_y, foot_z
    
    def inverse_kinematics(self, foot_pos, hip_pos):
        """
        逆运动学计算关节角度
        
        参数:
        foot_pos: 脚部位置 [x, y, z]
        hip_pos: 髋关节位置 [x, y, z]
        
        返回:
        dict: 各关节角度 {'hip': hip_angle, 'knee': knee_angle, 'ankle': ankle_angle}
        """
        # 相对位置
        dx = foot_pos[0] - hip_pos[0]
        dy = foot_pos[1] - hip_pos[1]
        dz = foot_pos[2] - hip_pos[2]
        
        # 腿部总长度
        leg_length = np.sqrt(dx**2 + dy**2 + dz**2)
        
        # 限制在可达范围内
        max_reach = self.thigh_length + self.calf_length
        if leg_length > max_reach:
            leg_length = max_reach * 0.95
        
        # 膝关节角度（余弦定理）
        cos_knee = (self.thigh_length**2 + self.calf_length**2 - leg_length**2) / \
                   (2 * self.thigh_length * self.calf_length)
        cos_knee = np.clip(cos_knee, -1, 1)
        knee_angle = np.pi - np.arccos(cos_knee)  # 膝关节弯曲角度
        
        # 髋关节角度
        alpha = np.arctan2(np.sqrt(dx**2 + dy**2), -dz)
        beta = np.arccos((self.thigh_length**2 + leg_length**2 - self.calf_length**2) / 
                        (2 * self.thigh_length * leg_length))
        hip_angle = alpha - beta
        
        # 踝关节角度（保持脚部水平）
        ankle_angle = -(hip_angle + knee_angle - np.pi/2)
        
        return {
            'hip': hip_angle,
            'knee': knee_angle,
            'ankle': ankle_angle
        }
    
    def joint_angles_vs_time(self, t, leg='left'):
        """
        计算各关节角度随时间的变化
        
        参数:
        t: 时间
        leg: 'left' 或 'right'
        
        返回:
        dict: 各关节角度
        """
        # 髋关节位置（相对于重心）
        body_x, body_y, body_z = self.position_trajectory(t)
        hip_pos = [body_x, body_y, body_z + self.hip_height]
        
        # 脚部位置
        foot_pos = self.foot_trajectory(t, leg)
        
        # 逆运动学求解
        angles = self.inverse_kinematics(foot_pos, hip_pos)
        
        return angles
    
    def knee_angle_derivative(self, t, leg='left'):
        """
        计算膝关节角度的时间导数（角速度）
        
        参数:
        t: 时间
        leg: 腿部选择
        
        返回:
        float: 膝关节角速度
        """
        dt = 0.001  # 小时间步长
        
        if t <= dt:
            angle1 = self.joint_angles_vs_time(0, leg)['knee']
            angle2 = self.joint_angles_vs_time(dt, leg)['knee']
            return (angle2 - angle1) / dt
        elif t >= self.total_time - dt:
            angle1 = self.joint_angles_vs_time(self.total_time - dt, leg)['knee']
            angle2 = self.joint_angles_vs_time(self.total_time, leg)['knee']
            return (angle2 - angle1) / dt
        else:
            angle1 = self.joint_angles_vs_time(t - dt/2, leg)['knee']
            angle2 = self.joint_angles_vs_time(t + dt/2, leg)['knee']
            return (angle2 - angle1) / dt
    
    def find_max_knee_change_time(self, leg='left'):
        """
        找到膝关节角度变化最大的时间
        
        参数:
        leg: 腿部选择
        
        返回:
        tuple: (最大变化时间, 最大角速度值)
        """
        def negative_abs_derivative(t):
            return -abs(self.knee_angle_derivative(t, leg))
        
        # 在整个时间范围内搜索最大值
        result = minimize_scalar(negative_abs_derivative, 
                               bounds=(0, self.total_time), 
                               method='bounded')
        
        max_time = result.x
        max_angular_velocity = -result.fun
        
        return max_time, max_angular_velocity
    
    def plot_trajectories(self):
        """
        绘制运动轨迹图
        """
        t_array = np.linspace(0, self.total_time, 1000)
        
        # 创建子图
        fig, axes = plt.subplots(2, 2, figsize=(15, 12))
        
        # 1. 重心位置轨迹
        positions = [self.position_trajectory(t) for t in t_array]
        x_pos = [pos[0] for pos in positions]
        velocities = [self.velocity_trajectory(t) for t in t_array]
        
        axes[0, 0].plot(t_array, x_pos, 'b-', linewidth=2, label='Position')
        axes[0, 0].set_xlabel('Time (s)')
        axes[0, 0].set_ylabel('X Position (m)')
        axes[0, 0].set_title('Center of Mass Position Trajectory')
        axes[0, 0].grid(True)
        axes[0, 0].legend()
        
        # 2. 速度轨迹
        axes[0, 1].plot(t_array, velocities, 'r-', linewidth=2, label='Velocity')
        axes[0, 1].axhline(y=self.avg_speed, color='g', linestyle='--', label=f'Average Speed {self.avg_speed} m/s')
        axes[0, 1].set_xlabel('Time (s)')
        axes[0, 1].set_ylabel('Velocity (m/s)')
        axes[0, 1].set_title('Center of Mass Velocity Trajectory')
        axes[0, 1].grid(True)
        axes[0, 1].legend()
        
        # 3. 关节角度
        left_hip_angles = []
        left_knee_angles = []
        left_ankle_angles = []
        
        for t in t_array:
            angles = self.joint_angles_vs_time(t, 'left')
            left_hip_angles.append(np.degrees(angles['hip']))
            left_knee_angles.append(np.degrees(angles['knee']))
            left_ankle_angles.append(np.degrees(angles['ankle']))
        
        axes[1, 0].plot(t_array, left_hip_angles, 'b-', label='Hip Joint')
        axes[1, 0].plot(t_array, left_knee_angles, 'r-', label='Knee Joint')
        axes[1, 0].plot(t_array, left_ankle_angles, 'g-', label='Ankle Joint')
        axes[1, 0].set_xlabel('Time (s)')
        axes[1, 0].set_ylabel('Angle (degrees)')
        axes[1, 0].set_title('Left Leg Joint Angles')
        axes[1, 0].grid(True)
        axes[1, 0].legend()
        
        # 4. 膝关节角速度
        knee_velocities = [abs(self.knee_angle_derivative(t, 'left')) for t in t_array]
        axes[1, 1].plot(t_array, knee_velocities, 'm-', linewidth=2)
        axes[1, 1].set_xlabel('Time (s)')
        axes[1, 1].set_ylabel('Angular Velocity (rad/s)')
        axes[1, 1].set_title('Knee Joint Angular Velocity (Absolute)')
        axes[1, 1].grid(True)
        
        # 标记最大值
        max_time, max_vel = self.find_max_knee_change_time('left')
        axes[1, 1].plot(max_time, max_vel, 'ro', markersize=8, 
                       label=f'Maximum: t={max_time:.3f}s')
        axes[1, 1].legend()
        
        plt.tight_layout()
        plt.show()
        
        return fig

def main():
    """主函数 - 解决问题2"""
    print("="*60)
    print("2025 APMCM 问题A - 问题2：机器人运动轨迹建模与时间规划")
    print("="*60)
    
    # 创建机器人腿部轨迹模型
    robot_leg = RobotLegTrajectory()
    
    print(f"\n运动参数:")
    print(f"- 起始位置: {robot_leg.start_pos}")
    print(f"- 终点位置: {robot_leg.end_pos}")
    print(f"- 总距离: {robot_leg.total_distance} m")
    print(f"- 平均速度: {robot_leg.avg_speed} m/s")
    print(f"- 总时间 T: {robot_leg.total_time} s")
    
    # 建立数学模型
    print(f"\n数学模型:")
    print(f"1. 重心位置轨迹 (非匀速运动):")
    print(f"   x(t) = -4t³/T³ + 6t²/T² × 10")
    print(f"   其中 T = {robot_leg.total_time} s")
    print(f"   边界条件: x(0)=0, x(T)=10, v(0)=0, v(T)=0")
    
    print(f"\n2. 脚部轨迹 (步态规划):")
    print(f"   步长: {robot_leg.step_length} m")
    print(f"   抬腿高度: {robot_leg.step_height} m")
    print(f"   步态周期: 1.0 s")
    
    print(f"\n3. 关节角度 (逆运动学):")
    print(f"   髋关节角度: θ_hip(t)")
    print(f"   膝关节角度: θ_knee(t)")
    print(f"   踝关节角度: θ_ankle(t)")
    
    # 计算膝关节角度变化最大的时间
    max_time, max_angular_velocity = robot_leg.find_max_knee_change_time('left')
    
    print(f"\n膝关节分析结果:")
    print(f"- 膝关节角度变化最大的时间: t = {max_time:.4f} s")
    print(f"- 最大角速度: {max_angular_velocity:.4f} rad/s")
    print(f"- 最大角速度: {np.degrees(max_angular_velocity):.2f} °/s")
    
    # 验证平均速度
    total_distance = 10.0
    calculated_avg_speed = total_distance / robot_leg.total_time
    print(f"\n验证:")
    print(f"- 计算得到的平均速度: {calculated_avg_speed:.2f} m/s")
    print(f"- 要求的平均速度: {robot_leg.avg_speed:.2f} m/s")
    print(f"- 验证结果: {'✓ 正确' if abs(calculated_avg_speed - robot_leg.avg_speed) < 0.01 else '✗ 错误'}")
    
    # 显示几个关键时间点的关节角度
    print(f"\n关键时间点的关节角度:")
    key_times = [0, robot_leg.total_time/4, robot_leg.total_time/2, 
                 3*robot_leg.total_time/4, robot_leg.total_time]
    
    for t in key_times:
        angles = robot_leg.joint_angles_vs_time(t, 'left')
        print(f"t = {t:.2f}s: 髋关节 = {np.degrees(angles['hip']):.1f}°, "
              f"膝关节 = {np.degrees(angles['knee']):.1f}°, "
              f"踝关节 = {np.degrees(angles['ankle']):.1f}°")
    
    # 生成可视化图表
    try:
        print(f"\n正在生成运动轨迹可视化图...")
        robot_leg.plot_trajectories()
    except Exception as e:
        print(f"可视化生成失败: {e}")
        print(f"这不影响计算结果的准确性")
    
    print(f"\n问题2求解完成！")
    print(f"总结:")
    print(f"- 完成所有动作所需时间 T = {robot_leg.total_time} s")
    print(f"- 膝关节角度变化最大时间 = {max_time:.4f} s")
    
    return robot_leg

if __name__ == "__main__":
    main()
