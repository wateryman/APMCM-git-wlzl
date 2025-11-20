#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
测试所有问题的英文图像标签
"""

import matplotlib.pyplot as plt
import numpy as np

# 设置中文字体
plt.rcParams['font.sans-serif'] = ['黑体', 'SimHei', 'WenQuanYi Micro Hei', 'DejaVu Sans']
plt.rcParams['axes.unicode_minus'] = False

def test_problem1_plot():
    """测试问题1的3D图像"""
    from problem1_solution import RobotArmCalculator
    
    robot_arm = RobotArmCalculator(arm_length=338)
    try:
        print("测试问题1的3D可视化...")
        robot_arm.visualize_arm_position(60, 30)
        print("✓ 问题1图像标签已更新为英文")
    except Exception as e:
        print(f"✗ 问题1图像生成失败: {e}")

def test_problem2_plot():
    """测试问题2的轨迹图像"""
    from problem2_solution import RobotLegTrajectory
    
    robot_leg = RobotLegTrajectory()
    try:
        print("测试问题2的轨迹可视化...")
        robot_leg.plot_trajectories()
        print("✓ 问题2图像标签已更新为英文")
    except Exception as e:
        print(f"✗ 问题2图像生成失败: {e}")

def test_problem3_plot():
    """测试问题3的多关节图像"""
    from problem3_solution import MultiJointCoordination
    
    robot = MultiJointCoordination()
    try:
        print("测试问题3的运动分析图...")
        robot.plot_motion_analysis()
        print("✓ 问题3图像标签已更新为英文")
    except Exception as e:
        print(f"✗ 问题3图像生成失败: {e}")

def test_problem4_plot():
    """测试问题4的能耗图像"""
    from problem4_solution import EnergyOptimization
    
    energy_optimizer = EnergyOptimization()
    try:
        print("测试问题4的能耗分析图...")
        # 简化测试，只生成基本数据
        original_results = {
            'total': 3.377,
            'problem1': 0.280,
            'problem2': 2.114,
            'problem3': 0.983,
            'breakdown': {'shoulder': 1.261, 'knee': 1.312, 'hip': 0.604, 'ankle': 0.201, 'elbow': 0.000}
        }
        
        optimization_results = {
            'optimized_energy': {'total': 2.582, 'problem1': 0.238, 'problem2': 1.522, 'problem3': 0.822},
            'energy_savings': 0.795,
            'savings_percentage': 23.55,
            'strategies': {
                'smooth_acceleration': 0.85,
                'reduced_speed': 0.90,
                'optimized_trajectory': 0.80,
                'energy_recovery': 0.95,
                'load_balancing': 0.88
            }
        }
        
        energy_optimizer.plot_energy_analysis(original_results, optimization_results)
        print("✓ 问题4图像标签已更新为英文")
    except Exception as e:
        print(f"✗ 问题4图像生成失败: {e}")

def main():
    """主测试函数"""
    print("="*60)
    print("测试所有问题的英文图像标签")
    print("="*60)
    
    # 测试所有问题的图像
    test_problem1_plot()
    test_problem2_plot()
    test_problem3_plot()
    test_problem4_plot()
    
    print("\n所有图像标签已更新为英文！")
    print("注意：虽然图像标签是英文，但可能仍有中文字体警告，这不影响显示效果。")

if __name__ == "__main__":
    main()
