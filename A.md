2025 Asia and Pacific Mathematical Contest in Modeling
Problem A
Optimization of Robot’s Performance
Hangzhou Yushu Technology is a world-renowned civilian robot company,
focusing on the independent research and development, production, and sales of
consumer grade, industry grade high-performance universal foot/humanoid robots and
dexterous robotic arms.
Among them, the safety of the robot motor is the core of operation, and the
stability of its power output directly affects the safety of the entire machine. If the
motor brake fails, the speed suddenly changes, or the load matching is unbalanced, it
is easy to cause the risk of losing control; However, robot falls are often related to
motor abnormalities and unreasonable center of gravity design, such as insufficient
motor power leading to obstacle crossing failure, excessive start stop impact
disrupting posture balance, or excessively high center of gravity or center of gravity
deviation beyond the support range, all of which can cause the robot to lose stability;
To avoid falling, the key is to optimize the motor control algorithm to achieve smooth
power output, while reasonably allocating the weight of the aircraft and reducing the
height of the center of gravity, ensuring that the center of gravity always falls within
the support surface, and building a dual guarantee from both motor safety and center
of gravity stability.
The humanoid robot Unitree G1 of Yushu is divided into an upper body and a
lower body, with multiple degrees of freedom. The schematic diagram of the front and
back of Yushu's humanoid robot is shown in Figure 1.-1-
2025年亚太数学建模竞赛
问题A
机器人性能优化
杭州优舒科技是享誉全球的民用机器人企业，专注于消费级与工业级高性
能通用足式/人形机器人及灵巧机械臂的研发、生产与销售。
其中，机器人电机的安全性是核心运行要素，其动力输出的稳定性直接影
响整机安全性。若电机制动失效、速度突变或负载匹配失衡，极易引发失控风
险。而机器人坠落事故往往与电机异常及重心设计不合理相关，例如电机功率
不足导致障碍物跨越失败、频繁启停冲击破坏姿态平衡、重心过高或偏离支撑
范围等，这些因素均可能造成机器人失稳。为避免坠落，关键在于优化电机控
制算法以实现平稳动力输出，同时合理分配机体重量并降低重心高度，确保重
心始终处于支撑面内，从而构建电机安全与重心稳定双重保障体系。
玉树人形机器人Unitree G1分为上半身和下半身，具有多个自由度，其前后
示意图如图1所示。
-1-
front back
Figure 1. Schematic diagram of the front and back of Yushu's humanoid robot.
The G1 is equipped with a D435i depth camera on its head, providing the robot
with excellent visual perception capabilities. It can more accurately perceive and
understand the surrounding environment, achieve precise spatial perception and
obstacle detection, and enable the robot to interact with the environment and respond
to various scenarios more intelligently and flexibly, as shown in Figure 2.
Figure 2. Schematic diagram of the maximum range and joint distribution of different visual-2-
前面 向后
图1. 尤书人形机器人的前后示意图。
G1头部搭载D435i深度摄像头，赋予机器人卓越的视觉感知能力。如图2所
示，该系统能更精准地感知环境、实现精确的空间定位与障碍物识别，使机器
人能够智能灵活地与环境互动并应对各类场景。
图2. 不同视觉最大范围及关节分布示意图
-2-
sensors in Yushu's humanoid robot.
When all joints are at zero degrees, the coordinate systems are shown in Figure 3.
Figure 3. Schematic diagram of the coordinate system, joint rotation axis, and joint zero point of
Yushu's humanoid robot.
It is known that at the opening ceremony of an important technology exhibition,
the Uyghur humanoid robot Unitree G1 will perform a wonderful dance performance.
To ensure the smoothness and enjoyment of the performance, precise planning of the
robot's movements is necessary. The initial position of the robot is known to be at the
center of the stage, and the initial posture is that all joints are at zero degrees. The
performance venue is a rectangular area that is 20 meters long and 15 meters wide.
Please have your team establish a corresponding mathematical model based on the
above information to solve the following problems:-3-
玉树人形机器人中的传感器。
当所有关节均处于零度时，坐标系如图3所示。
图3. 尤舒人形机器人坐标系、关节旋转轴及关节零点示意图。
据悉，在某重要科技展览的开幕式上，维吾尔族人形机器人Unitree G1将带
来一场精彩的舞蹈表演。为确保表演顺利进行并提升观赏体验，需要对机器人
的动作进行精准规划。已知该机器人初始位置位于舞台中央，初始姿态时所有
关节均处于零度。表演场地为长20米、宽15米的矩形区域。请根据上述信息，
由团队建立相应的数学模型以解决以下问题：
-3-
Problem 1. Calculation of Angles and Positions of Robot’s Joints
At the beginning of the performance, the Yushu humanoid robot needs to
complete a simple action: extend and lift its left hand forward from its initial position,
forming a 60° angle with its body, while rotating its arm 30° to the left of its body.
Assuming an arm length of 338 mm and ignoring hand dimensions, a Cartesian
coordinate system is established with the robot shoulder as the coordinate origin
(0,0,0), with the x-axis pointing directly in front of the stage, the y-axis pointing
horizontally to the left, and the z-axis perpendicular to the stage facing upwards, as
shown in Figure 4.
Please calculate the final coordinate position of the robot’s left endpoint in this
coordinate system. When completing this action, it is necessary to ensure that the
motor operates within a safe range and verify whether the action meets the safety
requirements of the motor.-4-
问题1.机器人关节角度和位置的计算
表演开始时，玉树人形机器人需要完成一个基础动作：从初始位置向前伸
展并抬起左手，使其与身体形成60度角，同时将手臂向左旋转30度。假设机械
臂长度为338毫米且忽略手部尺寸，我们以机器人肩部为坐标原点（0,0,0）建立
笛卡尔坐标系，其中x轴正对舞台前方，y轴水平向左延伸，z轴垂直于舞台并朝
上，如图4所示。
请计算机器人左端点在此坐标系中的最终坐标位置。执行该动作时，需确
保电机运行在安全范围内，并验证该动作是否符合电机的安全要求。
-4-
Figure 4. Schematic diagram of angle and position calculation of robot joints.
Problem 2. Modeling and Time Planning of Robot’s Motion Trajectory
The Yushu humanoid robot will move along a straight line from the center of the
stage (0,0, 0) to point (10, 0, 0) (unit: meter) for non-uniform motion, with an average
speed of 2 m/s for straight walking. Assuming the robot starts moving from its initial
position, starts at time t = 0, and reaches the target point at t = T, as shown in Figure 5.
Please establish a mathematical model between the rotation angles of each joint
of the single leg of the Yushu humanoid robot and time t (0 ≤ t ≤ T), and calculate the
time with maximum change in the rotation angle of the robot’s knee joint during the
movement from the starting point to the target point. Additionally, determine the time-5-
图4. 机器人关节角度和位置计算示意图。
问题2.机器人运动轨迹建模与时间规划
玉树人形机器人将从舞台中心（0,0,0）沿直线移动至点（10,0,0）（单位：
米），进行非匀速运动，直线行走的平均速度为2 m/s。假设机器人从初始位置
开始移动，于时间t=0开始，并在t=T时到达目标点，如图5所示。
请建立玉树人形机器人单腿各关节旋转角度与时间t（0 ≤ t ≤ T）之间的数
学模型，并计算机器人从起点到目标点运动过程中膝关节旋转角度变化最大的
时间。此外，确定该时间
-5-
T required to complete all actions.
Figure 5. Schematic diagram of robot motion trajectory modeling and time planning.
Problem 3. Multi Joint Collaborative Motion Planning for Robots
At the climax of the dance performance, the Yushu humanoid robot needs to
perform a complex combination of movements: the body first rotates 45° to the left,
while the arms move in circles around the shoulders, with a circle radius of 300 mm
and a circle drawing period of 4 seconds, and the arms move in opposite directions. In
this process, to ensure the balance of the robot, corresponding adjustments need to be
made to the legs, as shown in Figure 6.
Please establish a mathematical model for the angles of each joint of the arms
and each joint of the legs of the Yushu humanoid robot over time t (0 ≤ t ≤ 4).-6-
完成所有操作所需的时间。
图5. 机器人运动轨迹建模与时间规划示意图。
问题3. 机器人多关节协同运动规划
在舞蹈表演的高潮部分，玉树人形机器人需要完成一系列复杂的动作组
合：身体先向左旋转45°，同时双臂以300毫米的圆周半径、4秒的圆周运动周期
绕肩部做圆周运动，且双臂运动方向相反。在此过程中，为确保机器人的平衡
性，需对腿部进行相应调整，如图6所示。
建立玉树人形机器人手臂和腿部各关节随时间t（0 ≤ t ≤ 4）变化的角度数学模型。
-6-
Figure 6. Schematic diagram of multi joint collaborative motion planning for robots.
Problem 4: Optimization of Robot’s Performance Actions and Energy
Consumption
Throughout the performance, the energy consumption of the Yushu humanoid
robot was an important factor. It is known that the battery capacity of the robot is 15
Ah and the maximum voltage is 67.2 V. The power consumption of each joint motor
of the robot during motion is related to the torque and speed of the motor, and relevant
references can be consulted.
Please calculate the total energy consumed by the Yushu humanoid robot during
the process of completing all complex actions from above problem one to problem
three. Then, based on the calculation results, a model for the optimized action plan
should be proposed to reduce energy consumption without affecting the performance,
and the optimized energy consumption is required to be recalculated again.-7-
图6. 机器人多关节协同运动规划示意图。
问题4：机器人性能动作与能耗的优化
在整套表演中，玉树人形机器人的能耗是一个重要的因素，已知机器人电
池容量为15Ah，最大电压为67.2V，机器人运动时各关节电机的功耗与电机的
转矩和转速有关，相关参考文献可查阅。
请计算玉树人形机器人在完成上述问题一至问题三中所有复杂动作时的总
能耗。随后，根据计算结果，提出优化动作方案的模型，以在不影响性能的前
提下降低能耗，并需重新计算优化后的能耗值。
-7-
References:
[1] https://www.unitree.com/cn/g1
[2] https://support.unitree.com/home/zh/G1_developer/about_G1
[3] Liang Liang, Wu Chengdong, Liu Shichang Absolute Position Accuracy
Calibration Algorithm for Robots Based on Joint Geometric Errors [J]. Journal of
Northeastern University (Natural Science Edition), 2025, 46 (4): 1-7
[4] Zhang Xiuli, Zhao Haoyu, Wu Jianing, etc Trajectory optimization and
control method for quadruped robot jumping in the air [J]. Journal of Beijing Jiaotong
University, 2024, 48 (3): 161-170
[5] Zhang Xinhao Research on Motion Control Method of Four legged Robot
Based on Trajectory Optimization [D]. University of Electronic Science and
Technology of China two thousand and twenty-three
[6] Zhang Xiuli, Sun Guokang, Zhou Hongmiao, Liu Ying, Li Wei A series
parallel hybrid bionic robotic arm with flexible driving joints [J]. Journal of Beijing
Jiaotong University, 2024, 48 (6): 154-161
[7] Zhu Haohui Optimization control method for motion trajectory accuracy of
quadruped robot based on joint angle compensation [J]. Modeling and Simulation,
2024, 13 (3): 2305-2314
[8] Liu Qingyun, You Xiong, Zhang Xin, Zuo Jiwei, Li Jia Overview of Path
Planning Algorithms for Mobile Robots [J]. Computer Science, 2025, 52 (6A):
240900074-10
[9] Xie Cunxi, Zheng Shixiong, Qu Hanhua Calculation of Position and Attitude
of Industrial Robots and Determination of Joint Motion Parameters [J]. Mechanical
Industry Automation, 1980 (4): 50-56
[10] Fu Haitao, Zhong Senming, Luo Zhida Development and Application of
Joint Angle Compensation Algorithm for Industrial Robots [J]. Metrology and Testing-8-
参照
[1] https://www.unitree.com/cn/g1
[2] https://support.unitree.com/home/zh/G1_developer/about_G1
[3] 梁亮、吴承东、刘世昌 基于关节几何误差的机器人绝对位置精度校准
算法[J]. 东北大学学报（自然科学版），2025,46(4)： 1-7
[4] 张秀丽、赵浩宇、吴建宁等. 四足机器人空中跳跃的轨迹优化与控制方
法[J]. 北京交通大学学报，2024,48(3)： 161-170.
[5] 张新浩基于轨迹优化的四足机器人运动控制方法研究[D].中国电子科技
大学，2023.
[6] 张秀丽、孙国康、周红淼、刘颖、李伟 一种具有柔性驱动关节的串联
并联混合仿生机械臂[J]. 北京交通大学学报，2024,48(6)： 154-161
[7] 朱浩辉 基于关节角度补偿的四足机器人运动轨迹精度优化控制方法[J].
建模与仿真，2024,13(3)： 2305-2314
[8] 刘庆云、游雄、张欣、左继伟、李佳 移动机器人路径规划算法综述 [J].
计算机科学，2025,52（6A）： 240900074-10
[9] 谢存喜、郑世雄、曲汉华 《工业机器人位置与姿态的计算及关节运动
参数的确定》[J] 《机械工业自动化》，1980(4)：50-56
[10] 付海涛、钟森明、罗志达 《工业机器人关节角度补偿算法的开发与应用》[J]。
计量与测试
-8-
Technology, 2021 (010): 048
[11] Wu Wenxiang Friction analysis and low-speed high-precision motion
control of multi degree of freedom serial robot joints [D]. Zhejiang University, 2013
[12] Wu Yongqiang, Tang Xianzhi, Song Wei, etc Power Equivalent Model and
Parameter Identification of Industrial Robots [J]. Journal of Chongqing University,
2021 (044-010)
[13] Bai Liping Robot dynamics analysis and motor selection calculation [J].
Knowledge output of Shenyang Institute of Automation: 2000 years ago, 2000
[14] Yuan Bing Research on Jump Control Method of Four legged Robot Based
on Deep Reinforcement Learning [D]. Wuhan University of Science and Technology
[25-11-10]
[15] Zhang Bin Multi constraint based robot joint space trajectory planning [J].
Journal of Mechanical Engineering, 2011, 47 (21): 6
[16] Wang Mei, Wu Tiejun Research on Multi Robot Collaborative Motion
Planning and Related Issues [J]. Manufacturing Automation, 2005, 27 (5): 6
[17] Zeng Qiang, Fang Yuefa Integrated coordinated motion planning for bipedal
walking robots [J]. Mechanical, 2007, 34 (2): 5
[18] Chen Anjun, Liu Daohua Joint trajectory planning for coordinated motion of
dual arm robots [J]. Journal of Xinyang Normal University: Natural Science Edition,
2001, 14 (1): 4
[19] Wang Mei, Wu Tiejun, Tu Dawei, etc Distributed Collaborative Motion
Planning for Multiple Joint Robots [J]. Information and Control, 2011.0.2011-04-011
[20] Wang Ruimao, Yu Yueqing Terminal positioning planning for coordinated
operation of flexible robots [J]. Mechanical Design and Research, 2004 (z1): 3
[21] Zhang Man, Gao Yubo, Deng Jiayu, etc Research on Linear Walking Gait
Planning and Joint Trajectory of bipedal Walking Robot [J]. Forestry Machinery and-9-
《科技》2021年第010期第048页
[11] 吴文祥 多自由度串联机器人关节摩擦分析与低速高精度运动控制[D]. 浙江大学，
2013
[12] 吴永强、唐先知、宋伟等 《工业机器人功率等效模型及参数辨识》[J]
《重庆大学学报》，2021（044-010）
[13] 白立平 机器人动力学分析与电机选型计算 [J]. 阿尔伯特·罗伯特·施耐德沈阳自动化
研究所知识库： 2000年前，2000
[14] 基于深度强化学习的四足机器人跳跃控制方法研究[D] 武汉理工大学
[2010-11-25]
[15] 张斌 多约束机器人关节空间轨迹规划[J]. 《机械工程学报》，2011,47（21）：
6
[16] 王梅、吴铁军 多机器人协同运动规划及相关问题研究 [J]。《制造自动化》，
2005,27(5)：6
[17] 曾强、方跃发 足式行走机器人集成协调运动规划[J]. 《机械》，2007,34(2)： 5
[18] 陈安君、刘道华 双臂机器人协同运动的联合轨迹规划[J]. 新阳师范学
院学报·自然科学版，2001,14(1)： 4
[19] 王梅、吴铁军、涂大伟等 多关节机器人分布式协同运动规划[J]. 信息与控制，
2011.0.2011-04-011
[20] 王瑞茂、于月清 灵活机器人协同作业的终端定位规划[J]. 机械设计与研究，2004
(1)： 3
[21] 张曼、高宇波、邓佳宇等《双足行走机器人线性步态规划与关节轨迹研究》[J]。
《林业机械与
-9-
Woodworking Equipment, 2017 (006): 045
[22] Jiang Yujie, Li Jingchun, Zhang Guozhong Motion Planning of Joint type
Redundant Robots [J]. Combination Machine Tool and Automation Processing
Technology, 2005 (3): 2
[23] Qiu Binquan, Chen Silu, Gu Yingkui, etc Synchronization planning of robot
joint trapezoidal velocity trajectory for optimal energy consumption [J]. Mechanical
Design and Research, 2022 (004): 038
[24] Chen Anjun, Cai Jianle Joint trajectory planning for dual arm robots based
on optimal load allocation [J]. Journal of Hebei University: Natural Science Edition,
2001, 21 (3): 6
[25] Ma Junwei Motion Planning for Complex Robots with Series Parallel Joints
[D]. Harbin University of Science and Technology, 2009-10-
《木材加工设备》2017年第006期第045页
[22] 蒋玉杰、李景春、张国忠 联合型冗余机器人运动规划[J].组合机床与
自动化加工技术，2005(3)：2
[23] 邱斌全、陈思禄、顾英奎等 机器人关节梯形速度轨迹同步规划以实现
最优能耗[J]. 机械设计与研究，2022（004）： 038
[24] 陈安军、蔡建乐 双臂机器人联合轨迹规划与最优负载分配[J]. 河北大
学学报·自然科学版，2001,21(3)： 6
[25] 复杂机器人运动规划研究——基于串联并联关节的运动规划方法[博士论文]。哈
尔滨工业大学，2009年
-10-