# Robotics

基于 MuJoCo 的机器人仿真与控制项目:涵盖仿真环境、控制算法、感知处理、失败恢复与评估的完整闭环。

## 环境准备

```bash
python -m venv .venv
.venv\Scripts\activate
pip install -r requirements.txt
```

主要依赖:MuJoCo 4.x、NumPy、SciPy、OpenCV、Matplotlib、pytest。

## 目录结构

```text
robotics/
├── configs/         # 仿真、控制、评估参数(YAML/JSON)
├── simulation/      # MuJoCo 模型加载、场景搭建、仿真步进封装
├── control/         # 控制器与规划算法(PD、阻抗、MPC 等)
├── perception/      # 传感器数据处理、状态估计、视觉
├── recovery/        # 失败检测与恢复策略
├── evaluation/      # 实验指标、批量评测脚本、结果汇总
├── tests/           # 单元测试与仿真回归测试
├── results/         # 运行输出:日志、指标、图表
├── docs/
│   ├── devlog/          # 开发日志
│   ├── design_notes/    # 设计说明与决策记录
│   └── failure_cases/   # 失败案例归档与复盘
├── media/           # 截图、演示视频、动图
├── README.md
├── LICENSE
├── requirements.txt
└── .gitignore
```

## 开发约定

- 每个功能模块只通过公开函数接口对外暴露,内部实现可独立替换。
- 所有可调参数放在 `configs/`,代码中不写魔法数字。
- 新增实验先写进 `evaluation/`,只把需要长期对比的指标存进 `results/`。
- 出现失败先归档到 `docs/failure_cases/`,再改代码。
 
 
# Vision-Based Self-Correcting Robotic Manipulation

A MuJoCo-based robotic manipulation system that uses camera-based object
localisation, detects empty grasps, and autonomously relocalises and retries.

## Current status

Environment setup and simulation preparation.

## Initial project scope

- MuJoCo robotic arm simulation
- Top-down RGB camera
- OpenCV colour-based object localisation
- Pick-and-place state machine
- Empty-grasp detection
- Autonomous relocalisation and retry
- Matched-seed baseline evaluation
- Reproducible experiment logging

## Planned evaluation

The baseline and recovery-enabled systems will be evaluated on matched
randomised scenes with target displacements of:

- 0 mm
- 10 mm
- 20 mm
- 30 mm
- 40 mm

## Technology stack

- Python 3.12
- MuJoCo
- NumPy
- SciPy
- OpenCV
- Pandas
- Matplotlib
- PyTest

## Project status

Work in progress.

## Author

Cheng Zou  
MEng Mechanical and Electrical Engineering  
University of Bristol