# Heuristic Learning · 基于启发式学习的人形机器人空翻模拟

<p align="center">
  <strong>宇树 G1（29 自由度）无神经网络后空翻动力学仿真平台 · 360° / 720° / 1080°</strong>
</p>

<p align="center">
  <a href="https://github.com/ZHT1235456/heuristic-learning/releases"><strong>下载 Windows 桌面版 (Releases)</strong></a> ·
  <a href="docs/基于启发式学习的人形机器人空翻模拟.pdf"><strong>中文技术文档 (PDF)</strong></a> ·
  <a href="reports/preview.mp4"><strong>动作演示视频 (MP4)</strong></a> ·
  <a href="reports/README.md"><strong>完整物理验证报告</strong></a>
</p>

<p align="center">
  <img src="docs/images/ui_overview.png" alt="Heuristic Learning 主交互界面" width="92%" />
</p>

---

## 1. 项目概述与技术背景

**Heuristic Learning** 是一套面向宇树科技 **Unitree G1（29 自由度）** 人形机器人的高动态后空翻离线物理仿真系统。项目以 **MuJoCo 4.2.0 WebAssembly** 作为独立 Web Worker 刚体动力学求解器（1 kHz / RK4 积分），以 **Three.js 0.188** 提供高精度三维渲染，并基于 **Vite 8** 与 **Tauri 2** 封装为原生 Windows x64 桌面应用。全部刚体模型、物理引擎、渲染材质与字体均随软件本地打包，运行全程无需联网。

本项目的核心控制思想源自 OpenAI 研究员 **翁家翌（Jiayi Weng）** 提出的 **启发式学习（Heuristic Learning, HL）** 范式（[*Beating Neural Nets with Code*](https://trinkle23897.github.io/beating-neural-nets/)、[*Learning Beyond Gradients*](https://trinkle23897.github.io/learning-beyond-gradients/)）。与人形机器人高动态控制的三大传统主流路线——**基于物理模型的纯手工最优控制（TO/MPC/WBC）**、**端到端深度强化学习（Deep RL）** 以及依赖人类动捕参考的 **模仿学习（IL）**——不同，本项目**全程不训练神经网络、无需人类示范对象，也不依赖纯人工逐地形繁琐调参**：由编程智能体在仿真审计闭环中自动演化显式、可读、确定性的控制代码。尤其是原地单次起跳 **1080° 三周后空翻** 已超越人类生理记录，客观上不存在可供模仿的人类示范轨迹，常规模仿学习路线无法适用。控制器直接融合经典刚体力学先验（比角动量守恒、抛体运动学）、多阶段有限状态机、孤立物理状态前向试算（Rollout）以及阻尼最小二乘（DLS）局部适配，在仿真期间仅向宇树 G1 的 29 个关节执行器输出限幅力矩，骨盆的自由浮动平动、腾空时间与多周翻转完全由牛顿-欧拉动力学与地面接触约束自然涌现。

---

## 2. 多类型空翻全过程可视化

### 2.1 单周后空翻（360° · 6 阶段序列）

单周动作延续原版运动学口径，膝关节限幅 $\pm 120\,\text{N}\cdot\text{m}$。在标准平台上纯腾空 $629\,\text{ms}$，质心最高点 $1.157\,\text{m}$，越过顶点后由孤立状态前向预测器在第 $409\,\text{ms}$ 精准触发展体，全过程躯干净转角 $359.36^\circ$。

| 1. 下蹲蓄力与后摆臂 | 2. 爆发蹬伸起跳 | 3. 空中倒立团身 |
| :---: | :---: | :---: |
| ![360° 下蹲蓄力](docs/images/flip360_0_crouch.png) | ![360° 起跳](docs/images/flip360_1_load.png) | ![360° 空中倒立](docs/images/flip360_2_tuck.png) |
| **4. 前向预测展体对准** | **5. 双足触地柔性缓冲** | **6. 稳态直立站稳** |
| ![360° 展体](docs/images/flip360_3_open.png) | ![360° 触地缓冲](docs/images/flip360_4_absorb.png) | ![360° 稳态站立](docs/images/flip360_5_stand.png) |

### 2.2 双周后空翻（720° · 9 阶段序列）

双周动作采用单次蹬地、单次连续飞行方案，膝关节采用宇树模型 $\pm 139\,\text{N}\cdot\text{m}$ 限幅。在标准平台上纯腾空 $822\,\text{ms}$，质心峰值高度 $1.545\,\text{m}$，离地第 $473\,\text{ms}$ 与 $818\,\text{ms}$ 依次完成两周，末圈足底净空 $13.80\,\text{mm}$，骨盆 / 躯干纯空中净转角达 $721.43^\circ / 722.71^\circ$，着地零回弹。

| 1. 深蹲后摆高能蓄势 | 2. 高能蹬伸离地 | 3. 第一周空中倒立 |
| :---: | :---: | :---: |
| ![720° 深蹲蓄势](docs/images/flip720_0_crouch.png) | ![720° 离地](docs/images/flip720_1_launch.png) | ![720° 第一周倒立](docs/images/flip720_2_turn1.png) |
| **4. 第一周完成（+473 ms）** | **5. 第二周紧致团身加速** | **6. 第二周高速倒立（≈540°）** |
| ![720° 第一周完成](docs/images/flip720_2b_turn1end.png) | ![720° 第二周团身](docs/images/flip720_3_turn2.png) | ![720° 第二周倒立](docs/images/flip720_3b_turn2inv.png) |
| **7. 双周达成与展体对地（+818 ms）** | **8. 无回弹深屈缓冲** | **9. 姿态回正站稳** |
| ![720° 展体对地](docs/images/flip720_3c_preland.png) | ![720° 缓冲](docs/images/flip720_4_absorb.png) | ![720° 站稳](docs/images/flip720_5_stand.png) |

### 2.3 三周后空翻（1080° · 12 阶段序列）

三周动作在单次连续腾空（$823\,\text{ms}$）内结合髋侧摆/偏航与肩部偏航三维紧致团身，依次于离地第 $328\,\text{ms}$、$561\,\text{ms}$ 与 $821\,\text{ms}$ 突破三周，末圈足底净空 $4.89\,\text{mm}$，纯空中骨盆 / 躯干净转角达 $1080.98^\circ / 1084.39^\circ$。

| 1. 极限深蹲后摆蓄势 | 2. 极限爆发蹬伸离地 | 3. 第一周快速倒立 |
| :---: | :---: | :---: |
| ![1080° 深蹲](docs/images/flip1080_0_crouch.png) | ![1080° 起跳](docs/images/flip1080_1_launch.png) | ![1080° 第一周倒立](docs/images/flip1080_2_turn1.png) |
| **4. 第一周完成（+328 ms）** | **5. 第二周顶点紧致团身** | **6. 第二周完成（+561 ms）** |
| ![1080° 第一周完成](docs/images/flip1080_2b_turn1end.png) | ![1080° 第二周团身](docs/images/flip1080_3_turn2.png) | ![1080° 第二周完成](docs/images/flip1080_3b_turn2end.png) |
| **7. 第三周高速倒立翻腾** | **8. 第三周后段高速下落** | **9. 三周完成对地（+821 ms）** |
| ![1080° 第三周倒立](docs/images/flip1080_4_turn3.png) | ![1080° 第三周下落](docs/images/flip1080_4b_turn3late.png) | ![1080° 三周完成](docs/images/flip1080_4c_preland.png) |
| **10. 无回弹触地缓冲** | **11. 伸膝与躯干回正** | **12. 三周后稳态直立** |
| ![1080° 缓冲](docs/images/flip1080_5_absorb.png) | ![1080° 恢复](docs/images/flip1080_5b_recover.png) | ![1080° 站稳](docs/images/flip1080_6_stand.png) |

### 2.4 复杂地形泛化与实时物理遥测

系统内置 8 种涵盖硬质、低摩擦、软接触与大坡度的预设地面，并在软件内按 `/` 键提供实时实测遥测报告：

| 硬质地面（2.5 ms · 1080°） | 低摩擦地面（μ=0.32 · 720°） | 弹性软垫侧视（7 ms · 360°） |
| :---: | :---: | :---: |
| ![硬质地面](docs/images/terrain_hard_1080.png) | ![低摩擦地面](docs/images/terrain_lowfric_720.png) | ![弹性软垫](docs/images/terrain_softmat_side.png) |
| **面朝上坡 +3°（μ=0.90 · 360°）** | **湿滑上坡 +5°（μ=0.20 · 1080°）** | **湿滑下坡 −5°（μ=0.20 · 720°）** |
| ![面朝上坡](docs/images/terrain_slope3_360.png) | ![湿滑上坡](docs/images/terrain_uphill_1080.png) | ![湿滑下坡](docs/images/terrain_downhill_720.png) |

<p align="center">
  <img src="docs/images/ui_telemetry_1080.png" alt="实时物理遥测面板（快捷键 /）" width="76%" />
  <br />
  <sub>应用内按 <code>/</code> 键调出的 1080° 实时物理审计与各圈耗时/足底净空遥测面板</sub>
</p>

---

## 3. 快速开始与交互说明

### 3.1 下载与运行（Windows x64）

前往本仓库的 **[Releases 页面](https://github.com/ZHT1235456/heuristic-learning/releases)** 下载发行包：
- **免安装便携版**：直接双击运行 `Heuristic Learning.exe` 即可全屏启动。
- **标准安装程序**：运行 `Heuristic Learning-Setup.exe` 安装至当前用户目录。

> **运行环境要求**：Windows x64 系统，需支持 WebGL 2 的显卡驱动及 Microsoft Edge WebView2 运行时（安装程序在缺少 WebView2 时可能自动联网补齐）。发布二进制未附加商业数字签名。

### 3.2 快捷键与操作

启动后默认以 0.5x 慢放循环演示 **360°** 后空翻；若系统启用了“减少动态效果”，则默认以暂停状态启动。底部控制栏在闲置 2.8 秒后自动隐藏，移动鼠标、触屏或按 `Tab` 即可唤回。

| 快捷键 | 功能说明 |
| --- | --- |
| `Space` / `R` | 播放或暂停 / 从首帧重新播放 |
| `D` | 在 `360°`、`720°`、`1080°` 之间循环切换（保持当前地面） |
| `←` / `→` | 暂停并前后步进 `16 ms`；按住 `Shift` 时逐毫秒（`1 ms`）精细微调 |
| `Home` / `End` | 跳转至首帧 / 末帧 |
| `1` – `8` | 切换 8 种预设地面（详见下表） |
| `0` / `T` | 恢复默认 3/4 视角 / 显示或隐藏质心（COM）抛物线轨迹 |
| `M` / `H` / `/` | 展开更多设置菜单 / 隐藏或恢复全部 HUD / 查看当前动作实测遥测与许可 |
| `F` / `F11` / `Esc` | 切换全屏 / 依次关闭弹窗、收起菜单或退出全屏 |

### 3.3 预设地面参数

| 键位 | 场景名称 | 滑动摩擦系数 μ | 接触时间常数 (ms) | 坡度 |
| :---: | --- | ---: | ---: | ---: |
| `1` | 标准平台 | 1.25 | 3.5 | 0° |
| `2` | 硬质地面 | 0.85 | 2.5 | 0° |
| `3` | 低摩擦地面 | 0.32 | 3.0 | 0° |
| `4` | 弹性软垫 | 1.05 | 7.0 | 0° |
| `5` | 面朝上坡 | 0.90 | 4.0 | +3° |
| `6` | 面朝下坡 | 0.90 | 4.0 | −3° |
| `7` | 湿滑上坡 | 0.20 | 3.5 | +5° |
| `8` | 湿滑下坡 | 0.20 | 3.5 | −5° |

---

## 4. 控制原理与代码架构

1. **单周空翻（360°）**：采用 9 阶段状态机（`ready → load → push → launch → tuck → open → absorb → recover → stand`）。当质心竖直速度 $v_z$ 首次转负时，在独立 `MjData` 中执行最多 4 次前向试算，依据质心绕两踝中点的矢状面比角动量 $h_{\text{ankle}} = H_{\text{com}}/m + \Delta z \cdot v_x - \Delta x \cdot v_z$ 动态修正展体时机与踝关节角。
2. **多周空翻（720° / 1080°）**：结合参考轨迹前馈、支持期骨盆俯仰/角速度反馈与空中髋肩三维偏航团身耦合；在非预设局部地形扰动下，自动触发起跳探测、阻尼最小二乘（DLS）展体修正与触地缓冲探测三级在线适配，仅将通过全部安全审计的微调参数返回主仿真从初值完整重积分。
3. **验证成绩**：8 种地形 × 3 种周数共 **24/24** 组预设及 9.5 s 延长仿真 100% 通过；单周 175 组网格消融由 122/175 提升至 **175/175**（6 个测试集共 **688/688** 通过）；多周 96 次单参数局部微调由 7/96 提升至 **96/96**，32 次三参数混合微调 **32/32** 通过。详见 [验证报告](reports/README.md) 与 [中文技术文档](docs/基于启发式学习的人形机器人空翻模拟.pdf)。

| 核心模块 | 功能职责 |
| --- | --- |
| [src/sim/controller.ts](src/sim/controller.ts) | 底层 29 关节 PD 力矩伺服 `MotorBank` 与单周状态机 `FlipController` |
| [src/sim/planner.ts](src/sim/planner.ts) | 斜面法向净空几何 `ContactPlane` 与孤立状态展体前向预测器 `predictor` |
| [src/sim/references.ts](src/sim/references.ts) | 单周关节参考轨迹、坡度法向对齐与低摩擦补偿 |
| [src/sim/multiple/controller.ts](src/sim/multiple/controller.ts) | 720° / 1080° 起跳、三维团身飞行、着地缓冲与站稳恢复控制 |
| [src/sim/multiple/adapt.ts](src/sim/multiple/adapt.ts) | 局部地形微调的三级在线前向试算适配（起跳探测 / DLS 展体 / 缓冲探测） |
| [src/sim/audit.ts](src/sim/audit.ts) | 空中纯转角展开计算、视觉四元数一致性与物理守恒运行时审计 |
| [src/sim/physics.ts](src/sim/physics.ts) | MuJoCo WASM 初始化、1 kHz RK4 步进、足底接触监测与逐帧录制 |
| [src/view/](src/view) | Three.js 场景照明、金属/橡胶 PBR 材质、地面网格与跟随相机 |
| [docs/基于启发式学习的人形机器人空翻模拟.tex](docs/基于启发式学习的人形机器人空翻模拟.tex) | 中文 LaTeX 技术论文源码与 TikZ 彩色架构流程图 |

---

## 5. 从源码构建与自动化验证

项目测试依赖 **Node.js ≥ 22.18**（已在 Node.js 24 上验证），桌面端打包需安装 Rust、MSVC 构建工具与 Windows SDK。已预导出全部物理与渲染模型，日常开发无需 Python。

```powershell
# 安装依赖并启动 Web 开发预览
npm ci
npm run dev
```

| 命令 | 说明 |
| --- | --- |
| `npm run desktop` | 启动 Tauri 2 桌面开发窗口 |
| `npm run build` | TypeScript 类型检查并打包前端至 `dist/` |
| `npm run package` | 生成桌面可执行程序与 NSIS 安装包 |
| `npm test` | 运行物理约束、复现性及 24 组 9.5 秒延长稳态单元测试 |
| `npm run test:ui` | 基于无头 Edge 自动验证全部 24 种动作、界面交互与离线资源 |
| `npm run verify:flips` | 重算 3 种动作 × 8 种地面的标准及延长仿真并导出 CSV |
| `npm run baseline:local` / `npm run verify:local` | 对比双周与三周在 96 次局部单参数微调下的消融结果 |
| `npm run verify:mixed` | 运行 32 次三参数同时混合局部扰动测试 |
| `npm run baseline` / `npm run verify` | 对比单周在 175 组网格及全部 688 次广域地形中的通过率 |

---

## 6. 仿真边界声明与开源许可

> **重要声明**：所有实验均基于理想平面、理想全状态反馈及已知地面参数完成，未包含真机传感器噪声、通信延迟、电机热/电池限制或非结构化复杂地形。**本项目仅用于动力学仿真与算法研究，不连接任何实体机器人，亦不用于推算真机成功率。**

- 宇树 G1 29 自由度物理与几何模型源自 [unitree_mujoco](https://github.com/unitreerobotics/unitree_mujoco/tree/1eb6642e3f3fdfb7fb13a9794fd6a2dd93ea0e7d/unitree_robots/g1)，遵循 [BSD-3-Clause](licenses/Unitree-BSD-3-Clause.txt) 许可协议。
- 全部第三方开源组件许可声明见 [licenses/](licenses) 目录及软件内“操作说明”面板。
