# Heuristic Learning · 基于启发式学习的人形机器人空翻模拟

<p align="center">
  <strong>宇树 G1（29 自由度）无神经网络后空翻动力学仿真平台 · 360° / 720° / 1080° / 1440°</strong>
</p>

<p align="center">
  <a href="https://github.com/ZHT1235456/heuristic-learning/releases"><strong>下载 Windows 桌面版 (Releases)</strong></a> ·
  <a href="docs/基于启发式学习的人形机器人空翻模拟.pdf"><strong>中文技术文档 (PDF)</strong></a> ·
  <a href="reports/preview.mp4"><strong>动作演示视频 (MP4)</strong></a> ·
  <a href="reports/quad/1440.mp4"><strong>四周慢放 (MP4)</strong></a> ·
  <a href="reports/wet/1440.mp4"><strong>湿滑上坡四周 (MP4)</strong></a> ·
  <a href="reports/README.md"><strong>完整物理验证报告</strong></a>
</p>

<p align="center">
  <img src="docs/images/ui_overview.png" alt="Heuristic Learning v1.3 主交互界面（1440° 四周后空翻）" width="92%" />
</p>

---

## 1. 项目概述与技术背景

**Heuristic Learning** 是一套面向宇树科技 **Unitree G1（29 自由度）** 人形机器人的高动态后空翻离线物理仿真系统。项目以 **MuJoCo 4.2.0 WebAssembly** 作为独立 Web Worker 刚体动力学求解器（1 kHz / RK4 积分），以 **Three.js 0.188** 提供高精度三维渲染，并基于 **Vite 8** 与 **Tauri 2** 封装为原生 Windows x64 桌面应用。全部刚体模型、物理引擎、渲染材质与字体均随软件本地打包，运行全程无需联网。

本项目的核心控制思想源自 OpenAI 研究员 **翁家翌（Jiayi Weng）** 提出的 **启发式学习（Heuristic Learning, HL）** 范式（[*Beating Neural Nets with Code*](https://trinkle23897.github.io/beating-neural-nets/)、[*Learning Beyond Gradients*](https://trinkle23897.github.io/learning-beyond-gradients/)）。与人形机器人高动态控制的三大传统主流路线——**基于物理模型的纯手工最优控制（TO/MPC/WBC）**、**端到端深度强化学习（Deep RL）** 以及依赖人类动捕参考的 **模仿学习（IL）**——不同，本项目**全程不训练神经网络、无需人类示范对象，也不依赖纯人工逐地形繁琐调参**：尤其是原地单次起跳 **1080° 三周与 1440° 四周后空翻** 已远超人类生理记录，客观上不存在可供模仿的人类示范轨迹，常规模仿学习路线无法适用。控制器结合角动量守恒、抛体运动学、无标签连续物理参数插值、分阶段反馈和独立前向试算，向 29 个执行器输出限幅力矩；自由基座的运动和足底接触完全由 MuJoCo 积分求出。本文档、[中文技术文档](docs/基于启发式学习的人形机器人空翻模拟.pdf)与[验证报告](reports/README.md)均已完整覆盖全部四种空翻模式及自定义地面调参。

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

### 2.4 四周后空翻（1440° · 12 阶段序列）

在标准平台上，G1 一次离地，在 **841 ms** 内连续完成四周。以双足完全离地为零点，骨盆和躯干都转满四周的首帧在 **+840 ms**，此时最低足底点仍离地 **3.124 mm**。下一毫秒触地，随后双脚没有再同时离开地面。骨盆与躯干的纯腾空净转角分别为 **1440.429°** 与 **1440.899°**。下图取自同一段仿真，逐帧数据见[验证报告](reports/README.md)。

| 1. 单次起跳离地（0 ms） | 2. 第一周高速倒立 | 3. 第一周完成（+273 ms） |
| :---: | :---: | :---: |
| ![1440° 离地](docs/images/flip1440_01_launch.png) | ![1440° 第一周倒立](docs/images/flip1440_02_t1inv.png) | ![1440° 第一周完成](docs/images/flip1440_03_t1end.png) |
| **4. 第二周极限展髋团身** | **5. 第二周完成（+457 ms）** | **6. 第三周高速倒立翻腾** |
| ![1440° 第二周团身](docs/images/flip1440_04_t2inv.png) | ![1440° 第二周完成](docs/images/flip1440_05_t2end.png) | ![1440° 第三周翻转](docs/images/flip1440_06_t3inv.png) |
| **7. 第三周完成（+636 ms）** | **8. 第四周超高速下落旋转** | **9. 四周完成对地（+840 ms）** |
| ![1440° 第三周完成](docs/images/flip1440_07_t3end.png) | ![1440° 第四周翻转](docs/images/flip1440_08_t4inv.png) | ![1440° 四周完成](docs/images/flip1440_09_t4end.png) |
| **10. 1 ms 失撑防护缓冲** | **11. 伸膝与躯干平衡恢复** | **12. 四周后稳态直立** |
| ![1440° 缓冲](docs/images/flip1440_10_absorb.png) | ![1440° 恢复](docs/images/flip1440_11_recover.png) | ![1440° 站稳](docs/images/flip1440_12_stand.png) |

### 2.5 复杂地形与物理遥测

软件内置 8 种地面。按 `/` 可查看当前仿真实测的腾空时间、净转角和逐圈净空。

| 硬质地面（2.5 ms · 1080°） | 低摩擦地面（μ=0.32 · 720°） | 弹性软垫侧视（7 ms · 360°） |
| :---: | :---: | :---: |
| ![硬质地面](docs/images/terrain_hard_1080.png) | ![低摩擦地面](docs/images/terrain_lowfric_720.png) | ![弹性软垫](docs/images/terrain_softmat_side.png) |
| **面朝上坡 +3°（μ=0.90 · 360°）** | **湿滑上坡 +5°（1440° 着地溅水）** | **湿滑下坡 −5°（1440° 着地倒影）** |
| ![面朝上坡](docs/images/terrain_slope3_360.png) | ![湿滑上坡](docs/images/terrain_uphill_1440.png) | ![湿滑下坡](docs/images/terrain_downhill_1440.png) |

按 `7` 和 `8` 切换湿滑上坡和下坡。石板顶面与接触平面共用坡度。镜面相机随观察视角和机器人位置更新，水膜的流动方向随坡向改变。足底八个接触点的运动决定水珠从哪里溅起。逐帧回看时，水珠与动作使用同一仿真时钟。

[着地画面](reports/wet/touchdown.png)　[足底特写](reports/wet/closeup.png)　[上下坡落地近景 · 1/8 速度](reports/wet/contact.mp4)　[湿滑上坡四周慢放](reports/wet/1440.mp4)

[湿坡边界测试](reports/README.md#湿坡边界验证)覆盖两种坡向、四种圈数，共 **64/64** 组通过。四周在 16 组里都只起跳一次，连续腾空 933 至 945 ms。第四周完成时，足底离坡面至少还有 19.376 mm。

石板倒角、水膜和飞溅属于视觉细节。两种湿坡的物理模型仍采用摩擦系数 0.20、接触时间常数 3.5 ms 的斜平面。修改地面参数会改变仿真条件，水珠本身不向机器人施力。

<p align="center">
  <img src="docs/images/ui_telemetry_1440.png" alt="实时物理遥测面板（快捷键 /）" width="76%" />
  <br />
  <sub>应用内按 <code>/</code> 键调出的 1440° 实时物理审计与各圈耗时/足底净空遥测面板</sub>
</p>

---

## 3. 快速开始与交互说明

### 3.1 下载与运行（Windows x64）

本地构建的 1.3 版包含四周空翻、地面参数面板和重新建模的湿滑坡面。仓库已公开的版本见 [Releases 页面](https://github.com/ZHT1235456/heuristic-learning/releases)。
- 双击便携版 `Heuristic Learning.exe` 即可全屏启动。
- 运行 `Heuristic Learning-Setup.exe` 可将软件安装至当前用户目录。

> **运行环境要求**：Windows x64 系统，需支持 WebGL 2 的显卡驱动及 Microsoft Edge WebView2 运行时（安装程序在缺少 WebView2 时可能自动联网补齐）。发布二进制未附加商业数字签名。

### 3.2 快捷键与操作

启动后默认以 0.5x 慢放循环演示 **360°** 后空翻；若系统启用了“减少动态效果”，则默认以暂停状态启动。底部控制栏在闲置 2.8 秒后自动隐藏，移动鼠标、触屏或按 `Tab` 即可唤回。

| 快捷键 | 功能说明 |
| --- | --- |
| `Space` / `R` | 播放或暂停 / 从首帧重新播放 |
| `D` | 在 `360°`、`720°`、`1080°`、`1440°` 之间循环切换，数值兼容时保持当前地面 |
| `←` / `→` | 暂停并前后步进 `16 ms`；按住 `Shift` 时逐毫秒（`1 ms`）精细微调 |
| `Home` / `End` | 跳转至首帧 / 末帧 |
| `1` – `8` | 切换 8 种预设地面（详见下表） |
| `G` | 打开地面参数面板，支持拖动滑块和直接输入 |
| `Esc` | 放弃本次编辑或取消自定义试算，保留上一次成功的动作 |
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

### 3.4 自定义地面

按 **`G`** 或从地面菜单选择「调整参数…」。选择基准地面后，可以同时修改三项数值。拖动滑块、点击两端数值或在右侧输入框键入数值。点击「应用参数」才开始试算。「恢复预设」将面板里的数值还原到所选基准，关闭面板会放弃本次编辑。

| 参数 | 360° 范围 | 720° / 1080° / 1440° 相对基准的范围 | 步长 |
| --- | ---: | ---: | ---: |
| 摩擦系数 | 0.15 至 1.25 | ±0.01 | 0.001 |
| 接触时间常数 | 2.2 至 10 ms | ±0.05 ms | 0.005 ms |
| 坡度 | −5° 至 +5° | ±0.05° | 0.005° |

时间常数越大，接触越软。正坡度表示机器人面向上坡。基准地面决定外观。选择湿滑坡面后，即便调到水平，也会保留水膜，此时水膜停止沿坡流动。多周模式的范围随基准地面变化。若切换周数时当前数值超出可调范围，软件先显示新范围和基准值，等待确认。按 `/` 查看当前生效的数值、腾空时间和质心峰值。

![地面参数面板](docs/images/ui_terrain_panel.png)

**可输入的组合不保证都能成功。** 软件保留原场景，直至当前参数的仿真通过检查。遇到未通过的组合，面板会重新显示这组数值。软件预存了部分边界组合的关节控制修正量，仍会从初始姿态重新做物理仿真。[打包版复核的 192 组边界参数](reports/inputs.csv)都能复现离线求解的腾空时间和转角。其他自定义多周动作需要在本机试算，四周可能耗时数分钟或更久，可点击「取消」或按 `Esc`。同一次运行中，最近 12 个成功的结果可直接重播。地面菜单里的「自定义」可重新选择上一次成功的设置。

---

## 4. 控制原理与代码架构

1. **单周空翻（360°）**：采用 9 阶段状态机（`ready → load → push → launch → tuck → open → absorb → recover → stand`）。当质心竖直速度 $v_z$ 首次转负时，在独立 `MjData` 中执行最多 4 次前向试算，依据质心绕两踝中点的矢状面比角动量 $h_{\text{ankle}} = H_{\text{com}}/m + \Delta z \cdot v_x - \Delta x \cdot v_z$ 动态修正展体时机与踝关节角。
2. **多周空翻（720° / 1080° / 1440°）** 共用同一控制器。控制器按摩擦系数、接触时间常数和坡度对 8 组离线标定值连续插值。起跳和落地使用俯仰与关节反馈，飞行中控制团身和展体。四周模式在触地后向前试算 1 ms，预测到足底即将失去全部支撑时用限幅力矩调整踝、膝。局部扰动导致首次试算失败时，在独立的物理状态中修正动作，再从初值验证。
3. **验证结果** 覆盖 8 种地面 × 4 种圈数。常规仿真、9.5 秒延长仿真和禁止读取地名与材质的测试均通过 **32/32**。单周在 175 点网格上由 122/175 提升至 **175/175**，6 个测试集共 **688/688**。开启局部修正后，双周和三周的单参数扰动由 7/96 提升至 **96/96**，四周由 0/48 提升至 **48/48**。三参数同时变化的 48 次多周测试和 32 次滑块取样测试均通过。部分四周动作在落地前仅余 1 ms，详见[验证报告](reports/README.md#地面参数变化)。结果仅适用于所测参数。

| 核心模块 | 功能职责 |
| --- | --- |
| [src/sim/controller.ts](src/sim/controller.ts) | 底层 29 关节 PD 力矩伺服 `MotorBank` 与单周状态机 `FlipController` |
| [src/sim/planner.ts](src/sim/planner.ts) | 斜面法向净空几何 `ContactPlane` 与孤立状态展体前向预测器 `predictor` |
| [src/sim/references.ts](src/sim/references.ts) | 单周关节参考轨迹、坡度法向对齐与低摩擦补偿 |
| [src/sim/multiple/controller.ts](src/sim/multiple/controller.ts) | 720° / 1080° / 1440° 起跳、三维团身飞行、着地缓冲与站稳恢复控制 |
| [src/sim/multiple/program.ts](src/sim/multiple/program.ts) | 按物理量对标定参考做连续插值，控制器不读取场景编号、名称和材质 |
| [src/sim/multiple/support.ts](src/sim/multiple/support.ts) | 四周触地后预测足底脱离，试算踝、膝修正力矩 |
| [src/sim/multiple/adapt.ts](src/sim/multiple/adapt.ts) | 双周、三周的蹬地试算、展体校正和落地试算，必要时与四周共用离地修正 |
| [src/sim/multiple/release.ts](src/sim/multiple/release.ts) | 分两段修正蹬地动作，细化脚尖离地前的力矩 |
| [src/sim/multiple/fold.ts](src/sim/multiple/fold.ts) | 检查收臂时的关节余量，必要时调整腰部力矩 |
| [src/sim/multiple/four.ts](src/sim/multiple/four.ts) | 四周蹬地、收腿、展体、接触前后力矩修正的独立试算 |
| [src/sim/audit.ts](src/sim/audit.ts) 与 [rotation.ts](src/sim/rotation.ts) | 腾空、落地、转角、可视姿态与守恒量核验 |
| [src/ui/terrain.ts](src/ui/terrain.ts) 与 [parameters.ts](src/ui/parameters.ts) | 地面参数面板、数值边界与切换动作时的兼容性检查 |
| [src/sim/client.ts](src/sim/client.ts) | 取消后台试算与管理最近的成功结果 |
| [src/sim/physics.ts](src/sim/physics.ts) | MuJoCo WASM 初始化、1 kHz RK4 步进、足底接触监测与逐帧录制 |
| [src/view/wet.ts](src/view/wet.ts)、[倒影](src/view/reflection.ts)和[水珠](src/view/spray.ts) | 湿滑坡面的几何、镜面反射与接触效果 |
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
| `npm test` | 运行物理约束、复现性及 32 组 9.5 秒延长稳态单元测试 |
| `npm run test:ui` | 基于无头 Edge 自动验证全部 32 组动作和地面组合、界面交互与离线资源 |
| `npm run verify:inputs` | 在 Edge 中逐项检查打包后的 Worker 是否能复现边界条件下的修正量、飞行时间与转角 |
| `npm run verify:sliders` | 按多周模式的滑块范围取 1/4 或 3/4 处的数值，8 个组合分别测试 4 种圈数 |
| `npm run verify:wet` | 在两种湿坡上组合三个参数的端点，测试 4 种圈数。单周坡度按界面限在 ±5° 内 |
| `npm run verify:flips` | 重算 4 种动作 × 8 种地面的标准及延长仿真并导出 CSV |
| `npm run verify:blind` | 打乱 8 种地面的顺序并禁止读取名称与材质，检查全部 32 对仿真的每个数据字节是否相同 |
| `npm run baseline:local` / `npm run verify:local` | 对比双周与三周在 96 次局部单参数微调下的消融结果 |
| `npm run verify:mixed` | 运行双周和三周的 32 次三参数混合扰动测试 |
| `npm run baseline:quad-local` / `npm run verify:quad-local` | 比较四周在 48 次单参数扰动下关闭和开启在线修正的结果 |
| `npm run verify:quad-mixed` | 运行四周的 16 次三参数混合扰动测试 |
| `npm run prepare:inputs` | 对单参数边界和湿坡组合边界从头试算。经再次积分且逐字节相同后，保存控制修正量供打包使用 |
| `npm run baseline` / `npm run verify` | 对比单周在 175 组网格及全部 688 次广域地形中的通过率 |

---

## 6. 仿真边界声明与开源许可

> **重要声明**：所有实验均基于理想平面、理想全状态反馈及已知地面参数完成，未包含真机传感器噪声、通信延迟、电机热/电池限制或非结构化复杂地形。**本项目仅用于动力学仿真与算法研究，不连接任何实体机器人，亦不用于推算真机成功率。**

- 宇树 G1 29 自由度物理与几何模型源自 [unitree_mujoco](https://github.com/unitreerobotics/unitree_mujoco/tree/1eb6642e3f3fdfb7fb13a9794fd6a2dd93ea0e7d/unitree_robots/g1)，遵循 [BSD-3-Clause](licenses/Unitree-BSD-3-Clause.txt) 许可协议。
- 全部第三方开源组件许可声明见 [licenses/](licenses) 目录及软件内“操作说明”面板。
