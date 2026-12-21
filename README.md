# pid_v2

[![License: MITNC-1.0](https://img.shields.io/badge/License-MITNC--1.0-red.svg)](LICENSE)

基于 **STM32F407VET6** 与 **FreeRTOS** 的大疆 **M3508 P19 + C620** 单轴位置伺服控制固件。通过参考轨迹整形、位置-速度双环串级 PID 与到位保持状态机，实现高精度、低超调且静置无抖动的位置控制，并支持串口在线调参、VOFA+ 波形监控及 Python 自动化测试。

## 核心特性

- **1 kHz 闭环控制**：FreeRTOS 任务以 `1 ms` 周期运行，基于 1/16 输出轴细计数（`131072 count/rev`，减速比 `187:3591 ≈ 1:19.203`）执行最短路径寻角。
- **三条抗抖动设计**：
  1. **参考轨迹整形**：目标角度先经过加速度与制动曲线受限的参考轨迹生成器，避免目标跳变造成电流尖峰。
  2. **微分对测量值求导**：速度环微分项作用于实测转速变化（`-Kd * Δv`），消除设定值突变带来的微分冲击。
  3. **到位保持状态机**：进入 `±pos_db` 死区后切入保持状态，清零位置环比例项并保留慢速积分与电流变化率限幅，消除静摩擦引起的粘滑极限环抖动。
- **CAN 掉线保护**：超过 `20 ms` 未收到电调反馈帧（`0x203`）时自动撤电流、清积分并将目标对齐到当前实际位置。
- **串口在线调参 & VOFA+ 波形**：支持 `USART1`（`115200 8N1`）实时修改 17 项控制参数，并以 `500 Hz` 输出 JustFloat 二进制波形。

## 实测指标（默认参数，M3508 P19 + C620，500 Hz 录波）

| 指标 | 实测表现 |
| --- | --- |
| 上升时间（10%–90%） | 44 ms（20°）/ 50 ms（25°）/ 66 ms（45°）/ 92 ms（90°） |
| 超调量 | ≤ 0.20% |
| 调节时间（±0.1°） | 126–292 ms |
| 稳态误差 | ≤ 0.055° |
| 双向重复精度 | ≤ 0.07° |
| 到位静置抖动 | 多数 0.0000°，最差 0.074° |

## 硬件与通信约定

- **主控**：STM32F407VET6（CubeMX 工程 `pid_v2.ioc`）
- **电机与电调**：DJI M3508（P19 减速箱）+ C620 电调，**默认电调 ID 为 3**
  - 控制帧 ID：`0x200`（数据段 `data[4..5]` 对应 3 号电机电流）
  - 反馈帧 ID：`0x203`（CAN1 过滤器精确匹配 `0x203`）
- **串口（USART1）**：`PA9`（TX）/ `PA10`（RX），`115200 8N1`
- **坐标系**：上电瞬间的输出轴位置自动归零（相对上电位置 `0°`），默认目标 `0°` 即原地保持。

## 串口命令协议

所有命令均以 `!` 结尾（参数名区分大小写）：

| 命令格式 | 示例 | 说明 |
| --- | --- | --- |
| `=角度!` | `=90!`、`=180.5!` | 设定输出轴目标角度（范围 `0 ~ 360°`，自动走最短路径） |
| `$参数名=值!` | `$posKp=0.75!`、`$profA=30000!` | 在线修改参数并立即生效，越界自动限幅 |
| `$wave=N!` | `$wave=2!` | 切换 VOFA+ JustFloat 波形通道组（`0` 误差/角度、`1` 速度指令/实测、`2` 参考/实际位置、`3` 电流/转速、`4` 积分/总电流） |

常用可调参数包括：`posKp`、`posKd`、`spdMax`、`spdKp`、`spdKd`、`spdKi`、`spdKf`、`iMax`、`curMax`、`profV`、`profA`、`profEn`、`posDb`、`holdKi`、`holdRt`、`holdRm`、`wave`（默认值与限幅见 `Core/Src/main.c` 中的 `param_tbl[]`）。

## 编译与烧录

工程内置通用 ARM GCC CMake 模板（`CMakeLists.txt` + `cmake/gcc-arm-none-eabi.cmake`）：

```bash
cmake -S . -B build -G Ninja
cmake --build build
```

Windows 下也可在调整工具链路径后直接双击 `build_and_flash.bat`，一键完成 CMake 配置、Ninja 编译及 OpenOCD（CMSIS-DAP）烧录。

## 上位机测试工具（`tools/`）

需安装 `pyserial`（`pip install pyserial`）：

| 脚本 | 用途 | 示例命令 |
| --- | --- | --- |
| `tools/step_test.py` | 单角度阶跃响应测试，计算上升时间、超调、调节时间与稳态误差，支持导出 CSV | `python tools/step_test.py --port COM7 --angle 90` |
| `tools/jitter_survey.py` | 多角度静置保持抖动普查（统计峰峰值 `ptp` 与标准差） | `python tools/jitter_survey.py --port COM4` |
| `tools/perf_table.py` | 多角度综合性能表（一次录波同时统计动态响应与静置抖动） | `python tools/perf_table.py --port COM4` |

## 项目结构

```text
pid_v2/
├── Core/                  # STM32 应用源码（核心控制逻辑在 Core/Src/main.c）
├── Drivers/               # STM32F4 HAL 与 CMSIS 驱动
├── Middlewares/           # FreeRTOS 中间件
├── cmake/                 # arm-none-eabi 交叉编译工具链配置
├── tools/                 # Python 串口阶跃与抖动测试脚本
├── CMakeLists.txt         # 通用 STM32 CMake 构建脚本
├── build_and_flash.bat    # Windows 一键编译 + CMSIS-DAP 烧录脚本
└── pid_v2.ioc             # STM32CubeMX 配置文件
```
