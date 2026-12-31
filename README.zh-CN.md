# ETS2 SatNav HUD

[English](README.md) | 简体中文

ETS2 SatNav HUD 为《欧洲卡车模拟 2》提供贴合道路的导航轨迹与航空仪表风格的挡风玻璃抬头显示（HUD）。它结合游戏实时遥测、ETS2LA SDK 导航数据、本地预处理的地图几何信息以及 Prism3D 原生渲染。

当前测试环境为 ETS2 1.62.4.2、Windows x64、DirectX 11 和驾驶员视角。

## 主要功能

- 贴合道路的三维导航箭头，按道路曲率显示颜色，保留路口几何形状并提前引导变道。
- 挡风玻璃 HUD，显示速度、航向、姿态、导航以及车头朝上的小地图，支持调整位置、大小、透明度和颜色。
- 随 Windows 外部音频低频节拍变化的导航轨迹发光与抬升动画。
- 未打转向灯偏离车道时的方向性光效，以及适用于持续巡航的轨迹变形模式。

## 安装

1. 退出 ETS2，将发布版 ZIP 解压到任意文件夹。如尚未安装 .NET 10 运行时，请先安装，以便预处理地图。
2. 在 PowerShell 中运行 `Install.ps1`，按提示输入 ETS2 游戏安装目录。若游戏安装目录下的 `bin\win_x64\`（即 `eurotrucks2.exe` 所在目录）尚无 `ets2_satnav.ini`，安装程序会自动复制随附配置；升级时会保留现有配置。
3. 启动 ETS2，在 MOD 管理器中启用 **ETS2 SatNav Driving Trace**，进入驾驶员视角并设置导航目的地。

安装程序会根据本机游戏和 DLC 生成导航缓存。正常游戏时仅需运行 ETS2。游戏、地图或 DLC 更新后，请重新安装以刷新缓存。

## HUD 显示

编辑 ETS2 安装目录下的 `bin\win_x64\ets2_satnav.ini`（与 `eurotrucks2.exe` 同目录）可单独控制各项显示内容，无需退出游戏即可重新加载配置。`1` 表示显示，`0` 表示隐藏。

```ini
[hud]
show_roll = 1
show_pitch = 0
show_map = 1
show_heading = 1
show_flight_path_marker = 0
show_boresight = 0
show_combiner_brackets = 1
```

`show_map` 显示周边道路及路口，地图始终车头朝上。距离环表示游戏坐标中的 50 米和 100 米范围，当前导航路线使用强调色。未设置导航路线时仍可显示道路。设为 `0` 可恢复原有 SATNAV 布局。

`show_roll` 控制横滚刻度与指针，`show_pitch` 控制人工地平线与俯仰刻度，`show_heading` 控制航向刻度带与数字航向。

在 `[hud]` 中将 `enabled` 设为 `0` 可关闭挡风玻璃 HUD。驾驶时可使用以下快捷键调整位置。

| 快捷键 | 调整内容 |
| --- | --- |
| Ctrl + Alt + 方向键 | 水平及垂直位置 |
| Ctrl + Alt + Page Up / Page Down | 前向距离 |
| Ctrl + Alt + 加号 / 减号 | 缩放比例 |
| Ctrl + Alt + 0 | 重置 HUD 位置 |

`[hud.colors]` 支持十六进制 RGB 颜色。完整参数请参阅随附的[配置文件](ets2_satnav.ini)。

## 导航轨迹

编辑 ETS2 安装目录下的 `bin\win_x64\ets2_satnav.ini`。插件会在加载时补全缺失设置，并在驾驶过程中检测配置变更。

```ini
[driving_line]
lead_distance_m = 200
lane_change_distance_m = 100
arrow_length_m = 0.90
arrow_interval_m = 1.00
```

距离使用米为单位的正数。变道斜线至少提前 10 秒的行驶距离开始；若设置的提前距离更大，则使用该距离。提前距离始终不小于变道斜线长度。以 90 km/h 行驶时，默认在出口前 250 米开始变道，并在出口前 150 米完成。

箭头长度预设为 `0.45`、`0.90`、`1.35` 和 `1.80` 米。箭头间隔可调，最小为 `0.50` 米。建议间隔不小于箭头长度，避免箭头重叠。这两项设置均可在驾驶中重新加载。

导航轨迹沿道路形状生成，即使横跨多个车道也只使用一段连续斜线，距离不足时会缩短变道过程。选定车道后，规划器还会检测路线自身的突然横向偏移，包括只有一条连接线的路口，并应用相同的提前距离和变道距离进行修正。

几何检测查找 35 米内、横向偏移 1.5–14 米、航向变化至少 10° 且随后恢复到与进入方向相差 5° 以内的路段。持续转向新方向的弯道保留原地图形状。由于检测仅依赖路线几何形状，较急的连续反向弯道也可能被识别为变道。

### 音频响应轨迹

在 `[driving_line]` 中启用 `audio_reactive = 1` 后，Windows 共享模式下外部音频的低频节拍会触发沿导航轨迹传播的发光与抬升脉冲。ETS2 自身音效会被排除。同一配置段内可调整灵敏度、低频截止频率、总强度（`audio_intensity`）、传播速度、脉冲长度及距离衰减。`audio_glow_intensity`、`audio_lift_intensity` 和 `audio_thread_intensity` 分别控制箭头发光、抬升及中心细线闪烁的强度倍率（0 为关闭，1 为默认值，更大的数值可增强效果）。

### 防疲劳与巡航轨迹变形

`anti_fatigue` 和 `lane_drift_alert` 控制未打转向灯偏离车道时的方向性光效。稳定巡航时，`[cruise_transform]` 支持以下三种轨迹变形模式。

| 模式 | 效果 |
| --- | --- |
| `split_wing` | 每个箭头向车道两侧分离并向上倾斜 |
| `unzip` | 相邻箭头交替向车道左右两侧移动 |
| `condense` | 箭头聚合为间隔分布的节奏标记 |

在 `mode` 中以逗号分隔多个模式，例如 `mode = split_wing, unzip, condense`，即可按随机顺序轮换。通过 `hold_min_s` 和 `hold_max_s` 设置每种模式的随机保持时间范围，通过 `switch_min_s` 和 `switch_max_s` 设置每次非线性平滑切换的随机时长范围。仅设置一种模式时，巡航期间将始终保持该模式。

设置 `sequence_override = 1` 和 `sequence = condense, split_wing, unzip` 可按指定顺序循环，保持及切换时间仍随机。序列可以包含重复模式。将 `sequence_override` 设为 `0` 可恢复 `mode` 中的模式选择。

前方出现变道、转弯等导航动作，或转向幅度过大、车速下降、触发车道偏离提示时，轨迹会平滑恢复正常形态。在 `[cruise_transform]` 中将 `enabled` 设为 `0` 可关闭此功能。

## 一键部署

退出 ETS2 后，双击 [Deploy.cmd](Deploy.cmd) 进行常规更新。游戏、地图或 DLC 变更后，使用 [Deploy-Full.cmd](Deploy-Full.cmd) 重新生成导航缓存。两者均会构建、测试、安装并校验 MOD。游戏安装路径及部署细节请参阅[部署文档](DEPLOYMENT.md#one-click-deployment)（英文）。

## 从源码构建

开发环境需要 Windows x64、安装了「使用 C++ 的桌面开发」工作负载及 Windows SDK 的 Visual Studio、CMake 3.24 或更高版本、.NET 10 SDK、Git、Python 3、NumPy 和 Pillow。安装和游戏需要 ETS2。项目使用 Git 子模块固定外部依赖版本。

- `third_party/BackingLanePrediction` — [源代码](https://github.com/robertBojor/Reverse-Overlay---Guide-Lines---ATS)，提交 `3b4697d46ae15b378466642eb24fef22bf4e1ee5`。
- `third_party/TruckLib` — [源代码](https://github.com/ETS2LA/TruckLib)，提交 `f51328b336acc134a7d29c7d8edb76c597c34416`，与 ETS2LA 子模块匹配。
- `third_party/imgui` — [Dear ImGui](https://github.com/ocornut/imgui)，版本 `v1.93.1`。
- `ETS2LA` — [源代码](https://github.com/ETS2LA/ETS2LA)，`ETS2LA/Assets/SDKs/` 包含适配游戏版本的 `ets2la_plugin.dll`。

在仓库根目录初始化固定版本的子模块并构建安装包。

```powershell
git submodule update --init --recursive
python -m pip install numpy Pillow
.\tools\build.ps1
.\build\package\Install.ps1
```

构建还会生成 `build/ETS2-SatNav-0.3.zip`，其中包含游戏插件、SDK、资源 MOD、MapPrep 与安装程序。导航缓存根据本地游戏文件在安装时生成。

## 故障排查与卸载

日志位于用户文档目录下的 `Euro Truck Simulator 2/ets2_satnav.log`。若导航轨迹未显示，请确认 MOD 已启用、已设置导航目的地且安装的 SDK 与游戏版本匹配。更多排查及安装校验方法请参阅[部署文档](DEPLOYMENT.md)（英文）。

卸载时先退出游戏，从游戏目录的 `bin/win_x64/plugins` 中删除 `ets2_satnav.dll` 和 `satnav/navigation.bin`，删除 `bin/win_x64/ets2_satnav.ini`，并在 MOD 管理器中停用及删除游戏 MOD 目录内的 `ets2_satnav.scs`。已有的 ETS2LA SDK 可以继续供其他 MOD 使用。

## 致谢

- 原生渲染与原始轨迹模型来自 [Backing & Lane Prediction](https://github.com/robertBojor/Reverse-Overlay---Guide-Lines---ATS) 和 [Reverse Posture Assistant](https://github.com/yyysheng/ATSmods)，采用 MIT 许可证。渲染器、MinHook 及 SCS SDK 的许可声明位于 `third_party/BackingLanePrediction/LICENSE` 和其 `third_party/licenses` 目录。
- 地图预处理使用 [TruckLib](https://github.com/ETS2LA/TruckLib)，采用 GPL-2.0 许可证，其许可声明及依赖声明位于相应源代码与安装包目录。
- 导航数据来自 [ETS2LA 游戏端 SDK](https://gitlab.com/ETS2LA/ets2la_plugin)，来源记录位于 `ETS2LA/Assets/SDKs/`。
- HUD 渲染使用 [Dear ImGui](https://github.com/ocornut/imgui)，采用 MIT 许可证。

缓存与记录的路线均为 `build/` 下的本地测试数据，由已安装游戏重新生成。

## 许可证

本项目自身源代码采用 [GNU 通用公共许可证 v2.0](LICENSE)。第三方依赖继续适用各自的许可证。
