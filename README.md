# Lidar Studio · 光学测振

Lidar Studio 是一套 Windows x64 激光测振软件，包含 Qt 图形界面和 C++ 控制台程序。它从 OSP 设备读取连续位移，实时计算 FFT，显示振动谱峰，并支持原始位移回放和结果导出。

![Lidar Studio 模拟演示，显示位移波形、幅度谱和候选主频趋势](docs/qt-demo.png)

截图来自 159 Hz 模拟正弦信号。实测频率由采集数据计算。

## 安装并开始使用

1. 在 [GitHub Releases](https://github.com/YBBZY-eng/laser-vibrometer/releases/tag/v1.0.0) 下载 `LaserVibrometer_Setup_v1.0.exe`。安装程序面向 Windows 10 1809 或更新版本及 Windows 11 x64。安装到 Program Files 需要管理员权限。
2. 在开始菜单打开 **Lidar Studio → 模拟演示**。无需连接设备即可查看单频、双频、扫频、噪声和静止信号，测试缩放、回放或导出。
3. 实测时通过网口连接设备，让电脑和设备处于同一网段。选择 **真实设备**，填写设备 IP（默认 `192.168.1.2`），点击 **连接 / 准备**，随后点击 **开始测量**。
4. 等待完整的连续窗口。默认窗口为 **2 秒**，目标更新间隔为 **0.5 秒**。结束时点击 **停止 / 断开**。

安装包包含运行所需的 Qt、设备通信 DLL 和 Visual C++ x64 运行库安装程序。可用 PowerShell 核对下载文件的 SHA256：

```powershell
Get-FileHash .\LaserVibrometer_Setup_v1.0.exe -Algorithm SHA256
```

v1.0.0 的 SHA256 为 `42FD5947EDBE5B5D0FF587105658FAE64221031CF5A2E56E20237CF4DA1FE7FB`。安装程序未做 Authenticode 签名。完整安装、连接和验收步骤见 [目标电脑检查清单](deployment/TARGET_PC_CHECKLIST.md)。

## 图形界面

| 功能 | 操作和输出 |
| --- | --- |
| 实时波形 | 显示激光方向上的位移，可切换原始位移和去均值显示。 |
| 幅度频谱 | 显示单边幅度谱，并标注最多 5 个候选谱峰。 |
| 主频趋势 | 显示最近 5 分钟的最强局部谱峰。仅同一连续段中相邻且突出的候选点连线。 |
| 图表操作 | 滚轮缩放横轴，Ctrl + 滚轮缩放纵轴，左键拖动平移，双击复位。 |
| 文件回放 | 选择连续位移 `.bin` 文件，支持暂停、继续和定位。 |
| 保存数据与图表 | 导出当前完整窗口、统计和趋势 CSV，以及波形、频谱、趋势三张 PNG。 |

连接后，程序从设备读取实际采样率。窗口参数在下次开始时生效，每个窗口需包含 1024 至 800 万个采样点。遇到 tick 不连续、无效包或饱和，程序重新积累完整窗口，等待期间将旧图标为历史数据。

## 控制台

控制台可持续打印多个候选峰，也可执行单次采集或离线复算。在同一 [Release](https://github.com/YBBZY-eng/laser-vibrometer/releases/tag/v1.0.0) 下载 `Lidar_CLI_v1.0.0_win-x64.zip` 并解压。控制台需要 Visual C++ x64 运行库，GUI 安装包也会按需安装它。以下命令假设当前目录包含 `Lidar.exe` 和 `osp_lidar_net.dll`。

```powershell
# 默认 IP、2 秒窗口、每 0.5 秒更新、最多 5 个候选峰
.\Lidar.exe

# 4 秒窗口，每秒更新，最多显示 8 个候选峰
.\Lidar.exe 192.168.1.2 4 1 8

# 单次采集 10 秒，保存汇总 CSV 和连续位移 .bin
.\Lidar.exe --once 192.168.1.2 10

# 回放文件，并将峰搜索限制在 140–180 Hz
.\Lidar.exe --replay recording.bin --band 140 180
```

持续模式按 **Q** 或 **Ctrl+C** 停止。仅在指定 `--band lowHz highHz` 时限制搜索频段，上限须小于采样率的一半。

## 测量和 FFT

光学设备解调目标沿激光方向的位移。软件使用 SDK 的 `rem_angle` 作为位移输入，工程按 μm 标度输出。SDK 的 `amp` 是光信号幅度。精确的物理幅值依赖设备标定、对焦和测量方向。

1. 解析设备采样率和包间 tick。对有效数据检查时间连续性、包长、饱和及非有限数值。
2. 对连续位移去直流和线性趋势，施加 Hann 窗并执行 FFT。
3. 在约 `3/T` 以上寻找局部谱峰，按窗口长度排除过近的重复候选，并插值估计峰值频率。
4. 将最强局部谱峰作为主频候选。其局部对比达到 6 时标为突出候选。复杂信号中的最强分量可能是谐波，也可能随各频率的振幅变化而切换。

`T` 是实际记录时长。`1/T` 表示记录频率间隔，补零会加密 FFT 采样网格。默认 2 秒窗口的间隔为 **0.5 Hz**，搜索下限约为 **1.5 Hz**。需要观察更低或更接近的频率时，可延长窗口，同时考虑刷新耗时。正弦分量的单边振幅为峰值，峰峰值为其两倍。界面 RMS 和峰峰值来自去趋势后的完整时域窗口。

## 数据格式

| 文件 | 内容 |
| --- | --- |
| `*.bin` | 小端 64 位浮点二进制。第一个 `double` 为采样率（Hz），其后依次为连续位移样本（μm）。 |
| `*.csv` | 窗口采样率、时长、候选频率、振幅、RMS 和异常计数。控制台和 GUI 的列由各自导出定义。 |
| `*_trend.csv` | 会话时间（s）、候选与突出状态、频率（Hz）、振幅（μm）、连续段编号。 |
| `*_wave.png`、`*_spectrum.png`、`*_trend.png` | GUI 当前视图及数据来源标记。 |

BIN 不含逐包时间戳或设备标识。回放时按记录采样率处理，文件长度必须覆盖所选窗口。

## 从源码构建

已验证的环境为 **Visual Studio 2026 x64**（桌面 C++、MSVC v145、Windows SDK）、**Qt 6.11.2 MSVC x64** 及 VS 自带的 CMake。GUI 工程声明的 Qt 最低版本为 6.8。CMake 还需支持 `Visual Studio 18 2026` 生成器。

从仪器供应商取得匹配的 x64 OSP SDK。在仓库根目录放置以下目录结构，或将 `LidarSdkDir`／`LIDAR_SDK_DIR` 指向已有 SDK。

```text
SDK/
├── include/
│   ├── lib_def.h
│   └── lib_lidar_net.h
├── lib/osp_lidar_net.lib
└── dll/osp_lidar_net.dll
```

控制台可直接打开根目录 [Lidar.slnx](Lidar.slnx)，选 **Release / x64** 后生成。也可以在 Visual Studio x64 开发者命令行运行：

```bat
msbuild Lidar.slnx /p:Configuration=Release /p:Platform=x64
x64\Release\Lidar.exe --help
```

在 PowerShell 中，从仓库根目录构建 GUI。先将示例中的 Qt 路径替换为本机实际路径：

```powershell
$qt = 'C:\Qt\6.11.2\msvc2022_64'
$env:Path = "$qt\bin;$env:Path"
Set-Location gui
cmake --preset windows-x64 "-DCMAKE_PREFIX_PATH=$qt"
cmake --build --preset release
.\build-qt611\Release\LidarQt.exe --demo
```

SDK 在其他目录时，向 CMake 配置命令增加 `-DLIDAR_SDK_DIR=C:/path/to/SDK`。生成后可用 VS 打开 `gui/build-qt611/LidarQt.slnx`，也可通过 Qt Creator 打开 `gui/CMakeLists.txt` 并选择 x64 MSVC 套件。独立部署需要收集 Qt 运行库和平台插件，参见下方打包章节。

## 源码目录

| 位置 | 内容 |
| --- | --- |
| [Lidar/](Lidar) | Visual Studio 控制台、设备采集类、连续窗口缓冲、时序和 FFT。 |
| [gui/](gui) | Qt 主窗口、后台处理引擎、绘图与 GUI 自动化测试。 |
| [tests/](tests) | 算法、设备采集类测试以及真实设备连接诊断。 |
| [examples/](examples) | 早期 SDK 回调和连接示例，独立保存，当前程序不调用。 |
| [deployment/](deployment) | Inno Setup 安装器源码、依赖检查和目标机验收。 |
| [docs/](docs) | 模拟演示界面截图。 |

## 验证、排查和打包

在 Visual Studio x64 开发者命令行，从仓库根目录运行：

```bat
tests\build_and_test.cmd
tests\build_meter_tests.cmd
```

第一项无需 OSP SDK，覆盖 FFT 及采集缓冲。第二项需要 SDK 头文件，使用测试替身验证连接失败、开始停止、断包恢复和单次模式。GUI 在 Qt `bin` 已加入 PATH 的环境下运行：

```powershell
ctest --test-dir gui/build-qt611 -C Release --output-on-failure
```

设置 `LIDAR_TEST_RECORDING` 指向自有的连续位移 BIN 可加跑回放一致性测试。需要直接读取真实设备的连接及包参数时，运行 `tests\diagnose.cmd`（默认设备 IP `192.168.1.2`）。

| 现象 | 排查 |
| --- | --- |
| 连接失败或没有数据 | 核对设备地址、网卡子网、设备供电和 SDK 版本，查看状态区或运行诊断。 |
| 连续窗口长时间收不满 | 看断包、无效包、饱和计数。尝试缩短窗口，检查网线、回光和设备设置。 |
| 有位移但没有突出主频 | 查看时域和背景谱。慢漂移、弱周期信号、间歇振动或窗口周期数不足都会影响候选峰。 |
| 回放报窗口过长 | 把窗口设置为不超过 BIN 实际时长。 |
| 找不到 Qt 平台插件 | 开发运行时使用对应 Qt 套件的 PATH，分发时保留 `platforms/qwindows.dll` 等运行依赖。 |

安装包由 [Build-Installer.ps1](deployment/Build-Installer.ps1) 和 [LaserVibrometer.iss](deployment/LaserVibrometer.iss) 生成。重建 v1.0.0 需要 Qt 6.11.2 的 MSVC 套件及对应源码、脚本支持的 VC++ 运行库版本、Inno Setup 以及设备 SDK 的再分发授权。将参数替换为本机安装路径：

```powershell
.\deployment\Build-Installer.ps1 -QtRoot $qt -VisualStudio $vs -SdkRoot $sdk -Iscc $iscc -OspRedistributionAuthorized
```

输出位于 `dist/installer/`。安装和离线测试可确认程序流程。实机测量精度需在实际光路和装夹下用已知频率及位移振幅的振动源校验。

## 权利和第三方组件

项目目前未声明开源许可证。构建所需的 OSP SDK 头文件和导入库请向设备供应商获取。安装包内的设备 DLL、Qt 和 Microsoft 运行库适用各自的条款，详见 [第三方组件说明](deployment/THIRD_PARTY_NOTICES.txt)。安装包附有对应 Qt 源码、许可文本和组件清单。
