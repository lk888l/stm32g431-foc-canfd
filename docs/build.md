# 构建与维护

需要支持 C++23 的 Arm GNU `arm-none-eabi` 工具链、CMake ≥3.25、Ninja、Python ≥3.10。Host 使用本机 GCC。HAL/CMSIS、FreeRTOS、CANopenNode 均在仓库中，不在构建时下载。

```powershell
./tools/build.ps1 -Preset Host -Fresh
./tools/build.ps1 -Preset Bringup -Fresh
./tools/build.ps1 -Preset Bench -Fresh
./tools/build.ps1 -Preset Debug -Fresh
./tools/build.ps1 -Preset Release -Fresh
python -m unittest discover -s tools -p 'test_*.py'
```

`build.ps1` 检查 OD 生成一致性、第三方哈希、引脚/外设配置约束，构建并运行 CTest 或检查 ELF 静态分配和中断归属。更换工具链或复制旧缓存后用 `-Fresh`。Bringup 使用 SWD 邮箱且编译时禁止电机输出；Bench 保留 SWD 传输并允许显式运动；Debug/Release 使用物理 CAN。

## 烧录与只读验证

构建不会自动烧录。使用目标 preset 的 ELF/HEX，仅擦写映像覆盖的页，保留 `0x0801F000..0x0801FFFF` 参数区。首次迁移先备份原 Flash。程序映像不包含本机校准数据，显式保存与版本兼容性见[协议](protocol.md#102-保存范围与生效时机)。

```powershell
openocd -f tools/rollercan-openocd.cfg
python tools/hardware_probe.py --elf build/Bringup/canopen_foc.elf --samples 100 --output .work/probe.json
python tools/stlink_bench.py --elf build/Bringup/canopen_foc.elf inspect
```

诊断工具仅请求快照；不暂停 MCU、不发送校准或使能命令。与固件不匹配的 ELF 会提供错误地址，必须使用同一构建产物。Bringup 通过内部 64 B CAN-FD+BRS 回环检查 FDCAN，`can_loopback=1` 表示通过，2 为失败；不验证外部收发器、终端电阻或总线 ACK。

## Bench 运动采集

Bench 的 Python 运动工具在 NMT Start 前开启 600 ms 超时停机。台架停止发送 SDO 下载时，板端通过 NMT Stop 关桥。只读快照不续期。物理 CAN 的通信超时策略见架构文档。连续轨迹和 PWM 峰值记录的用法见[第三轮台架记录](motor-response.md)。

校准期间保持 Pre-operational。新版 Bench 的 `stlink_bench.py calibrate` 和 `precision_calibration.py run` 单独启用 600 ms 校准超时，主机需要持续请求新快照。若调试连接停顿，板端中止校准并关桥。重新连接后先检查故障、校准状态和桥输出，复位可重新载入已保存的参数。多轮校准工具只更新 RAM，不会自动保存。

## CubeMX 状态

工程保留 CubeMX **6.17.0 / STM32CubeG4 V1.6.3** 配置。2026-11-16 本机配置路径中的 6.17.0 不存在，实际安装可找到的版本为 6.16.1；**本轮未宣称已验证 CubeMX 重生成**，没有通过降低 `.ioc` 版本绕过检查。

当前七 rank 采样序列同时维护在 `.ioc` 与 `Core/Src/adc.c`。静态检查核对 `.ioc` 内的 ADC 分频、rank 顺序、输入通道和采样时间。`Core/Src/adc.c` 的双 ADC 初始化和 Bringup 的 GPIO 低电平分支当前为手动维护。重新生成前应安装匹配版本，在隔离副本运行生成并复核差异，尤其保留 Bringup 不输出的逻辑；不能直接覆盖后默认认为语义相同。

```powershell
./tools/cubemx.ps1 -Check -CubeMxHome '<实际安装的 6.17.0 或更新版本目录>'
python tools/check_project.py
```

ADC1/ADC2 的七个同步 rank 依次采样 A/B 三次、C/母线三次、NTC/母线一次，使用 CDR 32 位循环 DMA。TIM1 CCR4 的 CubeMX 初值为 3920，运行时由 `Board::start_sampling()` 改为 3760。PWM A/B/C=CH1/2/3、SPI3 mode1/8bit/5 MHz、TIM1/SSI NVIC=1、ADC DMA NVIC=2、CAN=PB8/9、nSLEEP=PB10。DMA1 通道 2/3 由 SSI 驱动管理。重新生成时保留 `stm32g4xx_it.c` 中的 DMA1 Channel1 分发与 DWT 计时代码。FreeRTOS 静态内核拥有 SysTick、SVC 和 PendSV。

实际链接脚本为 `linker/STM32G431CB_FLASH.ld`。禁止动态分配。20 kHz 控制域及关键中断源文件在 MCU 构建中统一使用 `-O3 -fno-math-errno`，保留浮点有限性检查。

## 验证边界

Host 覆盖 MT6701 全部 18 位负载 CRC 和单比特翻转、完整 SVPWM 圆周、重建/预测、速度换向、校准失步、非有限值故障复位、NMT 同批状态边界、CAN-FD 和 Flash 掉电日志。硬件 Bringup 覆盖静止编码器、ADC 母线、内部 CAN 回环、协议只读访问。

2026-11-17 的 [首轮记录](motor-commissioning.md) 与 [第二轮性能记录](motor-performance.md) 保留旧版测试条件。观测器及板载计时见 [MIT 与采样验证](mit-observer-can0.md)。多轮校准、整圈低速对照、实体 CAN0 验证及局限见 [4015 低速台架记录](low-speed-4015.md)。真实 R/L/Kt、示波器采样建立时间、带载阶跃与满电压带载工况仍需单独确认。

表格拟合工具 `fit_cogging.py`、`fit_cogging_residual.py`，校准和测量工具 `precision_calibration.py`、`low_speed.py`、`low_speed_report.py` 以及 `motor_response.py spectrum` 依赖 NumPy。固件构建和基础 SWD 控制使用 Python 标准库。运行 `python -m unittest discover -s tools` 时请检查 NumPy 相关用例是否被跳过。
