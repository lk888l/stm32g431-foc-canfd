# STM32G431 · DRV8316C · MT6701 FOC / CAN-FD

面向 simple-foc v2.0 驱动板和东兴威 G2208（100T、120 KV、7 极对、星形）的 C++23 固件。MCU 为 STM32G431CBU6，主频 160 MHz，20 kHz 电流环、1 kHz 运动环、FreeRTOS 静态任务和 CANopenNode。支持单圈/多圈位置、速度、力矩和 MIT 模式。

本分支按 G2208 的 0.8 A 额定电流限制电流目标，母线最高 24 V。更换电机后先做电角校准。固件会忽略旧 4015 的电机参数、偏置和角度表，保留节点号、通信配置和可持久化的运动限值。

SVPWM 使用完整线性范围 `|Vdq| <= Vbus / sqrt(3)`，占空比 0～100%，不再固定限制为 4 V 或 10%～90%。DRV8316C 是低侧电流检测；近饱和区采用有效相重建和模型预测，**满电压利用率不等于每周期都能直接测到三相电流，也不等于已经实测验证的带载性能**。

## 当前板上固件

本次台架使用固定空载的 G2208、MT6701 和 HexMeow Quad CAN-FD。物理 CAN0 接入 `wl1-studio` 独立 FOC 应用的 `foc-drive` 库，节点 1，仲裁段 1 Mbit/s、数据段 5 Mbit/s、BRS 开启。参数依据、实测结果和使用说明见 [G2208 调试记录](docs/motor-2208.md)。

MIT 在 20 kHz 下估算速度和负载，电流 EKF 按采样质量校正。双向校准用每向 8000 个角度样本生成 64 点编码器修正表。需要检查多次校准的一致性时，可以使用 Bench 的[多轮校准工具](tools/precision_calibration.py)。

1024 点齿槽电流表按原始 SSI 码索引，适用于这台电机及当前的编码器安装。更换电机或调整磁钢后应重校编码器，并在重新测量前关闭齿槽补偿。两张表的用途和保存方式见[协议说明](docs/protocol.md#23-电角校准)。

## 历史 4015 台架记录

[4015 低速台架记录](docs/low-speed-4015.md) 保留原电机的速度波动、静差和验收条件。

上版 MIT 观测器、编码器校准、采样计时和高速六次电角谐波补偿见 [MIT 观测器和编码器校准记录](docs/mit-observer-can0.md)。

2026-11-18 的 Bench 固件按整数编码器计数求位置误差，并用双向低速轨迹细调了周期电流表。实机净转 10007.11 圈后完成单计数相对步进测试。低速波动、MIT 静差、换向响应和 ±900 rpm 同周期电流峰值见[第三轮台架记录](docs/motor-response.md)。

2026-11-17 第二轮实机优化采用 1 ms 差分窗 + 0.25 ms 低通测速、随速度调整的速度 PI、20 kHz 周期电流补偿及高速淡出，并将电流 PI 标称整定频率提高至 800 Hz。已完成 ±840 rpm（0.30 A 电流目标限幅）和 ±900 rpm（0.50 A 限幅）的短时空载测试；900 rpm 接近当前约 19.3 V 供电的电压余量边界，实际电流峰值不等于目标限幅。低速、整圈位置和各模式的对比及限制见 [第二轮性能记录](docs/motor-performance.md)。

首轮校准及补偿见[电机调试记录](docs/motor-commissioning.md)，此前 Bringup 见 [v2 验证记录](docs/v2-validation.md)，2026-12-06 的相电流 EKF 和 CAN0 测试见[上版台架记录](docs/mit-ekf-can0.md)。

## 构建

```powershell
./tools/build.ps1 -Preset Host
./tools/build.ps1 -Preset Bringup
./tools/build.ps1 -Preset Bench
./tools/build.ps1 -Preset Debug
./tools/build.ps1 -Preset Release
```

| 构建 | 传输 | 电机输出 |
|---|---|---|
| Bringup | SWD 邮箱；另有启动时 64 B FD+BRS 内部回环 | 编译时禁用，PWM 引脚为低电平 GPIO |
| Bench | SWD 邮箱 | 显式校准/使能命令后允许 |
| Debug / Release | 物理 CAN-FD | 显式校准/使能命令后允许 |
| Host | 假 CAN、便携域逻辑 | 无 MCU |

构建不自动烧录。固件位于 `build/<Preset>/canopen_foc.elf/.hex/.bin`。最后 4 KiB 为双页参数日志。v5 在 v4 编码器表之后增加电机型号。只有型号和校准数据都匹配时才恢复电机配置。v1～v4 迁移时不自动写 Flash。

## 不转动电机的读取

当前板上运行 Release。启动 OpenOCD 后，在另一个终端使用烧录时同一构建的 ELF 读取诊断。工具通过 ELF 符号定位快照请求地址，换用其他构建的 ELF 可能写错内存。

```powershell
openocd -f tools/rollercan-openocd.cfg
python tools/hardware_probe.py --elf build/Release/canopen_foc.elf --samples 100 --output build/probe.json
```

`hardware_probe.py` 只写诊断快照请求，不发送运动命令、不暂停 MCU。读数包含原始 ADC、编码器 CRC/状态、nSLEEP、PWM 使能和运行计数。只有刷入 Bench 后才使用 `python tools/stlink_bench.py --elf build/Bench/canopen_foc.elf inspect` 读取 Bench 邮箱。Bringup 下 CSA 未唤醒、零点未建立，其电流模拟输入不能解释为有效相电流。

- [硬件与采样](docs/hardware.md)
- [G2208 参数和台架记录](docs/motor-2208.md)
- [G2208 静止使能降噪与 CAN 复测](docs/standstill-noise.md)
- [历史 4015 直流无刷电机参数](docs/motor-4015.md)
- [电机调试、SWD 验收与补偿结果](docs/motor-commissioning.md)
- [架构与运行异常策略](docs/architecture.md)
- [构建和 CubeMX 维护](docs/build.md)
- [CANopen 使用协议](docs/protocol.md)、[对象字典](docs/object-dictionary.md)、[EDS](config/rollercan.eds)

自有代码采用 MIT，HAL/CMSIS、FreeRTOS、CANopenNode 保留各自许可，见 [第三方依赖](ThirdParty/README.md)。
