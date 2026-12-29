# 固件使用的第三方组件

## 编译器运行库

[链接映射表](../编译产物/stm32u073_cubemx_sensor_node.map)列出了下列运行库。许可文件取自本次构建使用的 xPack Arm GNU 工具链。

| 运行库 | 组件 | 许可原文 |
|---|---|---|
| `libc_nano.a` | Newlib 4.5.0 精简 C 库 | [COPYING.NEWLIB](COPYING.NEWLIB) |
| `libnosys.a` | Newlib 4.5.0 的 Libgloss 系统调用桩 | [COPYING.LIBGLOSS](COPYING.LIBGLOSS) |
| `libgcc.a` | GCC 15.2.1 运行库 | [GPL v3](COPYING3) 和 [GCC 运行库例外条款 3.1](COPYING.RUNTIME) |

## 随源码提供的驱动和设备支持文件

- [Arm CMSIS Core](../board/stm32u073/cubemx/Drivers/CMSIS/Core/LICENSE.txt)
- [STM32U0 CMSIS 设备支持](../board/stm32u073/cubemx/Drivers/CMSIS/Device/ST/STM32U0xx/LICENSE.md)
- [STM32U0 HAL 驱动](../board/stm32u073/cubemx/Drivers/STM32U0xx_HAL_Driver/LICENSE.md)
- [Bosch Sensortec BMP5 驱动](../vendor/bmp5/LICENSE)

各组件的版权声明和适用条件见对应文件。单独分发固件二进制文件时，请随附相关许可和声明。
