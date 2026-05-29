# 编译 + Ozone 调试

## 工具链 (已检测到)

- arm-none-eabi-gcc 13.3.0 (msys64/mingw64)
- CMake 4.2.3
- Ninja 1.13.2

PATH 都已经配好,直接进入项目根目录用下面命令.

## 编译

```bash
# Configure (只在第一次或改了 CMakeLists.txt 后跑)
cmake --preset Debug

# Build
cmake --build build/Debug

# 完全清理重建
rm -rf build/Debug && cmake --preset Debug && cmake --build build/Debug
```

输出位于 `build/Debug/`:

| 文件 | 用途 |
|---|---|
| `diansai.elf` | Ozone 加载这个 |
| `diansai.hex` | 备用,通用烧录器用 |
| `diansai.map` | 看代码大小 / 链接错位定位 |

## Release 版本

```bash
cmake --preset Release
cmake --build build/Release
```

## Ozone 调试

1. 打开 Ozone, **File → Open** → 选 `diansai.jdebug`
2. **Download & Reset Program** (F5) → 烧到 Flash 并复位停在 Reset_Handler
3. **Resume** (F5 再按一次) 跑起来
4. ThreadX 插件已启用,左下角 **Threads 窗口** 能看到 motor / ultrasonic / debug 三个线程的状态

### 调试器接口

工程默认 **SWD via J-Link**.

- 用 ST-Link 也行,但需要先用 SEGGER 的 [STLinkReflash](https://www.segger.com/products/debug-probes/j-link/models/other-j-links/st-link-on-board/) 把 ST-Link 刷成 J-Link 固件 (不可逆).
- 不想刷固件 → 改用 STM32CubeIDE / OpenOCD 调试,Ozone 必须配 J-Link.

### SVD (外设寄存器视图,可选)

`diansai.jdebug` 里默认只加载了通用的 `Cortex-M4F.svd`,这意味着 Ozone 的 **Register View** 只能看到内核寄存器(R0-R15, xPSR 等),看不到 GPIOA/TIM2/USART2 这些外设寄存器名.

想看完整的外设寄存器:
1. 从 [SEGGER SVD 仓库](https://www.keil.com/dd2/Pack/) 或 STM32CubeF4 包里找到 `STM32F407.svd`
2. 放到 Ozone 安装目录 `Config/CPU/` 下
3. 把 `diansai.jdebug` 里这两行换一下:
   ```
   Project.AddSvdFile ("$(InstallDir)/Config/CPU/STM32F407.svd");
   // Project.AddSvdFile ("$(InstallDir)/Config/CPU/Cortex-M4F.svd");
   ```

## 串口查看 (调试电机用)

PA2/PA3 是 USART2,接 USB-TTL 后用任意串口工具看 (波特率默认 CubeMX 配的,通常 115200,具体看 `Core/Src/usart.c`).

## 常见问题

**编译报找不到 `arm-none-eabi-gcc`**: 在 Windows 资源管理器里把 `C:/msys64/mingw64/bin` 加到系统 PATH,或者在 PowerShell 里临时:
```
$env:PATH = "C:\msys64\mingw64\bin;" + $env:PATH
```

**Ozone 显示 "Could not connect to target"**: 
- 检查 J-Link 接线 (SWDIO/SWCLK/GND/3.3V)
- 检查目标板是否有电
- TIF Speed 调到 1 MHz 试试

**改了 motor.h 里的 `*_REVERSE` 宏不生效**: 必须 rebuild 后再 Download. Ozone 不会自动检测源码变化.
