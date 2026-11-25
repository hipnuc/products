[English](README.md) | [中文](README_zh.md)

# C 与 C++

小型 C99 解码库，支持 HiPNUC 串口二进制帧（HI91 / HI81 / HI83）、NMEA（GGA / RMC）、CAN（J1939 / CANFD83）与 I2C 主机访问。核心不依赖堆内存、`stdio`、操作系统或全局可变状态。Windows / Linux 应用还可使用 `c/serial/` 提供的同步串口接口；C++ 直接调用同一套 C API。

## MCU 或已有接收代码

从 [hipnuc/](hipnuc) 复制所需源文件，将对应 `.c` 文件及头文件目录加入工程即可：

| 功能 | 所需文件 |
| ---- | -------- |
| 串口二进制 HI91 / HI81 / HI83（含夹杂文本行） | `hipnuc_data.c/.h`、`hipnuc_decoder.c/.h`、`hipnuc_internal.h` |
| NMEA GGA / RMC（搭配串口解码器） | 追加 `hipnuc_nmea.c/.h` |
| CAN J1939 / CANFD83 与 `0xEF00` 寄存器读写 | `hipnuc_data.c/.h`、`hipnuc_can.c/.h`、`hipnuc_internal.h` |
| I2C 主机（`-I2C` 型号）：寄存器与最新 HI83 帧 | `hipnuc_data.c/.h`、`hipnuc_decoder.c/.h`、`hipnuc_i2c.c/.h`、`hipnuc_internal.h` |

把串口收到的字节块送入流式解码器：

```c
#include "hipnuc_decoder.h"

static hipnuc_decoder_t dec; /* 清零即完成初始化；每个串口独立维护一个实例 */

void on_bytes(const uint8_t *buf, size_t count)
{
    const uint8_t *p = buf;
    size_t n = count;
    hipnuc_data_t imu;
    int ev;

    while ((ev = hipnuc_decoder_feed(&dec, &p, &n, &imu)) != 0) {
        if (ev == HIPNUC_EV_DATA && (imu.valid & HIPNUC_VALID_ACC)) {
            /* 使用 imu.acc[0..2] (m/s^2) 或其他有效字段 */
        } else if (ev == HIPNUC_EV_LINE) {
            /* 收到命令应答或 NMEA 文本行：hipnuc_decoder_line(&dec) */
        }
    }
}
```

`hipnuc_decoder_feed()` 返回 `HIPNUC_EV_DATA`（解出完整帧）、`HIPNUC_EV_LINE`（收到文本行）或 `0`（当前缓冲消费完毕）。坏帧不会吞掉后续好帧或文本行；中断中只接收缓存字节，在主循环调用解码器。[STM32 例程](../stm32/README_zh.md) 提供接线说明和完整的 CubeMX / Keil 工程。

- **NMEA**：对 `HIPNUC_EV_LINE` 上报的行调用 `hipnuc_nmea_decode(hipnuc_decoder_line(&dec), &imu)`。
- **CAN**：将驱动收到的帧填入 `hipnuc_can_frame_t` 后调用 `hipnuc_can_decode()`；返回 `1` 表示有效样本，多设备总线请检查 `imu.node_id`。配置读写使用 `hipnuc_can_read_request()`、`hipnuc_can_write_request()` 和 `hipnuc_can_reply()`。
- **I2C**：提供 `write` / `read` / `delay_ms` 回调给 `hipnuc_i2c_t`，按 `hipnuc_i2c_init()` → `hipnuc_i2c_read_data()` / `hipnuc_i2c_read_regs()` / `hipnuc_i2c_write_regs()` 使用，详见 [hipnuc_i2c.h](hipnuc/hipnuc_i2c.h)。

## Windows 或 Linux 读取设备

需要 CMake 3.16 及以上版本和 C 编译器（Windows 用 Visual Studio / Build Tools，Linux 用 GCC 或 Clang）。修改所选例程顶部的端口或速率参数后构建：

| 示例 | 用途 |
| ---- | ---- |
| [read.c](examples/read.c) | C 串口读取 |
| [read.cpp](examples/read.cpp) | C++ 调用同一套 C 串口 API |
| [read_can.c](examples/read_can.c) | Linux SocketCAN，支持 Classic CAN 和 CAN FD |

从仓库根目录构建：

```sh
cmake -S c -B build/c
cmake --build build/c --config Release
```

Linux 运行 `./build/c/examples/read_c`、`./build/c/examples/read_cpp` 或 `./build/c/examples/read_can`；Windows 运行 `.\build\c\examples\Release\read_c.exe` 或 `read_cpp.exe`。Ubuntu 串口权限通常需执行 `sudo usermod -aG dialout "$USER"` 后重新登录。

SocketCAN 先按设备速率启动接口，例如 Classic CAN 500 kbit/s：

```sh
sudo ip link set can0 type can bitrate 500000
sudo ip link set can0 up
```

CAN FD 需配置匹配的数据段速率与采样点，例如 `bitrate 500000 sample-point 0.8 dbitrate 4000000 dsample-point 0.8 fd on`。

## CMake 集成

核心库由单个静态库目标 `hipnuc` 提供（仅链接实际调用到的模块）：

```cmake
add_subdirectory(path/to/c/hipnuc hipnuc)
target_link_libraries(my_app PRIVATE hipnuc)
```

桌面串口应用可改为包含整个 `c/` 目录并链接 `hipnuc_serial`：从清零的 `hipnuc_serial_t` 开始，依次调用 `hipnuc_serial_open()`、`hipnuc_serial_read()` / `hipnuc_serial_command()`、`hipnuc_serial_close()`。资源归属与超时约定见 [hipnuc_serial.h](serial/hipnuc_serial.h)。

## 数据约定

- 只有当 `imu.valid` 中对应 `HIPNUC_VALID_*` 位置 1 时才读取该字段。有效位表示**本帧携带此字段**，不代表姿态已收敛或定位有效（收敛判断请使用 `imu.attitude_converged` / `imu.gyro_bias_converged`，原始状态字中 `ATT_CONV`/`WB_CONV` 置 1 表示未收敛告警）。
- 单次解码对应单条报文，J1939 多帧合并至同一历元可使用 `hipnuc_data_merge()`。
- 统一采用 SI 国际单位：加速度 m/s²（含重力）、角速度 rad/s、角度 rad、磁场 T、气压 Pa；经纬度为 deg，温度为 °C。保持设备配置的坐标系不变，不做隐式旋转。完整字段定义见 [hipnuc_data.h](hipnuc/hipnuc_data.h)。

桌面可视化配置与固件升级请使用 [官方下载](https://download.hipnuc.com) 中的 CHCenter；命令行自动发现、录制、Modbus / CAN 管理及无界面升级请使用 [Python SDK](../python/README_zh.md)。
