[English](README.md) | [中文](README_zh.md)

# C and C++

Small C99 decoders for HiPNUC serial binary frames (HI91 / HI81 / HI83), NMEA (GGA / RMC), CAN (J1939 / CANFD83), and I2C host links. The core needs no heap, `stdio`, operating system, or global mutable state. Desktop Windows/Linux apps can also use the synchronous serial wrapper in `c/serial/`; C++ calls the same C API directly.

## MCU or an existing receive loop

Copy the required source files from [hipnuc/](hipnuc) and add the `.c` files and include directory to your project:

| Feature | Required files |
| --- | --- |
| Serial binary HI91 / HI81 / HI83 (and interleaved text lines) | `hipnuc_data.c/.h`, `hipnuc_decoder.c/.h`, `hipnuc_internal.h` |
| NMEA GGA / RMC (with the serial decoder) | add `hipnuc_nmea.c/.h` |
| CAN J1939 / CANFD83 and `0xEF00` register access | `hipnuc_data.c/.h`, `hipnuc_can.c/.h`, `hipnuc_internal.h` |
| I2C host (`-I2C` models): registers and newest HI83 frame | `hipnuc_data.c/.h`, `hipnuc_decoder.c/.h`, `hipnuc_i2c.c/.h`, `hipnuc_internal.h` |

Feed received UART chunks into the stream decoder:

```c
#include "hipnuc_decoder.h"

static hipnuc_decoder_t dec; /* zero-initialized; one instance per serial port */

void on_bytes(const uint8_t *buf, size_t count)
{
    const uint8_t *p = buf;
    size_t n = count;
    hipnuc_data_t imu;
    int ev;

    while ((ev = hipnuc_decoder_feed(&dec, &p, &n, &imu)) != 0) {
        if (ev == HIPNUC_EV_DATA && (imu.valid & HIPNUC_VALID_ACC)) {
            /* Use imu.acc[0..2] (m/s^2) or other valid fields. */
        } else if (ev == HIPNUC_EV_LINE) {
            /* Command reply or NMEA line: hipnuc_decoder_line(&dec) */
        }
    }
}
```

`hipnuc_decoder_feed()` returns `HIPNUC_EV_DATA` (complete decoded frame), `HIPNUC_EV_LINE` (completed text line), or `0` (buffer consumed). A damaged frame never swallows subsequent good frames or lines. Buffer bytes in your interrupt handler and run the decoder from the main loop; see the [STM32 example](../stm32/README.md) for wiring and a complete CubeMX / Keil project.

- **NMEA**: pass lines from `HIPNUC_EV_LINE` to `hipnuc_nmea_decode(hipnuc_decoder_line(&dec), &imu)`.
- **CAN**: copy received driver frames into `hipnuc_can_frame_t` and call `hipnuc_can_decode()`; `1` indicates a decoded sample (check `imu.node_id` on a shared bus). Use `hipnuc_can_read_request()`, `hipnuc_can_write_request()`, and `hipnuc_can_reply()` for `0xEF00` register access.
- **I2C**: supply `write`, `read`, and `delay_ms` hooks in `hipnuc_i2c_t`, then call `hipnuc_i2c_init()`, `hipnuc_i2c_read_data()`, `hipnuc_i2c_read_regs()`, and `hipnuc_i2c_write_regs()`; see [hipnuc_i2c.h](hipnuc/hipnuc_i2c.h).

## Read from Windows or Linux

Requires CMake 3.16+ and a C compiler (Visual Studio / Build Tools on Windows, GCC or Clang on Linux). Edit the port/bitrate constants at the top of an example:

| Example | Use |
| --- | --- |
| [read.c](examples/read.c) | C serial reader |
| [read.cpp](examples/read.cpp) | C++ using the same C serial API |
| [read_can.c](examples/read_can.c) | Linux SocketCAN (Classic CAN and CAN FD) |

Build from the repository root:

```sh
cmake -S c -B build/c
cmake --build build/c --config Release
```

Run `./build/c/examples/read_c`, `./build/c/examples/read_cpp`, or `./build/c/examples/read_can` on Linux, or `.\build\c\examples\Release\read_c.exe` / `read_cpp.exe` on Windows. On Ubuntu, serial access typically requires `sudo usermod -aG dialout "$USER"` followed by re-login.

Bring up SocketCAN at the device bitrate first, e.g. Classic CAN at 500 kbit/s:

```sh
sudo ip link set can0 type can bitrate 500000
sudo ip link set can0 up
```

For CAN FD, set matching data-phase bitrate and sample points, e.g. `bitrate 500000 sample-point 0.8 dbitrate 4000000 dsample-point 0.8 fd on`.

## CMake integration

The core is exposed as a single static target `hipnuc` (the linker pulls in only the functions you call):

```cmake
add_subdirectory(path/to/c/hipnuc hipnuc)
target_link_libraries(my_app PRIVATE hipnuc)
```

For Windows/Linux serial apps, add `c/` and link `hipnuc_serial`. Start with a zero-initialized `hipnuc_serial_t`, then call `hipnuc_serial_open()`, `hipnuc_serial_read()` / `hipnuc_serial_command()`, and `hipnuc_serial_close()`. See [hipnuc_serial.h](serial/hipnuc_serial.h) for ownership and timeout rules.

## Measurement conventions

- Read a field only when its `HIPNUC_VALID_*` bit is set in `imu.valid`. These bits indicate field presence, not attitude convergence or fix quality (use `imu.attitude_converged` / `imu.gyro_bias_converged`; a set `ATT_CONV` or `WB_CONV` bit in raw `main_status` is a warning).
- Each call decodes one message; use `hipnuc_data_merge()` to assemble J1939 messages from one epoch into a single record.
- All outputs use SI units: acceleration in m/s² (specific force, gravity included), angular rate in rad/s, angles in rad, magnetic field in T, pressure in Pa; latitude/longitude in deg and temperature in °C. The device's coordinate frame is preserved without implicit rotation. See [hipnuc_data.h](hipnuc/hipnuc_data.h) for full field definitions.

For desktop configuration and firmware updates, use CHCenter from [official downloads](https://download.hipnuc.com). For auto-discovery, recording, Modbus/CAN management, and headless updates, use the [Python SDK](../python/README.md).
