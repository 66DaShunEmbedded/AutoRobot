# RM2027-Template-F103

This repository provides a template project for the F103 Internal Board.

It includes basic LED blinking functionality.

## Application Code

User-owned application code should be placed under `Application/`.
CubeMX-generated code remains under `Core/`, while RTOS integration and diagnostics remain under `os/`.

C++ source files directly under `Application/` and `os/` are collected automatically
with `wildcard`. Add C source files to `C_SOURCES` in the root `Makefile`.

## Code Style

Use the repository's [`.clang-format`](.clang-format) configuration to format and keep user-owned code consistent.
Apply it to code under `Application/`, but do not reformat CubeMX-generated or third-party sources.

## Balance Control

The balance task in `Application/Src/mainTask.cpp` schedules the control loop and
selects the motor pins. `BalanceDrive` owns the motor drivers and encoders, while
`BalanceController` contains the balance and yaw calculations. Its configuration
in `Application/Inc/balance_controller.hpp` holds the control gains and the 1 ms
sample period. Keep that period consistent with the balance task when tuning.

The IMU task in `Application/Src/pos.cpp` passes sensor samples to
`AttitudeEstimator`, which owns calibration and attitude-filter state. It uses
200 samples for gyro calibration followed by a 1 ms fixed-step filter. Keep the
robot stationary during calibration. No dynamic allocation is used.

The hardware-independent regression test can be run with a host GNU C++ compiler:

```powershell
g++ -std=gnu++17 -Wall -Wextra -Werror -IApplication\Inc -IModules tests\balance_control_test.cpp Application\Src\attitude.cpp Application\Src\balance_controller.cpp Modules\pid\pid.cpp -o balance_control_test.exe
.\balance_control_test.exe
```

## Memory Allocation

Dynamic memory allocation is not allowed.
User code must not use `malloc`, `calloc`, `realloc`, `free`, or the C++ `new` and `delete` operators.
Use static storage, fixed-size buffers, and statically allocated RTOS objects instead.

## OS

The `os/` directory contains the RTOS, diagnostic utilities, and their configuration.

**See [`os/README.md`](os/README.md) for details.**

## JC24B receive

The JC24B receiver uses USART3 at 9600 baud, 8 data bits, no parity and one stop
bit. Connect the module's TX to PB11 (USART3_RX) and share ground. The expected
frame is four bytes: `0x40`, position 1, position 2, `0x44`. Frames may span
multiple UART idle events. The application retains the first valid command while
`cmdReceived` is set, but continues receiving and discards later commands.

Reception uses normal-mode DMA with UART idle and DMA transfer-complete events;
short frames normally trigger the USART3 interrupt rather than the DMA
transfer-complete interrupt. `cv_uart_error_count` and `cv_uart_last_error` in
`mainTask.cpp` can be inspected with a debugger for UART/DMA errors. A failed
callback registration or DMA restart enters `Error_Handler`.

## TLA2528 receive

The TLA2528 driver registers the I2C master receive completion callback before
starting DMA. It supports one long-lived driver instance with exclusive use of
that I2C callback. The follow task reads a synchronized channel snapshot and
starts another receive when the bus is ready, at intervals of at least 10 ms.
Callback registration, device detection, and transfer errors enter
`Error_Handler`. Device scan configuration and channel ordering must match
the connected hardware.

The callback and address-handling regression test uses a mock I2C HAL:

```powershell
g++ -std=gnu++17 -Wall -Wextra -Werror -Itests\mocks -IModules tests\tla2528_test.cpp Modules\sensor\tla2528.cpp -o tla2528_test.exe
.\tla2528_test.exe
```

## Build

The project builds with GNU Make 3.81 or newer and the Arm GNU Toolchain.
Put `make` (or `mingw32-make`), `arm-none-eabi-gcc`, `arm-none-eabi-g++`,
`arm-none-eabi-objcopy`, and `arm-none-eabi-size` on `PATH`.
Windows builds use the native GNU Make executable and Windows `cmd.exe` built-ins;
MSYS2, Bash, awk, Python, CMake, and Ninja are not required.

Run commands from the project directory containing `Makefile`:

```powershell
make -j4
make size
make clean
```

If your Windows executable is named `mingw32-make.exe`, replace `make` with
`mingw32-make` in these commands. PowerShell can be used directly.
On macOS, the system GNU Make 3.81 is supported.
If the toolchain is not on `PATH`, pass its bin directory, including quotes for spaces:

```powershell
make -j4 "GCC_PATH=C:/Program Files/Arm GNU Toolchain/bin"
```

The project uses one build configuration: `-Og` optimization with
`-g3 -gdwarf-4` debug information.

All build outputs are written directly to `build/`, with no configuration subdirectories.
`make clean` removes `build/`.

SystemView is selected automatically from `RM_ENABLE_SYSTEMVIEW` in
`os/diagnostic_config.h`, without an external text-processing command.

## CubeMX Regeneration

The `.ioc` selects the Makefile toolchain. Back up the project-owned `Makefile`
before generating code, then restore it: CubeMX may replace it with its generated
Makefile, which does not include the project's C++ application and RTOS integration.
Update the source lists to match the peripherals enabled in CubeMX; disabled
peripheral source files must not remain in the build list.

## Compiler Options

Project-wide optimization, debug information, warning, C++ policy, and linker
reporting options are defined in `Makefile`.
