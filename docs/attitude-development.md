# AR 姿态解算：接入说明

2026-10-27：基础六轴姿态解算已实现，位于本地 `feature/attitude-estimation`。
张经昊只负责姿态解算；IMU 通信由队友负责。平衡、车速、位置、yaw 控制均不属于本模块。
本版未接实际 IMU、未烧录；提交和推送状态以 Git 为准。

## 提供什么

- `application/attitude_estimator.hpp`：输入、输出、参数及接口。
- `application/attitude_estimator.cpp`：四元数姿态积分和 Mahony 风格的比例重力纠正。
- `tests/attitude_estimator_test.cpp`：独立旋转矩阵作为预期结果的电脑测试。
- `tests/run_attitude_tests.sh`：编译/运行测试，启用 AddressSanitizer 和 UndefinedBehaviorSanitizer，临时产物退出时删除。

数据流：队友读取 IMU → 换算单位/安装方向 → 本模块 → 姿态结构体 → 队友控制程序。
没有新增依赖、动态内存、HAL/FreeRTOS 调用或电机命令。
原有 `app_entry.cpp` 不变，仍未创建姿态任务；本次不修改引脚、通信和电机模块。

## 接口约定（算法约定，不代表已确认实车安装）

- 加速度：m/s²，静止水平时约为 `(0, 0, +9.80665)`，输入的是加速度计比力，**不要先减掉重力**。
- 输入角速度和零偏：rad/s；输出角度：rad；`dt_s`：两次新样本之间实际经过的秒数。
- 车体坐标系：右手系，x 向前、y 向左、z 向上。两组输入向量和零偏都要转换到同一车体系。
- 欧拉角采用 `R = Rz(yaw) * Ry(pitch) * Rx(roll)`，R 把车体向量转换到参考系。
- 正方向遵守右手定则：水平时正 yaw 是向左转，正 pitch 是车头向下，正 roll 是左侧抬高。控制端若用另一约定，应明确转换。
- roll/yaw 范围约为 `[-pi, pi]`，pitch 为 `[-pi/2, pi/2]`。yaw 在 ±pi 处跳变，不是累计圈数。
- pitch 接近 ±90° 时 roll/yaw 的单独取值不唯一（欧拉角奇异）；内部四元数仍可继续更新。第一版面向近直立平衡车，不适合用欧拉角直接处理翻滚机动。
- `angular_velocity_rad_s` 是**去除所设零偏后的车体三轴角速度**，不是三个欧拉角的变化率；尤其不能在任意倾角下直接把 `.z` 等同于 yaw 的变化率。

队友分支 `feature/mpu6500-spi` 的 `472c662` 已将加速度换成 m/s²、角速度换成 rad/s，**不要重复换算**。安装轴映射需根据实际装配确认，不能默认其 x/y/z 已是车体轴。

## 调用方式

同一实例由一个任务持有并更新。下面的 `sample_in_body_frame` 和 `measured_dt_s` 由接入层准备，不是新增的驱动接口：

```cpp
#include "attitude_estimator.hpp"

// 定义在任务外或任务持续作用域中，不要每次收帧都重新构造。
attitude::AttitudeEstimator estimator;

// 仅在一次新的、完整且成功读取的样本到达后执行：
estimator.Update(sample_in_body_frame, measured_dt_s);
const attitude::AttitudeEstimate state = estimator.GetEstimate();
// 每次都发布 state（包括 valid=false），消费者检查 state.valid 后才使用：
// state.roll_rad / pitch_rad / yaw_rad
// state.angular_velocity_rad_s.x / y / z
// 跨任务/中断传递完整快照，需由接入层保护。

// 读取失败或等待新样本超时：
estimator.Invalidate();
// 同时把无效快照发布给消费者，不能让消费者继续持有旧的 valid=true。
```

`GetEstimate()` 按值返回结构体。始终检查 `valid`；无效时零值不是测量结果。
`Update()` 不读取时钟，也不知道是否重复传入同一帧。接入层须只提交新样本，并自行检测断流；如果不再调用任何方法，旧的 `valid` 不会自动过期。

不要在收到失败/无效结果后仅跳过发布，否则消费者可能永远使用上一次的有效数据。
实际接入应在每次更新后发布 `GetEstimate()`，读取失败/超时后也发布无效状态。

## 初始化、零偏与异常

1. 启动时尽量静止。首次有效输入要求加速度模长在默认 `0.8g–1.2g` 内，去零偏后的角速度模长不超过 `0.2 rad/s`。
2. 首帧用加速度建立 roll/pitch，把 yaw 定义为零；首帧不再积分这段 dt，避免把初始化前的运动重复算入。
3. 这些幅值检查只能筛掉明显运动，不能证明完全静止；持续的线性加速度仍可误导初始化。
4. 静止零偏由实测均值取得。调用 `SetGyroBias({bx, by, bz})`，单位 rad/s，车体坐标系。它不是自动标定，也不纠正加速度计零偏、比例或温漂。
5. 第一版不在线估计零偏，不启用积分反馈。默认比例纠正增益为 `2 /s`，是起始值，未做实车调参。
6. 初始化后，加速度模长超出范围（包括零加速度）时，只积分陀螺仪，`valid` 可为 true，但 `accelerometer_used=false`，表示没有本帧重力纠正，误差可能继续增长。
7. 范围内的运动加速度仍可能被误认成重力；模长门限不是完整的运动干扰抑制方案。
   已复现的数学模拟：水平车身受到持续 `0.2g` 水平加速度、陀螺仪为零，两秒后估计 pitch 约为 `-11.1°`，且 `valid=true`。因此有效标志不能当作运动中倾角准确性的保证。
8. NaN/Inf、计算溢出、`dt<=0` 或默认 `dt>0.05s` 会清空姿态并返回 false；下一次满足初始化要求后重新建立姿态。
9. `Reset()`、`Invalidate()`、成功设置零偏都会重建初始状态，**之前的 yaw 零点不保留**。断流重建后需要控制端重新建立目标方向，不能沿用旧目标直接纠偏。
10. 首次调用同样需要一个合法 dt：可在得到两个连续样本后开始计算；不要用未经确认的固定间隔替代实际间隔。

通过 `EstimatorConfig` 可在构造时修改增益、加速度范围、最长 dt 和启动角速度门限。无效配置会使更新失败。

## 六轴融合的边界

陀螺仪经四元数积分跟踪旋转；加速度方向与预测重力方向的叉积用作比例反馈，纠正倾斜漂移。角速度输出保留去零偏后的测量值，不混入融合纠正量。

这是依据公开数学形式自行实现的基础版本，没有复制或引入第三方源码包。采用比例重力反馈、外部固定零偏和指数旋转增量，不是完整的带在线零偏估计的 Mahony 实现。

数学参考：

- Mahony、Hamel、Pflimlin，*Nonlinear Complementary Filters on the Special Orthogonal Group*，2008，[作者所在大学的论文记录](https://researchportalplus.anu.edu.au/en/publications/nonlinear-complementary-filters-on-the-special-orthogonal-group/)，DOI `10.1109/TAC.2008.923738`。
- [x-io 的 IMU/AHRS 原始资料入口](https://x-io.co.uk/open-source-imu-and-ahrs-algorithms/)，包含四元数形式的参考实现入口。本模块未引入其中代码。

没有磁力计或其他方向参考，yaw 是相对方向，长期会漂移；`valid=true` 不能解释为绝对航向准确，也不代表实物已校准或采集正常。

## 验证与使用状态

在仓库根目录运行：

```sh
bash tests/run_attitude_tests.sh
make -j4
```

2026-10-27 实际验证：

- 电脑测试 9 组通过，ASan/UBSan 未报告问题，编译启用 `-Wall -Wextra -Werror -pedantic`。
- 包括 25 种静止姿态、正负三轴旋转与变化 dt、耦合三轴运动、yaw 多圈跨界、倾斜纠正、加速度拒绝与自由落体、零偏/复位/断流恢复、所有六轴输入的 NaN/Inf/溢出、异常参数及 ±90° pitch。
- 耦合运动测试以双精度 Rodrigues 旋转矩阵生成预期值，而不是复刻实现中的四元数计算；纯陀螺仪对照用于确认重力纠正确实起作用。这些是确定性数学检查，不是实测性能评估。
- ARM `make -j4` 编译及链接成功；因为应用还没有调用模块，链接器可以移除未使用代码。这不能证明板上实时性或完整采集链路。

未完成：实际采集接入、静止标定、安装方向核对、板上执行耗时/任务栈测量、运动干扰与温漂实测、实车验收。

当前模板仍针对 Internal F103 调试板，不能视为最终 AR 板固件。队友的 `feature/mpu6500-spi`（472c662）提供了读取/解析接口，但该版本尚未在应用中接入采集调用、DMA 配置及完成回调；SPI2 配置也需由通信负责人核对。采集工程可运行后再接本模块。
