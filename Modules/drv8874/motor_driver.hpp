/*驱动电机的interface
 */

#pragma once

namespace Hardware
{

class MotorDriver
{
   public:
    virtual ~MotorDriver()           = default;
    virtual void SetDuty(float duty) = 0;  // -1.0 ~ 1.0，正负表示方向 这只是一个比例 正数正转 负数反转
};

}  // namespace Hardware