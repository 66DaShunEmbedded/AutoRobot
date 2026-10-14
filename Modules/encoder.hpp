/*和TIM硬件沟通的一个接口
*/
#pragma once

#include <cstdint> //固定位数整数类型

namespace Modules
{

class Encoder
{
public:
    virtual int32_t ReadDelta() = 0;  // 距离上次调用的计数增量，带正负
};
}  // namespace Modules