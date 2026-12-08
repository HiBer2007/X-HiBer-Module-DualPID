/* SPDX-License-Identifier: LGPL-3.0-or-later */
/**
 * @file    xh_pid_common.cpp
 * @brief   XH::PID::v1 的版本字符串与内存服务（dynamic/static 共用）。
 *
 * Alloc / Free 的后端在构建期决定：
 *   - 工程里有 xhiber_ccm 目标（X-HiBer-CCM）时走 XH_CCM_v1_Alloc / Free，
 *     控制器实例与历史缓冲放进零等待的 CCM 高速内存；
 *   - 否则退化为普通堆（malloc / free），PC 自检与无 CCM 工程同样可用。
 */
#include "xh_pid.hpp"

#ifdef XH_PID_WITH_CCM
#include "xh_ccm.h"
#else
#include <cstdlib>
#endif

#ifndef XH_PID_VERSION_STRING_VALUE
#define XH_PID_VERSION_STRING_VALUE "0.1.0"
#endif

namespace XH
{
namespace PID
{
inline namespace v1
{

const char *Version()
{
    return XH_PID_VERSION_STRING_VALUE;
}

void *Alloc(uint32_t size)
{
    if (size == 0U)
    {
        return nullptr;
    }
#ifdef XH_PID_WITH_CCM
    return XH_CCM_v1_Alloc(size);
#else
    return std::malloc(static_cast<size_t>(size));
#endif
}

void Free(void *ptr)
{
    if (ptr == nullptr)
    {
        return;
    }
#ifdef XH_PID_WITH_CCM
    XH_CCM_v1_Free(ptr);
#else
    std::free(ptr);
#endif
}

}  // namespace v1
}  // namespace PID
}  // namespace XH
