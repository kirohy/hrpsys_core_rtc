#pragma once

#include <cmath>
#include <cstddef>
#include <rtm/idl/BasicDataType.hh>
#include <rtm/idl/ExtendedDataTypes.hh>

namespace state_holder {
// 関節順の q、ベース位置、ベース RPY、ベース座標系の ZMP の順。全要素を検証してから更新する。
inline bool applyPosture(const RTC::TimedDoubleSeq &posture, std::size_t n, bool busy, RTC::TimedDoubleSeq &q,
                         RTC::TimedPoint3D &pos, RTC::TimedOrientation3D &rpy, RTC::TimedPoint3D &zmp) {
    const auto &data = posture.data;
    if (busy || n == 0 || q.data.length() != n || data.length() != n + 9) return false;
    for (std::size_t i = 0; i < data.length(); ++i) {
        if (!std::isfinite(data[i])) return false;
    }
    for (std::size_t i = 0; i < n; ++i) q.data[i] = data[i];
    pos.data.x = data[n];
    pos.data.y = data[n + 1];
    pos.data.z = data[n + 2];
    rpy.data.r = data[n + 3];
    rpy.data.p = data[n + 4];
    rpy.data.y = data[n + 5];
    zmp.data.x = data[n + 6];
    zmp.data.y = data[n + 7];
    zmp.data.z = data[n + 8];
    return true;
}
} // namespace state_holder
