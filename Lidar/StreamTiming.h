#pragma once
#include <cmath>
#include <cstdint>
#include <stdexcept>

/**
  * @brief  经 SDK 元数据解析与一致性检查后的采样时序。
  */
struct StreamTiming {
    double sampleRate;    /*!< 实际采样率，单位 Hz，为有限正数。 */
    uint64_t packetTicks; /*!< 相邻包预期 tick 间隔，范围为 (0,2^31)。 */
};

// Some SDK versions leave tick_delta=0 even with valid per-point timing.
// Do not estimate timing from PC callback intervals or disable continuity checks.
/**
  * @brief  解析设备采样率和包间 tick 间隔，并检查时序参数的一致性。
  * @param[in] packRate: 数据包声明的采样率，单位 Hz，有限且大于 0 时优先使用。
  * @param[in] deviceRate: 备用设备采样率，单位 Hz。
  * @param[in] length: 每包有效采样点数，须大于 0 且不超过 capacity。
  * @param[in] capacity: 当前协议的数据包数组容量，单位为采样点。
  * @param[in] packetTicks: 设备声明的包间 tick 间隔；不大于 0 时使用 pointTicks × length。
  * @param[in] pointTicks: 相邻采样点的 tick 间隔。
  * @param[in] tickClock: 设备 tick 时钟频率，单位 Hz；有限且大于 0 时启用交叉校验。
  * @retval StreamTiming：sampleRate 为采样率 Hz，packetTicks 为包间 tick 间隔。
  * @note   参数无效、包间隔冲突或时钟推算采样率偏差超过 0.1% 时抛出 std::runtime_error。
  */
inline StreamTiming resolveStreamTiming(double packRate, double deviceRate,
    int length, int capacity, int packetTicks, int pointTicks, double tickClock=0) {
    if (length<=0 || length>capacity)
        throw std::runtime_error("Invalid rem_len; see SDK diagnostics above");
    const double fs=std::isfinite(packRate) && packRate>0 ? packRate : deviceRate;
    if (!std::isfinite(fs) || fs<=0)
        throw std::runtime_error("Both SDK sample-rate sources are invalid");
    const uint64_t fromPoints=pointTicks>0 ? uint64_t(pointTicks)*uint64_t(length) : 0;
    const uint64_t delta=packetTicks>0 ? uint64_t(packetTicks) : fromPoints;
    if (delta==0 || delta>=0x80000000ULL)
        throw std::runtime_error("Cannot establish packet tick interval; see SDK diagnostics above");
    if (packetTicks>0 && fromPoints>0 && delta!=fromPoints)
        throw std::runtime_error("SDK packet and per-point tick intervals disagree");
    // SDK manual: packetTicks = tickClock / sampleRate * packetLength.
    if(std::isfinite(tickClock) && tickClock>0) {
        const double tickRate=tickClock*double(length)/double(delta);
        if(std::abs(tickRate-fs)>0.001*fs)
            throw std::runtime_error("SDK sample rate disagrees with device tick clock (>0.1%); frequency scale is unreliable");
    }
    return {fs,delta};
}
