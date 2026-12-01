#pragma once
#include "VibrationAnalysis.h"

namespace vibration {
// Live and once modes share all numerical operations and detection criteria.
/**
  * @brief  调用统一分析算法，返回实时显示所需的候选谱峰列表。
  * @param[in] x: 连续等间隔位移数据，单位 μm，长度为 1024～8000000。
  * @param[in] fs: 实际采样率，单位 Hz，须为有限正数。
  * @param[in] count: 最多返回的谱峰数量，范围 1～20，默认 5。
  * @param[in] lowHz: 搜索下限，单位 Hz；与 highHz 同为 0 时使用全频搜索。
  * @param[in] highHz: 搜索上限，单位 Hz；指定频段时须满足 lowHz < highHz < fs/2。
  * @retval 候选谱峰列表；各项包含频率 Hz、单边振幅 μm 和局部对比；无峰时为空。
  * @note   参数检查及异常与 vibration::analyze 一致；不修改输入数据。
  */
inline std::vector<SpectralPeak> spectrumPeaks(const std::vector<double>& x,
    double fs, size_t count=5, double lowHz=0, double highHz=0) {
    return analyze(x,fs,lowHz,highHz,count).peaks;
}
}
