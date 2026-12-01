#pragma once
#include <algorithm>
#include <cmath>
#include <complex>
#include <limits>
#include <stdexcept>
#include <vector>

namespace vibration {
constexpr double pi = 3.14159265358979323846;
/**
  * @brief  单个候选谱峰的频率、单边振幅及局部突出程度。
  * @note   候选谱峰可能来自噪声或旁瓣，不等同于已确认的振动源。
  */
struct SpectralPeak {
    double frequency=0; /*!< 插值得到的候选频率，单位 Hz。 */
    double amplitude=0; /*!< 单边位移振幅，单位 μm；首峰经 DFT 细化，其余峰使用插值估计。 */
    double contrast=0;  /*!< 峰值与邻近背景谱中位数之比，无量纲；无法估计时为 0。 */
};
/**
  * @brief  统一频谱分析结果，供单次测量、持续测量及图形界面使用。
  * @note   frequency 和 amplitude 仅在 hasCandidate 为 true 时有候选意义。
  */
struct Result {
    size_t samples = 0; /*!< 本次分析使用的连续位移采样点数。 */
    double duration = 0;   /*!< 有效记录时长，单位 s，等于 samples / fs。 */
    double resolution = 0; /*!< 记录频率间隔 1/T，单位 Hz；不等于仪器测量精度。 */
    double frequency = 0;  /*!< 最强局部谱峰候选频率，单位 Hz；无候选时为 0。 */
    double amplitude = 0;  /*!< 主候选的 Hann 加权 DFT 单边振幅，单位 μm。 */
    double peakToPeak = 0; /*!< 去直流和线性漂移后的全记录峰峰值，单位 μm。 */
    double rms = 0;        /*!< 去直流和线性漂移后的全记录均方根值，单位 μm。 */
    double localContrast = 0; /*!< 主候选峰相对局部背景的幅度比，无量纲。 */
    bool hasCandidate = false; /*!< true：找到可分辨的局部谱峰；false：没有候选峰。 */
    double unresolvedPowerFraction = 0; /*!< 低于 3/T 的加窗非直流频谱功率占比，范围 0～1。 */
    std::vector<SpectralPeak> peaks; /*!< 保留的候选谱峰；主候选位于首项，数量不超过 peakCount。 */
    // Optional display spectrum; never downsample the input used by the FFT.
    double spectrumStep=0; /*!< 绘图频谱相邻点的频率间隔 fs/nfft，单位 Hz。 */
    std::vector<double> spectrum; /*!< 可选单边幅度谱，单位 μm；第 k 点频率为 k*spectrumStep。 */
    bool hasPeak = false; /*!< true：主候选局部对比达到 6；仅为启发式突出标记。 */
};

/**
  * @brief  对复数序列执行原地、未归一化的正向快速傅里叶变换。
  * @param[in,out] a: 输入为时域复数序列；返回后覆盖为频域复数序列。
  * @retval 无。
  * @note   序列长度必须为非零的 2 的整数次幂，否则抛出 std::invalid_argument。
  */
inline void fft(std::vector<std::complex<double>>& a) {
    const size_t n = a.size();
    if(n==0 || (n & (n-1))) throw std::invalid_argument("FFT length must be a power of two");
    for (size_t i = 1, j = 0; i < n; ++i) {
        size_t bit = n >> 1;
        for (; j & bit; bit >>= 1) j ^= bit;
        j ^= bit;
        if (i < j) std::swap(a[i], a[j]);
    }
    for (size_t len = 2; len <= n; len <<= 1) {
        const auto step = std::polar(1.0, -2 * pi / double(len));
        for (size_t i = 0; i < n; i += len) {
            std::complex<double> w(1, 0);
            for (size_t j = 0; j < len / 2; ++j) {
                auto u = a[i+j], v = a[i+j+len/2] * w;
                a[i+j] = u + v; a[i+j+len/2] = u - v;
                w *= step;
            }
        }
    }
}

// Input: uniformly sampled SDK displacement in um. No samples may be omitted.
// Linear detrend suppresses slow drift. Hann-window coherent gain is corrected.
// Dominant spectral component, not necessarily the fundamental of a complex wave.
/**
  * @brief  去除直流和线性漂移，执行 Hann 加窗 FFT，并提取候选谱峰。
  * @param[in] x: 连续、等间隔采样的位移，单位 μm；长度为 1024～8000000，元素须有限。
  * @param[in] fs: 实际采样率，单位 Hz，须为有限正数。
  * @param[in] lowHz: 搜索下限，单位 Hz；与 highHz 同为 0 时使用全频搜索。
  * @param[in] highHz: 搜索上限，单位 Hz；指定频段时须满足 lowHz < highHz < fs/2。
  * @param[in] peakCount: 最多保留的候选谱峰数量，范围 1～20，默认 5。
  * @param[in] includeSpectrum: 为 true 时同时返回用于绘图的单边幅度谱。
  * @retval Result：包含时长、分辨间隔、RMS、峰峰值、候选谱峰和可选幅度谱。
  * @note   hasCandidate 为 true 时才使用主频候选；hasPeak 仅表示局部谱峰突出。
  * @note   频率单位 Hz，位移量单位 μm；参数无效时抛出 std::invalid_argument。
  */
inline Result analyze(const std::vector<double>& x, double fs, double lowHz=0, double highHz=0, size_t peakCount=5, bool includeSpectrum=false) {
    if (x.size() < 1024 || x.size() > 8000000 || !std::isfinite(fs) || fs <= 0)
        throw std::invalid_argument("Invalid sample count or sample rate");
    const bool band=lowHz!=0 || highHz!=0;
    if (peakCount==0 || peakCount>20 || (band && (!std::isfinite(lowHz) || !std::isfinite(highHz) ||
        lowHz<0 || highHz<=lowHz || highHz>=fs/2)))
        throw std::invalid_argument("Invalid frequency band or peak count");
    const size_t n = x.size();
    double mean = 0, maxAbs = 0;
    for (double v : x) {
        if (!std::isfinite(v)) throw std::invalid_argument("Non-finite displacement");
        mean += (v - x[0]) / double(n);
        maxAbs = std::max(maxAbs, std::abs(v));
    }
    // Center before regression to retain precision with large DC offsets.
    double cross = 0, denom = 0;
    const double center = (double(n)-1)/2;
    for (size_t i = 0; i < n; ++i) {
        double t = (double(i)-center)/double(n);
        cross += t * ((x[i]-x[0])-mean); denom += t*t;
    }
    const double slope = cross / denom;
    size_t nf = 1;
    while (nf < n) nf <<= 1;
    nf <<= 1; // Zero padding refines peak interpolation, not physical resolution.
    std::vector<std::complex<double>> a(nf);
    double windowSum = 0, sum2 = 0;
    double lo = std::numeric_limits<double>::infinity(), hi = -lo;
    for (size_t i = 0; i < n; ++i) {
        double y = (x[i]-x[0])-mean-slope*(double(i)-center)/double(n);
        double w = 0.5-0.5*std::cos(2*pi*double(i)/double(n-1));
        lo = std::min(lo,y); hi = std::max(hi,y); sum2 += y*y;
        a[i] = y*w; windowSum += w;
    }
    Result r;
    r.samples=n; r.duration=double(n)/fs; r.resolution=fs/double(n);
    r.peakToPeak=hi-lo; r.rms=std::sqrt(sum2/double(n));
    if(includeSpectrum) { r.spectrumStep=fs/double(nf); r.spectrum.resize(nf/2+1); }
    if (r.rms <= std::max(1e-12, maxAbs*32*std::numeric_limits<double>::epsilon())) return r;
    fft(a);
    if(includeSpectrum) {
        for(size_t k=0;k<=nf/2;++k) r.spectrum[k]=(k==0 || k==nf/2 ? 1 : 2)*std::abs(a[k])/windowSum;
    }
    // Require at least three observed periods; do not identify drift as vibration.
    double power=0, unresolved=0;
    const size_t cycleLimit=size_t(std::ceil(3.0*double(nf)/double(n)));
    for(size_t k=1;k<nf/2;++k) {
        const double p=std::norm(a[k]); power+=p;
        if(k<cycleLimit) unresolved+=p;
    }
    r.unresolvedPowerFraction=power>0 ? unresolved/power : 0;
    const size_t first = size_t(std::ceil(std::max(3.0*fs/double(n),lowHz)*double(nf)/fs));
    const size_t last = band ? std::min(nf/2-2,size_t(std::floor(highHz*double(nf)/fs))) : nf/2-2;
    if(first>last) return r;
    // A sloping boundary must not abort the search for interior local maxima.
    std::vector<size_t> candidates;
    for(size_t k=first;k<=last;++k)
        if(std::norm(a[k])>std::norm(a[k-1]) && std::norm(a[k])>=std::norm(a[k+1])) candidates.push_back(k);
    std::sort(candidates.begin(),candidates.end(),[&](size_t l,size_t h){return std::norm(a[l])>std::norm(a[h]);});
    const size_t exclude=size_t(std::ceil(3.0*double(nf)/double(n)));
    for(size_t k:candidates) {
        const double l=std::log(std::max(std::abs(a[k-1]),1e-300));
        const double m=std::log(std::max(std::abs(a[k]),1e-300));
        const double h=std::log(std::max(std::abs(a[k+1]),1e-300));
        const double curvature=l-2*m+h;
        const double d=curvature<0 ? std::clamp(0.5*(l-h)/curvature,-0.5,0.5) : 0;
        const double f=(double(k)+d)*fs/double(nf);
        if(f<3.0*fs/double(n) || (band && (f<lowHz || f>highHz))) continue;
        bool close=false;
        for(const auto& p:r.peaks) if(std::abs(p.frequency-f)<3*fs/double(n)) close=true;
        if(close) continue;
        std::vector<double> background;
        const size_t begin=k>10*exclude ? std::max(first,k-10*exclude) : first;
        const size_t end=std::min(last,k+10*exclude);
        for(size_t j=begin;j<=end;++j)
            if(j+exclude<k || j>k+exclude) background.push_back(std::abs(a[j]));
        double contrast=0;
        if(background.size()>=8) {
            auto mid=background.begin()+background.size()/2;
            std::nth_element(background.begin(),mid,background.end());
            contrast=std::abs(a[k])/std::max(*mid,1e-300);
        }
        r.peaks.push_back({f,2*std::exp(m-0.25*(l-h)*d)/windowSum,contrast});
        if(r.peaks.size()==peakCount) break;
    }
    if(r.peaks.empty()) return r;
    std::sort(r.peaks.begin(),r.peaks.end(),[](const auto& l,const auto& h){return l.amplitude>h.amplitude;});
    r.hasCandidate=true;
    r.frequency=r.peaks.front().frequency;
    r.localContrast=r.peaks.front().contrast;
    // Evaluate the Hann-weighted DFT at the refined frequency. This compensates
    // both coherent gain and off-bin scalloping instead of reading a raw FFT bin.
    std::complex<double> z(0,0), ph(1,0);
    const auto step=std::polar(1.0,-2*pi*r.frequency/fs);
    for (size_t i=0; i<n; ++i) {
        double y=(x[i]-x[0])-mean-slope*(double(i)-center)/double(n);
        double w=0.5-0.5*std::cos(2*pi*double(i)/double(n-1));
        z += y*w*ph; ph*=step;
    }
    r.amplitude=2*std::abs(z)/windowSum;
    r.peaks.front().amplitude=r.amplitude;
    // Keep candidates even when not prominent; contrast is a heuristic, NOT
    // calibrated confidence or proof of a stable vibration source.
    r.hasPeak=r.localContrast>=6;
    return r;
}
} // namespace vibration
