#pragma once
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <vector>

/**
  * @brief  绘图使用的二维点及连线、突出状态。
  * @note   坐标单位由图表决定：时间 s、频率 Hz 或位移 μm。
  */
struct DisplayPoint {
    double x=0; /*!< 横轴数据坐标。 */
    double y=0; /*!< 纵轴数据坐标。 */
    bool connected=true; /*!< 是否允许从前一点连线到当前点。 */
    bool prominent=true; /*!< 是否按突出候选样式绘制，false 时通常绘制灰色点。 */
};
// Ordered extrema per pixel column preserve impulses and peaks when zoomed out.
/**
  * @brief  按可见像素列提取有序极值，缩小显示时保留尖峰和脉冲。
  * @param[in] data: 原始纵轴数据，只读且不改变分析用采样点。
  * @param[in] start: 第一个采样点的横轴坐标。
  * @param[in] step: 相邻采样点的横轴间隔，须大于 0。
  * @param[in] xmin: 可见横轴下限。
  * @param[in] xmax: 可见横轴上限，须大于 xmin。
  * @param[in] pixels: 用于显示的横向像素列数，须大于 0。
  * @param[in] offset: 显示时从纵轴值中减去的偏移量。
  * @retval 按原始时间顺序排列的显示点；输入为空或范围无效时返回空列表。
  */
inline std::vector<DisplayPoint> envelope(const std::vector<double>& data,double start,double step,
    double xmin,double xmax,size_t pixels,double offset=0) {
    std::vector<DisplayPoint> out;
    if(data.empty() || step<=0 || xmax<=xmin || pixels==0) return out;
    const size_t begin=size_t(std::clamp(std::floor((xmin-start)/step),0.,double(data.size())));
    const size_t end=size_t(std::clamp(std::ceil((xmax-start)/step)+1,0.,double(data.size())));
    if(end<=begin) return out;
    const size_t stride=std::max(size_t(1),(end-begin+pixels-1)/pixels);
    for(size_t i=begin;i<end;i+=stride) {
        size_t lo=i,hi=i;
        for(size_t j=i+1;j<std::min(end,i+stride);++j) {
            if(data[j]<data[lo]) lo=j;
            if(data[j]>data[hi]) hi=j;
        }
        if(lo>hi) std::swap(lo,hi);
        out.push_back({start+double(lo)*step,data[lo]-offset});
        if(hi!=lo) out.push_back({start+double(hi)*step,data[hi]-offset});
    }
    return out;
}
/**
  * @brief  保存某个分析窗口的主频候选，用于趋势图及导出。
  */
struct TrendPoint {
    double seconds=0;   /*!< 会话或回放时间，单位 s。 */
    double frequency=0; /*!< 主频候选频率，单位 Hz，candidate 为 true 时有效。 */
    double amplitude=0; /*!< 主频候选单边位移振幅，单位 μm。 */
    bool candidate=false; /*!< 是否存在可分辨的主频候选。 */
    bool prominent=false; /*!< 该候选是否达到局部突出判据。 */
    uint64_t segment=0; /*!< 会话代次与连续段组合标识；不同标识之间不连线。 */
};
/**
  * @brief  把候选频率历史转换为绘图点，并在缺测或分段处断开连线。
  * @param[in] history: 按时间排列的主频候选历史。
  * @retval 横轴为秒、纵轴为 Hz 的显示点列表。
  * @note   仅同一连续段中相邻且突出的候选点连接；无候选点不绘制。
  */
inline std::vector<DisplayPoint> trendDisplay(const std::vector<TrendPoint>& history) {
    std::vector<DisplayPoint> result;
    const TrendPoint* previous=nullptr;
    for(const auto& p:history) {
        if(!p.candidate) { previous=nullptr; continue; }
        bool link=previous && previous->prominent && p.prominent && previous->segment==p.segment && p.seconds>previous->seconds;
        result.push_back({p.seconds,p.frequency,link,p.prominent}); previous=&p;
    }
    return result;
}
/**
  * @brief  判断结果帧是否属于当前请求代次。
  * @param[in] frame: 结果帧的代次编号。
  * @param[in] requested: 当前请求的代次编号。
  * @retval true：代次一致；false：帧已过期。
  */
inline bool currentGeneration(uint64_t frame,uint64_t requested) { return frame==requested; }
