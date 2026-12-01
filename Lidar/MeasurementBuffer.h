#pragma once
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <vector>

// Caller serializes access. Stop accepting data before taking a snapshot.
/**
  * @brief  保存连续位移数据并检查数据包的连续性、长度及饱和状态。
  * @note   支持单次最长连续段和持续环形窗口；并发访问由调用方加锁。
  */
struct MeasurementBuffer {
    std::vector<double> values; /*!< 位移缓冲，单位 μm；单次模式按时间排列，环形模式按写入位置存储。 */
    std::vector<double> longest; /*!< 单次模式保留的历史最长连续段，单位 μm。 */
    size_t target=0; /*!< 单次目标点数或环形容量，配置时必须大于 0。 */
    int expectedLength=0; /*!< 每个数据包应包含的有效采样点数。 */
    uint64_t expectedDelta=0; /*!< 预期相邻数据包的 tick 间隔。 */
    uint64_t previous=0;      /*!< 上一包去掉饱和标志后的 31 位 tick 值。 */
    uint64_t packets=0;       /*!< 本次配置以来接收并检查的数据包总数。 */
    uint64_t gaps=0;          /*!< tick 不连续次数，包括丢包、重复或倒序。 */
    uint64_t bad=0;           /*!< 无效数据包或回调处理异常的累计次数。 */
    uint64_t saturated=0;     /*!< 带饱和标志的数据包累计数量。 */
    bool havePrevious=false; /*!< true：已有可用于连续性校验的上一包时间戳。 */
    bool rolling=false; /*!< true：持续环形模式；false：单次模式。 */
    size_t writeIndex=0; /*!< 环形缓冲下一次写入位置，范围为 [0,target)。 */
    size_t filled=0;     /*!< 当前环形连续段有效点数，最大为 target。 */
    uint64_t revision=0; /*!< 数据接收或环形分段时递增的版本号，用于识别更新。 */
    /**
      * @brief  初始化持续测量用的固定容量环形缓冲区。
      * @param[in] count: 窗口容量，单位为采样点，调用方须保证大于 0。
      * @param[in] length: 每包预期有效点数。
      * @param[in] delta: 预期包间 tick 间隔。
      * @retval 无。
      * @note   清空历史数据和统计计数；调用方负责串行访问。
      */
    void configureRolling(size_t count, int length, uint64_t delta) {
        configure(count,length,delta);
        rolling=true; values.resize(count);
    }
    /**
      * @brief  按采样时间顺序复制当前完整连续窗口。
      * @param  无。
      * @retval 位移副本，单位 μm；非环形模式或窗口未积满时返回空数组。
      * @note   调用方须与 append 串行访问，或在同一互斥锁下调用。
      */
    std::vector<double> snapshot() const {
        if (!rolling || filled<target) return {};
        std::vector<double> result; result.reserve(target);
        result.insert(result.end(),values.begin()+writeIndex,values.end());
        result.insert(result.end(),values.begin(),values.begin()+writeIndex);
        return result;
    }
    uint64_t firstGapDelta=0; /*!< 首次异常包间 tick 差；无间断时为 0。 */
    /**
      * @brief  初始化单次采集缓冲区，并清空历史段和统计计数。
      * @param[in] count: 目标采样点数，调用方须保证大于 0。
      * @param[in] length: 每包预期有效点数。
      * @param[in] delta: 预期包间 tick 间隔。
      * @retval 无。
      */
    void configure(size_t count, int length, uint64_t delta) {
        target=count; expectedLength=length; expectedDelta=delta;
        previous=packets=gaps=bad=saturated=0; havePrevious=false;
        firstGapDelta=0;
        rolling=false; writeIndex=filled=0; revision=0;
        values.clear(); values.reserve(count);
        longest.clear(); longest.reserve(count);
    }
    /**
      * @brief  判断单次采集是否已达到目标点数。
      * @param  无。
      * @retval true：单次缓冲已满；false：未满或处于持续环形模式。
      */
    bool full() const { return !rolling && values.size() >= target; }
    /**
      * @brief  检查本次采集是否出现数据间断、无效包或饱和包。
      * @param  无。
      * @retval true：三项异常计数均为 0；false：至少发生过一项异常。
      * @note   该结果反映整次采集历史，不等同于当前连续窗口是否可分析。
      */
    bool valid() const { return gaps==0 && bad==0 && saturated==0; }
    /**
      * @brief  在数据异常处切断当前连续段，避免跨间断拼接数据。
      * @param  无。
      * @retval 无。
      * @note   单次模式保留最长历史段；环形模式重置有效点数和写入位置。
      */
    void split() {
        if (rolling) { filled=writeIndex=0; havePrevious=false; ++revision; return; }
        if (values.size()>longest.size()) values.swap(longest);
        values.clear();
        havePrevious=false;
    }
    /**
      * @brief  选择单次模式下最长的有效连续数据段。
      * @param  无。
      * @retval 当前段或历史最长段的只读引用，单位 μm；无数据时引用空数组。
      * @note   仅用于单次模式；引用内容会随后续写入或重新配置而变化。
      */
    const std::vector<double>& best() const {
        return values.size()>=longest.size() ? values : longest;
    }
    /**
      * @brief  校验并写入一个位移数据包，遇到异常时自动切断连续段。
      * @param[in] tick: 包时间戳；第 31 位为饱和标记，其余 31 位用于连续性检查。
      * @param[in] data: 固定容量 N 的位移数组，单位 μm；N 为模板参数。
      * @param[in] length: 本包有效点数，必须与 expectedLength 相同且不超过 N。
      * @retval 无。
      * @note   更新数据缓冲、revision 及异常统计；不修改 data。
      * @note   调用方须保证已配置缓冲并串行访问；单次缓冲已满时忽略后续包。
      */
    template<size_t N>
    void append(uint64_t tick, const double (&data)[N], int length) {
        if (full()) return;
        ++packets;
        if (tick & 0x80000000ULL) { ++saturated; split(); return; }
        tick &= 0x7fffffffULL;
        if (havePrevious && ((tick-previous)&0x7fffffffULL)!=expectedDelta) {
            const auto delta=(tick-previous)&0x7fffffffULL;
            if (gaps==0) firstGapDelta=delta;
            ++gaps;
            split();
            // Discard duplicate or backward packets, rather than seeding a new segment.
            if (delta==0 || delta>0x40000000ULL) return;
        }
        previous=tick; havePrevious=true;
        if (length<=0 || length>int(N) || length!=expectedLength) { ++bad; split(); return; }
        for (int i=0; i<length; ++i)
            if (!std::isfinite(data[i])) { ++bad; split(); return; }
        // Every segment is contiguous; never concatenate across an invalid packet.
        for (int i=0; i<length && !full(); ++i) {
            if (rolling) {
                values[writeIndex]=data[i]; writeIndex=(writeIndex+1)%target;
                filled=std::min(target,filled+1);
            } else values.push_back(data[i]);
        }
        ++revision;
    }
};
