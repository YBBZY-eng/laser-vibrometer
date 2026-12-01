#pragma once
#include "MeasurementBuffer.h"
#include "StreamTiming.h"
#include "VibrationAnalysis.h"
#include "lib_lidar_net.h"
#include <atomic>
#include <mutex>
#include <stdexcept>
#include <string>

/** 激光测振仪采集类（C++20，无 Qt 依赖）。
 * 使用方法：
 *   VibrationMeter meter;
 *   meter.open("192.168.1.2");       // 连接并读取设备实际采样率
 *   meter.start(2.0);               // 最近 2 秒的连续窗口，SDK 后台回调采集
 *   // 调用方每隔约 0.5 秒执行以下代码；不要忙循环：
 *   auto frame = meter.read();
 *   if (!frame.samples.empty()) {
 *       auto result = meter.analyze(frame);
 *       // result.hasCandidate 才能使用 frequency (Hz)、amplitude (um)。
 *       // hasPeak 仅表示突出候选，不能单凭它确认物理振动源的基频。
 *   }
 *   meter.stop();                  // 停止采集，保留缓冲结果
 *   meter.close();                 // 断开并释放 SDK；析构也会自动执行
 *
 * open/start 失败抛出 std::exception，调用方应 try/catch。
 * 生命周期操作与 read/analyze 应在同一控制线程串行调用；SDK 回调内部加锁。
 * 一个进程只允许一个本类实例占用 SDK，不可与其他 SDK 采集流程同时运行。
 * 本类不可复制。使用 x64，链接 osp_lidar_net.lib，运行目录放 SDK DLL。
 * 断包/无效/饱和数据会切断窗口；连续窗口不足时 samples 为空。
 * read 返回副本，FFT 不持有回调锁；revision 未变时无需重复分析。
 */
/**
  * @brief  封装激光测振设备连接、连续采集、停止及分析操作。
  * @note   生命周期接口在同一控制线程串行调用；内部回调使用互斥锁。
  */
class VibrationMeter {
public:
    /**
      * @brief  一次读取获得的位移窗口及采集状态快照。
      * @note   samples 为副本，窗口未完整时可能为空；分析须检查 failed。
      */
    struct Frame {
        std::vector<double> samples; /*!< 连续等间隔的原始位移副本，单位 μm，未去均值。 */
        double sampleRate=0;         /*!< 设备采样率，单位 Hz；由时序参数校验。 */
        uint64_t revision=0;  /*!< 缓冲版本号；未变化时通常无需重复分析。 */
        uint64_t gaps=0;      /*!< 本次采集累计 tick 间断次数。 */
        uint64_t bad=0;       /*!< 本次采集累计无效包或处理异常次数。 */
        uint64_t saturated=0; /*!< 本次采集累计饱和包数量。 */
        size_t filled=0;   /*!< 环形模式为当前有效点数；单次模式为最长连续段点数。 */
        bool failed=false; /*!< true 表示 SDK 回调处理异常，需要停止并检查。 */
    };
    /**
      * @brief  构造尚未初始化 SDK、尚未连接设备的采集对象。
      * @param  无。
      * @retval 无（构造函数）。
      */
    VibrationMeter()=default;
    /**
      * @brief  禁止复制采集对象，避免多个对象共同拥有同一 SDK 资源。
      * @param[in] 未命名引用: 拟复制的采集对象。
      * @retval 无；该构造函数已删除，调用会导致编译错误。
      */
    VibrationMeter(const VibrationMeter&)=delete;
    /**
      * @brief  禁止复制赋值，避免重复释放设备资源。
      * @param[in] 未命名引用: 拟赋值的采集对象。
      * @retval 不可返回；该赋值运算符已删除，调用会导致编译错误。
      */
    VibrationMeter& operator=(const VibrationMeter&)=delete;
    /**
      * @brief  析构采集对象，自动停止采集并关闭设备和 SDK。
      * @param  无。
      * @retval 无（析构函数）。
      */
    ~VibrationMeter(){close();}

    // 重连前自动关闭当前连接；失败时自动回滚已获取的 SDK 资源。
    /**
      * @brief  连接指定设备，读取协议信息并校验实际采样时序。
      * @param[in] ip: 设备 IP 地址，默认 192.168.1.2。
      * @retval 无。
      * @note   重连前关闭旧连接；失败抛出异常并回滚已获取资源。
      * @note   生命周期操作须在控制线程串行调用；同一进程仅允许一个本类实例占用 SDK。
      */
    void open(std::string ip="192.168.1.2") {
        close();
        { std::lock_guard route(routeMutex_);
        if(owner_) throw std::runtime_error("SDK is already owned by another VibrationMeter");
        owner_=this; }
        try {
            check(device_init(),"device_init"); initialized_=true;
            check(device_add(&handle_,ip.data(),callback),"device_add"); connected_=true;
            check(device_get_info_ex(handle_,&info_),"device_get_info_ex");
            check(device_get_pack_details(handle_,&details_),"device_get_pack_details");
            if(info_.data_protocol_ver!=0 && info_.data_protocol_ver!=1)
                throw std::runtime_error("Unsupported data protocol");
            auto t=resolveStreamTiming(details_.sample_rate,device_get_sample_rate(handle_),details_.rem_len,
                info_.data_protocol_ver==0?256:512,details_.tick_delta,details_.tick_delta_per_point,info_.tick_clock_freq);
            fs_=t.sampleRate; delta_=t.packetTicks;
        } catch(...) {
            if(connected_) device_remove(handle_);
            if(initialized_) device_deinit();
            connected_=initialized_=false;
            { std::lock_guard route(routeMutex_); owner_=nullptr; } throw;
        }
    }
    // rolling=true：持续更新；false：收满后停止接纳数据，read 返回最长连续段。
    // 每次 start 清空上次缓冲及计数。1024..8000000 点，秒数范围 (0,120]。
    /**
      * @brief  清空采集状态并启动指定窗口长度的设备采集。
      * @param[in] seconds: 窗口时长，单位 s，范围 (0,120]，默认 2。
      * @param[in] rolling: true 为持续环形采集；false 为达到目标点数后不再接纳数据。
      * @retval 无。
      * @note   须先成功 open；窗口必须对应 1024～8000000 点，失败抛出异常。
      */
    void start(double seconds=2, bool rolling=true) {
        if(!connected_) throw std::runtime_error("Call open before start");
        const double n=std::ceil(seconds*fs_);
        if(!std::isfinite(seconds)||seconds<=0||seconds>120||n<1024||n>8000000)
            throw std::runtime_error("Window requires 1024..8000000 samples and 0..120 seconds");
        stop();
        { std::lock_guard lock(mutex_);
          if(rolling) buffer_.configureRolling(size_t(n),details_.rem_len,delta_);
          else buffer_.configure(size_t(n),details_.rem_len,delta_);
          failed_=false; accepting_=true; }
        try { check(device_measure_mode_entry(handle_),"device_measure_mode_entry"); measuring_=true; }
        catch(...) { stop(); throw; }
    }
    // 可重复调用；不在回调锁内等待 SDK 停止，避免回调线程与主线程互相等待。
    /**
      * @brief  停止接纳回调数据并退出设备测量模式，保留已有缓冲。
      * @param  无。
      * @retval 无。
      * @note   可重复调用；在缓冲锁外调用 SDK 停止接口。
      */
    void stop() noexcept {
        { std::lock_guard lock(mutex_); accepting_=false; }
        if(measuring_) { device_measure_mode_exit(handle_); measuring_=false; }
    }
    /**
      * @brief  停止测量、移除设备并释放本对象占用的 SDK 资源。
      * @param  无。
      * @retval 无。
      * @note   可重复调用；不会清空已保留的缓冲或设备信息。
      */
    void close() noexcept {
        stop();
        if(connected_) { device_remove(handle_); connected_=false; }
        if(initialized_) { device_deinit(); initialized_=false; }
        std::lock_guard route(routeMutex_);
        if(owner_==this) owner_=nullptr;
    }
    /**
      * @brief  在互斥锁保护下复制采集窗口及状态信息。
      * @param  无。
      * @retval Frame 副本：包含位移 μm、采样率 Hz、版本号、异常计数及失败状态。
      * @note   持续模式窗口未满时 samples 为空；单次模式返回最长连续段。
      */
    Frame read() const {
        std::lock_guard lock(mutex_);
        Frame f;
        f.samples=buffer_.rolling?buffer_.snapshot():buffer_.best();
        f.sampleRate=fs_; f.revision=buffer_.revision; f.gaps=buffer_.gaps;
        f.bad=buffer_.bad; f.saturated=buffer_.saturated;
        f.filled=buffer_.rolling?buffer_.filled:buffer_.best().size(); f.failed=failed_;
        return f;
    }
    // 仅用于停止后的详细诊断；返回副本，不暴露可修改的内部缓冲。
    /**
      * @brief  复制完整缓冲及诊断计数，用于停止采集后的详细检查。
      * @param  无。
      * @retval MeasurementBuffer 副本，包含数据段、tick 和异常统计。
      * @note   建议仅在 stop 后调用，避免复制大缓冲影响实时采集。
      */
    MeasurementBuffer diagnostics() const { std::lock_guard lock(mutex_); return buffer_; }
    /**
      * @brief  读取已解析的实际采样率。
      * @param  无。
      * @retval 采样率，单位 Hz；首次成功 open 前为 0。
      */
    double sampleRate() const noexcept { return fs_; }
    /**
      * @brief  读取最近一次设备连接取得的设备信息。
      * @param  无。
      * @retval 内部 DeviceInfo_Ex_t 的只读引用。
      * @note   成功 open 后使用；对象销毁后引用失效，重连会更新内容。
      */
    const DeviceInfo_Ex_t& deviceInfo() const noexcept { return info_; }
    /**
      * @brief  读取最近一次设备连接取得的数据包参数。
      * @param  无。
      * @retval 内部 T_PackDetails 的只读引用。
      * @note   成功 open 后使用；对象销毁后引用失效，重连会更新内容。
      */
    const T_PackDetails& packetDetails() const noexcept { return details_; }
    // 默认全频搜索，不固定 159 Hz。includeSpectrum=true 可获取单边幅度谱用于绘图。
    // 本函数也可独立分析回放数据：填写 Frame.samples 和 Frame.sampleRate 即可。
    /**
      * @brief  使用统一频谱算法分析采集帧或离线回放帧。
      * @param[in] f: 输入帧；samples 为连续位移 μm，sampleRate 为采样率 Hz。
      * @param[in] peaks: 最多保留的候选峰数量，范围 1～20。
      * @param[in] includeSpectrum: true 时返回单边幅度谱，供界面绘图。
      * @param[in] lowHz: 搜索下限 Hz；与 highHz 同为 0 表示全频搜索。
      * @param[in] highHz: 搜索上限 Hz；指定时须小于采样率的一半且大于 lowHz。
      * @retval vibration::Result：候选频率、振幅、统计量和可选幅度谱。
      * @note   f.failed 为 true 时抛出 std::runtime_error；其他参数检查由统一分析函数执行。
      */
    static vibration::Result analyze(const Frame& f, size_t peaks=5, bool includeSpectrum=false,
                                     double lowHz=0, double highHz=0) {
        if(f.failed) throw std::runtime_error("Acquisition callback failed");
        return vibration::analyze(f.samples,f.sampleRate,lowHz,highHz,peaks,includeSpectrum);
    }
private:
    /**
      * @brief  检查 SDK 返回码，将失败状态转换为异常。
      * @param[in] code: SDK 返回码；0 表示成功。
      * @param[in] name: 接口名称，用于构造错误消息。
      * @retval 无。
      * @note   code 非 0 时抛出 std::runtime_error。
      */
    static void check(int code,const char* name) {
        if(code) throw std::runtime_error(std::string(name)+" failed, code="+std::to_string(code));
    }
    /**
      * @brief  接收 SDK 推送的数据包，按协议写入采集缓冲。
      * @param[in] 未命名 DevHandle: SDK 传入的设备句柄，本实现未使用。
      * @param[in] out: SDK 数据包数组首地址，仅在回调期间读取。
      * @param[in] count: 本次回调包含的数据包数量。
      * @retval 无。
      * @note   由 SDK 线程调用；内部加锁，数据处理异常会置失败标记并停止接纳数据。
      */
    static void callback(DevHandle,const void* out,unsigned int count) noexcept {
        std::lock_guard route(routeMutex_);
        auto* self=owner_; if(!self||!out) return;
        std::lock_guard lock(self->mutex_);
        if(!self->accepting_) return;
        try {
            for(unsigned i=0;i<count&&!self->buffer_.full();++i) {
                if(self->info_.data_protocol_ver==0) {
                    const auto& p=static_cast<const MeasureResult_t*>(out)[i];
                    self->buffer_.append(p.tick,p.rem_angle,p.rem_angle_len);
                } else {
                    const auto& p=static_cast<const MeasureResult1_t*>(out)[i];
                    self->buffer_.append(p.tick,p.rem_angle,p.rem_angle_len);
                }
            }
        } catch(...) { ++self->buffer_.bad; self->failed_=true; self->accepting_=false; }
    }
    inline static std::recursive_mutex routeMutex_; /*!< 保护静态 owner_ 的递归互斥锁，用于回调路由和资源归属。 */
    inline static VibrationMeter* owner_=nullptr; /*!< 当前独占 SDK 的采集对象；nullptr 表示未占用。 */
    mutable std::mutex mutex_; /*!< 保护缓冲及回调状态的互斥锁；允许 const 读取函数加锁。 */
    MeasurementBuffer buffer_; /*!< 原始连续位移缓冲与异常统计。 */
    DeviceInfo_Ex_t info_{}; /*!< 最近一次连接读取的设备信息，包括协议和 tick 时钟。 */
    T_PackDetails details_{}; /*!< SDK 数据包布局、采样率及时间间隔参数。 */
    DevHandle handle_=0; /*!< SDK 设备句柄，连接成功后使用。 */
    double fs_=0; /*!< 校验后的实际采样率，单位 Hz。 */
    uint64_t delta_=0; /*!< 校验后的预期包间 tick 间隔。 */
    bool initialized_=false; /*!< SDK 初始化成功标志，用于配对释放。 */
    bool connected_=false;   /*!< 设备连接成功标志，用于配对移除。 */
    bool measuring_=false;   /*!< 设备已进入测量模式的标志。 */
    bool accepting_=false;   /*!< 允许回调写入采集缓冲的标志。 */
    bool failed_=false;      /*!< 回调处理失败标志；start 时清零。 */
};
