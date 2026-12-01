#include "Engine.h"
#include "MeasurementBuffer.h"
#include "StreamTiming.h"
#include "lib_lidar_net.h"
#include <QFile>
#include <algorithm>
#include <chrono>
#include <cstring>
#include <random>

using Clock=std::chrono::steady_clock;
namespace {
/**
  * @brief  检查 SDK 返回码并报告失败接口。
  * @param[in] code: SDK 返回码，0 表示成功。
  * @param[in] name: 接口名称，用于错误消息。
  * @retval 无。
  * @note   非 0 返回码抛出 std::runtime_error。
  */
void check(int code,const char* name) {
    if(code) throw std::runtime_error(std::string(name)+" failed: "+std::to_string(code));
}
/**
  * @brief  后台引擎内部使用的 SDK 设备会话及环形采集缓冲。
  * @note   生命周期由工作线程管理，SDK 回调通过 owner 找到当前会话。
  */
class DeviceSession {
public:
    static std::atomic<DeviceSession*> owner; /*!< 当前回调所属会话指针，无会话时为 nullptr。 */
    std::mutex mutex; /*!< 保护回调和工作线程共享的缓冲及状态。 */
    MeasurementBuffer buffer; /*!< 连续环形位移窗口及包异常计数。 */
    bool initialized=false;    /*!< SDK 已初始化标志。 */
    bool connected=false;      /*!< 设备已连接标志。 */
    bool measuring=false;      /*!< 已进入测量模式的标志。 */
    bool accepting=false;      /*!< 允许回调写入数据的标志。 */
    bool callbackFailed=false; /*!< 回调数据处理发生异常的标志。 */
    DevHandle handle=0; /*!< SDK 返回的设备连接句柄。 */
    int protocol=-1; /*!< 数据协议版本：0 或 1；-1 表示尚未识别。 */
    int length=0;    /*!< 当前协议每包有效采样点数。 */
    double fs=0; /*!< 校验后的实际采样率，单位 Hz。 */
    uint64_t delta=0; /*!< 预期相邻包 tick 间隔。 */
    QString ip; /*!< 当前连接的设备 IP，用于避免重复连接同一地址。 */
    /**
      * @brief  在 SDK 回调中将接收的数据包写入环形采集缓冲。
      * @param[in] 未命名 DevHandle: 设备句柄，本实现未使用。
      * @param[in] out: SDK 数据包数组地址，仅在本次回调期间读取。
      * @param[in] count: 本次回调的数据包数量。
      * @retval 无。
      * @note   按设备协议选择包类型；数据处理失败时置 callbackFailed 并停止接纳数据。
      */
    static void callback(DevHandle,const void* out,unsigned int count) noexcept {
        auto self=owner.load(); if(!self || !out) return;
        try {
            std::lock_guard lock(self->mutex);
            if(!self->accepting) return;
            for(unsigned int i=0;i<count;++i) {
                if(self->protocol==0) {
                    const auto& p=static_cast<const MeasureResult_t*>(out)[i];
                    self->buffer.append(p.tick,p.rem_angle,p.rem_angle_len);
                } else {
                    const auto& p=static_cast<const MeasureResult1_t*>(out)[i];
                    self->buffer.append(p.tick,p.rem_angle,p.rem_angle_len);
                }
            }
        } catch(...) {
            std::lock_guard lock(self->mutex); self->callbackFailed=true; self->accepting=false;
        }
    }
    /**
      * @brief  打开图形界面使用的设备会话，并验证协议和采样时序。
      * @param[in] address: 设备 IP 地址。
      * @retval 无。
      * @note   已连接同一地址时直接返回；SDK 或时序检查失败时抛出异常。
      */
    void open(const QString& address) {
        if(connected && ip==address) return;
        close(); owner=this;
        check(device_init(),"device_init"); initialized=true;
        auto utf=address.toUtf8();
        check(device_add(&handle,utf.data(),callback),"device_add"); connected=true; ip=address;
        DeviceInfo_Ex_t info{}; T_PackDetails details{};
        check(device_get_info_ex(handle,&info),"device_get_info_ex");
        check(device_get_pack_details(handle,&details),"device_get_pack_details");
        protocol=info.data_protocol_ver;
        if(protocol!=0 && protocol!=1) throw std::runtime_error("Unsupported protocol");
        auto timing=resolveStreamTiming(details.sample_rate,device_get_sample_rate(handle),details.rem_len,
            protocol==0?256:512,details.tick_delta,details.tick_delta_per_point,info.tick_clock_freq);
        fs=timing.sampleRate; delta=timing.packetTicks; length=details.rem_len;
    }
    /**
      * @brief  重置环形缓冲并启动设备测量。
      * @param[in] n: 连续分析窗口的采样点数，调用方须已校验有效范围。
      * @retval 无。
      * @note   调用前须成功 open；启动失败抛出异常。
      */
    void start(size_t n) {
        stop();
        { std::lock_guard lock(mutex); buffer.configureRolling(n,length,delta); callbackFailed=false; accepting=true; }
        try { check(device_measure_mode_entry(handle),"device_measure_mode_entry"); measuring=true; }
        catch(...) { std::lock_guard lock(mutex); accepting=false; throw; }
    }
    /**
      * @brief  停止接纳回调数据并退出测量模式。
      * @param  无。
      * @retval 无。
      * @note   保留缓冲区，可重复调用。
      */
    void stop() {
        { std::lock_guard lock(mutex); accepting=false; }
        if(measuring) { device_measure_mode_exit(handle); measuring=false; }
    }
    /**
      * @brief  停止测量并释放设备连接与 SDK，清除回调对象指针。
      * @param  无。
      * @retval 无。
      */
    void close() {
        stop();
        if(connected) { device_remove(handle); connected=false; }
        if(initialized) { device_deinit(); initialized=false; }
        owner=nullptr;
    }
    /**
      * @brief  销毁设备会话并释放采集资源。
      * @param  无。
      * @retval 无（析构函数）。
      */
    ~DeviceSession(){close();}
};
std::atomic<DeviceSession*> DeviceSession::owner{nullptr};
/**
  * @brief  读取并校验二进制连续位移记录。
  * @param[in] path: 原始 .bin 文件路径。
  * @param[out] fs: 从文件首个 double 读取的采样率，单位 Hz。
  * @retval 文件中全部位移采样点，单位 μm。
  * @note   文件须包含采样率及 1024～8000000 个有限位移值；失败抛出异常。
  */
std::vector<double> loadRecording(const QString& path,double& fs) {
    QFile file(path);
    if(!file.open(QIODevice::ReadOnly)) throw std::runtime_error("Cannot open recording");
    const auto bytes=file.size();
    if(bytes<qint64(1025*sizeof(double)) || bytes>qint64(8000001*sizeof(double)) || bytes%sizeof(double))
        throw std::runtime_error("Recording must contain 1024..8000000 samples (double rate + double samples)");
    if(file.read(reinterpret_cast<char*>(&fs),sizeof(fs))!=sizeof(fs)) throw std::runtime_error("Truncated sample rate");
    if(!std::isfinite(fs) || fs<=0) throw std::runtime_error("Invalid recorded sample rate");
    std::vector<double> data(size_t(bytes)/sizeof(double)-1);
    const auto need=qint64(data.size()*sizeof(double));
    if(file.read(reinterpret_cast<char*>(data.data()),need)!=need) throw std::runtime_error("Truncated recording");
    for(double v:data) if(!std::isfinite(v)) throw std::runtime_error("Non-finite recorded displacement");
    return data;
}
/**
  * @brief  根据整数索引生成可重复的伪随机均匀数。
  * @param[in] i: 样本索引或随机序列索引。
  * @retval 范围 (0,1) 的 double 值，用于生成模拟噪声。
  */
double randomUnit(uint64_t i) {
    i+=0x9e3779b97f4a7c15ULL; i=(i^(i>>30))*0xbf58476d1ce4e5b9ULL;
    i=(i^(i>>27))*0x94d049bb133111ebULL; i^=i>>31;
    return (double(i>>11)+0.5)/9007199254740992.0;
}
}
/**
  * @brief  构造分析引擎并启动后台工作线程。
  * @param  无。
  * @retval 无（构造函数）。
  */
Engine::Engine():thread([this]{run();}){}
/**
  * @brief  请求后台线程退出并等待线程结束。
  * @param  无。
  * @retval 无（析构函数）。
  * @note   可能等待当前采集清理或分析操作完成。
  */
Engine::~Engine(){shutdown(); if(thread.joinable()) thread.join();}
/**
  * @brief  提交新的控制命令，并使旧代次结果失效。
  * @param[in] action: 准备、开始、停止或定位命令。
  * @param[in] settings: 本次命令使用的设备、回放或模拟参数。
  * @retval 新命令的代次编号，用于过滤过期结果。
  * @note   尚未执行的旧命令会被最新命令替换。
  */
uint64_t Engine::request(Action action,const Settings& settings) {
    std::lock_guard lock(mutex);
    const uint64_t id=++generation;
    pending=Command{action,settings,id}; output.reset(); wake.notify_all(); return id;
}
/**
  * @brief  通知后台线程退出并唤醒等待中的线程。
  * @param  无。
  * @retval 无。
  * @note   本函数不等待线程结束，可通过 finished 查询完成状态。
  */
void Engine::shutdown(){closing=true; ++generation; wake.notify_all();}
/**
  * @brief  取走当前最新结果帧，并清空输出槽。
  * @param  无。
  * @retval 最新只读帧的共享指针；没有待处理帧时为空。
  * @note   内部加锁；重复调用不会重复返回同一待处理帧。
  */
std::shared_ptr<const Frame> Engine::take(){std::lock_guard lock(mutex); auto value=output; output.reset(); return value;}
/**
  * @brief  发布与当前命令代次匹配的最新结果帧。
  * @param[in] frame: 待发布的结果帧，须为非空共享指针。
  * @retval 无。
  * @note   关闭期间或代次过期时丢弃；输出槽仅保留最新帧。
  */
void Engine::publish(std::shared_ptr<Frame> frame) {
    std::lock_guard lock(mutex);
    if(frame->generation==generation && !closing) output=std::move(frame);
}
/**
  * @brief  在后台处理命令、采集或生成数据，并执行连续窗口频谱分析。
  * @param  无。
  * @retval 无。
  * @note   工作线程入口；异常转换为错误帧发布，退出时释放设备。
  */
void Engine::run() {
    DeviceSession device;
    Settings settings;
    std::vector<double> recording;
    QString loadedFile;
    double recordedFs=0,fs=4000,origin=0;
    size_t n=8000;
    uint64_t id=0,sequence=0,lastRevision=0;
    bool active=false,oneShot=false;
    auto started=Clock::now(),next=started;
    auto latest=std::make_shared<Frame>();
    auto status=[&](QString message,bool error=false){
        auto f=std::make_shared<Frame>(*latest);
        f->generation=id; f->running=active; f->error=error; f->message=std::move(message);
        if(error) f->ready=false;
        latest=f; publish(f);
    };
    while(!closing) {
        try {
            std::optional<Command> command;
            {
                std::unique_lock lock(mutex);
                wake.wait_for(lock,std::chrono::milliseconds(20),[&]{return pending.has_value() || closing;});
                command=std::move(pending); pending.reset();
            }
            if(closing) break;
            if(command) {
                id=command->generation; settings=command->settings;
                active=false; oneShot=false; device.stop();
                latest=std::make_shared<Frame>(); latest->generation=id;
                latest->source=settings.source==Source::Device ? "真实设备" : settings.source==Source::Replay ? "文件回放" : "模拟数据";
                if(command->action==Action::Stop) { device.close(); status("已停止 · 图像为历史数据"); continue; }
                if(!std::isfinite(settings.window) || settings.window<=0 || settings.window>120 ||
                    !std::isfinite(settings.interval) || settings.interval<0.1 || settings.interval>60)
                    throw std::runtime_error("Invalid window or update interval");
                status(settings.source==Source::Device ? "正在连接设备…" : "正在准备数据…");
                if(settings.source==Source::Device) { device.open(settings.ip); fs=device.fs; }
                else {
                    device.close(); fs=4000;
                    if(settings.source==Source::Replay) {
                        if(loadedFile!=settings.file) { recording=loadRecording(settings.file,recordedFs); loadedFile=settings.file; }
                        fs=recordedFs; latest->totalTime=double(recording.size())/fs;
                    } else if(!std::isfinite(settings.frequency) || settings.frequency<1 || settings.frequency>1000 ||
                        !std::isfinite(settings.amplitude) || settings.amplitude<0 || settings.amplitude>10000 ||
                        !std::isfinite(settings.noise) || settings.noise<0 || settings.noise>10000)
                        throw std::runtime_error("Invalid demo parameters");
                }
                const double count=std::ceil(fs*settings.window);
                if(count<1024 || count>8000000) throw std::runtime_error("Window must contain 1024..8000000 samples");
                n=size_t(count); latest->fs=fs; latest->ready=true;
                if(settings.source==Source::Replay && recording.size()<n)
                    throw std::runtime_error("Recording is shorter than the analysis window; reduce window duration");
                if(!std::isfinite(settings.seek) || settings.seek<0) throw std::runtime_error("Invalid replay position");
                origin=settings.source==Source::Replay ? std::clamp(settings.seek,0.,latest->totalTime) : 0;
                active=command->action==Action::Start;
                oneShot=command->action==Action::Seek;
                if(settings.source==Source::Device && active) device.start(n);
                started=next=Clock::now(); lastRevision=0;
                status(active ? "正在积累连续窗口…" : "已准备 · 点击开始测量");
            }
            if(!active && !oneShot) continue;
            const auto now=Clock::now();
            if(now<next) continue;
            next=now+std::chrono::duration_cast<Clock::duration>(std::chrono::duration<double>(settings.interval));
            auto frame=std::make_shared<Frame>(); frame->generation=id; frame->ready=true; frame->running=active;
            frame->fs=fs; frame->source=latest->source; frame->totalTime=latest->totalTime;
            frame->endTime=origin+(active?std::chrono::duration<double>(now-started).count():0);
            std::vector<double> data;
            if(settings.source==Source::Device) {
                std::lock_guard lock(device.mutex);
                if(device.callbackFailed) throw std::runtime_error("SDK callback failed");
                const auto& b=device.buffer;
                frame->gaps=b.gaps; frame->bad=b.bad; frame->saturated=b.saturated;
                frame->segment=b.gaps+b.bad+b.saturated;
                frame->filled=double(b.filled)/fs;
                if(b.revision!=lastRevision) data=b.snapshot();
                lastRevision=b.revision;
            } else {
                if(settings.source==Source::Replay) frame->endTime=std::min(frame->endTime,frame->totalTime);
                const size_t end=size_t(std::floor(frame->endTime*fs+1e-6));
                frame->filled=std::min(double(n),double(end))/fs;
                if(end>=n) {
                    if(settings.source==Source::Replay) {
                        const size_t finish=std::min(end,recording.size());
                        data.assign(recording.begin()+finish-n,recording.begin()+finish);
                    } else {
                        data.resize(n);
                        for(size_t i=0;i<n;++i) {
                            const uint64_t index=end-n+i;
                            double t=double(index)/fs;
                            double phase=2*vibration::pi*settings.frequency*t;
                            if(settings.demoMode==2) phase+=std::min(60.,0.4*settings.frequency)*20*(1-std::cos(2*vibration::pi*t/20));
                            double value=settings.demoMode>=3 ? 0 : settings.amplitude*std::sin(phase);
                            if(settings.demoMode==1) value+=0.5*settings.amplitude*std::sin(2*vibration::pi*std::min(1700.,settings.frequency*1.618)*t);
                            if(settings.demoMode!=4) value+=settings.noise*std::sqrt(-2*std::log(randomUnit(2*index)))*std::cos(2*vibration::pi*randomUnit(2*index+1));
                            data[i]=20+value;
                        }
                    }
                }
            }
            const bool ended=settings.source==Source::Replay && frame->endTime>=frame->totalTime;
            if(ended) { active=false; frame->running=false; }
            oneShot=false;
            if(data.empty()) {
                frame->message="窗口未完整或没有新数据 · 图像为历史数据";
                latest=frame; publish(frame); continue;
            }
            frame->samples=std::make_shared<const std::vector<double>>(std::move(data));
            frame->result=vibration::analyze(*frame->samples,fs,0,0,5,true);
            if(settings.source==Source::Device) {
                std::lock_guard lock(device.mutex);
                if(device.buffer.gaps+device.buffer.bad+device.buffer.saturated!=frame->segment) {
                    frame->samples.reset(); frame->result={}; frame->message="分析期间发生数据间断 · 重新积累窗口";
                    latest=frame; publish(frame); continue;
                }
            }
            frame->analyzed=true; frame->sequence=++sequence;
            frame->message=ended ? "回放结束 · 图像为历史数据" : "测量中 · 全频搜索";
            latest=frame; publish(frame);
        } catch(const std::exception& e) {
            active=false; oneShot=false; device.close(); status(QString::fromUtf8(e.what()),true);
        }
    }
    device.close(); done=true;
}
