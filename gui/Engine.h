#pragma once
#include "VibrationAnalysis.h"
#include <QString>
#include <atomic>
#include <condition_variable>
#include <memory>
#include <mutex>
#include <optional>
#include <thread>

/**
  * @brief  后台引擎的数据来源类型。
  */
enum class Source {
    Device, /*!< 真实激光测振设备。 */
    Replay, /*!< 二进制位移文件回放。 */
    Demo    /*!< 软件生成模拟信号，不代表实测。 */
};
/**
  * @brief  提交给后台引擎的一组采集、回放或模拟配置。
  * @note   参数在命令处理时生效，不直接改变已运行窗口。
  */
struct Settings {
    Source source=Source::Device; /*!< 数据来源，默认为真实设备。 */
    QString ip="192.168.1.2"; /*!< 真实设备 IP 地址。 */
    QString file;             /*!< 回放 .bin 文件路径，仅 Replay 模式使用。 */
    double window=2;      /*!< 分析窗口长度，单位 s，范围 (0,120]，还需满足点数限制。 */
    double interval=0.5;  /*!< 目标更新间隔，单位 s，范围 0.1～60。 */
    double frequency=159; /*!< 模拟信号基准频率，单位 Hz，范围 1～1000。 */
    double amplitude=2;   /*!< 模拟信号峰值位移，单位 μm，范围 0～10000。 */
    double noise=0.02;    /*!< 模拟高斯噪声 RMS，单位 μm，范围 0～10000。 */
    double seek=0;        /*!< 回放起始或定位时间，单位 s，必须非负。 */
    int demoMode=0; /*!< 模拟模式：0 正弦、1 双频、2 扫频、3 噪声、4 静止。 */
};
/**
  * @brief  界面向后台引擎发送的控制命令。
  */
enum class Action {
    Prepare, /*!< 准备数据源但不开始持续分析。 */
    Start,   /*!< 开始或继续采集、回放、模拟分析。 */
    Stop,    /*!< 停止处理并释放设备连接。 */
    Seek     /*!< 定位后执行一次窗口分析。 */
};
/**
  * @brief  后台发布的状态或完整分析结果帧。
  * @note   analyzed 为 true 才包含本次有效分析；界面按 generation 丢弃过期结果。
  */
struct Frame {
    uint64_t generation=0; /*!< 命令代次编号，用于取消旧命令结果。 */
    uint64_t sequence=0;   /*!< 完整分析帧的递增序号，用于避免重复显示。 */
    uint64_t segment=0;    /*!< 连续段标识；设备模式由异常计数总和构成。 */
    uint64_t gaps=0;       /*!< 累计 tick 间断次数。 */
    uint64_t bad=0;        /*!< 累计无效包或回调异常次数。 */
    uint64_t saturated=0;  /*!< 累计饱和包数量。 */
    double fs=0;        /*!< 当前数据采样率，单位 Hz。 */
    double endTime=0;   /*!< 当前会话或回放窗口结束位置，单位 s；设备模式使用主机经过时间。 */
    double totalTime=0; /*!< 回放记录总时长，单位 s；其他来源通常为 0。 */
    double filled=0;    /*!< 当前已积累的连续窗口时长，单位 s，并非采样点数。 */
    bool running=false;  /*!< 引擎是否处于持续运行状态。 */
    bool ready=false;    /*!< 数据源配置是否准备就绪；不代表窗口已完整。 */
    bool analyzed=false; /*!< 本帧是否包含一次完整有效的频谱分析。 */
    bool error=false;    /*!< 本帧是否报告错误状态。 */
    QString message; /*!< 供界面显示的状态或错误说明。 */
    QString source;  /*!< 可读的数据来源名称，用于标签和导出。 */
    std::shared_ptr<const std::vector<double>> samples; /*!< 只读连续位移共享数据，单位 μm；状态帧可为空。 */
    vibration::Result result;                           /*!< 统一频谱分析结果，analyzed 为 true 时使用。 */
};
/**
  * @brief  后台采集与分析引擎，隔离耗时操作与 Qt 界面线程。
  * @note   命令槽和输出槽均仅保留最新项，通过代次编号过滤过期结果。
  */
class Engine {
public:
    /**
      * @brief  构造分析引擎并启动后台工作线程。
      * @param  无。
      * @retval 无（构造函数）。
      */
    Engine();
    /**
      * @brief  请求后台线程退出并等待线程结束。
      * @param  无。
      * @retval 无（析构函数）。
      * @note   可能等待当前采集清理或分析操作完成。
      */
    ~Engine();
    /**
      * @brief  提交新的控制命令，并使旧代次结果失效。
      * @param[in] action: 准备、开始、停止或定位命令。
      * @param[in] settings: 本次命令使用的设备、回放或模拟参数。
      * @retval 新命令的代次编号，用于过滤过期结果。
      * @note   尚未执行的旧命令会被最新命令替换。
      */
    uint64_t request(Action action,const Settings& settings);
    /**
      * @brief  取走当前最新结果帧，并清空输出槽。
      * @param  无。
      * @retval 最新只读帧的共享指针；没有待处理帧时为空。
      * @note   内部加锁；重复调用不会重复返回同一待处理帧。
      */
    std::shared_ptr<const Frame> take();
    /**
      * @brief  通知后台线程退出并唤醒等待中的线程。
      * @param  无。
      * @retval 无。
      * @note   本函数不等待线程结束，可通过 finished 查询完成状态。
      */
    void shutdown();
    /**
      * @brief  查询后台线程是否已经释放设备并退出工作循环。
      * @param  无。
      * @retval true：清理完成；false：仍在运行或清理。
      */
    bool finished() const { return done.load(); }
private:
    /**
      * @brief  后台待执行命令及其参数快照。
      */
    struct Command {
        Action action;       /*!< 请求执行的操作。 */
        Settings settings;   /*!< 提交命令时复制的参数。 */
        uint64_t generation; /*!< 该命令对应的代次编号。 */
    };
    std::mutex mutex; /*!< 保护命令槽和输出槽的互斥锁。 */
    std::condition_variable wake; /*!< 有新命令或退出请求时唤醒后台线程。 */
    std::optional<Command> pending; /*!< 尚未处理的最新命令；为空表示没有待执行命令。 */
    std::shared_ptr<const Frame> output; /*!< 最新待取走的只读结果帧。 */
    std::atomic<uint64_t> generation{0}; /*!< 当前命令代次，每次请求或关闭时递增。 */
    std::atomic<bool> closing{false}; /*!< 退出请求标志，工作线程观察后开始清理。 */
    std::atomic<bool> done{false};    /*!< 线程清理设备并完成工作循环的标志。 */
    std::thread thread; /*!< 执行 run 的后台工作线程。 */
    /**
      * @brief  在后台处理命令、采集或生成数据，并执行连续窗口频谱分析。
      * @param  无。
      * @retval 无。
      * @note   工作线程入口；异常转换为错误帧发布，退出时释放设备。
      */
    void run();
    /**
      * @brief  发布与当前命令代次匹配的最新结果帧。
      * @param[in] frame: 待发布的结果帧，须为非空共享指针。
      * @retval 无。
      * @note   关闭期间或代次过期时丢弃；输出槽仅保留最新帧。
      */
    void publish(std::shared_ptr<Frame> frame);
};
