#pragma once
#include "Engine.h"
#include "PlotWidget.h"
#include <QMainWindow>
#include <QComboBox>
#include <QDoubleSpinBox>
#include <QLabel>
#include <QLineEdit>
#include <QPlainTextEdit>
#include <QProgressBar>
#include <QPushButton>
#include <QSlider>
#include <QTimer>
#include <array>

/**
  * @brief  激光测振主界面，负责参数设置、状态展示、绘图和数据导出。
  * @note   控件由 Qt 父子对象关系管理；采集与 FFT 由 Engine 后台线程完成。
  */
class MainWindow:public QMainWindow {
    Q_OBJECT
public:
    /**
      * @brief  创建测振主窗口、参数控件、图表和定时刷新连接。
      * @param[in] parent: 父窗口，可为空。
      * @retval 无（构造函数）。
      */
    explicit MainWindow(QWidget* parent=nullptr);
    /**
      * @brief  切换到模拟数据源并开始新的演示会话。
      * @param[in] mode: 模拟模式：0 正弦、1 双频、2 扫频、3 噪声、4 静止。
      * @retval 无。
      * @note   模拟数据不代表真实设备测量。
      */
    void startDemo(int mode=0);
    /**
      * @brief  切换到文件回放源并准备或播放指定记录。
      * @param[in] path: 原始二进制位移文件路径。
      * @param[in] play: true 立即开始回放；false 仅准备数据。
      * @retval 无。
      */
    void replayFile(const QString& path,bool play=true);
    /**
      * @brief  导出最新完整窗口、汇总、趋势和三张图表 PNG。
      * @param[in] directory: 目标输出目录。
      * @param[out] error: 失败时接收错误说明，可为空；成功时不修改。
      * @retval true：全部保存成功；false：无有效数据或保存失败。
      * @note   文件名使用时间戳；部分文件已保存后仍可能报告后续保存失败。
      */
    bool saveTo(const QString& directory,QString* error=nullptr);
    std::shared_ptr<const Frame> latestFrame() const {return latest;}
    /**
      * @brief  判断当前显示帧是否属于最新控制请求。
      * @param  无。
      * @retval true：有帧且代次匹配；false：无帧或属于历史请求。
      */
    bool hasCurrentFrame() const {return latest && latest->generation==generation;}
protected:
    /**
      * @brief  请求后台安全退出，待资源释放后允许关闭窗口。
      * @param[in] 未命名 QCloseEvent*: Qt 窗口关闭事件，由实现接受或忽略。
      * @retval 无。
      */
    void closeEvent(QCloseEvent*) override;
private:
    Engine engine; /*!< 后台采集和分析引擎。 */
    QTimer timer; /*!< 界面轮询定时器，每 80 ms 读取最新后台帧。 */
    QComboBox* source;   /*!< 数据来源选择框：设备、回放、模拟。 */
    QComboBox* demoMode; /*!< 模拟波形类型选择框。 */
    QLineEdit* ip;   /*!< 设备 IP 地址输入框。 */
    QLineEdit* file; /*!< 回放文件路径显示框。 */
    QDoubleSpinBox* window;    /*!< 分析窗口长度输入，单位 s。 */
    QDoubleSpinBox* interval;  /*!< 更新间隔输入，单位 s。 */
    QDoubleSpinBox* frequency; /*!< 模拟频率输入，单位 Hz。 */
    QDoubleSpinBox* amplitude; /*!< 模拟峰值位移输入，单位 μm。 */
    QDoubleSpinBox* noise;     /*!< 模拟噪声 RMS 输入，单位 μm。 */
    QPushButton* connectButton; /*!< 连接或准备按钮。 */
    QPushButton* startButton;   /*!< 开始采集或分析按钮。 */
    QPushButton* stopButton;    /*!< 停止并断开按钮。 */
    QPushButton* pauseButton;   /*!< 暂停或继续回放按钮。 */
    QPushButton* saveButton;    /*!< 导出当前数据及图像按钮。 */
    QSlider* seek; /*!< 回放位置滑块，范围 0～10000 映射到记录总时长。 */
    QProgressBar* progress; /*!< 连续窗口积累进度，范围 0～1000。 */
    QLabel* banner;   /*!< 顶部数据来源标签。 */
    QLabel* status;   /*!< 当前运行或错误状态标签。 */
    QLabel* counts;   /*!< 断包、无效包和饱和包计数标签。 */
    QLabel* position; /*!< 回放当前位置和总时长标签，单位 s。 */
    QComboBox* waveformMode; /*!< 波形显示方式：去均值相对位移或原始位移。 */
    QPlainTextEdit* log; /*!< 状态日志控件，最多保留 300 个文本块。 */
    std::array<QLabel*,7> metrics; /*!< 七项显示：主频、突出程度、振幅、峰峰值、RMS、采样率、窗口时长。 */
    PlotWidget* wave;     /*!< 位移时域图。 */
    PlotWidget* spectrum; /*!< 当前单边幅度频谱图。 */
    PlotWidget* trend;    /*!< 主频候选随时间变化的趋势图。 */
    std::shared_ptr<const Frame> latest; /*!< 最近显示的完整分析帧，供绘图和导出共享。 */
    std::vector<TrendPoint> history; /*!< 当前会话的主频历史；图表显示最近 300 s，导出使用全部保留历史。 */
    uint64_t generation=0;   /*!< 界面最近一次提交命令的代次。 */
    uint64_t lastSequence=0; /*!< 最近一次显示的完整分析帧序号。 */
    bool running=false; /*!< 界面记录的引擎运行状态。 */
    bool closing=false; /*!< 正在等待引擎退出并关闭窗口的标志。 */
    double replayPosition=0; /*!< 当前回放位置，单位 s。 */
    double replayDuration=0; /*!< 回放文件总时长，单位 s。 */
    QString lastMessage; /*!< 上一条日志消息，用于抑制相邻重复输出。 */
    /**
      * @brief  汇总界面控件当前值为后台引擎配置。
      * @param  无。
      * @retval Settings：数据来源、窗口、更新间隔、模拟及回放参数。
      */
    Settings settings() const;
    /**
      * @brief  发送后台控制命令，并更新界面运行和历史状态。
      * @param[in] action: 准备、开始、停止或定位操作。
      * @param[in] clearHistory: true 时清空当前趋势历史和序号。
      * @retval 无。
      * @note   窗口正在关闭时忽略命令。
      */
    void send(Action action,bool clearHistory=false);
    /**
      * @brief  定时取走后台结果，过滤旧代次并刷新状态及图表。
      * @param  无。
      * @retval 无。
      * @note   关闭期间等待引擎退出，再触发窗口关闭。
      */
    void poll();
    /**
      * @brief  显示完整结果帧，并更新频谱标记和主频历史。
      * @param[in] frame: 非空且含完整采样和频谱的结果帧。
      * @retval 无。
      * @note   由 poll 在新分析帧到达时调用。
      */
    void showFrame(std::shared_ptr<const Frame> frame);
    /**
      * @brief  使用最新采样数据刷新原始或去均值位移波形。
      * @param  无。
      * @retval 无。
      * @note   仅改变显示偏移，不修改原始位移和 FFT 输入。
      */
    void refreshWave();
    /**
      * @brief  按数据来源调整控件可用状态及图表来源标签。
      * @param  无。
      * @retval 无。
      */
    void updateSource();
    /**
      * @brief  将带时间的状态消息追加到界面日志。
      * @param[in] message: 待记录消息。
      * @retval 无。
      * @note   与上一条消息相同则不重复追加。
      */
    void record(QString message);
};
