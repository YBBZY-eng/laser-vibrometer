#define NOMINMAX
#include <windows.h>
#include <chrono>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <mutex>
#include <string>
#include <thread>
#include <atomic>
#include <conio.h>
#include "LiveSpectrum.h"
#include "lib_lidar_net.h"
#include "VibrationAnalysis.h"
#include "MeasurementBuffer.h"
#include "StreamTiming.h"
#include "VibrationMeter.h"

// 默认沿用原项目设备 IP 和 10 秒采集时长。可通过命令行覆盖。
// Lidar.exe [IP] [seconds]。SDK rem_angle 为位移；amp 是光信号幅度。
static std::atomic<bool> stopRequested{false};
/**
  * @brief  响应控制台中断事件，通知持续测量循环退出。
  * @param[in] type: Windows 控制台事件类型。
  * @retval TRUE：已处理 Ctrl+C 或 Ctrl+Break；FALSE：交由其他处理器处理。
  */
static BOOL WINAPI consoleControl(DWORD type) {
    if(type==CTRL_C_EVENT || type==CTRL_BREAK_EVENT) { stopRequested=true; return TRUE; }
    return FALSE;
}

/**
  * @brief  将统计量、候选谱峰及低频慢变化提示输出到控制台。
  * @param[in] r: 统一频谱分析结果；频率单位 Hz，位移单位 μm。
  * @retval 无。
  */
static void printSpectrum(const vibration::Result& r) {
    std::cout << std::fixed << std::setprecision(6)
        << "有效时长: " << r.duration << " s；1/T=" << r.resolution
        << " Hz；可分辨搜索下限约 " << 3*r.resolution << " Hz\n"
        << "去直流/线性漂移后：峰峰值=" << r.peakToPeak << " um，RMS=" << r.rms << " um\n";
    if(!r.hasCandidate) {
        std::cout << "没有可分辨的局部谱峰：信号近似恒定/线性漂移，或观测周期不足。\n";
    } else {
        std::cout << "最强局部谱峰（主频候选）: " << r.frequency << " Hz；振幅=" << r.amplitude
            << " um；局部对比=" << r.localContrast << '\n'
            << (r.hasPeak ? "该候选峰相对邻近频谱突出；尚不能单凭此确认振动源基频。\n"
                          : "该候选峰不够突出，保留计算结果供检查；不能确认稳定主频。\n");
        std::cout << "序号  候选频率(Hz)  单边振幅(um)  局部对比  状态\n";
        size_t rank=0;
        for(const auto& p:r.peaks) std::cout << ++rank << "  " << p.frequency << "  " << p.amplitude
            << "  " << p.contrast << "  " << (p.contrast>=6 ? "突出候选" : "不突出") << '\n';
    }
    if(r.unresolvedPowerFraction>0.5)
        std::cout << "提示：" << 100*r.unresolvedPowerFraction
            << "% 的加窗非直流频谱功率低于 3/T，记录由慢变化主导；可延长观测并检查光路/装夹。\n";
}

/**
  * @brief  循环读取最新连续窗口并按设定间隔输出频谱结果。
  * @param[in,out] meter: 已连接且已启动持续采集的设备对象，退出循环时调用 stop。
  * @param[in] fs: 实际采样率，单位 Hz。
  * @param[in] seconds: 窗口时长，单位 s，用于显示采集进度。
  * @param[in] interval: 两次更新的目标间隔，单位 s。
  * @param[in] peakCount: 最多显示的候选谱峰数量，范围 1～20。
  * @param[in] lowHz: 搜索下限，单位 Hz；与 highHz 同为 0 时使用全频搜索。
  * @param[in] highHz: 搜索上限，单位 Hz；指定频段时须满足 lowHz < highHz < fs/2。
  * @retval 无。
  * @note   按 Q、Ctrl+C 或 Ctrl+Break 结束；回调失败或分析异常向调用方传播。
  */
static void runLive(VibrationMeter& meter, double fs, double seconds, double interval, size_t peakCount, double lowHz, double highHz) {
    SetConsoleCtrlHandler(consoleControl,TRUE);
    /**
      * @brief  实时测量作用域的控制台事件处理器清理对象。
      * @note   无成员变量；析构时注销处理器。
      */
    struct HandlerCleanup {
        /**
          * @brief  离开实时测量作用域时注销临时控制台事件处理器。
          * @param  无。
          * @retval 无（析构函数）。
          */
        ~HandlerCleanup(){SetConsoleCtrlHandler(consoleControl,FALSE);}
    } cleanup;
    std::cout << "\n持续测量：窗口 " << seconds << " s，更新间隔 " << interval
        << " s，显示前 " << peakCount << " 个候选谱峰。按 Q 或 Ctrl+C 停止。\n"
        << "按振幅排序，序号不是固定模态编号；突出标记不保证是实际振动。\n";
    uint64_t lastRevision=0;
    auto next=std::chrono::steady_clock::now();
    const auto start=next;
    while(!stopRequested) {
        if(_kbhit()) { int key=_getch(); if(key=='q' || key=='Q') break; }
        auto now=std::chrono::steady_clock::now();
        if(now<next) { std::this_thread::sleep_for(std::chrono::milliseconds(20)); continue; }
        next=now+std::chrono::duration_cast<std::chrono::steady_clock::duration>(std::chrono::duration<double>(interval));
        auto frame=meter.read();
        if(frame.failed) throw std::runtime_error("采集回调失败");
        const auto revision=frame.revision, gaps=frame.gaps, bad=frame.bad, saturated=frame.saturated;
        const auto filled=frame.filled;
        const auto& data=frame.samples;
        std::cout << "\n[运行 " << std::fixed << std::setprecision(2)
            << std::chrono::duration<double>(now-start).count() << " s] 断包=" << gaps
            << " 无效=" << bad << " 饱和=" << saturated << '\n';
        if(revision==lastRevision) { std::cout << "暂无新数据（旧谱峰不重复输出）。\n"; continue; }
        lastRevision=revision;
        if(data.empty()) { std::cout << "正在积累连续窗口：" << double(filled)/fs << " / " << seconds << " s\n"; continue; }
        printSpectrum(vibration::analyze(data,fs,lowHz,highHz,peakCount));
        std::cout << std::flush;
    }
    meter.stop();
    std::cout << "持续测量已停止。\n";
}

/**
  * @brief  解析命令行并执行持续测量、单次测量或离线回放。
  * @param[in] argc: 命令行参数数量，包含程序名。
  * @param[in] argv: 命令行参数字符串数组；具体选项见 --help。
  * @retval 0：正常完成；1：参数、采集、读取或分析失败。
  * @note   单次模式保存 CSV 汇总及原始位移文件；持续模式输出控制台结果。
  */
int main(int argc, char** argv) {
    SetConsoleOutputCP(CP_UTF8);
    if (argc>1 && (std::string(argv[1])=="--help" || std::string(argv[1])=="-h")) {
        std::cout << "Lidar.exe [IP=192.168.1.2] [window_seconds=2] [update_seconds=0.5] [peaks=5]\n"
            << "默认搜索全部可分辨频率，不预设振动源频率；可选 --band lowHz highHz。\n"
            << "默认持续测量，Q 或 Ctrl+C 停止。peaks 范围 1..20；更新速度受 FFT 耗时限制。\n"
            << "Lidar.exe --once [IP=192.168.1.2] [seconds=10] 保留单次测量。\n"
            << "Lidar.exe --replay recording.bin 离线复算原始连续位移，无需连接设备。\n"
            << "测量沿激光方向的位移振动；输出主频 Hz、单边振幅 um、峰峰值和 RMS。\n"
            << "最多 800 万点；分析去除直流和线性漂移，需至少约 3 个周期。\n";
        return 0;
    }
    try {
        double lowHz=0, highHz=0;
        // Strip the optional band before parsing the existing positional arguments.
        std::vector<char*> args;
        args.push_back(argv[0]);
        for(int i=1;i<argc;++i) {
            if(std::string(argv[i])=="--band") {
                if(i+2>=argc) throw std::runtime_error("--band requires lowHz highHz");
                size_t used=0;
                lowHz=std::stod(argv[++i],&used);
                if(used!=std::string(argv[i]).size()) throw std::runtime_error("Invalid lowHz");
                highHz=std::stod(argv[++i],&used);
                if(used!=std::string(argv[i]).size()) throw std::runtime_error("Invalid highHz");
            } else args.push_back(argv[i]);
        }
        argc=int(args.size()); argv=args.data();
        if(!std::isfinite(lowHz) || !std::isfinite(highHz) || lowHz<0 ||
            !((lowHz==0 && highHz==0) || highHz>lowHz))
            throw std::runtime_error("Invalid frequency band");
        if(argc>1 && std::string(argv[1])=="--replay") {
            if(argc!=3) throw std::runtime_error("Use --replay recording.bin");
            std::ifstream input(argv[2],std::ios::binary|std::ios::ate);
            if(!input) throw std::runtime_error("Cannot open recording");
            const auto bytes=input.tellg();
            if(bytes<std::streamoff(1025*sizeof(double)) || bytes>std::streamoff(8000001*sizeof(double)) ||
                bytes%std::streamoff(sizeof(double))!=0) throw std::runtime_error("Invalid recording size");
            input.seekg(0);
            double fs=0;
            input.read(reinterpret_cast<char*>(&fs),sizeof(fs));
            std::vector<double> data(size_t(bytes)/sizeof(double)-1);
            input.read(reinterpret_cast<char*>(data.data()),std::streamsize(data.size()*sizeof(double)));
            if(!input) throw std::runtime_error("Cannot read complete recording");
            std::cout << "离线复算，文件记录采样率: " << fs << " Hz\n";
            printSpectrum(vibration::analyze(data,fs,lowHz,highHz));
            return 0;
        }
        const bool once=argc>1 && std::string(argv[1])=="--once";
        if(once) { --argc; ++argv; }
        if (argc>(once?3:5)) throw std::runtime_error("Use --help for arguments");
        std::string ip=argc>1 ? argv[1] : "192.168.1.2";
        double seconds=once?10:2;
        double interval=0.5;
        size_t peakCount=5;
        if(argc>3) {
            size_t used=0; interval=std::stod(argv[3],&used);
            if(used!=std::string(argv[3]).size() || !std::isfinite(interval) || interval<0.1 || interval>60)
                throw std::runtime_error("Update interval must be 0.1..60 seconds");
        }
        if(argc>4) {
            size_t used=0; int count=std::stoi(argv[4],&used);
            if(used!=std::string(argv[4]).size() || count<1 || count>20) throw std::runtime_error("Peak count must be 1..20");
            peakCount=size_t(count);
        }
        if (argc>2) {
            size_t used=0; seconds=std::stod(argv[2],&used);
            if (used!=std::string(argv[2]).size()) throw std::runtime_error("Invalid duration");
        }
        if (!std::isfinite(seconds) || seconds<=0 || seconds>120)
            throw std::runtime_error("Duration must be in (0,120] seconds");
        VibrationMeter meter;
        meter.open(ip);
        const auto& info=meter.deviceInfo();
        const auto& details=meter.packetDetails();
        const int protocol=info.data_protocol_ver;
        const double fs=meter.sampleRate();
        if(highHz>=fs/2) throw std::runtime_error("Band must be below sample_rate / 2");
        std::cout << "搜索频段: " << lowHz << "–" << (highHz>0 ? highHz : fs/2)
            << " Hz（频率由实测数据计算）\n";
        const double requested=std::ceil(fs*seconds);
        std::cout << "设备: " << std::string(info.product_name,
            std::find(info.product_name,info.product_name+sizeof(info.product_name),'\0'))
            << "  IP: " << ip << "  协议: " << protocol
            << "\n实际数据采样率: " << fs << " Hz  目标时长: " << seconds << " s\n"
            << "请先对准测点并调好焦距；采集期间保持设备和光路稳定。\n";
        meter.start(seconds,!once);
        if(!once) { runLive(meter,fs,seconds,interval,peakCount,lowHz,highHz); return 0; }
        const auto start=std::chrono::steady_clock::now();
        size_t collected=0;
        for (;;) {
            std::this_thread::sleep_for(std::chrono::milliseconds(100));
            const auto frame=meter.read();
            collected=frame.filled;
            const bool failed=frame.failed;
            std::cout << "\r最长连续段 " << collected << " / " << size_t(requested) << " 点   " << std::flush;
            if (collected>=size_t(requested) || failed ||
                std::chrono::duration<double>(std::chrono::steady_clock::now()-start).count()>2*seconds+5) break;
        }
        meter.stop();
        const auto capture=meter.diagnostics();
        std::cout << "\n数据包: " << capture.packets << "  tick不连续: " << capture.gaps
            << "  无效包: " << capture.bad << "  饱和包: " << capture.saturated << '\n';
        if (capture.gaps) std::cout << "首个异常 tick 间隔: " << capture.firstGapDelta
            << "，预期: " << capture.expectedDelta << '\n';
        const auto& continuous=capture.best();
        const double minimumSeconds=std::min(seconds,1.0);
        if (continuous.size()<1024 || double(continuous.size())/fs<minimumSeconds)
            throw std::runtime_error("没有足够长的连续有效数据段，请检查网络或降低设备采样率后重测。");
        if (continuous.size()<size_t(requested))
            std::cout << "[提示] 未获得完整目标时长，使用最长连续有效段 "
                << double(continuous.size())/fs << " s 分析；频率分辨能力随记录缩短而降低。\n";
        if (!capture.valid()) std::cout << "[提示] 已剔除异常包并分段，分析未跨越数据间断。\n";
        auto r=vibration::analyze(continuous,fs,lowHz,highHz);
        printSpectrum(r);
        std::cout << "主频指最强频率分量；多频信号的单边振幅不等于总峰峰值的一半。\n";
        // Unique filename protects previous measurements. CSV uses invariant units.
        SYSTEMTIME now; GetLocalTime(&now);
        char name[128];
        sprintf_s(name,"vibration_%04u%02u%02u_%02u%02u%02u_%03u_%lu.csv",
            now.wYear,now.wMonth,now.wDay,now.wHour,now.wMinute,now.wSecond,now.wMilliseconds,GetCurrentProcessId());
        std::ofstream csv(name);
        csv << "sample_rate_hz,samples,duration_s,record_bin_hz,peak_detected,frequency_hz,amplitude_peak_um,peak_to_peak_um,rms_um,target_duration_s,tick_gaps,invalid_packets,saturated_packets,band_low_hz,band_high_hz,local_contrast,candidate_found,candidate_frequency_hz,candidate_amplitude_um,unresolved_power_fraction\n"
            << std::setprecision(15) << fs << ',' << r.samples << ',' << r.duration << ',' << r.resolution << ',' << r.hasPeak << ',';
        if (r.hasPeak) csv << r.frequency;
        csv << ','; if (r.hasPeak) csv << r.amplitude;
        csv << ',' << r.peakToPeak << ',' << r.rms << ',' << seconds << ',' << capture.gaps << ',' << capture.bad << ',' << capture.saturated
            << ',' << lowHz << ',' << highHz << ',' << r.localContrast << ',' << r.hasCandidate << ',';
        if(r.hasCandidate) csv << r.frequency;
        csv << ','; if(r.hasCandidate) csv << r.amplitude;
        csv << ',' << r.unresolvedPowerFraction << '\n';
        csv.close();
        if (!csv) std::cerr << "结果已显示，但 CSV 保存失败。\n";
        else std::cout << "结果已保存到当前运行目录: " << name << '\n';
        const std::string rawName=std::string(name)+".bin";
        std::ofstream raw(rawName,std::ios::binary);
        raw.write(reinterpret_cast<const char*>(&fs),sizeof(fs));
        raw.write(reinterpret_cast<const char*>(continuous.data()),std::streamsize(continuous.size()*sizeof(double)));
        raw.close();
        if(!raw) std::cerr << "原始连续位移保存失败。\n";
        else std::cout << "原始连续位移已保存: " << rawName << "（首个 double 为采样率）\n";
        return 0;
    } catch (const std::exception& e) {
        std::cerr << "\n[错误] " << e.what() << '\n';
        return 1;
    }
}
