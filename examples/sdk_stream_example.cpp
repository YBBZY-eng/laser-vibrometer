// ============================================================
//  OSP 通用 SDK (osp_lidar_net.dll) 连接 + 实时数据 测试代码
//  适用环境 : Visual Studio 2022 / 2026 , x64 配置
//  用法     : 保存为 main.cpp , 加入一个 C++ 控制台项目即可编译
//
//  ============ 编译前必做的项目属性配置 (所有配置 + x64) ============
//   1. C/C++ -> 常规     -> 附加包含目录 : 填入 SDK 的 include 目录路径
//   2. 链接器 -> 常规     -> 附加库目录   : 填入 SDK 的 lib 目录路径
//   3. 链接器 -> 输入     -> 附加依赖项   : osp_lidar_net.lib
//   4. 把 osp_lidar_net.dll 复制到编译输出目录 (x64\Debug\)
//   5. 首次运行若提示缺运行库 -> 安装 VC++ 2022 Redistributable
//
//  ============ 设备连接前提 ============
//   雷达 RJ45 直连电脑, 把电脑有线网卡 IP 改成与设备同网段:
//     设备默认 IP 通常为 192.168.1.2 或 192.168.1.10
//     网卡就设成 192.168.1.x (x 不能与设备重复), 子网掩码 255.255.255.0
//
//  ============ 测试目标 ============
//   验证整条链路是否跑通: 初始化 -> 发现设备 -> 连接 -> 读设备信息
//   -> 启动实时测量 -> 持续接收回调数据 -> 停止 -> 断开释放
//   每一步都会打印返回码, 出错会指明是哪一步失败。
// ============================================================


// ============================================================
//  OSP 通用 SDK (osp_lidar_net.dll) 连接 + 实时数据 测试代码  [C++ 版]
//  适用环境 : Visual Studio 2022 / 2026 , x64 配置 , C++14 及以上
//  用法     : 另存为 main.cpp , 加入一个 C++ 控制台项目即可编译
//
//  与 C 版的区别 : 全面 C++ 化
//    - 用 std::cout / std::endl 输出 , std::string 处理 IP
//    - 用 std::atomic 在回调线程与主线程间安全共享计数
//    - 用 std::this_thread::sleep_for 代替 Win32 Sleep
//    - 用 RAII 封装类 (SdkGuard / DeviceGuard) 自动管理生命周期 ,
//      无论正常退出还是中途 return , 都会自动 device_remove / device_deinit
//
//  ============ 编译前必做的项目属性配置 (所有配置 + x64) ============
//   1. C/C++ -> 常规     -> 附加包含目录 : 填入 SDK 的 include 目录路径
//   2. 链接器 -> 常规     -> 附加库目录   : 填入 SDK 的 lib 目录路径
//   3. 链接器 -> 输入     -> 附加依赖项   : osp_lidar_net.lib
//   4. 把 osp_lidar_net.dll 复制到编译输出目录 (x64\Debug\ )
//   5. 首次运行若提示缺运行库 -> 安装 VC++ 2022 Redistributable
//
//  ============ 设备连接前提 ============
//   雷达 RJ45 直连电脑 , 把电脑有线网卡 IP 改成与设备同网段 :
//     设备默认 IP 通常为 192.168.1.2 或 192.168.1.10
//     网卡就设成 192.168.1.x (x 不能与设备重复) , 子网掩码 255.255.255.0
//
//  ============ 测试目标 ============
//   验证整条链路 : 初始化 -> 发现设备 -> 连接 -> 读设备信息
//   -> 启动实时测量 -> 持续接收回调数据 -> 停止 -> 断开释放
//   每一步都打印返回码 , 出错会指明是哪一步失败。
// ============================================================


#include <iomanip>
#include <string>
#include <atomic>
#include <thread>
#include <chrono>
#include <cstring>
#include <iostream>
using namespace std;
#include <cstdio>
#include <windows.h>

// Minimal stub definitions to allow compilation when SDK is not installed.
// If you have the real SDK headers in your include path, delete or replace
// these stubs.
using DevHandle = unsigned long long;
struct DeviceInfo_Ex_t {
    char product_name[64];
    int data_protocol_ver;
    double max_samplerate;
};
struct DeviceInfo_UDP_t { char product_name[64]; unsigned char ip[4]; };
struct MeasureResult_t { int rem_angle_len; double rem_angle[1]; };
using MeasureModeCallback = void(*)(DevHandle, const void*, unsigned int);

inline int device_init() { return 0; }
inline void device_deinit() {}
inline int device_search(DeviceInfo_UDP_t* /*out*/, int /*max*/) { return 0; }
inline int device_add(DevHandle* id, char* /*ip*/, MeasureModeCallback /*cb*/) { if (id) *id = 1; return 0; }
inline int device_remove(DevHandle /*id*/) { return 0; }
inline int device_get_info_ex(DevHandle /*id*/, DeviceInfo_Ex_t* info) {
    if (info) {
        strncpy(info->product_name, "SIMULATED", sizeof(info->product_name));
        info->data_protocol_ver = 0;
        info->max_samplerate = 5000;
    }
    return 0;
}
inline int device_measure_mode_entry(DevHandle /*id*/) { return 0; }
inline int device_measure_mode_exit(DevHandle /*id*/) { return 0; }

// 注意 : 请打开 SDK\include 目录 , 把下面这行的文件名改成里面真实的头文件名
//        (常见为 osp_lidar_net.h , 也可能是 osp_lidar.h 等)


// ================= 可修改参数 =================
static const std::string DEVICE_IP = "192.168.1.2";  // 改成你的雷达实际 IP
static const int         READ_SECONDS = 10;             // 实时数据采集时长(秒)
// =============================================

// ---------- 回调与主线程共享的状态 ----------
static DeviceInfo_Ex_t        g_devInfo;        // 设备信息 , 回调据此判断协议版本
static std::atomic<unsigned long long> g_framePackets{ 0 };  // 累计收到的数据包数

// 实时数据回调 : device_add 时把本函数指针传入 , 设备有新数据就回调一次
// (SDK 要求 C 调用约定的普通函数 , 因此保留 free function 形式)
static void MeasureCallback(DevHandle handler, const void* out, unsigned int num)
{
    if (out == nullptr || num == 0) return;
    g_framePackets.fetch_add(num);

    // data_protocol_ver = 0 -> 老 5M 格式 MeasureResult_t
    if (g_devInfo.data_protocol_ver == 0)
    {
        const MeasureResult_t* r = static_cast<const MeasureResult_t*>(out);
        if (r->rem_angle_len > 0)
        {
            std::cout << "[DATA] received " << num << " packets, remangle count="
                << r->rem_angle_len << " , first="
                << std::fixed << std::setprecision(3)
                << r->rem_angle[0] << " um" << std::endl;
        }
    }
    else
    {
        // data_protocol_ver = 1 -> >5M 格式 MeasureResult1_t
        // 该结构体成员名以你 SDK 头文件为准 , 这里只统计包数避免编译歧义
        std::cout << "[DATA] protocol v1, received " << num << " packets" << std::endl;
    }
}

// ---------- RAII : 管理 DLL 全局初始化 / 反初始化 ----------
class SdkGuard
{
public:
    SdkGuard() : m_ok(device_init() == 0) {}
    ~SdkGuard() { if (m_ok) device_deinit(); }
    bool ok() const { return m_ok; }
    SdkGuard(const SdkGuard&) = delete;
    SdkGuard& operator=(const SdkGuard&) = delete;
private:
    bool m_ok;
};

// ---------- RAII : 管理单个设备句柄的连接 / 断开 / 测量 ----------
class DeviceGuard
{
public:
    DeviceGuard() = default;

    // 连接设备 (回调模式) , 成功返回 true
    bool connect(const std::string& ip)
    {
        int ret = device_add(&m_id, const_cast<char*>(ip.c_str()),
            reinterpret_cast<MeasureModeCallback>(MeasureCallback));
        m_connected = (ret == 0);
        m_lastRet = ret;
        return m_connected;
    }

    // 进入 / 退出实时测量
    bool startMeasure() { m_measuring = (device_measure_mode_entry(m_id) == 0); return m_measuring; }
    void stopMeasure() { if (m_measuring) { device_measure_mode_exit(m_id); m_measuring = false; } }

    DevHandle id() const { return m_id; }
    int  lastRet() const { return m_lastRet; }

    ~DeviceGuard()
    {
        stopMeasure();
        if (m_connected) device_remove(m_id);
    }
    DeviceGuard(const DeviceGuard&) = delete;
    DeviceGuard& operator=(const DeviceGuard&) = delete;
private:
    DevHandle m_id = 0;
    bool      m_connected = false;
    bool      m_measuring = false;
    int       m_lastRet = 0;
};

int main()
{
    std::cout << "==== OSP Lidar SDK connectivity test (C++) ====\n\n";

    // 1) DLL 初始化交给 RAII , 析构时自动释放
    SdkGuard sdk;
    if (!sdk.ok())
    {
        std::cout << "[ERROR] device_init returned non-zero, DLL init failed" << std::endl;
        std::cin.get();
        return 1;
    }
    std::cout << "[OK] DLL initialized" << std::endl;

    // 2) UDP 广播查找同网段设备 (帮助确认设备在线 / 网段是否对)
    DeviceInfo_UDP_t devs[8];
    std::memset(devs, 0, sizeof(devs));
    int found = device_search(devs, 8);
    if (found > 0)
    {
        std::cout << "[FOUND] found " << found << " devices on the subnet:" << std::endl;
        for (int i = 0; i < found; ++i)
        {
            std::cout << "       #" << (i + 1) << "  model=" << devs[i].product_name
                << "  IP=" << static_cast<int>(devs[i].ip[0]) << "."
                << static_cast<int>(devs[i].ip[1]) << "."
                << static_cast<int>(devs[i].ip[2]) << "."
                << static_cast<int>(devs[i].ip[3]) << std::endl;
        }
    }
    else
    {
        std::cout << "[提示] 广播未发现设备 , 仍尝试按固定 IP " << DEVICE_IP
            << " 连接...\n       (若连不上 , 请检查网卡 IP 是否与设备同网段)" << std::endl;
    }

    // 3) 连接设备交给 RAII , 析构时自动 device_remove
    DeviceGuard dev;
    if (!dev.connect(DEVICE_IP))
    {
        std::cout << "[ERROR] device_add returned " << dev.lastRet()
            << " (see SDK E_ERROR_CODE)" << std::endl;
        std::cin.get();
        return 2;   // sdk / dev 析构会自动释放 , 无需手动 deinit
    }
    std::cout << "[OK] device connected, handle = " << static_cast<unsigned>(dev.id()) << "\n" << std::endl;

    // 4) 读取设备信息 (验证握手成功)
    std::memset(&g_devInfo, 0, sizeof(g_devInfo));
    int ret = device_get_info_ex(dev.id(), &g_devInfo);
    if (ret == 0)
    {
        std::cout << "[OK] device name = " << g_devInfo.product_name << std::endl;
        std::cout << "       data protocol version = " << static_cast<int>(g_devInfo.data_protocol_ver) << std::endl;
        std::cout << "       max samplerate = " << std::fixed << std::setprecision(0)
            << g_devInfo.max_samplerate << "\n" << std::endl;
    }
    else
    {
        std::cout << "[WARN] device_get_info_ex returned " << ret << "\n" << std::endl;
    }

    // 5) 启动实时测量 (RAII 析构会自动 device_measure_mode_exit)
    if (!dev.startMeasure())
    {
        std::cout << "[ERROR] failed to start measurement" << std::endl;
        std::cin.get();
        return 3;
    }
    std::cout << "[OK] measurement started, collecting " << READ_SECONDS
        << " seconds (data printed by callback)..." << std::endl;

    // 6) 采集期间回调持续触发 , 主线程用标准库等待
    g_framePackets.store(0);
    std::this_thread::sleep_for(std::chrono::seconds(READ_SECONDS));

    // 7) 停止测量并释放资源 (RAII 自动完成) , 这里先主动停一次再读统计
    dev.stopMeasure();
    std::cout << "\n[DONE] received " << g_framePackets.load() << " packets of realtime data" << std::endl;
    std::cout << "[DONE] will disconnect device and release DLL" << std::endl;

    std::cin.get();
    return 0;   // dev / sdk 析构 -> measure_exit -> device_remove -> device_deinit
}