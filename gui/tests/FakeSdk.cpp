// Only linked into gui_tests. Production LidarQt links the vendor SDK.
#include "lib_lidar_net.h"
#include "VibrationAnalysis.h"
#include <atomic>
#include <thread>
#include <chrono>
static std::atomic<int> mode{0};
static std::atomic<bool> streaming{false};
static std::thread producer;
static MeasureModeCallback callback=nullptr;
extern "C" void fakeSdkMode(int m){mode=m;}
extern "C" int device_init(){return 0;}
extern "C" int device_measure_mode_exit(DevHandle){streaming=false;if(producer.joinable())producer.join();return 0;}
extern "C" int device_deinit(){return device_measure_mode_exit(0);}
extern "C" int device_add(DevHandle* h,char*,MeasureModeCallback cb){if(mode==0)return -5;*h=1;callback=cb;return 0;}
extern "C" int device_remove(DevHandle){return 0;}
extern "C" double device_get_sample_rate(DevHandle){return 4000;}
extern "C" int device_get_info_ex(DevHandle,DeviceInfo_Ex_t* i){*i={};i->data_protocol_ver=0;i->tick_clock_freq=4000;return 0;}
extern "C" int device_get_pack_details(DevHandle,T_PackDetails* d){*d={};d->sample_rate=4000;d->rem_len=256;d->tick_delta=256;d->tick_delta_per_point=1;return 0;}
extern "C" int device_measure_mode_entry(DevHandle){
    if(mode==1)return -9;
    streaming=true;producer=std::thread([]{
        uint64_t tick=0;
        while(streaming){MeasureResult_t p{};if(mode==3)tick+=256;p.tick=tick;p.rem_angle_len=256;
            for(int i=0;i<256;++i)p.rem_angle[i]=2*std::sin(2*vibration::pi*159*double(tick+i)/4000);
            if(callback)callback(1,&p,1);tick+=256;std::this_thread::sleep_for(std::chrono::milliseconds(64));}
    });return 0;
}
