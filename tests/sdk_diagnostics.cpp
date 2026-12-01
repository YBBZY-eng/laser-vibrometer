#include <iostream>
#include "lib_lidar_net.h"
int main() {
 int rc=device_init(); std::cout<<"init="<<rc<<std::endl; if(rc) return 1;
 DevHandle h=0; char ip[]="192.168.1.2";
 rc=device_add(&h,ip,nullptr); std::cout<<"connect="<<rc<<std::endl;
 if(!rc) {
 DeviceInfo_Ex_t i{}; rc=device_get_info_ex(h,&i);
 std::cout<<"info="<<rc<<" protocol="<<int(i.data_protocol_ver)<<" max_fs="<<i.max_samplerate<<" tick_clock="<<i.tick_clock_freq<<std::endl;
 T_PackDetails p{}; rc=device_get_pack_details(h,&p);
 std::cout<<"pack_rc="<<rc<<" fs="<<p.sample_rate<<" rem_len="<<p.rem_len<<" tick_delta="<<p.tick_delta<<" point_delta="<<p.tick_delta_per_point<<std::endl;
 std::cout<<"device_fs="<<device_get_sample_rate(h)<<std::endl;
 device_remove(h);
 }
 device_deinit(); return rc ? 1 : 0;
}
