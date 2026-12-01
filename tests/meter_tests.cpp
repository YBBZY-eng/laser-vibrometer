#include "../Lidar/VibrationMeter.h"
#include <thread>
#include <cassert>
#include <iostream>
extern "C" void fakeSdkMode(int);
int main(){
 VibrationMeter m;
 fakeSdkMode(0); bool failed=false;try{m.open();}catch(...){failed=true;}assert(failed);
 fakeSdkMode(1);m.open();failed=false;try{m.start(.5);}catch(...){failed=true;}assert(failed);m.close();
 fakeSdkMode(2);m.open();
 {VibrationMeter other;failed=false;try{other.open();}catch(...){failed=true;}assert(failed);}
 for(int i=0;i<2;++i){m.start(.5);std::this_thread::sleep_for(std::chrono::milliseconds(650));auto f=m.read();assert(!f.samples.empty());auto r=m.analyze(f);assert(r.hasCandidate&&std::abs(r.frequency-159)<.05);m.stop();m.stop();}
 m.start(.5);fakeSdkMode(3);std::this_thread::sleep_for(std::chrono::milliseconds(300));auto f=m.read();assert(f.gaps>0&&f.samples.empty());fakeSdkMode(2);std::this_thread::sleep_for(std::chrono::milliseconds(650));assert(!m.read().samples.empty());m.close();m.close();
 m.open();m.start(.5,false);std::this_thread::sleep_for(std::chrono::milliseconds(650));m.stop();assert(m.read().samples.size()==2000);
 std::cout<<"VibrationMeter lifecycle, ownership, tone, gap and one-shot tests passed\n";
}
