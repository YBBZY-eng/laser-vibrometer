#include "../Lidar/VibrationAnalysis.h"
#include "../Lidar/MeasurementBuffer.h"
#include "../Lidar/StreamTiming.h"
#include "../Lidar/LiveSpectrum.h"
#include <chrono>
#include <iostream>
#include <fstream>
#include <random>
#include <stdexcept>
static void require(bool ok,const char* msg) { if(!ok) throw std::runtime_error(msg); }
static std::vector<double> tone(size_t n,double fs,double f,double amp,double drift=0) {
    std::vector<double> x(n);
    for(size_t i=0;i<n;++i) x[i]=12345+drift*double(i)/fs+amp*std::sin(2*vibration::pi*f*double(i)/fs+0.7);
    return x;
}
int main(int argc, char** argv) {
    try {
        // Verify the FFT arithmetic against a direct DFT, not another FFT.
        std::vector<std::complex<double>> directInput={{1,2},{3,-1},{-2,4},{0.5,0},{7,-3},{0,1},{-4,2},{2,0}};
        auto transformed=directInput; vibration::fft(transformed);
        for(size_t k=0;k<directInput.size();++k) {
            std::complex<double> expected=0;
            for(size_t j=0;j<directInput.size();++j)
                expected+=directInput[j]*std::polar(1.0,-2*vibration::pi*double(k*j)/double(directInput.size()));
            require(std::abs(transformed[k]-expected)<1e-10,"FFT differs from direct DFT");
        }
        for(size_t count:{size_t(0),size_t(3)}) {
            bool caught=false;
            try { std::vector<std::complex<double>> invalid(count); vibration::fft(invalid); }
            catch(const std::invalid_argument&) { caught=true; }
            require(caught,"invalid FFT length accepted");
        }
        auto live=tone(8000,4000,159.37,2);
        for(size_t i=0;i<live.size();++i) live[i]+=std::sin(2*vibration::pi*301.23*double(i)/4000);
        auto peaks=vibration::spectrumPeaks(live,4000,5);
        require(peaks.size()==5 && std::abs(peaks[0].frequency-159.37)<0.02 && std::abs(peaks[1].frequency-301.23)<0.02,"live two-tone ranking");
        require(std::abs(peaks[0].amplitude-2)<0.03 && peaks[0].contrast>=6,"live amplitude and contrast");
        require(vibration::spectrumPeaks(std::vector<double>(2048,5),4000).empty(),"live DC");
        require(vibration::spectrumPeaks(tone(8000,4000,0,0,12),4000).empty(),"live linear drift");
        MeasurementBuffer ring; double small[4]={1,2,3,4};
        ring.configureRolling(6,4,4); ring.append(0,small,4);
        require(ring.snapshot().empty(),"live window warmup");
        ring.append(4,small,4);
        require(ring.snapshot()==std::vector<double>({3,4,1,2,3,4}),"ring order");
        ring.append(8,small,4);
        require(!ring.full() && ring.snapshot()==std::vector<double>({3,4,1,2,3,4}),"ring continues");
        ring.append(16,small,4);
        require(ring.snapshot().empty() && ring.gaps==1,"ring invalidates on gap");
        ring.append(20,small,4); require(ring.snapshot().size()==6,"ring recovers");
        ring.append(20,small,4); require(ring.snapshot().empty(),"duplicate clears live window");
        ring.append(24,small,4); ring.append(0x8000001c,small,4);
        require(ring.snapshot().empty() && ring.saturated==1,"saturation clears live window");
        ring.append(32,small,4); small[0]=NAN; ring.append(36,small,4);
        require(ring.snapshot().empty() && ring.bad==1,"invalid clears live window");
        small[0]=1; ring.configureRolling(6,4,4); ring.append(0x7ffffffc,small,4); ring.append(0,small,4);
        require(ring.snapshot().size()==6 && ring.gaps==0,"live tick rollover");
        auto benchmark=tone(625000,312500,159.37,2);
        auto began=std::chrono::steady_clock::now();
        auto realtime=vibration::spectrumPeaks(benchmark,312500,5);
        require(std::abs(realtime[0].frequency-159.37)<0.02,"live device sample rate");
        std::cout<<"Live 2s FFT time: "<<std::chrono::duration<double>(std::chrono::steady_clock::now()-began).count()<<" s\n";
        const auto timing=resolveStreamTiming(312500,312500,256,256,0,768);
        require(timing.sampleRate==312500 && timing.packetTicks==196608,"device zero tick_delta regression");
        require(resolveStreamTiming(0,312500,256,256,0,768).sampleRate==312500,"sample rate fallback");
        require(resolveStreamTiming(312500,-1,256,256,196608,0).packetTicks==196608,"explicit packet ticks");
        require(resolveStreamTiming(312500,312500,256,256,0,768,240000000).sampleRate==312500,"tick clock cross-check");
        bool mismatch=false;
        try { resolveStreamTiming(156250,156250,256,256,0,768,240000000); }
        catch(const std::runtime_error&) { mismatch=true; }
        require(mismatch,"wrong frequency scale accepted");
        for(int mode=0;mode<4;++mode) {
            bool caught=false;
            try { resolveStreamTiming(mode==0 ? 0 : 312500,-1,mode==1 ? 257 : 256,256,mode==3 ? 42 : 0,mode==2 ? 0 : 768); }
            catch(const std::runtime_error&) { caught=true; }
            require(caught,"invalid metadata accepted");
        }
        MeasurementBuffer actual; double packet[256]{};
        actual.configure(768,256,timing.packetTicks);
        actual.append(0,packet,256); actual.append(196608,packet,256); actual.append(393216,packet,256);
        require(actual.valid() && actual.full(),"derived tick continuity");
        actual.configure(768,256,timing.packetTicks);
        actual.append(0,packet,256); actual.append(393216,packet,256);
        require(!actual.valid(),"derived ticks must still detect loss");
        for(double f : {10.37,159.0,159.37,732.21}) {
            auto r=vibration::analyze(tone(20000,4000,f,12.5,0.1),4000);
            std::cout<<"tone "<<f<<" -> "<<r.frequency<<" Hz, "<<r.amplitude<<" um, pp="<<r.peakToPeak<<"\n";
            require(r.hasPeak,"tone missing"); require(std::abs(r.frequency-f)<0.005,"frequency error");
            require(std::abs(r.amplitude-12.5)<0.025,"Hann amplitude correction");
            require(std::abs(r.rms-12.5/std::sqrt(2.0))<0.025,"RMS error");
            require(std::abs(r.peakToPeak-25)<0.5,"peak-to-peak error");
        }
        auto x=tone(20000,4000,159.37,12.5);
        auto weak=tone(40000,4000,159,0.02);
        for(size_t i=0;i<weak.size();++i) weak[i]+=100*std::sin(2*vibration::pi*0.7*double(i)/4000);
        auto band=vibration::analyze(weak,4000,140,180);
        require(band.hasPeak && std::abs(band.frequency-159)<0.005 && std::abs(band.amplitude-0.02)<0.0001,"weak tone under strong out-of-band drift");
        auto weakLive=vibration::spectrumPeaks(weak,4000,5,140,180);
        require(!weakLive.empty() && std::abs(weakLive[0].frequency-159)<0.005 && weakLive[0].contrast>=6,"live band ignores stronger drift");
        auto edge=vibration::analyze(tone(32768,4096,140.03,2),4096,140,180);
        require(edge.hasPeak && std::abs(edge.frequency-140.03)<0.01,"valid peak in first band bin");
        auto liveEdge=vibration::spectrumPeaks(tone(32768,4096,140.03,2),4096,5,140,180);
        require(!liveEdge.empty() && std::abs(liveEdge[0].frequency-140.03)<0.01,"live first band bin");
        auto absent=vibration::analyze(tone(40000,4000,25,10),4000,140,180);
        require(!absent.hasPeak,"do not force expected 159 Hz");
        for(size_t i=0;i<x.size();++i) x[i]+=3*std::cos(2*vibration::pi*300*double(i)/4000);
        auto multi=vibration::analyze(x,4000);
        require(multi.hasPeak && std::abs(multi.frequency-159.37)<0.005 && std::abs(multi.amplitude-12.5)<0.025,"multi-tone");
        require(!vibration::analyze(std::vector<double>(2048,17),4000).hasPeak,"static gives frequency");
        auto drift=tone(20000,4000,0,0,12);
        require(!vibration::analyze(drift,4000).hasPeak,"linear drift gives frequency");
        std::mt19937 rng(42); std::normal_distribution<double> noise(0,1);
        for(auto& v:x) v=noise(rng);
        require(!vibration::analyze(x,4000).hasPeak,"noise gives reliable peak");
        require(!vibration::analyze(x,4000,140,180).hasPeak,"band noise gives reliable peak");
        auto boundary=tone(40000,4000,137.23,0.15);
        for(size_t i=0;i<boundary.size();++i) {
            const double t=(double(i)-19999.5)/40000;
            boundary[i]+=1000*t*t;
        }
        require(vibration::analyze(boundary,4000,0.32,180).hasCandidate,
            "sloping search boundary must not suppress interior candidates");
        for(int seed=0;seed<10;++seed) {
            std::mt19937 generator(seed);
            auto buried=tone(40000,4000,137.23,0.15);
            for(auto& v:buried) v+=noise(generator);
            const auto recovered=vibration::analyze(buried,4000);
            require(recovered.hasCandidate && recovered.hasPeak && std::abs(recovered.frequency-137.23)<0.03,
                "full-spectrum weak tone under broadband RMS");
            require(recovered.amplitude<0.5*recovered.rms,"regression must exercise old RMS rejection");
            const auto livePeaks=vibration::spectrumPeaks(buried,4000);
            require(livePeaks.front().frequency==recovered.frequency && livePeaks.front().amplitude==recovered.amplitude,
                "once/live calculations disagree");
            std::vector<double> randomOnly(40000);
            for(auto& v:randomOnly) v=noise(generator);
            const auto randomResult=vibration::analyze(randomOnly,4000);
            require(randomResult.hasCandidate && !randomResult.hasPeak,"retain noise candidate without confirming it");
        }
        for(auto limits: {std::pair<double,double>{NAN,0},{1,0},{0,NAN},{2000,2100}}) {
            bool caught=false;
            try { vibration::analyze(std::vector<double>(2048,5),4000,limits.first,limits.second); }
            catch(const std::invalid_argument&) { caught=true; }
            require(caught,"invalid band on constant signal accepted");
        }
        for(int mode=0;mode<3;++mode) {
            auto bad=tone(2048,4000,159,1); if(mode==0) bad[10]=NAN;
            bool caught=false; try { vibration::analyze(bad,mode==1?0:mode==2?NAN:4000); } catch(const std::invalid_argument&) { caught=true; }
            require(caught,"invalid input accepted");
        }
        MeasurementBuffer b; double data[256]{};
        b.configure(512,256,256); b.append(0x7fffff00ULL,data,256); b.append(0,data,256);
        require(b.valid() && b.full(),"tick rollover");
        b.configure(512,256,256); b.append(0,data,256); b.append(512,data,256);
        require(!b.valid() && b.gaps==1,"packet loss");
        b.configure(512,256,256); b.append(0,data,256); b.append(0,data,256);
        require(!b.valid(),"duplicate packet");
        b.configure(2048,256,256);
        for(auto& v:data) v=1;
        b.append(0,data,256); b.append(256,data,256);
        for(auto& v:data) v=2;
        b.append(1024,data,256);
        require(b.best().size()==512 && b.best()[0]==1 && b.values.size()==256,"gap must split, not concatenate");
        b.append(1280,data,256); b.append(1536,data,256);
        require(b.best().size()==768 && b.best().front()==2 && b.best().back()==2,"longest segment selection");
        b.append(0x80000700ULL,data,256);
        require(b.values.empty() && b.best().size()==768,"saturation preserves previous valid segment");
        b.append(2048,data,256);
        require(b.values.size()==256 && b.best().size()==768,"restart after invalid packet");
        b.configure(512,256,256); b.append(0x80000000ULL,data,256); require(!b.valid(),"saturation");
        b.configure(512,256,256); b.append(0,data,257); require(!b.valid() && b.values.empty(),"invalid length");
        data[3]=NAN; b.configure(512,256,256); b.append(0,data,256);
        require(!b.valid() && b.values.empty(),"nonfinite sample deleted"); data[3]=0;
        double v1[512]{}; b.configure(600,512,512); b.append(0,v1,512); b.append(512,v1,512);
        require(b.valid() && b.values.size()==600,"v1 and exact capacity");
        auto high=vibration::analyze(tone(3125000,312500,159.37,2.0),312500);
        require(high.hasPeak && std::abs(high.frequency-159.37)<0.002 && std::abs(high.amplitude-2)<0.004,"312.5 kHz / 10 sec");
        std::cout<<"ALL TESTS PASSED (including 3,125,000 samples)\n";
        if(argc>1) {
            // Saved diagnostic format: one double sample rate, then double displacement samples.
            std::ifstream input(argv[1],std::ios::binary);
            double fs=0, value=0; input.read(reinterpret_cast<char*>(&fs),sizeof(fs));
            require(bool(input),"cannot read diagnostic sample rate");
            std::vector<double> recorded;
            while(input.read(reinterpret_cast<char*>(&value),sizeof(value))) recorded.push_back(value);
            require(input.eof() && input.gcount()==0,"truncated diagnostic sample");
            auto result=vibration::analyze(recorded,fs);
            std::cout << "RECORDED FULL SPECTRUM: samples=" << result.samples << " fs=" << fs
                << " detected=" << result.hasPeak << " frequency=" << result.frequency
                << " amplitude=" << result.amplitude << " contrast=" << result.localContrast << '\n';
            for(const auto& p:result.peaks) std::cout << "candidate " << p.frequency << ' ' << p.amplitude << ' ' << p.contrast << '\n';
        }
        return 0;
    } catch(const std::exception& e) { std::cerr<<"FAILED: "<<e.what()<<'\n'; return 1; }
}
