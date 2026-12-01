#include <QtTest>
#include <QTemporaryDir>
#include <QFile>
#include <QDir>
#include <QApplication>
#include <QWheelEvent>
#include "MainWindow.h"
#include "PlotData.h"
extern "C" void fakeSdkMode(int mode);

/**
  * @brief  图形界面和后台引擎的 Qt 自动化回归测试集合。
  * @note   无持久成员变量；测试槽分别构造所需对象和临时数据。
  */
class GuiTests:public QObject {
    Q_OBJECT
    static std::shared_ptr<const Frame> waitFrame(Engine& e,uint64_t generation,bool analyzed,int timeout=8000) {
        QElapsedTimer timer;timer.start();
        while(timer.elapsed()<timeout){auto f=e.take();if(f&&f->generation==generation&&(!analyzed||f->analyzed))return f;QTest::qWait(30);}
        return {};
    }
    static std::shared_ptr<const Frame> waitError(Engine& e,uint64_t generation) {
        QElapsedTimer timer;timer.start();
        while(timer.elapsed()<5000){auto f=e.take();if(f&&f->generation==generation&&f->error)return f;QTest::qWait(30);}
        return {};
    }
private slots:
    void envelopeKeepsImpulse(){
        std::vector<double> x(100000,0);x[50001]=100;x[50002]=-70;
        auto p=envelope(x,0,.001,0,100,800);
        QVERIFY(p.size()<=1600);bool hi=false,lo=false;double previous=-1;
        for(auto v:p){hi|=v.y==100;lo|=v.y==-70;QVERIFY(v.x>=previous);previous=v.x;}
        QVERIFY(hi&&lo);
        QVERIFY(envelope(x,0,.001,300,400,800).empty());
    }
    void trendBreaksAtGaps(){
        std::vector<TrendPoint> history={{1,10,2,true,true,0},{2,11,2,true,true,0},{3,0,0,false,false,0},
            {4,12,2,true,true,0},{5,13,2,true,true,1},{6,14,2,true,false,1},{7,15,2,true,true,1}};
        auto p=trendDisplay(history);QCOMPARE(p.size(),size_t(6));QVERIFY(!p[0].connected);QVERIFY(p[1].connected);
        for(size_t i=2;i<p.size();++i)QVERIFY(!p[i].connected);
        QVERIFY(!currentGeneration(4,5));
    }
    void fullSpectrumScale(){
        std::vector<double> x(8192);for(size_t i=0;i<x.size();++i)x[i]=3*std::sin(2*vibration::pi*128*double(i)/4096);
        auto r=vibration::analyze(x,4096,0,0,5,true);
        QVERIFY(r.hasPeak);QVERIFY(std::abs(r.frequency-128)<.01);
        QVERIFY(std::abs(r.spectrum[size_t(128/r.spectrumStep)]-3)<.001);
        auto blank=vibration::analyze(std::vector<double>(2048,20),4000,0,0,5,true);
        QVERIFY(!blank.hasCandidate);QVERIFY(!blank.spectrum.empty());
    }
    void plotZoomAndReset(){
        PlotWidget plot("test","s","um",Qt::blue);plot.resize(600,300);plot.show();
        plot.setSeries(std::make_shared<const std::vector<double>>(1000,1),0,.001);
        const auto original=plot.viewBounds();const QPointF center(300,140);
        QWheelEvent wheel(center,plot.mapToGlobal(center.toPoint()),QPoint(),QPoint(0,120),Qt::NoButton,Qt::NoModifier,Qt::NoScrollPhase,false);
        QApplication::sendEvent(&plot,&wheel);QVERIFY(plot.viewBounds().width()<original.width());
        QTest::mouseDClick(&plot,Qt::LeftButton,Qt::NoModifier,center.toPoint());QCOMPARE(plot.viewBounds(),original);
    }
    void replayErrors(){
        Engine e;Settings s;s.source=Source::Replay;s.file="missing-lidar-recording.bin";
        auto id=e.request(Action::Start,s);std::shared_ptr<const Frame> f;
        f=waitError(e,id);QVERIFY(f);
        QTemporaryDir tmp(QDir::currentPath()+"/error-test-XXXXXX");QFile bad(tmp.filePath("bad.bin"));QVERIFY(bad.open(QIODevice::WriteOnly));bad.write("invalid");bad.close();
        s.file=bad.fileName();id=e.request(Action::Prepare,s);
        f=waitError(e,id);QVERIFY(f);
    }
    void demoAndCancellation(){
        Engine e;Settings s;s.source=Source::Demo;s.window=.5;s.interval=.1;s.frequency=137.23;
        auto id=e.request(Action::Start,s);auto f=waitFrame(e,id,true);QVERIFY(f);QVERIFY(f->result.hasPeak);QVERIFY(std::abs(f->result.frequency-137.23)<.05);
        auto stopped=e.request(Action::Stop,s);f=waitFrame(e,stopped,false);QVERIFY(f);QVERIFY(!f->running);QVERIFY(!f->analyzed);
        s.demoMode=4;id=e.request(Action::Start,s);f=waitFrame(e,id,true);QVERIFY(f);QVERIFY(!f->result.hasCandidate);
        s.demoMode=3;s.noise=1;id=e.request(Action::Start,s);f=waitFrame(e,id,true);QVERIFY(f);QVERIFY(!f->result.hasPeak);
        s.demoMode=1;s.noise=.02;id=e.request(Action::Start,s);f=waitFrame(e,id,true);QVERIFY(f);QVERIFY(f->result.peaks.size()>=2);
        QVERIFY(std::abs(f->result.peaks[1].frequency-137.23*1.618)<.05);
        s.demoMode=2;id=e.request(Action::Start,s);auto first=waitFrame(e,id,true);QVERIFY(first);QTest::qWait(600);f=waitFrame(e,id,true);QVERIFY(f);QVERIFY(f->result.frequency>first->result.frequency);
        for(int i=0;i<6;++i){e.request(Action::Start,s);id=e.request(Action::Stop,s);}f=waitFrame(e,id,false);QVERIFY(f&&!f->running);
    }
    void replayMatchesAnalysis(){
        const QString path=qEnvironmentVariable("LIDAR_TEST_RECORDING");if(path.isEmpty())QSKIP("Set LIDAR_TEST_RECORDING for measured-data replay test");
        QFile input(path);QVERIFY(input.open(QIODevice::ReadOnly));double fs;QCOMPARE(input.read(reinterpret_cast<char*>(&fs),8),qint64(8));
        auto bytes=input.readAll();std::vector<double> raw(size_t(bytes.size())/8);std::memcpy(raw.data(),bytes.data(),size_t(bytes.size()));
        Engine e;Settings s;s.source=Source::Replay;s.file=path;s.window=double(raw.size())/fs;s.seek=s.window;
        auto id=e.request(Action::Seek,s);auto f=waitFrame(e,id,true,20000);QVERIFY(f);
        auto reference=vibration::analyze(raw,fs);QVERIFY(std::abs(f->result.frequency-reference.frequency)<1e-9);QVERIFY(std::abs(f->result.rms-reference.rms)<1e-9);
        s.window+=1;id=e.request(Action::Prepare,s);QVERIFY(waitError(e,id));
    }
    void windowExportAndSwitch(){
        MainWindow w;w.show();w.startDemo();QTRY_VERIFY_WITH_TIMEOUT(w.hasCurrentFrame(),12000);
        QVERIFY(w.findChild<QLabel*>("sourceBanner")->text().contains("模拟"));
        QVERIFY(std::abs(w.latestFrame()->result.frequency-159)<.03);
        QTest::qWait(1400);
        QTemporaryDir tmp(QDir::currentPath()+"/export-test-XXXXXX");QString error;QVERIFY2(w.saveTo(tmp.path(),&error),qPrintable(error));
        auto files=QDir(tmp.path()).entryList({"*.png"},QDir::Files);QCOMPARE(files.size(),3);
        auto bins=QDir(tmp.path()).entryList({"*.bin"},QDir::Files);QCOMPARE(bins.size(),1);
        QString qa=qEnvironmentVariable("LIDAR_QA_DIR");if(!qa.isEmpty()){QDir().mkpath(qa);QVERIFY(w.grab().save(QDir(qa).filePath("qt-demo.png")));}
        auto source=w.findChild<QComboBox*>("source");source->setCurrentIndex(1);QVERIFY(!w.hasCurrentFrame());
        QTest::qWait(200);QVERIFY(!w.hasCurrentFrame());
        w.replayFile(QDir(tmp.path()).filePath(bins.front()));QTRY_VERIFY_WITH_TIMEOUT(w.hasCurrentFrame(),12000);
        QVERIFY(std::abs(w.latestFrame()->result.frequency-159)<.03);
        QVERIFY(w.findChild<PlotWidget*>("wavePlot")->isStale()); // playback ended
        w.close();QTRY_VERIFY_WITH_TIMEOUT(!w.isVisible(),5000);
    }
    void sdkFailureAndGapRecovery(){
        Engine e;Settings s;s.source=Source::Device;s.window=.5;s.interval=.1;
        fakeSdkMode(0);auto id=e.request(Action::Start,s);QVERIFY(waitError(e,id));
        fakeSdkMode(1);id=e.request(Action::Start,s);QVERIFY(waitError(e,id));
        fakeSdkMode(2);id=e.request(Action::Start,s);auto f=waitFrame(e,id,true);QVERIFY(f);QVERIFY(std::abs(f->result.frequency-159)<.05);
        fakeSdkMode(3);QTest::qWait(300);f=e.take();QVERIFY(f);QVERIFY(!f->analyzed);QVERIFY(f->gaps>0);
        fakeSdkMode(2);f=waitFrame(e,id,true);QVERIFY(f);QVERIFY(f->segment>0);
        id=e.request(Action::Stop,s);f=waitFrame(e,id,false);QVERIFY(f&&!f->running);
    }
};
QTEST_MAIN(GuiTests)
#include "gui_tests.moc"
