#include "MainWindow.h"
#include <QCloseEvent>
#include <QDateTime>
#include <QDir>
#include <QFileDialog>
#include <QFormLayout>
#include <QGridLayout>
#include <QGroupBox>
#include <QHBoxLayout>
#include <QMessageBox>
#include <QSaveFile>
#include <QScrollArea>
#include <QSplitter>
#include <QTextStream>
#include <QSettings>
#include <QStandardPaths>
#include <numeric>

namespace {
/**
  * @brief  创建并配置浮点数输入控件。
  * @param[in] low: 允许的最小值。
  * @param[in] high: 允许的最大值。
  * @param[in] value: 初始值。
  * @param[in] digits: 小数位数，默认 2。
  * @retval 新建控件指针；加入布局后由父控件管理生命周期。
  */
QDoubleSpinBox* spin(double low,double high,double value,int digits=2){auto s=new QDoubleSpinBox;s->setRange(low,high);s->setDecimals(digits);s->setValue(value);s->setKeyboardTracking(false);return s;}
/**
  * @brief  将数值格式化为固定小数位字符串。
  * @param[in] x: 待格式化数值。
  * @param[in] digits: 小数位数，默认 4。
  * @retval 格式化后的 QString。
  */
QString number(double x,int digits=4){return QString::number(x,'f',digits);}
}
/**
  * @brief  创建测振主窗口、参数控件、图表和定时刷新连接。
  * @param[in] parent: 父窗口，可为空。
  * @retval 无（构造函数）。
  */
MainWindow::MainWindow(QWidget* parent):QMainWindow(parent){
    setWindowTitle("光学测振 · Lidar Studio");resize(1400,940);setMinimumSize(1180,800);
    setStyleSheet(R"(
        QMainWindow, QWidget#root {background:#f2f5f9;color:#263b50;}
        QLabel {color:#354b62;}
        QGroupBox {background:white;border:1px solid #dce4ed;border-radius:10px;margin-top:12px;padding:14px 10px 10px; font-weight:bold;}
        QGroupBox::title {subcontrol-origin:margin;left:14px;padding:0 4px;}
        QLineEdit,QComboBox,QDoubleSpinBox {background:#f8fafc;border:1px solid #d4deea;border-radius:5px;padding:5px;min-height:20px;}
        QPushButton {background:white;border:1px solid #cbd7e5;border-radius:6px;padding:8px 12px;color:#304b68;}
        QPushButton:hover {background:#eaf2fc;border-color:#8aafd9;}
        QPushButton:disabled {color:#9dabb9;background:#f1f4f8;}
        QPushButton#primary {background:#2869b5;color:white;border:0;font-weight:bold;}
        QPushButton#primary:disabled {background:#91b4d8;color:#f5f8fc;}
        QProgressBar {border:0;background:#e5edf5;border-radius:4px;text-align:center;min-height:17px;}
        QProgressBar::chunk {background:#43ab9b;border-radius:4px;}
        QPlainTextEdit {background:white;border:1px solid #dce4ed;border-radius:8px;color:#536b81;}
    )");
    auto root=new QWidget;root->setObjectName("root");setCentralWidget(root);auto outer=new QVBoxLayout(root);outer->setContentsMargins(20,16,20,14);outer->setSpacing(12);
    auto heading=new QHBoxLayout;auto name=new QLabel("光学测振  /  LIDAR STUDIO");name->setStyleSheet("font-size:23px;font-weight:700;color:#16395f;");heading->addWidget(name);heading->addStretch();
    banner=new QLabel("真实设备 · 未连接");banner->setObjectName("sourceBanner");banner->setStyleSheet("background:#dfeafa;color:#245d99;border-radius:6px;padding:8px 16px;font-weight:bold;");heading->addWidget(banner);outer->addLayout(heading);
    auto note=new QLabel("全频分析 · 连续窗口检测 · 候选主频不等于已确认的振动源基频");note->setStyleSheet("color:#73879b;");outer->addWidget(note);
    auto content=new QHBoxLayout;content->setSpacing(16);outer->addLayout(content,1);
    auto controls=new QWidget;auto left=new QVBoxLayout(controls);left->setContentsMargins(0,0,4,0);left->setSpacing(10);left->setSizeConstraint(QLayout::SetMinimumSize);
    auto leftPanel=new QWidget;leftPanel->setFixedWidth(300);auto panelLayout=new QVBoxLayout(leftPanel);panelLayout->setContentsMargins(0,0,0,0);panelLayout->setSpacing(8);content->addWidget(leftPanel);
    auto controlScroll=new QScrollArea;controlScroll->setWidgetResizable(true);controlScroll->setWidget(controls);controlScroll->setHorizontalScrollBarPolicy(Qt::ScrollBarAlwaysOff);controlScroll->setFrameShape(QFrame::NoFrame);panelLayout->addWidget(controlScroll,1);
    auto capture=new QGroupBox("采集与数据来源");auto form=new QFormLayout(capture);form->setSpacing(9);
    source=new QComboBox;source->setObjectName("source");source->addItems({"真实设备","文件回放","模拟演示"});form->addRow("数据来源",source);
    ip=new QLineEdit(QSettings().value("device/ip","192.168.1.2").toString());form->addRow("设备 IP",ip);
    connect(ip,&QLineEdit::editingFinished,this,[this]{QSettings().setValue("device/ip",ip->text().trimmed());});
    connectButton=new QPushButton("连接 / 准备");form->addRow(connectButton);
    window=spin(.01,120,2);window->setObjectName("window");window->setSuffix(" s");form->addRow("分析窗口",window);
    interval=spin(.1,60,.5);interval->setSuffix(" s");form->addRow("更新间隔",interval);
    left->addWidget(capture);
    auto replay=new QGroupBox("文件回放");auto replayLayout=new QVBoxLayout(replay);
    file=new QLineEdit;file->setPlaceholderText("选择 .bin 连续位移文件");file->setReadOnly(true);replayLayout->addWidget(file);
    auto browse=new QPushButton("打开原始数据…");replayLayout->addWidget(browse);
    seek=new QSlider(Qt::Horizontal);seek->setRange(0,10000);seek->setEnabled(false);seek->setObjectName("seek");replayLayout->addWidget(seek);
    position=new QLabel("0.00 / 0.00 s");replayLayout->addWidget(position);
    pauseButton=new QPushButton("暂停回放");pauseButton->setEnabled(false);replayLayout->addWidget(pauseButton);left->addWidget(replay);
    auto demo=new QGroupBox("模拟信号 · 非实测");auto df=new QFormLayout(demo);df->setSpacing(8);
    demoMode=new QComboBox;demoMode->addItems({"单频正弦","双频信号","连续扫频","纯噪声","静止"});df->addRow("波形",demoMode);
    frequency=spin(1,1000,159);frequency->setSuffix(" Hz");df->addRow("频率",frequency);
    amplitude=spin(0,10000,2,3);amplitude->setSuffix(" μm");df->addRow("峰值振幅",amplitude);
    noise=spin(0,10000,.02,3);noise->setSuffix(" μm");df->addRow("噪声 RMS",noise);left->addWidget(demo);
    startButton=new QPushButton("开始测量");startButton->setObjectName("primary");stopButton=new QPushButton("停止 / 断开");
    panelLayout->addWidget(startButton);panelLayout->addWidget(stopButton);
    auto hint=new QLabel("参数在下一次开始时生效。\n滚轮缩放，拖动平移，双击图表复位。\nCtrl + 滚轮缩放幅值轴。");hint->setWordWrap(true);hint->setStyleSheet("font-size:11px;color:#8293a4;");panelLayout->addWidget(hint);left->addStretch();
    auto right=new QVBoxLayout;right->setSpacing(10);content->addLayout(right,1);
    auto cards=new QHBoxLayout;cards->setSpacing(8);
    const QStringList labels={"主频候选 / Hz","突出程度","单边振幅 / μm","峰峰值 / μm","RMS / μm","采样率 / Hz","有效窗口 / s"};
    for(size_t i=0;i<metrics.size();++i){auto card=new QFrame;card->setStyleSheet("QFrame {background:white;border:1px solid #dce4ed;border-radius:8px;}");auto layout=new QVBoxLayout(card);layout->setContentsMargins(10,10,10,10);auto label=new QLabel(labels[int(i)]);label->setStyleSheet("border:0;font-size:10px;color:#7e90a3;");layout->addWidget(label);metrics[i]=new QLabel("—");metrics[i]->setStyleSheet("border:0;font-size:17px;font-weight:600;color:#1a436f;");layout->addWidget(metrics[i]);cards->addWidget(card,1);}
    right->addLayout(cards);
    auto options=new QHBoxLayout;waveformMode=new QComboBox;waveformMode->addItems({"波形：去均值相对位移","波形：原始位移"});options->addWidget(waveformMode);
    auto reset=new QPushButton("复位全部图表");options->addWidget(reset);options->addStretch();saveButton=new QPushButton("保存数据与三张图…");saveButton->setEnabled(false);options->addWidget(saveButton);right->addLayout(options);
    wave=new PlotWidget("01  实时位移波形","窗口内时间 / s","μm",QColor("#2875c7"));wave->setObjectName("wavePlot");
    spectrum=new PlotWidget("02  当前幅度频谱","频率 / Hz","μm",QColor("#229b8e"));spectrum->setObjectName("spectrumPlot");
    trend=new PlotWidget("03  主频变化趋势","会话 / 回放时间 / s","Hz",QColor("#7865bf"));trend->setObjectName("trendPlot");
    auto plots=new QSplitter(Qt::Horizontal);plots->addWidget(wave);plots->addWidget(spectrum);plots->setChildrenCollapsible(false);right->addWidget(plots,3);right->addWidget(trend,2);
    auto legend=new QLabel("趋势图：彩色连线＝突出候选；灰色散点＝不突出候选；缺测处留空。最强分量可能切换，不代表同一模态追踪。");legend->setWordWrap(true);legend->setStyleSheet("font-size:11px;color:#7f8fa2;");right->addWidget(legend);
    auto bottom=new QHBoxLayout;status=new QLabel("就绪 · 请选择数据来源");status->setWordWrap(true);bottom->addWidget(status,1);progress=new QProgressBar;progress->setRange(0,1000);progress->setValue(0);progress->setFixedWidth(160);bottom->addWidget(progress);right->addLayout(bottom);
    counts=new QLabel("断包 0    无效 0    饱和 0");right->addWidget(counts);
    log=new QPlainTextEdit;log->setReadOnly(true);log->setMaximumBlockCount(300);log->setFixedHeight(76);right->addWidget(log);
    connect(connectButton,&QPushButton::clicked,this,[this]{send(Action::Prepare);});
    connect(startButton,&QPushButton::clicked,this,[this]{send(Action::Start,source->currentIndex()!=1);});
    connect(stopButton,&QPushButton::clicked,this,[this]{send(Action::Stop);});
    connect(pauseButton,&QPushButton::clicked,this,[this]{send(running?Action::Stop:Action::Start);});
    connect(source,&QComboBox::currentIndexChanged,this,[this]{send(Action::Stop,true);latest.reset();saveButton->setEnabled(false);wave->clear();spectrum->clear();trend->clear();for(auto m:metrics)m->setText("—");replayPosition=0;replayDuration=0;seek->setValue(0);updateSource();});
    connect(browse,&QPushButton::clicked,this,[this]{auto path=QFileDialog::getOpenFileName(this,"打开连续位移数据",{},"原始数据 (*.bin)");if(!path.isEmpty())replayFile(path,false);});
    connect(seek,&QSlider::sliderReleased,this,[this]{replayPosition=double(seek->value())/10000*replayDuration;send(running?Action::Start:Action::Seek,true);});
    connect(waveformMode,&QComboBox::currentIndexChanged,this,[this]{refreshWave();});
    connect(reset,&QPushButton::clicked,this,[this]{wave->resetView();spectrum->resetView();trend->resetView();});
    connect(saveButton,&QPushButton::clicked,this,[this]{auto dir=QFileDialog::getExistingDirectory(this,"选择保存目录",QStandardPaths::writableLocation(QStandardPaths::DocumentsLocation));if(dir.isEmpty())return;QString error;if(!saveTo(dir,&error))QMessageBox::warning(this,"保存失败",error);else record("数据、趋势及三张 PNG 已保存到 "+dir);});
    connect(&timer,&QTimer::timeout,this,&MainWindow::poll);timer.start(80);updateSource();
}
/**
  * @brief  汇总界面控件当前值为后台引擎配置。
  * @param  无。
  * @retval Settings：数据来源、窗口、更新间隔、模拟及回放参数。
  */
Settings MainWindow::settings() const {
    Settings s;s.source=Source(source->currentIndex());s.ip=ip->text().trimmed();s.file=file->text();s.window=window->value();s.interval=interval->value();s.frequency=frequency->value();s.amplitude=amplitude->value();s.noise=noise->value();s.demoMode=demoMode->currentIndex();s.seek=replayPosition;return s;
}
/**
  * @brief  按数据来源调整控件可用状态及图表来源标签。
  * @param  无。
  * @retval 无。
  */
void MainWindow::updateSource(){
    const int index=source->currentIndex();ip->setEnabled(index==0);frequency->setEnabled(index==2);amplitude->setEnabled(index==2);noise->setEnabled(index==2);demoMode->setEnabled(index==2);seek->setEnabled(index==1&&replayDuration>0);pauseButton->setEnabled(index==1);
    banner->setText(index==0?"真实设备":index==1?"文件回放 · 非实时实测":"模拟数据 · 非实测");
    banner->setStyleSheet(index==2?"background:#fff0d7;color:#966116;border-radius:6px;padding:8px 16px;font-weight:bold;":"background:#dfeafa;color:#245d99;border-radius:6px;padding:8px 16px;font-weight:bold;");
    const QString sourceLabel=index==0?"真实设备":index==1?"文件回放":"模拟数据 · 非实测";
    wave->setSourceLabel(sourceLabel);spectrum->setSourceLabel(sourceLabel);trend->setSourceLabel(sourceLabel);
}
/**
  * @brief  发送后台控制命令，并更新界面运行和历史状态。
  * @param[in] action: 准备、开始、停止或定位操作。
  * @param[in] clearHistory: true 时清空当前趋势历史和序号。
  * @retval 无。
  * @note   窗口正在关闭时忽略命令。
  */
void MainWindow::send(Action action,bool clearHistory){
    if(closing)return;
    if(clearHistory){history.clear();trend->clear();lastSequence=0;}
    if(action==Action::Start && source->currentIndex()==1 && replayDuration>0 && replayPosition>=replayDuration)replayPosition=0;
    generation=engine.request(action,settings());running=action==Action::Start;
    wave->setStale(true);spectrum->setStale(true);trend->setStale(true);
    startButton->setEnabled(!running);connectButton->setEnabled(!running);pauseButton->setText(running?"暂停回放":"继续回放");
    status->setText(action==Action::Stop?"正在停止 · 显示历史数据":"正在准备…");
}
/**
  * @brief  将带时间的状态消息追加到界面日志。
  * @param[in] message: 待记录消息。
  * @retval 无。
  * @note   与上一条消息相同则不重复追加。
  */
void MainWindow::record(QString message){if(message!=lastMessage){log->appendPlainText(QTime::currentTime().toString("HH:mm:ss")+"  "+message);lastMessage=message;}}
/**
  * @brief  定时取走后台结果，过滤旧代次并刷新状态及图表。
  * @param  无。
  * @retval 无。
  * @note   关闭期间等待引擎退出，再触发窗口关闭。
  */
void MainWindow::poll(){
    if(closing){if(engine.finished())close();return;}
    auto f=engine.take();if(!f || !currentGeneration(f->generation,generation))return;
    running=f->running;startButton->setEnabled(!running);startButton->setText(running?"测量运行中":"开始测量");connectButton->setEnabled(!running);pauseButton->setText(running?"暂停回放":"继续回放");
    status->setText(f->message);status->setStyleSheet(f->error?"color:#ba3c3c;":"color:#354b62;");record(f->message);
    counts->setText(QString("断包 %1    无效 %2    饱和 %3").arg(f->gaps).arg(f->bad).arg(f->saturated));
    progress->setValue(int(std::clamp(f->filled/window->value(),0.,1.)*1000));
    progress->setFormat(number(f->filled,2)+" / "+number(window->value(),2)+" s");
    if(source->currentIndex()==1&&f->totalTime>0){replayPosition=f->endTime;replayDuration=f->totalTime;if(!seek->isSliderDown())seek->setValue(int(replayPosition/replayDuration*10000));position->setText(number(replayPosition,2)+" / "+number(replayDuration,2)+" s");seek->setEnabled(true);}
    if(!f->analyzed){wave->setStale(true);spectrum->setStale(true);trend->setStale(true);return;}
    if(f->sequence!=lastSequence){lastSequence=f->sequence;showFrame(f);}
}
/**
  * @brief  显示完整结果帧，并更新频谱标记和主频历史。
  * @param[in] f: 非空且含完整采样和频谱的结果帧。
  * @retval 无。
  * @note   由 poll 在新分析帧到达时调用。
  */
void MainWindow::showFrame(std::shared_ptr<const Frame> f){
    latest=f;saveButton->setEnabled(true);const auto& r=f->result;
    metrics[0]->setText(r.hasCandidate?number(r.frequency):"—");metrics[1]->setText(!r.hasCandidate?"无候选":r.hasPeak?"突出候选":"不突出");
    metrics[1]->setToolTip("局部对比 "+number(r.localContrast,2)+"；突出程度不等于确认振动源频率");
    metrics[2]->setText(r.hasCandidate?number(r.amplitude):"—");metrics[3]->setText(number(r.peakToPeak));metrics[4]->setText(number(r.rms));metrics[5]->setText(number(f->fs,0));metrics[6]->setText(number(r.duration,2));
    refreshWave();
    spectrum->setSeries(std::shared_ptr<const std::vector<double>>(f,&f->result.spectrum),0,r.spectrumStep);
    spectrum->setDefaultX(3*r.resolution,f->fs/2);
    std::vector<DisplayPoint> markers;for(const auto& p:r.peaks)markers.push_back({p.frequency,p.amplitude,false,p.contrast>=6});spectrum->setMarkers(std::move(markers));
    history.push_back({f->endTime,r.frequency,r.amplitude,r.hasCandidate,r.hasPeak,(f->generation<<32)^f->segment});
    auto begin=std::find_if(history.begin(),history.end(),[&](const auto& p){return p.seconds>=f->endTime-300;});
    trend->setTrend(trendDisplay(std::vector<TrendPoint>(begin,history.end())),std::max(0.,f->endTime-300),std::max(10.,f->endTime));
    wave->setStale(!f->running);spectrum->setStale(!f->running);trend->setStale(!f->running);
    if(r.unresolvedPowerFraction>.5)record(QString("慢变化主导：%1% 的非直流谱功率低于 3/T；可检查光路或延长窗口。").arg(100*r.unresolvedPowerFraction,0,'f',1));
}
/**
  * @brief  使用最新采样数据刷新原始或去均值位移波形。
  * @param  无。
  * @retval 无。
  * @note   仅改变显示偏移，不修改原始位移和 FFT 输入。
  */
void MainWindow::refreshWave(){if(!latest||!latest->samples)return;double mean=0;if(waveformMode->currentIndex()==0)for(double v:*latest->samples)mean+=v/double(latest->samples->size());wave->setSeries(latest->samples,0,1/latest->fs,mean);wave->setDefaultX(0,double(latest->samples->size())/latest->fs);}
/**
  * @brief  切换到模拟数据源并开始新的演示会话。
  * @param[in] mode: 模拟模式：0 正弦、1 双频、2 扫频、3 噪声、4 静止。
  * @retval 无。
  * @note   模拟数据不代表真实设备测量。
  */
void MainWindow::startDemo(int mode){source->setCurrentIndex(2);demoMode->setCurrentIndex(mode);send(Action::Start,true);}
/**
  * @brief  切换到文件回放源并准备或播放指定记录。
  * @param[in] path: 原始二进制位移文件路径。
  * @param[in] play: true 立即开始回放；false 仅准备数据。
  * @retval 无。
  */
void MainWindow::replayFile(const QString& path,bool play){source->setCurrentIndex(1);file->setText(path);replayPosition=0;replayDuration=0;send(play?Action::Start:Action::Prepare,true);}
/**
  * @brief  请求后台安全退出，待资源释放后允许关闭窗口。
  * @param[in,out] event: Qt 窗口关闭事件，资源尚未释放时忽略，否则接受。
  * @retval 无。
  */
void MainWindow::closeEvent(QCloseEvent* event){if(engine.finished()){event->accept();return;}event->ignore();if(!closing){closing=true;centralWidget()->setEnabled(false);status->setText("正在停止采集并释放设备，请稍候…");engine.shutdown();}}
/**
  * @brief  导出最新完整窗口、汇总、趋势和三张图表 PNG。
  * @param[in] directory: 目标输出目录。
  * @param[out] error: 失败时接收错误说明，可为空；成功时不修改。
  * @retval true：全部保存成功；false：无有效数据或保存失败。
  * @note   文件名使用时间戳；部分文件已保存后仍可能报告后续保存失败。
  */
bool MainWindow::saveTo(const QString& directory,QString* error){
    if(!latest||!latest->samples){if(error)*error="没有完整有效窗口";return false;}
    const auto f=latest;const auto& r=f->result;
    const QString prefix=QDir(directory).filePath("vibration_"+QDateTime::currentDateTime().toString("yyyyMMdd_HHmmss_zzz"));
    auto write=[&](QString name,const QByteArray& payload){QSaveFile out(name);if(!out.open(QIODevice::WriteOnly)||out.write(payload)!=payload.size()||!out.commit())throw std::runtime_error((name+": "+out.errorString()).toStdString());};
    try {
        QByteArray raw(reinterpret_cast<const char*>(&f->fs),sizeof(double));raw.append(reinterpret_cast<const char*>(f->samples->data()),qsizetype(f->samples->size()*sizeof(double)));write(prefix+".bin",raw);
        QString report="source,sample_rate_hz,samples,duration_s,candidate_found,prominent,candidate_frequency_hz,candidate_amplitude_um,peak_to_peak_um,rms_um,local_contrast,tick_gaps,invalid_packets,saturated_packets\n";
        QTextStream summary(&report,QIODevice::Append);summary.setRealNumberPrecision(15);summary<<f->source<<','<<f->fs<<','<<r.samples<<','<<r.duration<<','<<r.hasCandidate<<','<<r.hasPeak<<',';
        if(r.hasCandidate)summary<<r.frequency;summary<<',';if(r.hasCandidate)summary<<r.amplitude;summary<<','<<r.peakToPeak<<','<<r.rms<<','<<r.localContrast<<','<<f->gaps<<','<<f->bad<<','<<f->saturated<<'\n';summary.flush();write(prefix+".csv",report.toUtf8());
        QString trends="source,time_s,candidate_found,prominent,frequency_hz,amplitude_um,segment\n";QTextStream ts(&trends,QIODevice::Append);ts.setRealNumberPrecision(15);for(const auto& t:history){ts<<f->source<<','<<t.seconds<<','<<t.candidate<<','<<t.prominent<<',';if(t.candidate)ts<<t.frequency;ts<<',';if(t.candidate)ts<<t.amplitude;ts<<','<<t.segment<<'\n';}ts.flush();write(prefix+"_trend.csv",trends.toUtf8());
        if(!wave->grab().save(prefix+"_wave.png")||!spectrum->grab().save(prefix+"_spectrum.png")||!trend->grab().save(prefix+"_trend.png"))throw std::runtime_error("Cannot save plot PNG");
        return true;
    }catch(const std::exception& e){if(error)*error=QString::fromUtf8(e.what());return false;}
}
