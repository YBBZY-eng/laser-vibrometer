#include "PlotWidget.h"
#include <QPainter>
#include <QPainterPath>
#include <QMouseEvent>
#include <QWheelEvent>
#include <limits>

/**
  * @brief  构造支持缩放、平移和光标读数的图表控件。
  * @param[in] t: 图表标题。
  * @param[in] xu: 横轴单位标签。
  * @param[in] yu: 纵轴单位标签。
  * @param[in] c: 曲线颜色。
  * @param[in] parent: 父控件，可为空。
  * @retval 无（构造函数）。
  */
PlotWidget::PlotWidget(QString t,QString xu,QString yu,QColor c,QWidget* parent):QWidget(parent),title(t),xUnit(xu),yUnit(yu),color(c) {
    setMouseTracking(true); setMinimumSize(340,230); setSizePolicy(QSizePolicy::Expanding,QSizePolicy::Expanding);
    setToolTip("滚轮：缩放时间/频率轴；Ctrl+滚轮：缩放幅值轴；拖动：平移；双击：复位");
}
/**
  * @brief  计算扣除标题、坐标轴和边距后的绘图区域。
  * @param  无。
  * @retval 控件坐标系中的绘图矩形，单位为逻辑像素。
  */
QRectF PlotWidget::area() const {return QRectF(66,55,std::max(1,width()-90),std::max(1,height()-100));}
/**
  * @brief  将数据坐标转换为控件中的绘图坐标。
  * @param[in] x: 数据横轴坐标。
  * @param[in] y: 数据纵轴坐标。
  * @retval 控件坐标系中的二维点，单位为逻辑像素。
  */
QPointF PlotWidget::screen(double x,double y) const {const auto a=area(); return {a.left()+(x-xmin)/(xmax-xmin)*a.width(),a.bottom()-(y-ymin)/(ymax-ymin)*a.height()};}
/**
  * @brief  清空曲线和标记，并恢复初始坐标范围与历史数据状态。
  * @param  无。
  * @retval 无。
  */
void PlotWidget::clear(){values.reset(); points.clear(); markers.clear(); stale=true; automatic=true; xmin=0;xmax=1;ymin=-1;ymax=1;update();}
/**
  * @brief  设置等间隔数据序列，并按需自动缩放坐标轴。
  * @param[in] v: 非空且至少包含一个点的只读数据共享指针。
  * @param[in] s: 首点横轴坐标。
  * @param[in] d: 采样点横轴间隔，须大于 0。
  * @param[in] o: 从纵轴数值减去的显示偏移量，默认 0。
  * @retval 无。
  */
void PlotWidget::setSeries(std::shared_ptr<const std::vector<double>> v,double s,double d,double o){values=std::move(v);start=s;step=d;offset=o;trend=false;defaultMin=s;defaultMax=s+std::max(1.,double(values->size()-1))*d;if(automatic)autoscale();update();}
/**
  * @brief  设置自动视图使用的默认横轴范围。
  * @param[in] a: 横轴下限。
  * @param[in] b: 横轴上限，须大于下限。
  * @retval 无。
  */
void PlotWidget::setDefaultX(double a,double b){defaultMin=a;defaultMax=b;if(automatic)autoscale();update();}
/**
  * @brief  设置带断线信息的趋势点和默认横轴范围。
  * @param[in] p: 趋势显示点列表。
  * @param[in] a: 默认横轴下限。
  * @param[in] b: 默认横轴上限。
  * @retval 无。
  */
void PlotWidget::setTrend(std::vector<DisplayPoint> p,double a,double b){points=std::move(p);trend=true;values.reset();defaultMin=a;defaultMax=b;if(automatic)autoscale();update();}
/**
  * @brief  设置谱峰等辅助标记并请求重绘。
  * @param[in] p: 标记点列表，包含数据坐标和突出标志。
  * @retval 无。
  */
void PlotWidget::setMarkers(std::vector<DisplayPoint> p){markers=std::move(p);update();}
/**
  * @brief  切换图表实时或历史数据标记。
  * @param[in] s: true 表示历史数据，false 表示当前有效数据。
  * @retval 无。
  */
void PlotWidget::setStale(bool s){if(stale!=s){stale=s;update();}}
/**
  * @brief  恢复自动坐标范围并重新绘制图表。
  * @param  无。
  * @retval 无。
  */
void PlotWidget::resetView(){automatic=true;autoscale();update();}
/**
  * @brief  根据默认横轴范围和可见数据自动计算纵轴范围。
  * @param  无。
  * @retval 无。
  * @note   纵轴保留边距；无有效数据时使用 -1～1。
  */
void PlotWidget::autoscale(){
    xmin=defaultMin;xmax=std::max(xmin+1e-9,defaultMax);
    double lo=std::numeric_limits<double>::infinity(),hi=-lo;
    if(values){for(const auto& p:envelope(*values,start,step,xmin,xmax,1200,offset)){lo=std::min(lo,p.y);hi=std::max(hi,p.y);}}
    else for(const auto& p:points){if(p.x>=xmin && p.x<=xmax){lo=std::min(lo,p.y);hi=std::max(hi,p.y);}}
    if(!std::isfinite(lo)){ymin=-1;ymax=1;return;}
    double pad=std::max((hi-lo)*0.12,std::max(std::abs(hi)*0.02,1e-6));
    ymin=lo-pad;ymax=hi+pad;
}
/**
  * @brief  绘制图表背景、坐标轴、曲线、标记和光标读数。
  * @param[in] 未命名 QPaintEvent*: Qt 传入的绘制事件，本实现无需读取事件内容。
  * @retval 无。
  * @note   由 Qt 事件循环调用。
  */
void PlotWidget::paintEvent(QPaintEvent*){
    QPainter p(this);p.setRenderHint(QPainter::Antialiasing);
    p.setPen(QColor("#dce4ed"));p.setBrush(Qt::white);p.drawRoundedRect(rect().adjusted(1,1,-1,-1),12,12);
    p.setPen(QColor("#182c43"));QFont heading=font();heading.setBold(true);heading.setPointSize(11);p.setFont(heading);p.drawText(18,28,title);
    p.setFont(font());p.setPen(stale?QColor("#af7517"):QColor("#1c9477"));
    p.drawText(QRectF(width()-160,12,140,22),Qt::AlignRight,stale?"历史 / 等待有效数据":"最新窗口");
    const auto a=area();p.setPen(QColor("#e9eef4"));
    for(int i=0;i<=5;++i){double f=double(i)/5;p.drawLine(QPointF(a.left()+a.width()*f,a.top()),QPointF(a.left()+a.width()*f,a.bottom()));p.drawLine(QPointF(a.left(),a.bottom()-a.height()*f),QPointF(a.right(),a.bottom()-a.height()*f));}
    p.setPen(QColor("#61758b"));
    for(int i=0;i<=5;++i){double f=double(i)/5;p.drawText(QRectF(a.left()+a.width()*f-34,a.bottom()+7,68,18),Qt::AlignCenter,QString::number(xmin+(xmax-xmin)*f,'g',4));p.drawText(QRectF(4,a.bottom()-a.height()*f-9,54,18),Qt::AlignRight|Qt::AlignVCenter,QString::number(ymin+(ymax-ymin)*f,'g',4));}
    p.drawText(QRectF(a.left(),height()-24,a.width(),18),Qt::AlignCenter,xUnit);
    p.setPen(QColor("#8a99a9"));p.drawText(15,height()-10,sourceLabel);
    p.drawText(12,46,yUnit);
    auto visible=values?envelope(*values,start,step,xmin,xmax,size_t(std::max(1.,a.width())),offset):points;
    p.save();p.setClipRect(a);
    QPainterPath path;bool have=false;
    for(const auto& v:visible){const auto q=screen(v.x,v.y);if(!have||!v.connected||!v.prominent)path.moveTo(q);else path.lineTo(q);have=v.prominent;}
    p.setPen(QPen(color,1.4));p.drawPath(path);
    if(trend)for(const auto& v:visible){p.setPen(Qt::NoPen);p.setBrush(v.prominent?color:QColor("#99a6b5"));p.drawEllipse(screen(v.x,v.y),2.8,2.8);}
    bool firstMarker=true;
    for(const auto& v:markers){p.setPen(v.prominent?QColor("#d98520"):QColor("#98a6b4"));p.setBrush(v.prominent?QColor("#d98520"):QColor("#98a6b4"));const auto q=screen(v.x,v.y);p.drawEllipse(q,3.5,3.5);if(firstMarker){p.drawText(QPointF(std::clamp(q.x()+6,a.left()+4,a.right()-100),std::max(a.top()+17,q.y()-10)),QString::number(v.x,'f',2)+" Hz");firstMarker=false;}}
    if(a.contains(cursor)) {p.setPen(QPen(QColor("#91a6bd"),1,Qt::DashLine));p.drawLine(QPointF(cursor.x(),a.top()),QPointF(cursor.x(),a.bottom()));}
    p.restore();
    if(a.contains(cursor)){const double x=xmin+(cursor.x()-a.left())/a.width()*(xmax-xmin),y=ymax-(cursor.y()-a.top())/a.height()*(ymax-ymin);p.setPen(QColor("#61758b"));p.drawText(QRectF(a.left(),32,a.width(),20),Qt::AlignRight,QString("x %1   y %2").arg(x,0,'g',7).arg(y,0,'g',7));}
    if(visible.empty()){p.setPen(QColor("#9aa9b9"));p.drawText(a,Qt::AlignCenter,"等待连续有效数据");}
}
/**
  * @brief  处理滚轮缩放；默认缩放横轴，按 Ctrl 时缩放纵轴。
  * @param[in] e: Qt 滚轮事件，包含位置、滚动方向和修饰键。
  * @retval 无。
  */
void PlotWidget::wheelEvent(QWheelEvent* e){
    if(!area().contains(e->position()))return;
    automatic=false;double factor=e->angleDelta().y()>0?0.8:1.25;
    if(e->modifiers()&Qt::ControlModifier){double c=ymax-(e->position().y()-area().top())/area().height()*(ymax-ymin);ymin=c+(ymin-c)*factor;ymax=c+(ymax-c)*factor;}
    else{double c=xmin+(e->position().x()-area().left())/area().width()*(xmax-xmin);xmin=c+(xmin-c)*factor;xmax=c+(xmax-c)*factor;}
    if(xmax-xmin<1e-12 || ymax-ymin<1e-12)resetView();update();e->accept();
}
/**
  * @brief  在绘图区按下鼠标左键时开始平移操作。
  * @param[in] e: Qt 鼠标事件，包含按键和位置。
  * @retval 无。
  */
void PlotWidget::mousePressEvent(QMouseEvent* e){if(e->button()==Qt::LeftButton&&area().contains(e->position())){dragging=true;previous=e->position();automatic=false;}}
/**
  * @brief  更新光标读数，并在拖动期间平移坐标范围。
  * @param[in] e: Qt 鼠标移动事件，包含当前位置。
  * @retval 无。
  */
void PlotWidget::mouseMoveEvent(QMouseEvent* e){cursor=e->position();if(dragging){auto d=cursor-previous;double dx=d.x()/area().width()*(xmax-xmin),dy=d.y()/area().height()*(ymax-ymin);xmin-=dx;xmax-=dx;ymin+=dy;ymax+=dy;previous=cursor;}update();}
/**
  * @brief  鼠标释放时结束图表拖动。
  * @param[in] 未命名 QMouseEvent*: Qt 鼠标事件，本实现不读取事件内容。
  * @retval 无。
  */
void PlotWidget::mouseReleaseEvent(QMouseEvent*){dragging=false;}
/**
  * @brief  鼠标双击时恢复图表自动坐标范围。
  * @param[in] 未命名 QMouseEvent*: Qt 鼠标事件，本实现不读取事件内容。
  * @retval 无。
  */
void PlotWidget::mouseDoubleClickEvent(QMouseEvent*){resetView();}
