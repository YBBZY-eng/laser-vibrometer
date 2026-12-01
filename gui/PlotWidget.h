#pragma once
#include "PlotData.h"
#include <QWidget>
#include <QColor>
#include <memory>

/**
  * @brief  用于位移、幅度谱及主频趋势的交互式图表控件。
  * @note   仅在 Qt 界面线程调用；显示降采样不改变原始 FFT 数据。
  */
class PlotWidget:public QWidget {
    Q_OBJECT
public:
    /**
      * @brief  构造支持缩放、平移和光标读数的图表控件。
      * @param[in] title: 图表标题。
      * @param[in] xUnit: 横轴单位标签。
      * @param[in] yUnit: 纵轴单位标签。
      * @param[in] color: 曲线颜色。
      * @param[in] parent: 父控件，可为空。
      * @retval 无（构造函数）。
      */
    explicit PlotWidget(QString title,QString xUnit,QString yUnit,QColor color,QWidget* parent=nullptr);
    /**
      * @brief  设置等间隔数据序列，并按需自动缩放坐标轴。
      * @param[in] values: 非空且至少包含一个点的只读数据共享指针。
      * @param[in] start: 首点横轴坐标。
      * @param[in] step: 采样点横轴间隔，须大于 0。
      * @param[in] offset: 从纵轴数值减去的显示偏移量，默认 0。
      * @retval 无。
      */
    void setSeries(std::shared_ptr<const std::vector<double>> values,double start,double step,double offset=0);
    /**
      * @brief  设置带断线信息的趋势点和默认横轴范围。
      * @param[in] points: 趋势显示点列表。
      * @param[in] xmin: 默认横轴下限。
      * @param[in] xmax: 默认横轴上限。
      * @retval 无。
      */
    void setTrend(std::vector<DisplayPoint> points,double xmin,double xmax);
    /**
      * @brief  设置谱峰等辅助标记并请求重绘。
      * @param[in] points: 标记点列表，包含数据坐标和突出标志。
      * @retval 无。
      */
    void setMarkers(std::vector<DisplayPoint> points);
    /**
      * @brief  切换图表实时或历史数据标记。
      * @param[in] stale: true 表示历史数据，false 表示当前有效数据。
      * @retval 无。
      */
    void setStale(bool stale);
    /**
      * @brief  设置图表的数据来源标签并请求重绘。
      * @param[in] label: 真实设备、回放或模拟数据等来源说明。
      * @retval 无。
      */
    void setSourceLabel(QString label){sourceLabel=std::move(label);update();}
    /**
      * @brief  清空曲线和标记，并恢复初始坐标范围与历史数据状态。
      * @param  无。
      * @retval 无。
      */
    void clear();
    /**
      * @brief  恢复自动坐标范围并重新绘制图表。
      * @param  无。
      * @retval 无。
      */
    void resetView();
    /**
      * @brief  设置自动视图使用的默认横轴范围。
      * @param[in] minimum: 横轴下限。
      * @param[in] maximum: 横轴上限，须大于下限。
      * @retval 无。
      */
    void setDefaultX(double minimum,double maximum);
    /**
      * @brief  查询图表是否正在显示历史或待更新数据。
      * @param  无。
      * @retval true：历史数据；false：当前有效数据。
      */
    bool isStale() const { return stale; }
    /**
      * @brief  读取当前可见数据坐标范围。
      * @param  无。
      * @retval QRectF：左上角为 xmin、ymin，宽高为坐标轴跨度。
      */
    QRectF viewBounds() const {return {xmin,ymin,xmax-xmin,ymax-ymin};}
protected:
    /**
      * @brief  绘制图表背景、坐标轴、曲线、标记和光标读数。
      * @param[in] 未命名 QPaintEvent*: Qt 传入的绘制事件，本实现无需读取事件内容。
      * @retval 无。
      * @note   由 Qt 事件循环调用。
      */
    void paintEvent(QPaintEvent*) override;
    /**
      * @brief  处理滚轮缩放；默认缩放横轴，按 Ctrl 时缩放纵轴。
      * @param[in] 未命名 QWheelEvent*: Qt 滚轮事件，包含位置、滚动方向和修饰键。
      * @retval 无。
      */
    void wheelEvent(QWheelEvent*) override;
    /**
      * @brief  在绘图区按下鼠标左键时开始平移操作。
      * @param[in] 未命名 QMouseEvent*: Qt 鼠标事件，包含按键和位置。
      * @retval 无。
      */
    void mousePressEvent(QMouseEvent*) override;
    /**
      * @brief  更新光标读数，并在拖动期间平移坐标范围。
      * @param[in] 未命名 QMouseEvent*: Qt 鼠标移动事件，包含当前位置。
      * @retval 无。
      */
    void mouseMoveEvent(QMouseEvent*) override;
    /**
      * @brief  鼠标释放时结束图表拖动。
      * @param[in] 未命名 QMouseEvent*: Qt 鼠标事件，本实现不读取事件内容。
      * @retval 无。
      */
    void mouseReleaseEvent(QMouseEvent*) override;
    /**
      * @brief  鼠标双击时恢复图表自动坐标范围。
      * @param[in] 未命名 QMouseEvent*: Qt 鼠标事件，本实现不读取事件内容。
      * @retval 无。
      */
    void mouseDoubleClickEvent(QMouseEvent*) override;
private:
    QString title;       /*!< 图表标题。 */
    QString xUnit;       /*!< 横轴单位或含单位的标签。 */
    QString yUnit;       /*!< 纵轴单位标签。 */
    QString sourceLabel; /*!< 数据来源说明。 */
    QColor color; /*!< 曲线和突出趋势点的主颜色。 */
    std::shared_ptr<const std::vector<double>> values; /*!< 等间隔只读数据；趋势模式下为空。 */
    std::vector<DisplayPoint> points;  /*!< 非等间隔趋势显示点。 */
    std::vector<DisplayPoint> markers; /*!< 谱峰等辅助标记点。 */
    double start=0;      /*!< 等间隔序列首点横轴坐标。 */
    double step=1;       /*!< 相邻采样点的横轴间隔。 */
    double offset=0;     /*!< 显示时减去的纵轴偏移量，与 values 单位一致。 */
    double xmin=0;       /*!< 当前可视横轴下限。 */
    double xmax=1;       /*!< 当前可视横轴上限。 */
    double ymin=-1;      /*!< 当前可视纵轴下限。 */
    double ymax=1;       /*!< 当前可视纵轴上限。 */
    double defaultMin=0; /*!< 自动缩放的默认横轴下限。 */
    double defaultMax=1; /*!< 自动缩放的默认横轴上限。 */
    bool automatic=true; /*!< true 时数据更新会自动调整坐标范围。 */
    bool stale=true;     /*!< true 表示显示历史数据或等待更新。 */
    bool dragging=false; /*!< 鼠标左键平移操作进行中的标志。 */
    bool trend=false;    /*!< true 使用趋势点；false 使用等间隔序列。 */
    QPointF cursor;   /*!< 当前鼠标位置，控件逻辑像素坐标。 */
    QPointF previous; /*!< 上次拖动位置，用于计算平移量。 */
    /**
      * @brief  计算扣除标题、坐标轴和边距后的绘图区域。
      * @param  无。
      * @retval 控件坐标系中的绘图矩形，单位为逻辑像素。
      */
    QRectF area() const;
    /**
      * @brief  将数据坐标转换为控件中的绘图坐标。
      * @param[in] x: 数据横轴坐标。
      * @param[in] y: 数据纵轴坐标。
      * @retval 控件坐标系中的二维点，单位为逻辑像素。
      */
    QPointF screen(double x,double y) const;
    /**
      * @brief  根据默认横轴范围和可见数据自动计算纵轴范围。
      * @param  无。
      * @retval 无。
      * @note   纵轴保留边距；无有效数据时使用 -1～1。
      */
    void autoscale();
};
