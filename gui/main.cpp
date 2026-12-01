#include "MainWindow.h"
#include <QApplication>
#include <QFont>
#include <QDir>
#include <QFileInfo>
#include <QStandardPaths>
#include <QMessageBox>
/**
  * @brief  初始化 Qt 应用及用户数据目录，并启动测振图形界面。
  * @param[in] argc: 命令行参数数量。
  * @param[in] argv: 命令行参数数组，支持 --demo 和 --replay。
  * @retval 正常时返回 Qt 事件循环退出码；用户数据目录初始化失败返回 1。
  */
int main(int argc,char** argv){
    QApplication app(argc,argv);app.setApplicationName("LidarQt");app.setOrganizationName("LidarStudio");
    app.setFont(QFont("Microsoft YaHei UI",9));
    const auto args=app.arguments();
    const int replay=args.indexOf("--replay");
    const QString replayPath=replay>=0&&replay+1<args.size()?QFileInfo(args[replay+1]).absoluteFilePath():QString{};
    // 安装在 Program Files 时，SDK 的相对路径日志也必须写入用户目录。
    const auto dataDir=QStandardPaths::writableLocation(QStandardPaths::AppLocalDataLocation);
    if(!QDir().mkpath(dataDir)||!QDir::setCurrent(dataDir)){
        QMessageBox::critical(nullptr,"启动失败","无法创建用户数据目录："+dataDir);return 1;
    }
    MainWindow window;window.show();
    if(args.contains("--demo"))window.startDemo();
    if(!replayPath.isEmpty())window.replayFile(replayPath);
    return app.exec();
}
