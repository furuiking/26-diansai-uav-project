#include "mainwindow.h"

#include <QApplication>

#ifdef DIANSAI_WITH_ROS
#include "rosbridge.h"

#include <QTimer>
#include <rclcpp/rclcpp.hpp>
#endif

int main(int argc, char *argv[])
{
#ifdef DIANSAI_WITH_ROS
    rclcpp::init(argc, argv);
#endif
    QApplication app(argc, argv);
    QApplication::setApplicationName("26电赛");

    MainWindow window;
#ifdef DIANSAI_WITH_ROS
    auto bridge = new RosBridge(&window);
    QObject::connect(bridge, &RosBridge::carMessage, &window, &MainWindow::receiveCarTopicMessage);
    QObject::connect(bridge, &RosBridge::uavMessage, &window, &MainWindow::receiveUavTopicMessage);
    QObject::connect(bridge, &RosBridge::uavActionMessage, &window, &MainWindow::receiveUavActionTopicMessage);
    QObject::connect(bridge, &RosBridge::droneStateMessage, &window, &MainWindow::receiveDroneStateMessage);
    QObject::connect(&window, &MainWindow::missionCommandRequested, bridge, &RosBridge::publishMissionCommand);

    auto spinTimer = new QTimer(&window);
    QObject::connect(spinTimer, &QTimer::timeout, &window, [node = bridge->node()] {
        rclcpp::spin_some(node);
    });
    spinTimer->start(20);
    QObject::connect(&app, &QCoreApplication::aboutToQuit, [] {
        if (rclcpp::ok()) {
            rclcpp::shutdown();
        }
    });
    window.setRosEnabled(true);
#else
    window.setRosEnabled(false);
#endif
    window.resize(1200, 720);
    window.show();

    return app.exec();
}
