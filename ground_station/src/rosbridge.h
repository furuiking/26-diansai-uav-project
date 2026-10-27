#ifndef ROSBRIDGE_H
#define ROSBRIDGE_H

#include <QObject>
#include <QString>

#include <memory>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/string.hpp>

class RosBridge : public QObject
{
    Q_OBJECT

public:
    explicit RosBridge(QObject *parent = nullptr);
    std::shared_ptr<rclcpp::Node> node() const;

public slots:
    void publishMissionCommand(const QString &command);

signals:
    void carMessage(const QString &message);
    void uavMessage(const QString &message);
    void uavActionMessage(const QString &message);
    void droneStateMessage(const QString &message);

private:
    using StringMessage = std_msgs::msg::String;

    std::shared_ptr<rclcpp::Node> node_;
    rclcpp::Publisher<StringMessage>::SharedPtr missionPublisher_;
    rclcpp::Subscription<StringMessage>::SharedPtr carSubscription_;
    rclcpp::Subscription<StringMessage>::SharedPtr uavSubscription_;
    rclcpp::Subscription<StringMessage>::SharedPtr actionSubscription_;
    rclcpp::Subscription<StringMessage>::SharedPtr stateSubscription_;
};

#endif
