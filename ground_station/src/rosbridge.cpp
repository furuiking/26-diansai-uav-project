#include "rosbridge.h"

namespace {
QString toQString(const std_msgs::msg::String::SharedPtr &message)
{
    return QString::fromUtf8(message->data.c_str());
}
}

RosBridge::RosBridge(QObject *parent)
    : QObject(parent),
      node_(std::make_shared<rclcpp::Node>("diansai26_ground_station"))
{
    const auto qos = rclcpp::QoS(rclcpp::KeepLast(10)).reliable().durability_volatile();
    missionPublisher_ = node_->create_publisher<StringMessage>("/car/state", qos);

    carSubscription_ = node_->create_subscription<StringMessage>(
        "/car_info", qos, [this](const StringMessage::SharedPtr message) {
            emit carMessage(toQString(message));
        });
    uavSubscription_ = node_->create_subscription<StringMessage>(
        "/uav_info", qos, [this](const StringMessage::SharedPtr message) {
            emit uavMessage(toQString(message));
        });
    actionSubscription_ = node_->create_subscription<StringMessage>(
        "/uav_action", qos, [this](const StringMessage::SharedPtr message) {
            emit uavActionMessage(toQString(message));
        });
    stateSubscription_ = node_->create_subscription<StringMessage>(
        "/Drone/state", qos, [this](const StringMessage::SharedPtr message) {
            emit droneStateMessage(toQString(message));
        });
}

std::shared_ptr<rclcpp::Node> RosBridge::node() const
{
    return node_;
}

void RosBridge::publishMissionCommand(const QString &command)
{
    if (command != "Set off for Task One" && command != "Set off for Task Two") {
        RCLCPP_WARN(node_->get_logger(), "Ignored unsupported mission command");
        return;
    }

    StringMessage message;
    message.data = command.toStdString();
    missionPublisher_->publish(message);
    RCLCPP_INFO(node_->get_logger(), "Published mission command: %s", message.data.c_str());
}
