#include "mainwindow.h"

#include <QAction>
#include <QDateTime>
#include <QFileDialog>
#include <QFrame>
#include <QGridLayout>
#include <QGroupBox>
#include <QHBoxLayout>
#include <QJsonDocument>
#include <QJsonObject>
#include <QMenuBar>
#include <QMessageBox>
#include <QSaveFile>
#include <QStatusBar>
#include <QPlainTextEdit>
#include <QPushButton>
#include <QResizeEvent>
#include <QSizePolicy>
#include <QVBoxLayout>

namespace {
const QString kCarTopicName = "/car_info";
const QString kUavTopicName = "/uav_info";
const QString kUavActionTopicName = "/uav_action";
const QString kDroneStateTopicName = "/Drone/state";
const QStringList kCarPoints = {"A", "B", "C", "D"};
const QStringList kUavPoints = {"A", "B", "C", "D", "H"};
const QStringList kPointKeys = {"point", "position", "location", "site", "target"};
const QStringList kUavActions = {"伴飞", "抛投", "降落", "起飞"};
}

MapView::MapView(QWidget *parent)
    : QLabel(parent)
{
    setAlignment(Qt::AlignCenter);
    setMinimumWidth(260);
    setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Expanding);
    setStyleSheet("QLabel { background: #f7f7f4; border: 1px solid #c8c8c8; }");
}

void MapView::setMapPixmap(const QPixmap &pixmap)
{
    mapPixmap_ = pixmap;
    updateScaledPixmap();
}

void MapView::resizeEvent(QResizeEvent *event)
{
    QLabel::resizeEvent(event);
    updateScaledPixmap();
}

void MapView::updateScaledPixmap()
{
    if (mapPixmap_.isNull() || width() <= 0 || height() <= 0) {
        return;
    }

    setPixmap(mapPixmap_.scaled(size(), Qt::KeepAspectRatio, Qt::SmoothTransformation));
}

MainWindow::MainWindow(QWidget *parent)
    : QMainWindow(parent)
{
    setWindowTitle("26电赛地面站");

    auto *central = new QWidget(this);
    auto *rootLayout = new QHBoxLayout(central);
    rootLayout->setContentsMargins(14, 14, 14, 14);
    rootLayout->setSpacing(14);

    mapView_ = new MapView(central);
    const QPixmap mapPixmap(":/assets/field_map.png");
    if (mapPixmap.isNull()) {
        mapView_->setText("地图加载失败");
    } else {
        mapView_->setMapPixmap(mapPixmap);
    }

    auto *rightPanel = new QWidget(central);
    auto *rightLayout = new QVBoxLayout(rightPanel);
    rightLayout->setContentsMargins(0, 0, 0, 0);
    rightLayout->setSpacing(12);

    rightLayout->addWidget(createTopicPanel());
    rightLayout->addWidget(createPointPanel("小车", kCarPoints, &carBoxes_));
    rightLayout->addWidget(createPointPanel("无人机", kUavPoints, &uavBoxes_));
    rightLayout->addWidget(createActionPanel());
    missionPanel_ = createMissionPanel();
    rightLayout->addWidget(missionPanel_);

    logView_ = new QPlainTextEdit(rightPanel);
    logView_->setReadOnly(true);
    logView_->setMaximumBlockCount(200);
    logView_->setPlaceholderText("消息日志");
    logView_->setMinimumHeight(150);
    logView_->setStyleSheet(
        "QPlainTextEdit { background: #111; color: #d7f7d7; border: 1px solid #3a3a3a;"
        " font-family: monospace; font-size: 13px; padding: 6px; }"
    );
    rightLayout->addWidget(logView_, 1);

    auto *exportAction = menuBar()->addMenu("文件")->addAction("导出最近日志…");
    exportAction->setEnabled(false);
    connect(logView_, &QPlainTextEdit::textChanged, this, [this, exportAction] {
        exportAction->setEnabled(!logView_->document()->isEmpty());
    });
    connect(exportAction, &QAction::triggered, this, &MainWindow::exportLog);

    rootLayout->addWidget(mapView_, 1);
    rootLayout->addWidget(rightPanel, 2);

    setCentralWidget(central);
}

void MainWindow::setRosEnabled(bool enabled)
{
    if (missionPanel_) {
        missionPanel_->setEnabled(enabled);
        missionPanel_->setToolTip(enabled ? QString() : "未启用 ROS 2：请使用 CMake/colcon 构建完整版");
    }
}

QWidget *MainWindow::createTopicPanel()
{
    auto *group = new QGroupBox("话题", this);
    auto *layout = new QGridLayout(group);
    layout->setContentsMargins(14, 18, 14, 14);
    layout->setHorizontalSpacing(12);
    layout->setVerticalSpacing(10);

    auto *carName = new QLabel("小车", group);
    auto *uavName = new QLabel("无人机", group);
    auto *uavActionName = new QLabel("无人机动作", group);
    auto *droneStateName = new QLabel("飞行状态", group);
    auto *carTopic = new QLabel(kCarTopicName, group);
    auto *uavTopic = new QLabel(kUavTopicName, group);
    auto *uavActionTopic = new QLabel(kUavActionTopicName, group);
    auto *droneStateTopic = new QLabel(kDroneStateTopicName, group);
    carTopicStatus_ = new QLabel("等待消息", group);
    uavTopicStatus_ = new QLabel("等待消息", group);
    uavActionTopicStatus_ = new QLabel("等待消息", group);
    droneStateStatus_ = new QLabel("等待消息", group);

    const QString textStyle = "QLabel { color: #222; font-size: 15px; }";
    const QString topicStyle = "QLabel { color: #005a9c; font-size: 15px; font-family: monospace; }";
    const QString statusStyle = "QLabel { color: #555; font-size: 15px; }";
    carName->setStyleSheet(textStyle);
    uavName->setStyleSheet(textStyle);
    uavActionName->setStyleSheet(textStyle);
    droneStateName->setStyleSheet(textStyle);
    carTopic->setStyleSheet(topicStyle);
    uavTopic->setStyleSheet(topicStyle);
    uavActionTopic->setStyleSheet(topicStyle);
    droneStateTopic->setStyleSheet(topicStyle);
    carTopicStatus_->setStyleSheet(statusStyle);
    uavTopicStatus_->setStyleSheet(statusStyle);
    uavActionTopicStatus_->setStyleSheet(statusStyle);
    droneStateStatus_->setStyleSheet(statusStyle);

    layout->addWidget(carName, 0, 0);
    layout->addWidget(carTopic, 0, 1);
    layout->addWidget(carTopicStatus_, 0, 2);
    layout->addWidget(uavName, 1, 0);
    layout->addWidget(uavTopic, 1, 1);
    layout->addWidget(uavTopicStatus_, 1, 2);
    layout->addWidget(uavActionName, 2, 0);
    layout->addWidget(uavActionTopic, 2, 1);
    layout->addWidget(uavActionTopicStatus_, 2, 2);
    layout->addWidget(droneStateName, 3, 0);
    layout->addWidget(droneStateTopic, 3, 1);
    layout->addWidget(droneStateStatus_, 3, 2);
    layout->setColumnStretch(1, 1);

    return group;
}

QWidget *MainWindow::createMissionPanel()
{
    auto *group = new QGroupBox("任务控制", this);
    auto *layout = new QHBoxLayout(group);
    layout->setContentsMargins(14, 18, 14, 14);
    layout->setSpacing(12);

    auto *taskOne = new QPushButton("Task One\n航线·伴飞·抛投", group);
    auto *taskTwo = new QPushButton("Task Two\n降落平台", group);
    taskOne->setMinimumHeight(62);
    taskTwo->setMinimumHeight(62);
    taskOne->setToolTip("无人机单机联调入口；正式比赛流程优先使用 F407 任务按键");
    taskTwo->setToolTip("无人机单机联调入口；正式比赛流程优先使用 F407 任务按键");

    const auto requestMission = [this](const QString &label, const QString &command) {
        const auto answer = QMessageBox::question(
            this,
            "确认启动任务",
            QString("即将下发 %1。\n\n请确认桨叶区域已清空、PX4 无故障且可随时手动接管。").arg(label),
            QMessageBox::Yes | QMessageBox::No,
            QMessageBox::No
        );
        if (answer == QMessageBox::Yes) {
            emit missionCommandRequested(command);
            appendLog("指令", command, "已下发");
        }
    };

    connect(taskOne, &QPushButton::clicked, this, [requestMission] {
        requestMission("Task One", "Set off for Task One");
    });
    connect(taskTwo, &QPushButton::clicked, this, [requestMission] {
        requestMission("Task Two", "Set off for Task Two");
    });

    layout->addWidget(taskOne);
    layout->addWidget(taskTwo);
    return group;
}

QWidget *MainWindow::createActionPanel()
{
    auto *group = new QGroupBox("无人机动作", this);
    auto *layout = new QVBoxLayout(group);
    layout->setContentsMargins(14, 18, 14, 14);
    layout->setSpacing(10);

    uavActionLabel_ = new QLabel("等待动作", group);
    uavActionLabel_->setAlignment(Qt::AlignCenter);
    uavActionLabel_->setMinimumHeight(86);
    uavActionLabel_->setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Preferred);
    uavActionLabel_->setStyleSheet(actionStyle());

    auto *hint = new QLabel("支持动作：伴飞 / 抛投 / 降落 / 起飞", group);
    hint->setAlignment(Qt::AlignCenter);
    hint->setStyleSheet("QLabel { color: #555; font-size: 14px; }");

    layout->addWidget(uavActionLabel_);
    layout->addWidget(hint);

    return group;
}

QWidget *MainWindow::createPointPanel(const QString &title, const QStringList &points, QHash<QString, QLabel *> *boxes)
{
    auto *group = new QGroupBox(title, this);
    auto *layout = new QGridLayout(group);
    layout->setContentsMargins(14, 18, 14, 14);
    layout->setSpacing(12);

    for (int i = 0; i < points.size(); ++i) {
        QLabel *box = createPointBox(points.at(i), group);
        boxes->insert(points.at(i), box);
        layout->addWidget(box, i / 4, i % 4);
    }

    return group;
}

QLabel *MainWindow::createPointBox(const QString &name, QWidget *parent)
{
    auto *box = new QLabel(name, parent);
    box->setAlignment(Qt::AlignCenter);
    box->setMinimumSize(110, 74);
    box->setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Preferred);
    box->setStyleSheet(pointStyle(false));
    return box;
}

void MainWindow::receiveCarTopicMessage(const QString &message)
{
    const QString point = extractPoint(message, kCarPoints);
    if (point.isEmpty()) {
        appendLog("小车", message, "无效点位");
        return;
    }

    setActivePoint(carBoxes_, currentCarPoint_, point);
    carTopicStatus_->setText(QString("最新：%1").arg(point));
    appendLog("小车", message, point);
}

void MainWindow::receiveUavTopicMessage(const QString &message)
{
    const QString point = extractPoint(message, kUavPoints);
    if (point.isEmpty()) {
        appendLog("无人机", message, "无效点位");
        return;
    }

    setActivePoint(uavBoxes_, currentUavPoint_, point);
    uavTopicStatus_->setText(QString("最新：%1").arg(point));
    appendLog("无人机", message, point);
}

void MainWindow::receiveUavActionTopicMessage(const QString &message)
{
    const QString action = extractAction(message);
    if (action.isEmpty()) {
        appendLog("无人机动作", message, "无效动作");
        return;
    }

    currentUavAction_ = action;
    uavActionLabel_->setText(action);
    uavActionTopicStatus_->setText(QString("最新：%1").arg(action));
    appendLog("无人机动作", message, action);
}

void MainWindow::receiveDroneStateMessage(const QString &message)
{
    droneStateStatus_->setText(message);
    appendLog("飞行状态", message, message);
}

void MainWindow::setActivePoint(QHash<QString, QLabel *> &boxes, QString &currentPoint, const QString &point)
{
    if (currentPoint == point) {
        return;
    }

    if (!currentPoint.isEmpty() && boxes.contains(currentPoint)) {
        boxes.value(currentPoint)->setStyleSheet(pointStyle(false));
    }

    currentPoint = point;

    if (boxes.contains(point)) {
        boxes.value(point)->setStyleSheet(pointStyle(true));
    }
}

QString MainWindow::extractPoint(const QString &message, const QStringList &allowedPoints) const
{
    const QString text = message.trimmed();
    if (text.size() == 1) {
        const QString point = text.toUpper();
        return allowedPoints.contains(point) ? point : QString();
    }

    const QJsonDocument doc = QJsonDocument::fromJson(text.toUtf8());
    if (doc.isObject()) {
        const QJsonObject object = doc.object();
        for (const QString &key : kPointKeys) {
            const QString value = object.value(key).toString().trimmed().toUpper();
            if (allowedPoints.contains(value)) {
                return value;
            }
        }
    }

    return {};
}

QString MainWindow::extractAction(const QString &message) const
{
    QJsonParseError error;
    const QJsonDocument doc = QJsonDocument::fromJson(message.toUtf8(), &error);
    if (error.error == QJsonParseError::NoError && doc.isObject()) {
        const QJsonObject object = doc.object();
        const QStringList keys = {"action", "status", "state", "mode"};
        for (const QString &key : keys) {
            const QString value = object.value(key).toString().trimmed();
            if (kUavActions.contains(value)) {
                return value;
            }
        }
    }

    for (const QString &action : kUavActions) {
        if (message.contains(action)) {
            return action;
        }
    }

    return {};
}

void MainWindow::appendLog(const QString &source, const QString &message, const QString &point)
{
    const QString time = QDateTime::currentDateTime().toString("HH:mm:ss");
    logView_->appendPlainText(QString("[%1] %2 -> %3 | %4").arg(time, source, point, message));
}

void MainWindow::exportLog()
{
    // 在打开对话框前固定快照，避免选文件期间新消息挤掉要保存的日志。
    const QByteArray snapshot = logView_->toPlainText().toUtf8() + '\n';
    const QString name = QDateTime::currentDateTime().toString("'ground-station-'yyyyMMdd-HHmmss'.txt'");
    const QString path = QFileDialog::getSaveFileName(
        this, "导出最近日志", name, "文本文件 (*.txt);;所有文件 (*)");
    if (path.isEmpty()) {
        return;
    }

    QSaveFile file(path);
    if (!file.open(QIODevice::WriteOnly) || file.write(snapshot) != snapshot.size() || !file.commit()) {
        QMessageBox::warning(this, "日志导出失败", file.errorString());
        return;
    }
    statusBar()->showMessage(QString("日志已保存至 %1").arg(path), 5000);
}

QString MainWindow::pointStyle(bool active) const
{
    const QString background = active ? "#d9202f" : "#050505";
    return QString(
        "QLabel {"
        " background: %1;"
        " color: #ffffff;"
        " border: 1px solid #2d2d2d;"
        " border-radius: 6px;"
        " font-size: 30px;"
        " font-weight: 700;"
        "}"
    ).arg(background);
}

QString MainWindow::actionStyle() const
{
    return QString(
        "QLabel {"
        " background: #050505;"
        " color: #ffffff;"
        " border: 1px solid #2d2d2d;"
        " border-radius: 6px;"
        " font-size: 32px;"
        " font-weight: 700;"
        "}"
    );
}
