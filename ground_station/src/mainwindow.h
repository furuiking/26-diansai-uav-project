#ifndef MAINWINDOW_H
#define MAINWINDOW_H

#include <QHash>
#include <QLabel>
#include <QMainWindow>
#include <QPixmap>
#include <QString>
#include <QStringList>

class QPlainTextEdit;

class MapView : public QLabel
{
public:
    explicit MapView(QWidget *parent = nullptr);

    void setMapPixmap(const QPixmap &pixmap);

protected:
    void resizeEvent(QResizeEvent *event) override;

private:
    void updateScaledPixmap();

    QPixmap mapPixmap_;
};

class MainWindow : public QMainWindow
{
    Q_OBJECT

public:
    explicit MainWindow(QWidget *parent = nullptr);
    void setRosEnabled(bool enabled);

signals:
    void missionCommandRequested(const QString &command);

public slots:
    void receiveCarTopicMessage(const QString &message);
    void receiveUavTopicMessage(const QString &message);
    void receiveUavActionTopicMessage(const QString &message);
    void receiveDroneStateMessage(const QString &message);

private:
    QLabel *createPointBox(const QString &name, QWidget *parent);
    QWidget *createTopicPanel();
    QWidget *createPointPanel(const QString &title, const QStringList &points, QHash<QString, QLabel *> *boxes);
    QWidget *createActionPanel();
    QWidget *createMissionPanel();
    void setActivePoint(QHash<QString, QLabel *> &boxes, QString &currentPoint, const QString &point);
    QString extractPoint(const QString &message, const QStringList &allowedPoints) const;
    QString extractAction(const QString &message) const;
    void appendLog(const QString &source, const QString &message, const QString &point);
    void exportLog();
    QString pointStyle(bool active) const;
    QString actionStyle() const;

    MapView *mapView_ = nullptr;
    QPlainTextEdit *logView_ = nullptr;
    QLabel *carTopicStatus_ = nullptr;
    QLabel *uavTopicStatus_ = nullptr;
    QLabel *uavActionTopicStatus_ = nullptr;
    QLabel *droneStateStatus_ = nullptr;
    QLabel *uavActionLabel_ = nullptr;
    QWidget *missionPanel_ = nullptr;
    QHash<QString, QLabel *> carBoxes_;
    QHash<QString, QLabel *> uavBoxes_;
    QString currentCarPoint_;
    QString currentUavPoint_;
    QString currentUavAction_;
};

#endif
