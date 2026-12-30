#include "InterruptibleIo.h"
#pragma once
#include <QObject>
#include <QImage>
#include <QString>
#include <atomic>
#include <thread>
#include <mutex>
#include <condition_variable>
#include <vector>
#include <utility>
class SdiRelay : public QObject {
 Q_OBJECT
public:
 explicit SdiRelay(QObject* parent=nullptr):QObject(parent){}
 ~SdiRelay() override { stop(); }
 bool start(unsigned source, unsigned target, uint32_t width, uint32_t height, QString* error);
 void submit(const QImage& image);
 void stop();
signals:
 void statusText(QString text);
private:
 void run();
 uint32_t read(uint32_t offset) const;
 void write(uint32_t offset,uint32_t value);
 void closeSession();
 std::atomic_bool active_{false}, quit_{false};
 std::thread thread_;
 InterruptibleIo io_;
 std::mutex mutex_;
 std::condition_variable changed_;
 QImage pending_;
 int user_=-1,h2c_=-1;
 volatile uint32_t* bar_=nullptr;
 uint32_t base_=0,ping_=0,pong_=0,gpio_=0,bytes_=0,width_=0,height_=0;
 bool configured_=false;
 std::vector<std::pair<uint32_t,uint32_t>> saved_;
};
