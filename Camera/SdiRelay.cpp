#include "SdiHardwareLock.h"
#include "SdiRelay.h"
#include "FpgaProfile.h"
#include "SdiPixelPacking.h"
#include <QDebug>
#include <QByteArray>
#include <fcntl.h>
#include <unistd.h>
#include <sys/mman.h>
#include <chrono>
#include <cstring>
#include <stdexcept>
#include <cerrno>
namespace {
void barrier() {
#if defined(__aarch64__)
 asm volatile("dmb sy" ::: "memory");
#else
 __sync_synchronize();
#endif
}
}
uint32_t SdiRelay::read(uint32_t o) const { barrier(); const uint32_t v=bar_[o/4]; barrier(); return v; }
void SdiRelay::write(uint32_t o,uint32_t v) { barrier(); bar_[o/4]=v; barrier(); }
bool SdiRelay::start(unsigned source,unsigned target,uint32_t width,uint32_t height,QString* error) {
 stop();
 std::lock_guard<std::recursive_mutex> guard(sdiHardwareMutex());
 try {
  if(fpgaLegacyMode() || source<1 || source>2 || target<1 || target>2)
   throw std::runtime_error("SDI relay requires the new FPGA profile and channels 1 or 2.");
  const uint64_t size=uint64_t(width)*height*2u;
  if(!width || (width&1) || !height || width>4096 || height>4096 || size>0x01000000u || size%1024)
   throw std::runtime_error("YUYV frame must fit in 16 MiB and have a whole KB size.");
  base_=target*0x10000u; ping_=target*0x10000000u+0x08000000u; pong_=ping_+0x01000000u;
  gpio_=1u<<(2+target*2);bytes_=uint32_t(size);width_=width;height_=height;
  user_=::open("/dev/xdma0_user",O_RDWR|O_SYNC|O_CLOEXEC);
  if(user_<0) throw std::runtime_error("open xdma0_user failed");
  void* m=::mmap(nullptr,0x100000,PROT_READ|PROT_WRITE,MAP_SHARED,user_,0);
  if(m==MAP_FAILED) throw std::runtime_error("mmap user BAR failed");
  bar_=static_cast<volatile uint32_t*>(m);
  const uint32_t state=read(0x60000);
  if(state==0xffffffffu || (state & (gpio_ | (1u<<(11+target)))))
   throw std::runtime_error("Output is already enabled; stop its owner before relay.");
  if(source!=target && (state & (1u<<(1+target*2))))
   throw std::runtime_error("Target channel input is active; its shared format cannot be changed.");
  const uint32_t format=(height<<16)|width, param=(8u<<16)|3u;
  if(source==target && (read(base_+0x34)!=format || read(base_+0x38)!=param))
   throw std::runtime_error("Same-channel relay requires capture RGB888, bits=8, taps=3, matching dimensions.");
  h2c_=::open("/dev/xdma0_h2c_0",O_WRONLY|O_CLOEXEC);
  if(h2c_<0) throw std::runtime_error("open H2C failed");
  std::vector<std::pair<uint32_t,uint32_t>> plan={{0x10,ping_},{0x14,ping_+bytes_},{0x18,pong_},{0x1c,pong_+bytes_},{0x2c,bytes_/1024}};
  if(source!=target) { plan.push_back({0x34,format});plan.push_back({0x38,param}); }
  for(const auto& r:plan) saved_.push_back({base_+r.first,read(base_+r.first)});
  configured_=true;
  for(const auto& r:plan) write(base_+r.first,r.second);
  write(base_+0x20,0);write(base_+0x24,0);
  quit_=false;active_=true;
  thread_=std::thread([this]{run();});
  qInfo().noquote()<<QString("[SDI-RELAY] SDI%1 -> SDI%2 YUYV %3x%4 bytes=%5 base=0x%6 ping=0x%7 pong=0x%8")
    .arg(source).arg(target).arg(width).arg(height).arg(bytes_).arg(base_,0,16).arg(ping_,0,16).arg(pong_,0,16);
  return true;
 } catch(const std::exception& e) { if(error)*error=QString::fromUtf8(e.what());closeSession();return false; }
}
void SdiRelay::submit(const QImage& image) {
 if(!active_ || image.isNull())return;
 std::lock_guard<std::mutex> guard(mutex_);
 pending_=image; // bounded latest-frame queue; QImage keeps the captured frame alive
 changed_.notify_one();
}
void SdiRelay::run() {
 InterruptibleIo::Guard ioGuard(io_);
 using Clock=std::chrono::steady_clock;
 uint64_t sent=0;int slot=0;bool enabled=false;
 try {
  while(!quit_) {
   QImage image;
   { std::unique_lock<std::mutex> guard(mutex_);changed_.wait(guard,[this]{return quit_ || !pending_.isNull();});
    if(quit_)break;
    image=pending_;pending_=QImage(); }
   const uint32_t done=base_+(slot?0x24:0x20);
   const auto deadline=Clock::now()+std::chrono::seconds(2);
   while(read(done)!=0 && !quit_) {
    if(Clock::now()>deadline)throw std::runtime_error("FPGA DONE did not clear; buffer was not overwritten.");
    std::this_thread::sleep_for(std::chrono::milliseconds(1));
   }
   if(quit_)break;
   write(0x50008,1u<<(base_/0x10000u));
   image=image.scaled(int(width_),int(height_),Qt::IgnoreAspectRatio,Qt::FastTransformation).convertToFormat(QImage::Format_RGB888);
   if(image.isNull())throw std::runtime_error("Could not allocate RGB output frame.");
   const QByteArray bytes=packSdiYuyv(image);
   if(bytes.size()!=int(bytes_))throw std::runtime_error("YUYV byte count did not match DMA configuration.");
   size_t offset=0;const uint32_t address=slot?pong_:ping_;
   while(offset<size_t(bytes.size()) && !quit_) {
    const ssize_t n=::pwrite(h2c_,bytes.constData()+offset,size_t(bytes.size())-offset,address+offset);
    if(n<0 && errno==EINTR)continue;
    if(n<=0)throw std::runtime_error("H2C did not write a complete YUYV frame.");
    offset+=size_t(n);
   }
   if(quit_)break;
   if(!enabled) {
    size_t copied=0;while(copied<size_t(bytes.size())&&!quit_){ssize_t n=::pwrite(h2c_,bytes.constData()+copied,bytes.size()-copied,pong_+copied);if(n<0&&errno==EINTR)continue;if(n<=0)throw std::runtime_error("Second startup buffer DMA failed");copied+=size_t(n);}
    if(quit_)break;
    write(base_+0x20,1);write(base_+0x24,1);
    std::lock_guard<std::recursive_mutex> guard(sdiHardwareMutex());
    write(0x60000,read(0x60000)|gpio_);write(base_+0x2c,bytes_/1024);enabled=true;
    emit statusText(QString("[SDI-RELAY] both startup frames filled; output enabled GPIO=0x%1").arg(read(0x60000),0,16));
   } else write(done,1);
   ++sent;
   // Both startup slots were submitted; ping is consumed first.
   if(sent==1)slot=0;else slot^=1;
   if(sent==1 || sent%120==0)emit statusText(QString("[SDI-RELAY] submitted=%1 YUYV bytes=%2").arg(sent).arg(bytes_));
  }
 } catch(const std::exception& e) { emit statusText(QString("[SDI-RELAY] ERROR: %1").arg(QString::fromUtf8(e.what()))); }
 active_=false;
 closeSession();
 emit statusText(QString("[SDI-RELAY] stopped, submitted=%1").arg(sent));
}
void SdiRelay::stop() {
 quit_=true;active_=false;changed_.notify_all();io_.interrupt();
 if(thread_.joinable())thread_.join();
 {std::lock_guard<std::mutex> guard(mutex_);pending_=QImage();}
 closeSession();
}
void SdiRelay::closeSession() {
 std::lock_guard<std::recursive_mutex> guard(sdiHardwareMutex());
 if(bar_) {
  if(configured_) {
   write(0x60000,read(0x60000)&~gpio_);
   write(base_+0x20,0);write(base_+0x24,0);
   write(0x50008,1u<<(base_/0x10000u));
   for(const auto& r:saved_)write(r.first,r.second);
  }
  ::munmap(const_cast<uint32_t*>(bar_),0x100000);bar_=nullptr;
 }
 configured_=false;saved_.clear();
 if(h2c_>=0){::close(h2c_);h2c_=-1;}if(user_>=0){::close(user_);user_=-1;}
}
