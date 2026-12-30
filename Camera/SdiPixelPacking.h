#pragma once
#include <QImage>
#include <QByteArray>
#include <cstdint>
#include <algorithm>
// SDI uplink RGB888 and downlink YUYV are independent byte layouts.
// Keep capture bits/taps unchanged when packing the downlink frame.
inline QByteArray packSdiYuyv(const QImage& input) {
 if(input.isNull() || (input.width()&1))return {};
 const QImage image=input.convertToFormat(QImage::Format_RGB888);
 if(image.isNull())return {};
 QByteArray out(image.width()*image.height()*2,Qt::Uninitialized);
 auto* dst=reinterpret_cast<uint8_t*>(out.data());
 auto clamp=[](int x){return uint8_t(std::max(0,std::min(255,x)));};
 for(int y=0;y<image.height();++y) {
  const auto* row=image.constScanLine(y);
  for(int x=0;x<image.width();x+=2) {
   const auto* a=row+x*3;const auto* b=a+3;
   const int u1=((-43*a[0]-85*a[1]+128*a[2])>>8)+128;
   const int u2=((-43*b[0]-85*b[1]+128*b[2])>>8)+128;
   const int v1=((128*a[0]-107*a[1]-21*a[2])>>8)+128;
   const int v2=((128*b[0]-107*b[1]-21*b[2])>>8)+128;
   *dst++=clamp((77*a[0]+150*a[1]+29*a[2])>>8);
   *dst++=clamp((u1+u2)>>1);
   *dst++=clamp((77*b[0]+150*b[1]+29*b[2])>>8);
   *dst++=clamp((v1+v2)>>1);
  }
 }
 return out;
}
