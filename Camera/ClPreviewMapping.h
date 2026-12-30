#pragma once
#include <atomic>
#include <algorithm>
#include <opencv2/core.hpp>
namespace ClPreviewMapping {
inline std::atomic<bool>& fixed12(){static std::atomic<bool> value{false};return value;}
inline cv::Mat mapFixed12(const cv::Mat& input){
 CV_Assert(input.type()==CV_16UC1);cv::Mat out(input.rows,input.cols,CV_8UC1);
 for(int y=0;y<input.rows;++y){const uint16_t* src=input.ptr<uint16_t>(y);uint8_t* dst=out.ptr<uint8_t>(y);for(int x=0;x<input.cols;++x)dst[x]=static_cast<uint8_t>(std::min<uint16_t>(src[x] >> 4,255));}
 return out;
}
}
