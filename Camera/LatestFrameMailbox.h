#pragma once
#include <mutex>
#include <vector>
#include <cstdint>
#include <cstring>
// Producer copies once. Consumer swaps into owned storage; no buffer is reused
// while the consumer is converting it. Sequence numbers have no 1/2 ABA issue.
class LatestFrameMailbox {
public:
 void publish(const uint8_t* data,size_t size){if(!data||!size)return;std::lock_guard<std::mutex> lock(mutex_);latest_.resize(size);std::memcpy(latest_.data(),data,size);++sequence_;ready_=true;}
 bool take(uint64_t& sequence,std::vector<uint8_t>& owned){std::lock_guard<std::mutex> lock(mutex_);if(!ready_||sequence==sequence_)return false;owned.swap(latest_);sequence=sequence_;ready_=false;return true;}
 void reset(){std::lock_guard<std::mutex> lock(mutex_);latest_.clear();ready_=false;sequence_=0;}
private:std::mutex mutex_;std::vector<uint8_t> latest_;uint64_t sequence_=0;bool ready_=false;
};
