#pragma once
#include <cstdint>
#include <chrono>
#include <thread>
enum class SdiTransferResult { Sent, Stopped, Timeout, DmaFailure };
// Credits come from FPGA DONE, independently of interrupts/semaphores.
template<class Read,class Write,class Dma,class Stop>
SdiTransferResult sendSdiFramePolled(const uint8_t* frame,uint32_t bytes,int& slot,
 uint32_t base,uint32_t ping,uint32_t pong,Read read,Write write,Dma dma,Stop stop,
 std::chrono::milliseconds timeout=std::chrono::milliseconds(2000)) {
 const uint32_t done=base+(slot?0x24u:0x20u);
 const auto deadline=std::chrono::steady_clock::now()+timeout;
 while(!stop() && read(done)!=0) {
  if(std::chrono::steady_clock::now()>=deadline)return SdiTransferResult::Timeout;
  std::this_thread::sleep_for(std::chrono::milliseconds(1));
 }
 if(stop())return SdiTransferResult::Stopped;
 if(dma(slot?pong:ping,frame,bytes)!=int(bytes))return SdiTransferResult::DmaFailure;
 if(stop())return SdiTransferResult::Stopped;
 __sync_synchronize();write(done,1);__sync_synchronize();
 slot^=1;return SdiTransferResult::Sent;
}
