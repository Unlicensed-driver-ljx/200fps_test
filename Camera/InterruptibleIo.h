#pragma once
#include <pthread.h>
#include <signal.h>
#include <mutex>
// A private, non-restarting signal interrupts a blocking XDMA syscall. Never
// close a descriptor from another thread or terminate a thread owning a mapping.
class InterruptibleIo {
 static void wake(int){}
 static int signalNumber(){static int number=[](){for(int n=SIGRTMIN+6;n<=SIGRTMAX;++n){struct sigaction old{};if(sigaction(n,nullptr,&old)!=0||old.sa_handler!=SIG_DFL)continue;struct sigaction action{};action.sa_handler=&wake;sigemptyset(&action.sa_mask);action.sa_flags=0;if(sigaction(n,&action,nullptr)==0)return n;}return 0;}();return number;}
public:
 class Guard{InterruptibleIo& owner_;public:explicit Guard(InterruptibleIo& o):owner_(o){int n=signalNumber();if(n){sigset_t set;sigemptyset(&set);sigaddset(&set,n);pthread_sigmask(SIG_UNBLOCK,&set,nullptr);}std::lock_guard<std::mutex> lock(o.mutex_);o.thread_=pthread_self();o.live_=true;}~Guard(){std::lock_guard<std::mutex> lock(owner_.mutex_);owner_.live_=false;}Guard(const Guard&)=delete;};

 void interrupt(){std::lock_guard<std::mutex> lock(mutex_);int n=signalNumber();if(live_&&n)pthread_kill(thread_,n);}
private:std::mutex mutex_;pthread_t thread_{};bool live_=false;
};
