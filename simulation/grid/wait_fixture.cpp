// Synthetic pthread fixture only. No ROS or simulation dependencies.
#include <atomic>
#include <chrono>
#include <condition_variable>
#include <fstream>
#include <mutex>
#include <poll.h>
#include <pthread.h>
#include <sys/socket.h>
#include <sys/syscall.h>
#include <thread>
#include <unistd.h>
#include <vector>
using namespace std::chrono;
static std::mutex lock;
static std::condition_variable cv;
static std::atomic<bool> done{false};
static std::atomic<int> ready{0};
static std::atomic<int> phase{0};
static std::atomic<int> cycles[3];
static int sockets[2];
static std::ofstream mapping("fixture.tsv");

void run(int id) {
    const char* name=id==0?"bench_step":id==1?"sim_send":id==2?"sim_rcv":id%2?"bench_cv":"bench_poll";
    pthread_setname_np(pthread_self(),name);
    {
        std::lock_guard<std::mutex> l(lock);
        mapping << syscall(SYS_gettid) << "\t" << name << std::endl;
    }
    ++ready;
    pollfd fd{sockets[0],POLLIN,0};
    while (!done) {
        if (id==0) {
            int current=phase;
            if (current==2) {
                std::unique_lock<std::mutex> l(lock);
                cv.wait_for(l,milliseconds(46));
            } else {
                poll(&fd,1,46);
            }
            if (current==phase) ++cycles[current];
        } else if (id%2) {
            std::unique_lock<std::mutex> l(lock);
            cv.wait_for(l,milliseconds(100));
        } else poll(&fd,1,100);
    }
}
int main() {
    if (getppid()!=1 || socketpair(AF_UNIX,SOCK_STREAM,0,sockets)!=0) return 2;
    std::vector<std::thread> workers;
    for (int i=0;i<72;i++) workers.emplace_back(run,i);
    while (ready!=72) std::this_thread::sleep_for(milliseconds(1));
    std::ofstream("ready")<<getpid()<<std::endl;
    for (int i=0;i<3;i++) {
        phase=i;
        std::ofstream("phase"+std::to_string(i))<<i<<std::endl;
        std::this_thread::sleep_for(milliseconds(3500));
    }
    done=true;
    cv.notify_all();
    for (auto& t:workers) t.join();
    for(int i=0;i<3;i++) std::ofstream("count"+std::to_string(i)) <<cycles[i]<<std::endl;
}
