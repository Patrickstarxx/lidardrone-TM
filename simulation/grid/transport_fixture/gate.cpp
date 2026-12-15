#include <gazebo/gazebo.hh>
#include <gazebo/msgs/msgs.hh>
#include <gazebo/transport/transport.hh>
#include <gazebo/transport/ConnectionManager.hh>
#include <sys/syscall.h>
#include <unistd.h>
#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <fstream>
#include <mutex>
#include <string>
#include <thread>
#include <vector>
using Clock = std::chrono::steady_clock;
using namespace std::chrono_literals;
int64_t ns() { return std::chrono::duration_cast<std::chrono::nanoseconds>(Clock::now().time_since_epoch()).count(); }
struct Row { int64_t begin=0, end=0, cb=0, wait_seen=0, pulse_begin=0, pulse_end=0; unsigned count=0; };
int main(int argc, char** argv) {
  if (argc!=4) return 64;
  const std::string mode=argv[1], pace=argv[2];
  const bool intervention = pace=="late";
  const bool ab = intervention || pace=="control";
  if ((mode!="async" && mode!="blocking") || (pace!="steady" && pace!="jitter" && !ab)) return 64;
  const bool block=mode=="blocking", jitter=pace=="jitter";
  constexpr int N=60;
  std::vector<Row> samples(N);
  std::mutex mx;
  std::condition_variable cv;
  unsigned invalid=0;
  if (!gazebo::setupServer()) return 2;
  gazebo::transport::NodePtr tx(new gazebo::transport::Node), rx(new gazebo::transport::Node);
  tx->Init("transport_fixture"); rx->Init("transport_fixture");
  gazebo::transport::NodePtr helper(new gazebo::transport::Node);
  helper->Init("transport_fixture");
  const auto channel=std::string("~/counter");
  boost::function<void(const boost::shared_ptr<const gazebo::msgs::Vector3d>&)> receive =
      [&](const boost::shared_ptr<const gazebo::msgs::Vector3d>& m) {
        auto t=ns(); const int i=static_cast<int>(m->x());
        std::lock_guard<std::mutex> lock(mx);
        if(i<0 || i>=N) ++invalid;
        else { if(!samples[i].count) samples[i].cb=t; ++samples[i].count; }
        cv.notify_one();
      };
  auto sub=rx->Subscribe(channel, receive);
  auto pub=tx->Advertise<gazebo::msgs::Vector3d>(channel, 10);
  if(!pub->WaitForConnection(gazebo::common::Time(2,0)) || pub->GetRemoteSubscriptionCount()!=0) return 3;
  std::mutex gateMx;
  std::condition_variable gateCv;
  int entered=-1, released=-1;
  long gate_tid=0;
  std::vector<int64_t> release_ns(N);
  boost::function<void(const boost::shared_ptr<const gazebo::msgs::Vector3d>&)> gate =
      [&](const boost::shared_ptr<const gazebo::msgs::Vector3d>& m) {
        int i=static_cast<int>(m->x());
        std::unique_lock<std::mutex> lock(gateMx);
        gate_tid=syscall(SYS_gettid);
        entered=i;
        gateCv.notify_all();
        gateCv.wait_for(lock, 350ms, [&]{return released>=i;});
      };
  auto gateSub=helper->Subscribe("~/gate",gate);
  auto gatePub=tx->Advertise<gazebo::msgs::Vector3d>("~/gate",10);
  if (!gatePub->WaitForConnection(gazebo::common::Time(2,0)) || gatePub->GetRemoteSubscriptionCount()!=0) return 5;
  for(int i=0;i<N;++i) {
    const auto start=Clock::now();
    gazebo::msgs::Vector3d m; m.set_x(i); m.set_y(0); m.set_z(0);
    gatePub->Publish(m);
    long expected_tid=0;
    {
      std::unique_lock<std::mutex> lock(gateMx);
      if(!gateCv.wait_for(lock,350ms,[&]{return entered==i;})) break;
      expected_tid=gate_tid;
    }
    samples[i].begin=ns();
    pub->Publish(m,block);
    samples[i].end=ns();
    {
      std::lock_guard<std::mutex> lock(gateMx);
      released=i;
      release_ns[i]=ns();
      gateCv.notify_all();
    }
    if (ab) {
      const auto delay=Clock::now()+8ms;
      std::this_thread::sleep_until(delay);
      const std::string status="/proc/self/task/"+std::to_string(expected_tid)+"/wchan";
      while (Clock::now() < delay+15ms) {
        {
          std::lock_guard<std::mutex> lock(mx);
          if (samples[i].count) break;
        }
        std::string wchan;
        std::ifstream(status) >> wchan;
        if (wchan.find("futex") != std::string::npos) {
          samples[i].wait_seen=ns();
          if (intervention) {
            samples[i].pulse_begin=ns();
            gazebo::transport::ConnectionManager::Instance()->TriggerUpdate();
            samples[i].pulse_end=ns();
          }
          break;
        }
        std::this_thread::sleep_for(1ms);
      }
    }
    {
      std::unique_lock<std::mutex> lock(mx);
      if(!cv.wait_for(lock,350ms,[&]{return samples[i].count>0;})) break;
    }
    int offset=jitter? ((i*7919)%1201)-600 : 0;
    std::this_thread::sleep_until(start+std::chrono::microseconds(4000+offset));
  }
  std::this_thread::sleep_for(150ms);
  const unsigned remote=pub->GetRemoteSubscriptionCount();
  gateSub.reset(); gatePub.reset(); helper->Fini(); sub.reset(); pub.reset(); rx->Fini(); tx->Fini();
  gazebo::shutdown();
  std::ofstream out(argv[3]); out<<"seq,begin_ns,end_ns,callback_ns,count,release_ns,wait_seen_ns,pulse_begin_ns,pulse_end_ns\n";
  unsigned valid=0;
  for(int i=0;i<N;++i) {
    const auto& r=samples[i];
    valid+=r.begin>0 && r.end>=r.begin && r.cb>=r.begin && r.count==1;
    out<<i<<','<<r.begin<<','<<r.end<<','<<r.cb<<','<<r.count<<','<<release_ns[i]<<','<<r.wait_seen<<','<<r.pulse_begin<<','<<r.pulse_end<<'\n';
  }
  out.close();
  return valid==N && invalid==0 && remote==0 && out? 0 : 4;
}
