// Empty-world ground truth for a thread identity test. No ROS or physics writes.
#include <gazebo/common/Plugin.hh>
#include <gazebo/common/Events.hh>
#include <gazebo/common/UpdateInfo.hh>
#include <chrono>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <sys/syscall.h>
#include <unistd.h>

namespace gazebo {
class EmptyMark final: public WorldPlugin {
  std::ofstream marks;
  event::ConnectionPtr cb;
  uint64_t count=0;
  public: void Load(physics::WorldPtr, sdf::ElementPtr) override {
    const char *mode=std::getenv("EMPTY_TEST_ONLY");
    if (!mode || std::strcmp(mode,"isolated")) return;
    marks.open("updates.csv");
    marks<<"index,mono_ns,sim_ns,pid,tid"<<std::endl;
    cb=event::Events::ConnectWorldUpdateBegin([this](const common::UpdateInfo& info) {
      if (count++%50) return;
      timespec ts;
      clock_gettime(CLOCK_MONOTONIC,&ts);
      marks<<count<<","<<ts.tv_sec*1000000000LL+ts.tv_nsec<<","
           <<info.simTime.sec*1000000000LL+info.simTime.nsec<<","
           <<getpid()<<","<<syscall(SYS_gettid)<<std::endl;
    });
  }
};
GZ_REGISTER_WORLD_PLUGIN(EmptyMark)
}
