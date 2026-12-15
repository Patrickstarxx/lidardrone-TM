"""Generate producer timestamp additions; never alters IMU values or delivery."""
def instrument_producer(s):
    def rep(a,b):
        nonlocal s
        if s.count(a)!=1:
            raise ValueError('producer source anchor mismatch')
        s=s.replace(a,b)
    rep('namespace gazebo {\n', "#include <chrono>\n#include <cstdio>\nnamespace {\nlong long uNs(){\n  using Clock=std::chrono::steady_clock;\n  return std::chrono::duration_cast<std::chrono::nanoseconds>(Clock::now().time_since_epoch()).count();\n}\nvoid uRow(unsigned long long seq,long long sim,long long begin,long long pre,long long post){\n  static FILE* f=std::fopen(\"imu_publish.csv\",\"w\");\n  static unsigned calls=0;\n  if(!f) return;\n  if(!calls++) std::fputs(\"imu_seq,sim_us,entry_ns,publish_begin_ns,publish_end_ns\\n\",f);\n  std::fprintf(f,\"%llu,%lld,%lld,%lld,%lld\\n\",seq,sim,begin,pre,post);\n  if(calls%250==0) std::fflush(f);\n}\n}\n"+'namespace gazebo {\n')
    rep('void GazeboImuPlugin::OnUpdate(const common::UpdateInfo& _info) {',
        'void GazeboImuPlugin::OnUpdate(const common::UpdateInfo& _info) {\n  const auto uBegin=uNs();')
    rep('  imu_pub_->Publish(imu_message_);',"  const auto uPre=uNs();\n  imu_pub_->Publish(imu_message_);\n  uRow(static_cast<unsigned long long>(imu_message_.seq()),\n       static_cast<long long>(imu_message_.time_usec()),uBegin,uPre,uNs());")
    return s
