"""Build an append-only timing variant of the local Gazebo simulator plugin."""
import difflib
import hashlib
import json
import os
from pathlib import Path
import re
import shlex
import socket
import subprocess
import sys
from imu_producer import instrument_producer

EXPECTED = '9bd246a5f030249d3b90a276e88056d6bdc4862bc20520d717fdfa1e3ee00e49'
NAME = 'libgazebo_mavlink_interface.so'
OBJ = 'CMakeFiles/gazebo_mavlink_interface.dir/src/gazebo_mavlink_interface.cpp.o'


def need(ok, why):
    if not ok:
        raise RuntimeError(why)


def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def instrument(s):
    def rep(a,b):
        nonlocal s
        need(s.count(a)==1, 'source anchor mismatch')
        s=s.replace(a,b)
    rep('namespace gazebo {\n', '''#include <atomic>
#include <chrono>
#include <cstdio>
namespace {
using IClock=std::chrono::steady_clock;
long long iNs(){
  return std::chrono::duration_cast<std::chrono::nanoseconds>(IClock::now().time_since_epoch()).count();
}
std::atomic<long long> enterImu{0}, finishImu{0};
void iRow(long long tick,long long locked,long long ready,long long afterPoll,
          int waits,long long sim,unsigned long long seq,long long en,long long fin){
  static FILE* f=std::fopen("imu_timing.csv","w");
  static unsigned calls=0;
  if(!f) return;
  if(!calls++) std::fputs("tick_ns,lock_ns,ready_ns,poll_done_ns,waits,sim_ns,imu_seq,imu_enter_ns,imu_finish_ns\\n",f);
  std::fprintf(f,"%lld,%lld,%lld,%lld,%d,%lld,%llu,%lld,%lld\\n",tick,locked,ready,afterPoll,waits,sim,seq,en,fin);
  if(calls%250==0) std::fflush(f);
}
}
namespace gazebo {
''')
    rep('''void GazeboMavlinkInterface::OnUpdate(const common::UpdateInfo&  /*_info*/) {

  std::unique_lock<std::mutex> lock(imu_received_mutex_);''',
'''void GazeboMavlinkInterface::OnUpdate(const common::UpdateInfo&  /*_info*/) {
  const auto iTick=iNs();
  int iWaits=0;
  std::unique_lock<std::mutex> lock(imu_received_mutex_);
  const auto iLocked=iNs();''')
    rep('      imu_received_cond_.wait_for(lock, std::chrono::milliseconds(10));',
        '      ++iWaits;\n      imu_received_cond_.wait_for(lock, std::chrono::milliseconds(10));')
    rep('  imu_received_ = false;\n  // Always run', '  const auto iReady=iNs();\n  imu_received_ = false;\n  // Always run')
    rep('  // We need to send out heartbeats', '''  iRow(iTick,iLocked,iReady,iNs(),iWaits,
       current_time.sec*1000000000LL+current_time.nsec,
       static_cast<unsigned long long>(last_imu_message_seq_),
       enterImu.load(std::memory_order_relaxed),finishImu.load(std::memory_order_relaxed));
  // We need to send out heartbeats''')
    rep('void GazeboMavlinkInterface::ImuCallback(ImuPtr& imu_message)\n{',
        'void GazeboMavlinkInterface::ImuCallback(ImuPtr& imu_message)\n{\n  const auto callbackEntry=iNs();')
    rep('  lock.unlock();\n  imu_received_cond_.notify_one();',
        '  enterImu.store(callbackEntry,std::memory_order_relaxed);\n'
        '  finishImu.store(iNs(),std::memory_order_relaxed);\n'
        '  lock.unlock();\n  imu_received_cond_.notify_one();')
    return s


def main():
    need(len(sys.argv)==2 and os.getppid()==1 and
         re.fullmatch(r'/tmp/delivery-check\.[a-zA-Z0-9]+',str(Path.cwd())) and
         socket.if_nameindex()==[(1,'lo')] and
         all(os.readlink('/proc/self/ns/'+x) not in Path('parent.ns').read_text() for x in ('net','pid')),
         'private, disarmed preflight only')
    px=Path(sys.argv[1]).resolve()
    build_copy(px,'gazebo_mavlink_interface',EXPECTED,instrument)
    if os.environ.get('GRID_TRACE_PRODUCER')=='1':
        build_copy(px,'gazebo_imu_plugin',
                   'fffd39eb28db27f99d3ea59987960946ca47647c1692f2122ac93ccc71814c5c',instrument_producer)


def build_copy(px,target,expected,transform):
    name='lib'+target+'.so'
    obj_rel=f'CMakeFiles/{target}.dir/src/{target}.cpp.o'
    suffix='' if target=='gazebo_mavlink_interface' else '.producer'
    pkg=px/'Tools/simulation/gazebo-classic/sitl_gazebo-classic'
    source=pkg/'src'/(target+'.cpp')
    want=px/'build/px4_sitl_default/build_gazebo-classic'
    original=want/name
    start=sha(original)
    need(sha(source)==expected and original.is_file(),'unexpected source or build')
    out=Path.cwd()/'trace_plugin';out.mkdir(exist_ok=True)
    copy=out/source.name
    old=source.read_text()
    new=transform(old)
    copy.write_text(new)
    (out/('timing'+suffix+'.diff')).write_text(''.join(difflib.unified_diff(old.splitlines(True),new.splitlines(True),fromfile='upstream.cpp',tofile='timed-copy.cpp')))
    rule=[x for x in json.loads((want/'compile_commands.json').read_text()) if x['file']==str(source)]
    need(len(rule)==1 and Path(rule[0]['directory']).resolve()==want,'unknown build rule')
    cc=shlex.split(rule[0]['command'])
    need(cc[0]=='/usr/bin/c++' and cc[-4:]==['-o',obj_rel,'-c',str(source)],'unexpected compiler')
    obj=out/(target+'.o')
    cc[-3]=str(obj)
    cc[-1]=str(copy)
    raw=subprocess.check_output(['ninja','-t','commands',name],cwd=want,text=True).splitlines()[-1]
    li=shlex.split(raw)
    need(li[:3]==[':','&&','/usr/bin/c++'] and li[-2:]==['&&',':'] and li.count(obj_rel)==1,'link rule')
    link=li[2:-2]
    i=link.index('-o')
    need(link[i+1]==name and all(x not in ('&&',';','|','>') for x in link),'link output')
    link[i+1]=str(out/name)
    link[link.index(obj_rel)]=str(obj)
    subprocess.run(cc,cwd=want,check=True,timeout=70)
    subprocess.run(link,cwd=want,check=True,timeout=30)
    need(sha(original)==start and sha(source)==expected,'changed original')
    (out/('hashes'+suffix+'.json')).write_text(json.dumps(dict(original_source=expected,
         original_plugin=start,diagnostic_plugin=sha(out/name),diagnostic_source=sha(copy)),indent=2))


if __name__=='__main__':
    main()
