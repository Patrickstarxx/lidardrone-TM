set pagination off
set confirm off
set disable-randomization off
set print thread-events off
set startup-with-shell off
handle SIGPIPE nostop noprint pass
handle SIGTERM nostop noprint pass
set breakpoint pending on
tbreak _ZN6gazebo9transport17ConnectionManager3RunEv
run
python
import gdb
import os
import time

path = os.environ["TOY_GZ_TRACE"]
run = int(gdb.parse_and_eval(
    "(void *)&'_ZN6gazebo9transport17ConnectionManager3RunEv'"))
# x86_64 Gazebo Classic Ubuntu 11.15.1 build: verify before using offsets.
site = gdb.execute("x/i 0x%x" % (run + 0x139), to_string=True)
if "pthread_cond_timedwait@plt" not in site or "call" not in site:
    raise gdb.GdbError("Unexpected transport binary; refusing to trace guessed addresses")
notify = int(gdb.parse_and_eval(
    "(void *)&'_ZN6gazebo9transport17ConnectionManager13TriggerUpdateEv'"))
site = gdb.execute("x/i 0x%x" % (notify + 0x2d), to_string=True)
if "pthread_cond_broadcast@plt" not in site or "call" not in site:
    raise gdb.GdbError("Unexpected broadcast call site; refusing to trace")
cond_by_thread = {}
sink = open(path, "x", buffering=1)
with open("native.inferior", "x") as stamp:
    stamp.write(str(gdb.selected_inferior().pid)+"\n")
sink.write("ns,tid,tag,value,cond\n")
class Mark(gdb.Breakpoint):
    def __init__(self, location, tag):
        super().__init__(location, internal=True)
        self.tag = tag
    def stop(self):
        t = time.monotonic_ns()
        tid = gdb.selected_thread().ptid[1]
        if self.tag in ("W", "N"):
            cond_by_thread[tid, self.tag] = int(gdb.parse_and_eval("$rdi"))
        cond = cond_by_thread[tid, self.tag.upper()]
        result = int(gdb.parse_and_eval("$eax")) if self.tag in ("w", "n") else 0
        sink.write("%d,%d,%s,%d,%d\n" % (t, tid, self.tag, result, cond))
        return False

Mark("*0x%x" % (run + 0x139), "W")
Mark("*0x%x" % (run + 0x13e), "w")
Mark("*0x%x" % (notify + 0x2d), "N")
Mark("*0x%x" % (notify + 0x32), "n")
end
continue
python
sink.close()
end
