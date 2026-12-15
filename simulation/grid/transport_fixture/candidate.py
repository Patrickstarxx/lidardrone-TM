"""Generate an A/B-only Gazebo Classic ConnectionManager.cc candidate."""
import argparse
from pathlib import Path

parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument("original", type=Path)
parser.add_argument("destination", type=Path)
args = parser.parse_args()
source = args.original.read_text()


def replace(old, new):
    global source
    if source.count(old) != 1:
        parser.error("upstream source layout mismatch")
    source = source.replace(old, new)


replace("using namespace transport;\n", """using namespace transport;

namespace
{
// ConnectionManager is a singleton. Keep the candidate state private to
// this translation unit and independent of the existing lifecycle lock.
boost::mutex pendingUpdateMutex;
std::uint64_t pendingUpdateGeneration = 0;
}
""")
source = "#include <cstdint>\n" + source
replace("""    this->RunUpdate();
    this->updateCondition.timed_wait(lock,
       boost::posix_time::milliseconds(100));""", """    std::uint64_t before;
    {
      boost::mutex::scoped_lock pendingLock(pendingUpdateMutex);
      before = pendingUpdateGeneration;
    }
    // Callback processing may itself publish. Do not hold pendingUpdateMutex.
    this->RunUpdate();
    lock.unlock();
    {
      boost::mutex::scoped_lock pendingLock(pendingUpdateMutex);
      this->updateCondition.timed_wait(pendingLock,
         boost::posix_time::milliseconds(100),
         [before] { return pendingUpdateGeneration != before; });
    }
    lock.lock();""")
replace("""void ConnectionManager::TriggerUpdate()
{
  this->updateCondition.notify_all();
}""", """void ConnectionManager::TriggerUpdate()
{
  {
    boost::mutex::scoped_lock lock(pendingUpdateMutex);
    ++pendingUpdateGeneration;
  }
  this->updateCondition.notify_all();
}""")
with args.destination.open("x") as out:
    out.write(source)
