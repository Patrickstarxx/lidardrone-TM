// Offline unit only: no roscpp, no node, and no publishers or system services.
#include <geometry_msgs/PoseStamped.h>
#include <xmlrpcpp/XmlRpcException.h>
#include <xmlrpcpp/XmlRpcValue.h>
#include <ros/time.h>
#include <cassert>
#include <iostream>
#include <sstream>
#include <string>

static int reads = 0;
namespace ros { namespace param {
bool get(const std::string& name, XmlRpc::XmlRpcValue& out) {
    assert(name == "/waypoints" && ++reads == 1);
    std::ostringstream input;
    input << std::cin.rdbuf();
    int pos = 0;
    return out.fromXml(input.str(), &pos);
}
}}
#define ROS_WARN(...) ((void)0)
#define ROS_ERROR(...) ((void)0)
#include "reader.inc"

int main(int argc, char** argv) {
    assert(argc == 2);
    ros::Time::init();
    const double xy[][2] = {{0,-.7},{3.5,-.7},{3.5,0},{0,0},{0,.7},{3.5,.7}};
    const std::string mode(argv[1]);
    if (mode != "empty") {
        for (const auto& p: xy) {
            auto g = getNextNavGoal();
            assert(g.header.frame_id == "world");
            auto& a = g.pose.position;
            auto& q = g.pose.orientation;
            assert(a.x == p[0] && a.y == p[1] && a.z == 1.5);
            assert(q.x==0 && q.y==0 && q.z==0 && q.w==1);
        }
    }
    if (mode != "baseline") {
        auto last = getNextNavGoal();
        assert(last.header.frame_id == "invalid");
        for (int i=0; i<10000; ++i) {
            auto g = getNextNavGoal();
            assert(g == last);
        }
    }
    assert(reads == 1);
    std::cout << mode << ": ok, parameter reads=" << reads << std::endl;
}
