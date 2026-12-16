// Optional Gazebo Classic 11 model plugin. No base actuation, flight or delivery interfaces.
#include "Gait.hh"
#include <gazebo/common/Events.hh>
#include <gazebo/common/Plugin.hh>
#include <gazebo/physics/Collision.hh>
#include <gazebo/physics/Contact.hh>
#include <gazebo/physics/ContactManager.hh>
#include <gazebo/physics/Joint.hh>
#include <gazebo/physics/Link.hh>
#include <gazebo/physics/Model.hh>
#include <gazebo/physics/PhysicsEngine.hh>
#include <gazebo/physics/World.hh>
#include <geometry_msgs/TwistStamped.h>
#include <ros/callback_queue.h>
#include <ros/ros.h>
#include <sensor_msgs/JointState.h>
#include <std_msgs/String.h>
#include <atomic>
#include <chrono>
#include <fstream>
#include <iomanip>
#include <sstream>
#include <stdexcept>

namespace gazebo {
using lite3::Vec;
using Clock = std::chrono::steady_clock;

class Lite3BodyMotion final : public ModelPlugin {
  physics::ModelPtr model;
  physics::WorldPtr world;
  physics::ContactManager* contacts = nullptr;
  std::string obstacleName;
  unsigned long obstacleSteps = 0;
  const std::array<std::string,4> legs{"FL","FR","HL","HR"};
  physics::JointPtr joint[4][3];
  physics::LinkPtr feet[4];
  lite3::Gait gait;
  double timeout = 0, stamp = -1, prev = -1, stillSince = -1, epochStart = 0;
  double maxV = 0, maxW = 0, holdTime = 0;
  Clock::time_point lastWall = Clock::now();
  std::atomic<bool> pendingReset{false};
  int epoch = 0;
  std::string reason = "initial";
  sensor_msgs::JointState joints;
  std::ofstream csv;
  ros::CallbackQueue queue;
  std::unique_ptr<ros::NodeHandle> node;
  ros::Publisher statePub, jointPub;
  ros::Subscriber commandSub;
  event::ConnectionPtr begin, end;

  void halt(const char* why) {
    gait.request({});
    reason = why;
  }

  void receive(const geometry_msgs::TwistStamped::ConstPtr& msg) {
    const auto& v = msg->twist.linear;
    const auto& w = msg->twist.angular;
    const double s = msg->header.stamp.toSec();
    const double age = world->SimTime().Double() - s;
    if (msg->header.frame_id != "base_link" || s <= epochStart || s < stamp ||
        age < -lite3::dt || age >= timeout || v.z != 0 || w.x != 0 || w.y != 0 ||
        !std::isfinite(v.x) || !std::isfinite(v.y) || !std::isfinite(w.z)) {
      halt("rejected");
      return;
    }
    stamp = s;
    const bool limited = gait.request({v.x, v.y, w.z});
    reason = gait.target == Vec{} ? "stop" : (limited ? "limited" : "applied");
  }

  void advance() {
    const auto wall = Clock::now();
    const double now = world->SimTime().Double();
    const bool reset = pendingReset.exchange(false) ||
        (prev >= 0 && (now < prev || now-prev > .05));
    const bool paused = prev >= 0 && std::chrono::duration<double>(wall-lastWall).count() >= timeout;
    lastWall = wall;
    prev = now;
    if (reset || paused) {
      // Consume callback tokens AND their queued subscription payloads. Clearing
      // only CallbackQueue leaves old messages in roscpp's SubscriptionQueue.
      // No force update occurs until after halt() below overwrites any old target.
      epochStart = now;
      queue.callAvailable(ros::WallDuration(0));
      stamp = -1;
      stillSince = -1;
      ++epoch;
      halt(reset ? "reset" : "pause");
    } else {
      queue.callAvailable(ros::WallDuration(0));
    }
    if (gait.target != Vec{} && now-stamp >= timeout) halt("timeout");
    gait.step();
    for (int i=0; i<4; ++i) {
      const auto q = gait.angles(i);
      for (int k=0; k<3; ++k) {
        const auto& j = joint[i][k];
        // Same r3 spring compensation and bounded proportional tracking as ParkWalk.
        const double tau = 110.*q[k] + 160.*(q[k]-j->Position(0));
        const double limit = j->GetEffortLimit(0);
        joints.effort[i*3+k] = std::clamp(tau, -limit, limit);
        j->SetForce(0, joints.effort[i*3+k]);
      }
    }
  }

  int support(bool& other) {
    int mask = 0;
    other = false;
    bool touchedObstacle = false;
    for (unsigned n=0; n<contacts->GetContactCount(); ++n) {
      const auto* c = contacts->GetContact(n);
      if (!c || !c->count) continue;
      for (auto* col : {c->collision1, c->collision2}) {
        if (!col || col->GetLink()->GetModel() != model) continue;
        // In the optional detour fixture, a foot on the box is a collision too.
        auto* peer = col == c->collision1 ? c->collision2 : c->collision1;
        if (!obstacleName.empty() && peer && peer->GetLink()->GetModel()->GetName() == obstacleName) {
          other = touchedObstacle = true;
          continue;
        }
        int i = 0;
        while (i<4 && col->GetLink()!=feet[i]) ++i;
        if (i==4) other = true;
        else mask |= 1<<i;
      }
    }
    // Retain a single 1 ms contact even between two ROS status publications.
    if (touchedObstacle) ++obstacleSteps;
    return mask;
  }

  static void triple(std::ostream& out, const Vec& v) {
    out << v[0] << ',' << v[1] << ',' << v[2];
  }

  void sample() {
    const double t = world->SimTime().Double();
    bool other;
    const int mask = support(other);
    // Truth is an observer only: pose is logged, speed confirms a stationary stance.
    const auto pose = model->WorldPose();
    const auto v = model->WorldLinearVel();
    const double omega = model->WorldAngularVel().Length();
    const bool quiet = gait.current==Vec{} && gait.target==Vec{} && mask==15 && !other &&
                       v.Length()<=maxV && omega<=maxW;
    if (!quiet) stillSince = -1;
    else if (stillSince<0) stillSince = t;
    const double held = quiet ? t-stillSince : 0;
    const std::string state = gait.target!=Vec{} ? reason :
        (quiet && held+1e-9>=holdTime ? "stopped" : "stopping");
    csv << t << ',' << epoch << ',' << pose.Pos().X() << ',' << pose.Pos().Y() << ',' << pose.Pos().Z()
        << ',' << pose.Rot().Roll() << ',' << pose.Rot().Pitch() << ',' << pose.Rot().Yaw()
        << ',' << v.X() << ',' << v.Y() << ',' << v.Z() << ',' << omega
        << ',' << mask << ',' << other << ',' << stamp << ',' << reason << ',' << state << ',' << held << ',';
    triple(csv, gait.target);
    csv << ',';
    triple(csv, gait.current);
    for (int i=0; i<4; ++i) {
      const auto f = feet[i]->WorldPose().Pos();
      csv << ',' << f.X() << ',' << f.Y() << ',' << f.Z();
      for (int k=0; k<3; ++k) {
        const int index = i*3+k;
        joints.position[index] = joint[i][k]->Position(0);
        joints.velocity[index] = joint[i][k]->GetVelocity(0);
        csv << ',' << joints.position[index] << ',' << joints.effort[index];
      }
    }
    if (!obstacleName.empty()) csv << ',' << obstacleSteps;
    csv << '\n';
    if (world->Iterations()%10) return;
    csv.flush();
    joints.header.stamp.fromSec(t);
    jointPub.publish(joints);
    std::ostringstream out;
    out << std::setprecision(12) << R"({"stamp":)" << t << R"(,"epoch":)" << epoch
        << R"(,"command_stamp":)" << stamp << R"(,"state":")" << state
        << R"(","reason":")" << reason << R"(","target":[)";
    triple(out,gait.target);
    out << R"(],"applied":[)";
    triple(out,gait.current);
    out << R"(],"support":)" << mask << R"(,"other_contact":)" << other;
    if (!obstacleName.empty()) out << R"(,"obstacle_steps":)" << obstacleSteps;
    out << R"(,"held_s":)" << held << '}';
    std_msgs::String msg;
    msg.data = out.str();
    statePub.publish(msg);
  }

 public:
  void Reset() override { pendingReset.store(true); }

  void Load(physics::ModelPtr m, sdf::ElementPtr cfg) override {
    model = m;
    world = model->GetWorld();
    if (cfg->HasElement("watch_obstacle")) {
      obstacleName = cfg->Get<std::string>("watch_obstacle");
      const auto block = world->ModelByName(obstacleName);
      if (!block || block == model || !block->IsStatic() || obstacleName == "floor")
        throw std::runtime_error("Missing static collision obstacle");
      std::cerr << "Monitoring all Lite3 contacts with " << obstacleName << std::endl;
    }
    if (!ros::isInitialized() || model->GetName()!="lite3" || model->IsStatic() ||
        world->Name()!="stand" || world->Physics()->GetType()!="ode" ||
        std::abs(world->Physics()->GetMaxStepSize()-lite3::dt)>1.e-10)
      throw std::runtime_error("Expected r3 stand.world, ROS and 1 ms ODE");
    gait.limits = {cfg->Get<double>("vx"),cfg->Get<double>("vy"),cfg->Get<double>("wz")};
    gait.rampTime = cfg->Get<double>("ramp_s");
    timeout = cfg->Get<double>("timeout_s");
    holdTime = cfg->Get<double>("hold_s");
    maxV = cfg->Get<double>("stopped_v_mps");
    maxW = cfg->Get<double>("stopped_w_radps");
    for (double x : {gait.limits[0],gait.limits[1],gait.limits[2],gait.rampTime,timeout,holdTime,maxV,maxW})
      if (!std::isfinite(x) || x<=0) throw std::runtime_error("Invalid motion configuration");

    csv.open("physics.csv");
    if (!csv) throw std::runtime_error("Cannot create physics log");
    csv << std::fixed << std::setprecision(9)
        << "t,epoch,x,y,z,roll,pitch,yaw,vx,vy,vz,omega,mask,other,stamp,reason,state,held_s,"
           "target_x,target_y,target_w,applied_x,applied_y,applied_w";
    joints.header.frame_id = "base_link";
    joints.position.resize(12);
    joints.velocity.resize(12);
    joints.effort.resize(12);
    for (int i=0; i<4; ++i) {
      feet[i] = model->GetLink(legs[i]+"_FOOT");
      if (!feet[i]) throw std::runtime_error("Missing Lite3 foot");
      for (const char* axis : {"_x","_y","_z"}) csv << ',' << legs[i] << axis;
      for (int k=0; k<3; ++k) {
        const char* names[] = {"HipX","HipY","Knee"};
        const auto key = legs[i]+"_"+names[k];
        auto& j = joint[i][k];
        j = model->GetJoint(key+"_joint");
        if (!j || j->GetEffortLimit(0)!=(k==2 ? 36 : 24))
          throw std::runtime_error("Missing or unexpected actuator "+key);
        joints.name.push_back(key+"_joint");
        csv << ',' << key << "_rad," << key << "_Nm";
        std::cerr << "Actuator " << j->GetScopedName() << " limit " << j->GetEffortLimit(0) << '\n';
      }
    }
    if (!obstacleName.empty()) csv << ",obstacle_steps";
    csv << std::endl;
    contacts = world->Physics()->GetContactManager();
    contacts->SetNeverDropContacts(true);
    node = std::make_unique<ros::NodeHandle>("/lite3_sim");
    node->setCallbackQueue(&queue);
    commandSub = node->subscribe("body_velocity", 4, &Lite3BodyMotion::receive, this,
                                 ros::TransportHints().tcpNoDelay());
    statePub = node->advertise<std_msgs::String>("motion_status", 4);
    jointPub = node->advertise<sensor_msgs::JointState>("joint_states", 4);
    begin = event::Events::ConnectWorldUpdateBegin([this](const common::UpdateInfo&){advance();});
    end = event::Events::ConnectWorldUpdateEnd([this]{sample();});
    std::cerr << "Lite3 motion ready" << std::endl;
  }
};
GZ_REGISTER_MODEL_PLUGIN(Lite3BodyMotion)
}  // namespace gazebo
