// Gazebo Classic 11, simulation only. Joint efforts on a free-floating model.
#include <gazebo/common/Plugin.hh>
#include <gazebo/common/Events.hh>
#include <gazebo/physics/Model.hh>
#include <gazebo/physics/Joint.hh>
#include <gazebo/physics/Link.hh>
#include <gazebo/physics/Collision.hh>
#include <gazebo/physics/World.hh>
#include <gazebo/physics/PhysicsEngine.hh>
#include <gazebo/physics/ContactManager.hh>
#include <gazebo/physics/Contact.hh>
#include <algorithm>
#include <array>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <string>
#include <stdexcept>
namespace gazebo {
class Lite3ParkWalk : public ModelPlugin {
  physics::ModelPtr model;
  physics::WorldPtr world;
  physics::ContactManager *cm = nullptr;
  std::array<std::string,4> leg{{"FL","FR","HL","HR"}};
  physics::JointPtr j[4][3];
  physics::LinkPtr foot[4];
  double command[4][3]{};
  std::ofstream log;
  event::ConnectionPtr start, end;
  const double settle = 2.0;
  double stride=0.09, height=0.025, period=0.44, duty=0.62, duration=7.04, kp=160;
  bool frames = false;
  int frame = 0;
  static double ease(double s) {
    s = std::clamp(s,0.,1.);
    return s*s*(3.-2.*s);
  }
  void advance() {
    const double t = world->SimTime().Double() - settle;
    const double ramp = ease(std::min(t,duration-t)/(period*1.25));
    for (int i=0;i<4;i++) {
      double p = std::fmod(std::max(t,0.)/period+((i==1||i==2)?.5:0.),1.);
      // Feet retract during support; cubic swing matches speeds at both ends.
      double x = stride*(0.5*duty-p), z=0.;
      if(p>duty) {
        const double u=(p-duty)/(1.-duty);
        x += stride*ease(u);
        z=height*std::pow(std::sin(M_PI*u),2);
      }
      constexpr double a=0.20,b=0.21012;
      x=x*ramp+(b-a)*std::sin(.65);
      double down=(a+b)*std::cos(.65)-z*ramp;
      const double knee=std::acos(std::clamp((x*x+down*down-a*a-b*b)/(2*a*b),-1.,1.));
      const double hip=std::atan2(x,down)-std::atan2(b*std::sin(knee),a+b*std::cos(knee));
      const double qd[]={0.,hip+.65,knee-1.30};
      for(int k=0;k<3;k++) {
        // Superimpose a bounded joint torque on the original 110 Nm/rad
        // biased spring and 3 Nms/rad implicit damper. No root actuation.
        auto &joint = j[i][k];
        double tau=110.*qd[k]+kp*(qd[k]-joint->Position(0));
        double lim=joint->GetEffortLimit(0);
        command[i][k]=std::clamp(tau,-lim,lim);
        joint->SetForce(0,command[i][k]);
      }
    }
  }
  void sample() {
    const double t = world->SimTime().Double();
    if(t>settle+duration+2.+1e-7 || !log.is_open()) return;
    bool touch[4]={}, other=false;
    for(unsigned n=0;n<cm->GetContactCount();n++) {
      const auto *c=cm->GetContact(n);
      if(!c || !c->count) continue;
      for(auto *col : {c->collision1,c->collision2}) {
        if(!col || col->GetLink()->GetModel()!=model) continue;
        bool isFoot=false;
        for(int i=0;i<4;i++) if(col->GetLink()==foot[i]) {
          touch[i]=true; isFoot=true;
        }
        if(!isFoot) other=true;
      }
    }
    const auto pose=model->WorldPose();
    const auto vel=model->WorldLinearVel();
    log<<t<<','<<pose.Pos().X()<<','<<pose.Pos().Y()<<','<<pose.Pos().Z()
       <<','<<pose.Rot().Roll()<<','<<pose.Rot().Pitch()<<','<<pose.Rot().Yaw()
       <<','<<vel.X()<<','<<vel.Y()<<','<<vel.Z()<<','<<other;
    for(int i=0;i<4;i++) {
      const auto f=foot[i]->WorldPose().Pos();
      log<<','<<touch[i]<<','<<f.X()<<','<<f.Y()<<','<<f.Z();
      for(int k=0;k<3;k++) log<<','<<j[i][k]->Position(0)<<','<<command[i][k];
    }
    log<<'\n';
    if(world->Iterations()%100==0) log.flush();
    if(t+1e-7>=settle+duration+2.) log.close();
    const double stops[]={settle,settle+7.81*period,settle+duration+2};
    if(frames && frame<3 && t+1e-7>=stops[frame]) {
      if(log.is_open()) log.flush();
      world->SetPaused(true);
      std::cerr<<"Lite3 frame "<<++frame<<" paused at "<<t<<" s"<<std::endl;
    }
  }
 public:
  void Load(physics::ModelPtr m, sdf::ElementPtr cfg) override {
    model=m; world=m->GetWorld();
    if(cfg->HasElement("frames")) frames=cfg->Get<bool>("frames");
    if(cfg->HasElement("stride")) stride=cfg->Get<double>("stride");
    if(cfg->HasElement("height")) height=cfg->Get<double>("height");
    if(cfg->HasElement("period")) period=cfg->Get<double>("period");
    if(cfg->HasElement("kp")) kp=cfg->Get<double>("kp");
    if(cfg->HasElement("duty")) duty=cfg->Get<double>("duty");
    duration=period*16.;
    log.open("lite3.csv");
    if(!log) throw std::runtime_error("Cannot open lite3.csv");
    log<<std::fixed<<std::setprecision(8);
    log<<"t,x,y,z,roll,pitch,yaw,vx,vy,vz,other_contact";
    for(int i=0;i<4;i++) {
      foot[i]=model->GetLink(leg[i]+"_FOOT");
      if(!foot[i]) throw std::runtime_error("Missing foot");
      for(const char* suffix:{"_contact","_x","_y","_z"}) log<<','<<leg[i]<<suffix;
      const char *names[]={"HipX","HipY","Knee"};
      for(int k=0;k<3;k++) {
        std::string name=leg[i]+"_"+names[k];
        j[i][k]=model->GetJoint(name+"_joint");
        if(!j[i][k]) throw std::runtime_error("Missing "+name);
        log<<','<<name<<"_rad,"<<name<<"_Nm";
      }
    }
    log<<std::endl;
    cm=world->Physics()->GetContactManager();
    cm->SetNeverDropContacts(true);
    start=event::Events::ConnectWorldUpdateBegin([this](const common::UpdateInfo &){ advance(); });
    end=event::Events::ConnectWorldUpdateEnd([this](){ sample(); });
    std::cerr<<"Lite3 joint controller loaded"<<std::endl;
  }
};
GZ_REGISTER_MODEL_PLUGIN(Lite3ParkWalk)
}
