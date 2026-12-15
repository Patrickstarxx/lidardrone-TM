// Client-side observer only. The world, model and every controller stay untouched.
#include <gazebo/gui/GuiPlugin.hh>
#include <gazebo/gui/GuiIface.hh>
#include <gazebo/gui/MainWindow.hh>
#include <gazebo/rendering/Scene.hh>
#include <gazebo/rendering/UserCamera.hh>
#include <gazebo/rendering/Visual.hh>
#include <QDateTime>
#include <QTimer>
#include <QDir>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <unistd.h>

namespace gazebo {
class ParkView final : public GUIPlugin {
  QTimer tick;
  std::ofstream trace;
  bool configured = false;
  unsigned int count = 0;

  void updateCamera() {
    auto camera = gui::get_active_camera();
    auto window = gui::get_main_window();
    if (!camera || !window || !window->isVisible()) return;
    auto scene = camera->GetScene();
    if (!scene || !scene->Initialized() || scene->Name() != "industrial_park") return;
    auto drone = scene->GetVisual("delivery_quad::base_link");
    if (!drone) drone = scene->GetVisual("delivery_quad");
    if (!drone || !drone->GetVisible()) return;
    if (!configured) {
      camera->SetRenderRate(9.0);
      camera->SetJoyPoseControl(false);
      camera->SetJoyTwistControl(false);
      window->showNormal();
      window->resize(1840, 1040);
      window->move(60,65);
      window->setWindowTitle("Gazebo  |  Industrial Park 1.1  |  " + QDir::current().dirName());
      configured = true;
    }
    const auto p = drone->WorldPose().Pos();
    // Only the spectator camera follows the rendered visual. Look NE across the apron.
    const double yaw = 0.66, pitch = 0.135, back = 1.85, lift = 0.46;
    ignition::math::Pose3d view(p.X()-back*std::cos(yaw),p.Y()-back*std::sin(yaw),
                                p.Z()+lift,0.0,pitch,yaw);
    camera->SetWorldPose(view);
    auto c = camera->WorldPose();
    trace << ++count << ',' << QDateTime::currentMSecsSinceEpoch() << ','
          << scene->SimTime().Double() << ',' << getpid() << ',' << window->winId() << ','
          << scene->Name() << ',' << drone->Name() << ','
          << p.X() << ',' << p.Y() << ',' << p.Z() << ','
          << c.Pos().X() << ',' << c.Pos().Y() << ',' << c.Pos().Z() << ','
          << c.Rot().Pitch() << ',' << c.Rot().Yaw() << ','
          << window->width() << ',' << window->height() << std::endl;
  }

 public:
  ParkView() {
    setFixedSize(0,0);
    if (!QFile::exists("live/gui.enabled") || !QFile::exists("private.ns")) return;
    trace.open("live/frames.csv");
    if (!trace) return;
    trace << "frame,wall_ms,scene_s,client_pid,window,world,visual,x,y,z,"
             "camera_x,camera_y,camera_z,pitch,yaw,width,height" << std::endl
          << std::setprecision(14);
    QObject::connect(&tick, &QTimer::timeout, this, [this]() { updateCamera(); });
    tick.start(100);
  }
};
GZ_REGISTER_GUI_PLUGIN(ParkView)
}
