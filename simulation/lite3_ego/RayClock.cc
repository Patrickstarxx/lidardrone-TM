// Read-only timing companion to Classic's gazebo_ros_block_laser.
// Its OnNewLaserScans runs inside RaySensor::UpdateImpl and reads LastUpdateTime
// BEFORE Sensor::Update advances it. ConnectUpdated runs AFTER both time fields
// have been written. Relate that old header to this scan's LastMeasurementTime.
#include <gazebo/common/Plugin.hh>
#include <gazebo/sensors/Sensor.hh>
#include <ros/ros.h>
#include <sensor_msgs/TimeReference.h>
#include <cstdlib>
#include <memory>
#include <string>

namespace gazebo {
class Lite3RayClock final : public SensorPlugin {
  std::weak_ptr<sensors::Sensor> ray;
  std::unique_ptr<ros::NodeHandle> node;
  ros::Publisher stamps;
  common::Time previous;
  event::ConnectionPtr connection;

  void observe() {
    auto sensor = ray.lock();
    if (!sensor) return;
    const auto t = sensor->LastMeasurementTime();
    if (previous > common::Time::Zero && t > previous) {
      sensor_msgs::TimeReference msg;
      msg.header.stamp = ros::Time(t.sec, t.nsec);
      msg.time_ref = ros::Time(previous.sec, previous.nsec);
      msg.source = "block_laser/LastUpdateTime";
      stamps.publish(msg);
    }
    previous = sensor->LastUpdateTime();
  }

 public:
  void Load(sensors::SensorPtr sensor, sdf::ElementPtr) override {
    const char* scene = std::getenv("LITE3_SCENE");
    if (!scene || std::string(scene) != "mid360" || !ros::isInitialized() ||
        !sensor || sensor->Name() != "delivery_ray" || sensor->Type() != "ray") return;
    ray = sensor;
    node.reset(new ros::NodeHandle());
    stamps = node->advertise<sensor_msgs::TimeReference>("/lite3_ego/mid360/time", 8);
    previous = sensor->LastUpdateTime();
    connection = sensor->ConnectUpdated([this]() { observe(); });
  }
};
GZ_REGISTER_SENSOR_PLUGIN(Lite3RayClock)
}  // namespace gazebo
