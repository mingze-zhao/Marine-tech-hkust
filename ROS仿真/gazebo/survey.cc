#include <array>
#include <fstream>
#include <vector>
#include <algorithm>
#include <cmath>
#include <random>
#include <string>
#include <gazebo/gazebo.hh>
#include <gazebo/physics/physics.hh>
#include <gazebo/physics/RayShape.hh>
#include <gazebo/common/Plugin.hh>
#include <ros/ros.h>
#include <ros/callback_queue.h>
#include <nav_msgs/Odometry.h>
#include <sensor_msgs/PointCloud.h>
#include <sensor_msgs/Imu.h>
#include <geometry_msgs/TwistWithCovarianceStamped.h>
#include <std_msgs/UInt8.h>
#include <std_msgs/String.h>
#include <Eigen/Dense>

namespace {
using V = ignition::math::Vector3d;
using Q = ignition::math::Quaterniond;
using Pose = ignition::math::Pose3d;

template <typename Msg> void put(Msg &m, const V &v) { m.x=v.X(); m.y=v.Y(); m.z=v.Z(); }
void put(geometry_msgs::Quaternion &m, const Q &q) {m.x=q.X();m.y=q.Y();m.z=q.Z();m.w=q.W();}

Pose target(double t) {
  // A smooth 120 s orbit of the wreck. The ROV crabs into the turn to inspect its side.
  const double seconds=std::clamp(t-5.,0.,120.);
  auto ramp_distance=[](double w){return .5*(w-3.*std::sin(M_PI*w/3.)/M_PI);};
  double along=seconds<3.?ramp_distance(seconds):(seconds<=117.?seconds-1.5:117.-ramp_distance(120.-seconds));
  const double phi=2*M_PI*along/117.;
  const double ramp=std::clamp((t-5.)/4.,0.,1.);
  const double x=18*std::sin(phi)*ramp, y=12*(1-std::cos(phi))*ramp;
  const double z=2+ramp*(.28*(1-std::cos(2*phi))+.70*(1-std::cos(phi)));
  const double gaze=std::atan2(9.5-y,4.0-x);
  const double ease=ramp*ramp*(3-2*ramp);
  const double finish=std::clamp((125.-t)/4.,0.,1.);
  return Pose(x,y,z, .035*std::sin(2*phi), .07*std::sin(phi),
              gaze*ease*finish);
}

class Survey : public gazebo::ModelPlugin {
  gazebo::physics::ModelPtr model;
  gazebo::physics::LinkPtr body;
  gazebo::physics::WorldPtr world;
  gazebo::physics::RayShapePtr ray;
  gazebo::event::ConnectionPtr update;
  std::unique_ptr<ros::NodeHandle> node;
  ros::CallbackQueue queue;
  ros::Publisher imu_pub,truth_pub,beams_pub,vel_pub,hits_pub;
  ros::Subscriber mask_sub;
  int mask_override=-1;
  std::string scenario;
  bool cannon=false;
  struct Waypoint {double t, x, y, z, roll, pitch, yaw;};
  std::vector<Waypoint> cave_route;
  Pose cave_pose(double t) const {
    auto upper=std::lower_bound(cave_route.begin(),cave_route.end(),t,
        [](const Waypoint &p,double value){return p.t<value;});
    if(upper==cave_route.end())upper=std::prev(cave_route.end());
    const auto &b=*upper,&a=upper==cave_route.begin()?b:*std::prev(upper);
    const double u=a.t==b.t?0.:std::clamp((t-a.t)/(b.t-a.t),0.,1.);
    auto mix=[u](double a,double b){return a+u*(b-a);};
    return Pose(mix(a.x,b.x),mix(a.y,b.y),mix(a.z,b.z),mix(a.roll,b.roll),mix(a.pitch,b.pitch),mix(a.yaw,b.yaw));
  }
  double start=0, last_update=0, last_imu=-1,last_beam=-1,last_truth=-1;
  V prev_velocity;
  std::mt19937 rng{5220};
  std::normal_distribution<double> normal{0.,1.};
  const std::array<V,4> dirs={V(.5,0,-std::sqrt(.75)),V(-.5,0,-std::sqrt(.75)),V(0,.5,-std::sqrt(.75)),V(0,-.5,-std::sqrt(.75))};
  void mask(const std_msgs::UInt8::ConstPtr &msg) { mask_override=msg->data<=15?msg->data:-1; }
  int valid_mask(double t) const {
    if(mask_override>=0)return mask_override;
    if(t<45 || t>=85)return 15;
    if(scenario=="gap40")return 0;
    if(scenario=="fore_aft")return 3;
    if(scenario=="port_starboard")return 12;
    return 15;
  }
public:
  void Load(gazebo::physics::ModelPtr m,sdf::ElementPtr sdf) override {
    model=m;body=m->GetLink("base_link");world=m->GetWorld();
    scenario=sdf->Get<std::string>("scenario");
    cannon=sdf->HasElement("mission") && sdf->Get<std::string>("mission")=="cannon_station";
    if(sdf->HasElement("waypoints")){
      std::ifstream input(sdf->Get<std::string>("waypoints"));Waypoint p;
      while(input>>p.t>>p.x>>p.y>>p.z>>p.roll>>p.pitch>>p.yaw)cave_route.push_back(p);
      if(cave_route.empty()){gzerr<<"No readable cave waypoints\n"; return;}
    }
    ray=boost::dynamic_pointer_cast<gazebo::physics::RayShape>(
        world->Physics()->CreateShape("ray",gazebo::physics::CollisionPtr()));
    if(!ros::isInitialized()||!body||!ray) {gzerr<<"Survey plugin needs gazebo_ros, base_link and ODE ray support\n"; return;}
    node.reset(new ros::NodeHandle);node->setCallbackQueue(&queue);
    imu_pub=node->advertise<sensor_msgs::Imu>("/imu/data",10);
    truth_pub=node->advertise<nav_msgs::Odometry>("/ground_truth/odom",10);
    beams_pub=node->advertise<sensor_msgs::PointCloud>("/dvl/beams",10);
    vel_pub=node->advertise<geometry_msgs::TwistWithCovarianceStamped>("/dvl/velocity",10);
    hits_pub=node->advertise<std_msgs::String>("/dvl/hit_entities",5);
    mask_sub=node->subscribe("/dvl/beam_mask",1,&Survey::mask,this);
    start=world->SimTime().Double();last_update=start;
    update=gazebo::event::Events::ConnectWorldUpdateBegin([this](const gazebo::common::UpdateInfo &){tick();});
  }
private:
  void tick(){
    double now=world->SimTime().Double(),dt=world->Physics()->GetMaxStepSize();
    if(now<last_update){start=now;last_imu=last_beam=last_truth=-1;prev_velocity=V::Zero;}
    last_update=now;queue.callAvailable(ros::WallDuration(0));
    double t=now-start;
    Pose pose=body->WorldPose();
    // Prescribe a body twist from the target path. Gazebo ODE integrates the dynamic link.
    Pose next=cannon?Pose(.09*std::sin(std::max(0.,t-5.)*.22),0,2,0,.60,0):(cave_route.empty()?target(t+dt):cave_pose(t+dt));
    V v=(next.Pos()-pose.Pos())/dt;
    Q dq=next.Rot()*pose.Rot().Inverse();dq.Normalize();
    if(dq.W()<0)dq=Q(-dq.W(),-dq.X(),-dq.Y(),-dq.Z());
    V qv(dq.X(),dq.Y(),dq.Z());double nv=qv.Length();
    V w=nv>1e-10?qv*(2.*std::atan2(nv,dq.W())/(nv*dt)):V::Zero;
    // Bounded feedback prevents impulses on contact.
    if(v.Length()>1.8)v=v.Normalized()*1.8;
    if(w.Length()>1.4)w=w.Normalized()*1.4;
    body->SetLinearVel(v);body->SetAngularVel(w);
    V vb=pose.Rot().RotateVectorReverse(v),wb=pose.Rot().RotateVectorReverse(w);
    ros::Time stamp;stamp.fromSec(now);
    if(now-last_imu>=.02-1e-8){
      double delta=now-last_imu;
      V a=last_imu<0?V::Zero:(v-prev_velocity)/delta;
      V proper=pose.Rot().RotateVectorReverse(a-world->Gravity());
      sensor_msgs::Imu out;out.header.stamp=stamp;out.header.frame_id="imu_link";
      out.orientation_covariance[0]=-1;
      put(out.angular_velocity,wb+V(.0004+.002*normal(rng),-.0002+.002*normal(rng),.0003+.002*normal(rng)));
      put(out.linear_acceleration,proper+V(.009+.02*normal(rng),-.006+.02*normal(rng),.005+.02*normal(rng)));
      for(int i:{0,4,8}){out.angular_velocity_covariance[i]=4e-6;out.linear_acceleration_covariance[i]=.0004;}
      imu_pub.publish(out);last_imu=now;prev_velocity=v;
    }
    if(now-last_truth>=.05-1e-8){
      nav_msgs::Odometry o;o.header.frame_id="world";o.header.stamp=stamp;o.child_frame_id="base_link";
      put(o.pose.pose.position,pose.Pos());put(o.pose.pose.orientation,pose.Rot());
      put(o.twist.twist.linear,vb);put(o.twist.twist.angular,wb);truth_pub.publish(o);last_truth=now;
    }
    if(now-last_beam>=.10-1e-8){publish_beams(t,stamp,pose,vb,wb);last_beam=now;}
  }
  void publish_beams(double t,ros::Time stamp,const Pose &pose,const V &vb,const V &wb){
    sensor_msgs::PointCloud c;c.header.stamp=stamp;c.header.frame_id="base_link";
    c.channels.resize(3);c.channels[0].name="radial_velocity";c.channels[1].name="range";c.channels[2].name="valid";
    const V lever(0,0,-.17),origin=pose.Pos()+pose.Rot().RotateVector(lever);
    V head=vb+wb.Cross(lever);int bits=valid_mask(t),n=0;
    Eigen::Matrix3d a=Eigen::Matrix3d::Zero();Eigen::Vector3d b=Eigen::Vector3d::Zero();
    std_msgs::String entities;
    for(int i=0;i<4;i++){
      V wdir=pose.Rot().RotateVector(dirs[i]);
      ray->SetPoints(origin,origin+6*wdir);double range;std::string hit;
      ray->GetIntersection(range,hit);
      const bool echo=!hit.empty() && range>.025 && range<5.8 && hit.find(model->GetName()+"::")!=0;
      const bool valid=echo && (bits&(1<<i));
      if(i)entities.data+=",";
      entities.data+=echo?hit:"none";
      const float radial=valid?head.Dot(dirs[i])+.010*normal(rng):std::numeric_limits<float>::quiet_NaN();
      geometry_msgs::Point32 p;put(p,dirs[i]);c.points.push_back(p);
      c.channels[0].values.push_back(radial);
      c.channels[1].values.push_back(echo?range:std::numeric_limits<float>::quiet_NaN());
      c.channels[2].values.push_back(valid?1:0);
      if(valid){Eigen::Vector3d d(dirs[i].X(),dirs[i].Y(),dirs[i].Z());a+=d*d.transpose();b+=d*radial;++n;}
    }
    beams_pub.publish(c);hits_pub.publish(entities);
    if(n>=3){
      auto inv=a.inverse().eval();Eigen::Vector3d vel=inv*b;
      geometry_msgs::TwistWithCovarianceStamped out;out.header=c.header;out.header.frame_id="dvl_link";
      put(out.twist.twist.linear,V(vel.x(),vel.y(),vel.z()));
      for(int i=0;i<3;i++)for(int j=0;j<3;j++)out.twist.covariance[i*6+j]=.0001*inv(i,j);
      for(int i:{21,28,35})out.twist.covariance[i]=1e6;
      vel_pub.publish(out);
    }
  }
};
GZ_REGISTER_MODEL_PLUGIN(Survey)
}
