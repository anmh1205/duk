// Public calibration bench: observe ECM collision components, never visuals.
#include <chrono>
#include <cmath>
#include <iomanip>
#include <iostream>
#include <locale>
#include <sstream>
#include <stdexcept>
#include <string>

#include <gz/plugin/Register.hh>
#include <gz/sim/EntityComponentManager.hh>
#include <gz/sim/System.hh>
#include <gz/sim/Util.hh>
#include <gz/sim/components/Collision.hh>
#include <gz/sim/components/Geometry.hh>
#include <gz/sim/components/Link.hh>
#include <gz/sim/components/Model.hh>
#include <gz/sim/components/Name.hh>
#include <gz/sim/components/Pose.hh>
#include <gz/sim/components/World.hh>
#include <sdf/Cylinder.hh>
#include <sdf/Geometry.hh>
#include <sdf/Plane.hh>

namespace duk {
namespace sim = gz::sim;
namespace c = gz::sim::components;
using ECM = sim::EntityComponentManager;
using Vec = gz::math::Vector3d;

template <typename Tag>
sim::Entity child(const ECM &ecm, sim::Entity parent, const char *name) {
  const auto hits = ecm.ChildrenByComponents(parent, Tag(), c::Name(name));
  if (hits.size() != 1 || !ecm.Component<c::Pose>(hits.front()))
    throw std::runtime_error(std::string("missing, ambiguous or unposed: ") + name);
  return hits.front();
}

void vector(std::ostream &s, const Vec &v) {
  if (!std::isfinite(v.X()) || !std::isfinite(v.Y()) || !std::isfinite(v.Z()))
    throw std::runtime_error("nonfinite vector");
  s << '[' << v.X() << ',' << v.Y() << ',' << v.Z() << ']';
}

void direction(std::ostream &s, const Vec &v) {
  if (!std::isfinite(v.Length()) || std::abs(v.Length() - 1.) > 1e-9)
    throw std::runtime_error("direction is not unit length");
  vector(s, v);
}

void shape(std::ostream &s, const ECM &ecm, sim::Entity world,
           const char *modelName, const char *linkName, const char *shapeName,
           bool plane) {
  const auto model = child<c::Model>(ecm, world, modelName);
  const auto link = child<c::Link>(ecm, model, linkName);
  const auto collision = child<c::Collision>(ecm, link, shapeName);
  const auto *g = ecm.Component<c::Geometry>(collision);
  if (!g) throw std::runtime_error("collision geometry is missing");
  const auto &geom = g->Data();
  const auto pose = sim::worldPose(collision, ecm);
  const auto &q = pose.Rot();
  const double norm2 = q.W()*q.W() + q.X()*q.X() + q.Y()*q.Y() + q.Z()*q.Z();
  if (!std::isfinite(norm2) || std::abs(norm2 - 1) > 1e-9)
    throw std::runtime_error("invalid collision orientation");

  s << "{\"scope\":\"" << modelName << "::" << linkName << "::" << shapeName
    << "\",\"entity_id\":" << collision << ",\"position_world_m\":";
  vector(s, pose.Pos());
  s << ",\"quaternion_world_wxyz\":[" << q.W() << ',' << q.X() << ','
    << q.Y() << ',' << q.Z() << ']';
  if (plane) {
    const auto *p = geom.PlaneShape();
    if (geom.Type() != sdf::GeometryType::PLANE || !p)
      throw std::runtime_error("ground is not a plane");
    s << ",\"kind\":\"plane\",\"normal_world\":";
    direction(s, q.RotateVector(p->Normal()));
  } else {
    const auto *cyl = geom.CylinderShape();
    if (geom.Type() != sdf::GeometryType::CYLINDER || !cyl)
      throw std::runtime_error("wheel is not a cylinder");
    const double r = cyl->Radius(), l = cyl->Length();
    if (!(r > 0 && l > 0) || !std::isfinite(r) || !std::isfinite(l))
      throw std::runtime_error("invalid cylinder dimensions");
    s << ",\"kind\":\"cylinder\",\"radius_m\":" << r << ",\"length_m\":" << l
      << ",\"axis_world\":";
    direction(s, q.RotateVector(Vec::UnitZ));
  }
  s << '}';
}

class CollisionObserver final : public sim::System, public sim::ISystemPostUpdate {
  bool done{false};

 public:
  void PostUpdate(const sim::UpdateInfo &info, const ECM &ecm) override {
    const auto ns = std::chrono::duration_cast<std::chrono::nanoseconds>(info.simTime).count();
    if (done || info.paused || ns <= 0 || info.iterations == 0) return;
    done = true;
    try {
      const auto worlds = ecm.EntitiesByComponents(c::World(), c::Name("duk_collision_bench"));
      if (worlds.size() != 1) throw std::runtime_error("expected exactly one target world");
      std::ostringstream s;
      s.imbue(std::locale::classic());
      s << std::setprecision(17)
        << "{\"schema\":\"duk.gazebo.ecm-collision.v1\",\"source\":\"PostUpdate.ECM\","
        << "\"gz_sim_build_version\":\"" << DUK_GZ_VERSION << "\",\"world\":\"duk_collision_bench\","
        << "\"iteration\":" << info.iterations << ",\"sim_time_ns\":" << ns << ",\"left\":";
      shape(s, ecm, worlds.front(), "test_rig", "left_link", "left_cylinder", false);
      s << ",\"right\":";
      shape(s, ecm, worlds.front(), "test_rig", "right_link", "right_cylinder", false);
      s << ",\"ground\":";
      shape(s, ecm, worlds.front(), "test_ground", "plane_link", "support_plane", true);
      s << '}';
      std::cout << "DUK_COLLISION_SNAPSHOT " << s.str() << std::endl;
    } catch (const std::exception &ex) {
      std::cerr << "DUK_COLLISION_ERROR " << ex.what() << std::endl;
    }
  }
};
}  // namespace duk

GZ_ADD_PLUGIN(duk::CollisionObserver, gz::sim::System, gz::sim::ISystemPostUpdate)
