// Binary contact evidence on a public calibration bench, never an inferred force.
// Every advancing native tick has an explicit observation, independent of whether
// the stock contact system elects to publish anything on transport at that tick.
#include <chrono>
#include <cmath>
#include <cstdint>
#include <iomanip>
#include <iostream>
#include <limits>
#include <locale>
#include <memory>
#include <mutex>
#include <sstream>
#include <stdexcept>
#include <string>

#include <gz/msgs/contacts.pb.h>
#include <gz/msgs/pose_v.pb.h>
#include <gz/plugin/Register.hh>
#include <gz/sim/EntityComponentManager.hh>
#include <gz/sim/Link.hh>
#include <gz/sim/System.hh>
#include <gz/sim/Util.hh>
#include <gz/sim/components/Collision.hh>
#include <gz/sim/components/ContactSensorData.hh>
#include <gz/sim/components/Geometry.hh>
#include <gz/sim/components/Gravity.hh>
#include <gz/sim/components/Link.hh>
#include <gz/sim/components/Model.hh>
#include <gz/sim/components/Name.hh>
#include <gz/sim/components/Pose.hh>
#include <gz/sim/components/World.hh>
#include <gz/transport/Node.hh>
#include <sdf/Box.hh>
#include <sdf/Cylinder.hh>
#include <sdf/Geometry.hh>

namespace duk {
namespace {
namespace sim = gz::sim;
namespace c = gz::sim::components;
namespace msgs = gz::msgs;
using ECM = sim::EntityComponentManager;
using Vec = gz::math::Vector3d;
constexpr const char *kContact = "/duk_touchdown/contact";
constexpr const char *kPose = "/model/wheel/pose";

void emit(const char *kind, const std::string &body) {
  // Stock transport callbacks run on different threads from simulation.
  static std::mutex lock;
  std::lock_guard<std::mutex> guard(lock);
  std::cout << std::string(kind) + " " + body + "\n" << std::flush;
}

std::ostringstream stream() {
  std::ostringstream s;
  s.imbue(std::locale::classic());
  s << std::setprecision(17);
  return s;
}

void require(bool ok, const char *message) {
  if (!ok) throw std::runtime_error(message);
}

std::int64_t stamp(const msgs::Header &h) {
  require(h.has_stamp(), "no source stamp");
  const std::int64_t sec = h.stamp().sec(), ns = h.stamp().nsec();
  constexpr std::int64_t billion = 1000000000;
  require(sec >= 0 && ns >= 0 && ns < billion &&
          sec <= (std::numeric_limits<std::int64_t>::max() - ns) / billion,
          "invalid source stamp");
  return sec * billion + ns;
}

std::string frame(const msgs::Header &h, const char *key) {
  std::string result;
  for (const auto &item : h.data()) {
    if (item.key() != key) continue;
    require(result.empty() && item.value_size() == 1 && !item.value(0).empty(),
            "ambiguous pose frame");
    result = item.value(0);
  }
  require(!result.empty(), "missing pose frame");
  return result;
}

void pairs(std::ostream &s, const msgs::Contacts &m, bool stamped) {
  s << '[';
  for (int i = 0; i < m.contact_size(); ++i) {
    const auto &contact = m.contact(i);
    if (i) s << ',';
    require(contact.has_collision1() && contact.has_collision2(),
            "missing collision label");
    s << '[' << contact.collision1().id() << ',' << contact.collision2().id()
      << ',' << contact.position_size();
    for (const auto &pt : contact.position())
      require(std::isfinite(pt.x()) && std::isfinite(pt.y()) &&
              std::isfinite(pt.z()), "nonfinite contact point");
    // Stock transport labels its own copy of each contact. Do not require
    // simulation-time stamps on the raw ECM message that physics populates.
    if (stamped) s << ',' << stamp(contact.header());
    s << ']';
  }
  s << ']';
}

void onContact(const msgs::Contacts &m) {
  try {
    auto s = stream();
    s << "{\"ns\":" << stamp(m.header()) << ",\"pairs\":";
    pairs(s, m, true);
    s << '}';
    emit("DUK_TOUCHDOWN_CONTACT", s.str());
  } catch (const std::exception &ex) { emit("DUK_TOUCHDOWN_ERROR", ex.what()); }
}

void onPose(const msgs::Pose_V &m) {
  try {
    // This single-model topic must not silently accept an unrelated subtree.
    require(m.pose_size() == 1, "expected only the registered model pose");
    const msgs::Pose *model = nullptr;
    for (const auto &p : m.pose()) {
      if (p.name() != "wheel") continue;
      require(model == nullptr, "duplicate wheel pose");
      model = &p;
    }
    require(model && model->has_position() && model->has_orientation(),
            "missing wheel model pose");
    require(frame(model->header(), "frame_id") == "touchdown" &&
            frame(model->header(), "child_frame_id") == "wheel",
            "wheel pose not expressed in world");
    const auto ns = stamp(model->header());
    require(!m.header().has_stamp() || stamp(m.header()) == ns,
            "conflicting batch source stamp");
    for (const auto &entry : m.header().data())
      require(entry.key() != "frame_id" && entry.key() != "child_frame_id",
              "unexpected batch frame over a nested model pose");
    require(!model->position().has_header() && !model->orientation().has_header(),
            "unexpected component frame");
    const auto &p = model->position();
    const auto &q = model->orientation();
    const double q2 = q.w()*q.w() + q.x()*q.x() + q.y()*q.y() + q.z()*q.z();
    require(std::isfinite(p.x()) && std::isfinite(p.y()) && std::isfinite(p.z())
            && std::isfinite(q2) && std::abs(q2 - 1) <= 1e-8, "invalid wheel pose");
    auto s = stream();
    s << "{\"ns\":" << ns << ",\"z_m\":" << p.z() << '}';
    emit("DUK_TOUCHDOWN_POSE", s.str());
  } catch (const std::exception &ex) { emit("DUK_TOUCHDOWN_ERROR", ex.what()); }
}

template <typename Tag>
sim::Entity child(const ECM &ecm, sim::Entity parent, const char *name) {
  const auto hits = ecm.ChildrenByComponents(parent, Tag(), c::Name(name));
  require(hits.size() == 1 && ecm.Component<c::Pose>(hits.front()),
          "missing, ambiguous or unposed entity in benchmark hierarchy");
  return hits.front();
}

}  // namespace

class TouchdownObserver final : public gz::sim::System, public gz::sim::ISystemConfigure,
                                public gz::sim::ISystemPreUpdate,
                                public gz::sim::ISystemPostUpdate {
  gz::transport::Node node;
  sim::Entity world{}, wheel{}, body{}, tire{}, floor{};
  bool initialized{false}, failed{false};

  void fail(const std::exception &ex) {
    failed = true;
    emit("DUK_TOUCHDOWN_ERROR", ex.what());
  }

 public:
  void Configure(const sim::Entity &entity, const std::shared_ptr<const sdf::Element> &,
                 ECM &ecm, sim::EventManager &) override {
    try {
      require(ecm.Component<c::World>(entity) &&
              ecm.ComponentData<c::Name>(entity) == "touchdown",
              "observer must be attached to the touchdown world");
      world = entity;
      require(node.Subscribe(kContact, &onContact) && node.Subscribe(kPose, &onPose),
              "typed subscriptions failed");
      emit("DUK_TOUCHDOWN_SUBSCRIBED",
           "{\"contact\":\"/duk_touchdown/contact\",\"pose\":\"/model/wheel/pose\"}");
    } catch (const std::exception &ex) { fail(ex); }
  }

  void PreUpdate(const sim::UpdateInfo &, ECM &ecm) override {
    if (initialized || failed) return;
    try {
      require(ecm.EntitiesByComponents(c::Collision()).size() == 2,
              "single-wheel public study requires exactly two collisions");
      wheel = child<c::Model>(ecm, world, "wheel");
      body = child<c::Link>(ecm, wheel, "body");
      tire = child<c::Collision>(ecm, body, "tire");
      // The independent model Pose_V and collision reading must describe the
      // same point. Equality of their z coordinates alone cannot show this.
      require(ecm.Component<c::Pose>(body)->Data().Pos().Length() < 1e-12 &&
              ecm.Component<c::Pose>(tire)->Data().Pos().Length() < 1e-12,
              "model, link and wheel collision origins must coincide");
      const auto ground = child<c::Model>(ecm, world, "ground");
      floor = child<c::Collision>(ecm, child<c::Link>(ecm, ground, "body"), "floor");
      sim::Link(body).EnableVelocityChecks(ecm);
      initialized = true;
    } catch (const std::exception &ex) { fail(ex); }
  }

  void PostUpdate(const sim::UpdateInfo &info, const ECM &ecm) override {
    if (failed) return;
    try {
      require(info.dt >= std::chrono::steady_clock::duration::zero(),
              "simulation rewind during capture");
      if (info.paused) return;
      using std::chrono::duration_cast;
      using std::chrono::nanoseconds;
      const auto ns = duration_cast<nanoseconds>(info.simTime).count();
      const auto dt = duration_cast<nanoseconds>(info.dt).count();
      require(initialized && dt > 0 && ns > 0 && info.iterations > 0,
              "non-advancing or unavailable active native tick");
      const auto *wg = ecm.Component<c::Geometry>(tire);
      const auto *fg = ecm.Component<c::Geometry>(floor);
      const auto *relative = ecm.Component<c::Pose>(tire);
      require(wg && fg && relative, "missing observed geometry");
      const auto *cyl = wg->Data().CylinderShape();
      const auto *box = fg->Data().BoxShape();
      require(cyl && box, "expected a cylinder and a finite box");
      const auto tp = sim::worldPose(tire, ecm), fp = sim::worldPose(floor, ecm);
      const auto gravity = ecm.ComponentData<c::Gravity>(world);
      const auto axis = tp.Rot().RotateVector(Vec::UnitZ);
      require(gravity && gravity->IsFinite() && std::abs(gravity->X()) < 1e-10 &&
              std::abs(gravity->Y()) < 1e-10 && tp.Pos().IsFinite() &&
              fp.Pos().IsFinite() && axis.IsFinite() &&
              std::abs(axis.Length() - 1.) < 1e-8 &&
              (fp.Rot().RotateVector(Vec::UnitX) - Vec::UnitX).Length() < 1e-8 &&
              (fp.Rot().RotateVector(Vec::UnitZ) - Vec::UnitZ).Length() < 1e-8,
              "invalid pose, gravity or non-axis-aligned floor");
      const auto size = box->Size();
      require(size.IsFinite() && size.Min() > 0 && std::isfinite(cyl->Radius()) &&
              std::isfinite(cyl->Length()) && cyl->Radius() > 0 && cyl->Length() > 0,
              "invalid shape dimensions");
      const auto velocity = sim::Link(body).WorldLinearVelocity(ecm, relative->Data().Pos());
      require(velocity && velocity->IsFinite(), "missing wheel center velocity");
      const auto *contacts = ecm.Component<c::ContactSensorData>(tire);
      auto s = stream();
      s << "{\"ns\":" << ns << ",\"dt_ns\":" << dt << ",\"iteration\":" << info.iterations
        << ",\"wheel_id\":" << tire << ",\"ground_id\":" << floor
        << ",\"wheel_model_id\":" << wheel
        << ",\"component_present\":" << (contacts ? "true" : "false") << ",\"pairs\":";
      if (contacts) pairs(s, contacts->Data(), false); else s << "null";
      s << ",\"x_m\":" << tp.Pos().X() << ",\"y_m\":" << tp.Pos().Y()
        << ",\"z_m\":" << tp.Pos().Z() << ",\"vz_m_s\":" << velocity->Z()
        << ",\"axis_z\":" << axis.Z() << ",\"radius_m\":" << cyl->Radius()
        << ",\"width_m\":" << cyl->Length() << ",\"ground_x_m\":" << fp.Pos().X()
        << ",\"ground_y_m\":" << fp.Pos().Y() << ",\"ground_size_x_m\":" << size.X()
        << ",\"ground_size_y_m\":" << size.Y()
        << ",\"ground_top_z_m\":" << fp.Pos().Z() + size.Z()/2
        << ",\"gravity_z_m_s2\":" << gravity->Z()
        << ",\"gz_sim_build\":\"" << DUK_GZ_VERSION << "\"}";
      emit("DUK_TOUCHDOWN_ECM", s.str());
    } catch (const std::exception &ex) { fail(ex); }
  }
};
}  // namespace duk

GZ_ADD_PLUGIN(duk::TouchdownObserver, gz::sim::System, gz::sim::ISystemConfigure,
              gz::sim::ISystemPreUpdate, gz::sim::ISystemPostUpdate)
