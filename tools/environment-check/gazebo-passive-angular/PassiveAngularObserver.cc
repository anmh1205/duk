// Passive contact observation only. The seven dynamic links exclude the floor.
// The only ECM components this system requests are native velocity/pose reports.
#include <array>
#include <cerrno>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdint>
#include <iomanip>
#include <iterator>
#include <locale>
#include <map>
#include <memory>
#include <optional>
#include <set>
#include <sstream>
#include <stdexcept>
#include <string>
#include <sys/stat.h>
#include <unistd.h>

#include <gz/msgs/contacts.pb.h>
#include <gz/plugin/Register.hh>
#include <gz/sim/EntityComponentManager.hh>
#include <gz/sim/Link.hh>
#include <gz/sim/System.hh>
#include <gz/sim/components/ChildLinkName.hh>
#include <gz/sim/components/Collision.hh>
#include <gz/sim/components/ContactSensorData.hh>
#include <gz/sim/components/DetachableJoint.hh>
#include <gz/sim/components/ExternalWorldWrenchCmd.hh>
#include <gz/sim/components/Gravity.hh>
#include <gz/sim/components/Inertial.hh>
#include <gz/sim/components/Joint.hh>
#include <gz/sim/components/JointForceCmd.hh>
#include <gz/sim/components/JointVelocityCmd.hh>
#include <gz/sim/components/JointType.hh>
#include <gz/sim/components/Link.hh>
#include <gz/sim/components/Model.hh>
#include <gz/sim/components/Name.hh>
#include <gz/sim/components/ParentLinkName.hh>
#include <gz/sim/components/Static.hh>
#include <gz/sim/components/World.hh>
#include <gz/sim/components/Pose.hh>

namespace duk {
namespace {
namespace sim = gz::sim;
namespace c = sim::components;
using ECM = sim::EntityComponentManager;
using Entity = sim::Entity;
using Vec = gz::math::Vector3d;
constexpr const char *names[] = {
    "base_link", "link_0", "link_1", "link_2", "link_3", "link_4", "dummy_link"};

void require(bool ok, const char *why) {
  if (!ok) throw std::runtime_error(why);
}

template <typename Tag>
Entity child(const ECM &ecm, Entity parent, const std::string &name) {
  const auto hits = ecm.ChildrenByComponents(parent, Tag(), c::Name(name));
  require(hits.size() == 1, "missing or ambiguous named entity");
  return hits.front();
}

void vector(std::ostream &o, const Vec &v) {
  require(v.IsFinite(), "nonfinite vector");
  o << '[' << v.X() << ',' << v.Y() << ',' << v.Z() << ']';
}

void quaternion(std::ostream &o, const gz::math::Quaterniond &q) {
  const double norm2 = q.W()*q.W() + q.X()*q.X() + q.Y()*q.Y() + q.Z()*q.Z();
  require(std::isfinite(norm2) && std::abs(norm2 - 1.) < 1e-8,
          "invalid native quaternion");
  o << '[' << q.W() << ',' << q.X() << ',' << q.Y() << ',' << q.Z() << ']';
}

std::ostringstream json() {
  std::ostringstream out;
  out.imbue(std::locale::classic());
  out << std::setprecision(17);
  return out;
}

// With >PIPE_BUF bytes per tick, a pipe is not an atomic record transport.
// The runner directs server stdout/stderr straight to a fresh regular file.
// A single regular-file write plus stdio locking prevents fragmented records.
void emit(const std::string &msg) {
  require(!msg.empty() && msg.size() <= 65536 && msg.back() == '\n',
          "oversized or unterminated observation row");
  struct stat st{};
  const int fd = ::fileno(stdout);
  require(::fstat(fd, &st) == 0 && S_ISREG(st.st_mode), "stdout must be a regular run log");
  ::flockfile(stdout);
  ssize_t sent = -1;
  if (std::fflush(stdout) == 0) {
    do { sent = ::write(fd, msg.data(), msg.size()); } while (sent < 0 && errno == EINTR);
  }
  ::funlockfile(stdout);
  require(sent == static_cast<ssize_t>(msg.size()), "incomplete observation log write");
}

Vec raw(const gz::msgs::Vector3d &v) {
  require(!v.has_header(), "unexpected frame metadata on vector");
  return Vec{v.x(), v.y(), v.z()};
}

// The pinned exporter may include a scoped collision name but never assigns
// an alternate frame, world, or per-wrench body slot. Do not discard
// contradictory metadata while replacing native IDs with the fixture labels.
bool matchesCollision(const gz::msgs::Entity &e, Entity id, const char *name) {
  return !e.has_header() && e.id() == id &&
         (e.name().empty() || e.name() == name) &&
         (e.type() == gz::msgs::Entity::NONE || e.type() == gz::msgs::Entity::COLLISION);
}

void contacts(std::ostream &o, const ECM &ecm, Entity tire, Entity floor) {
  const auto *sensor = ecm.Component<c::ContactSensorData>(tire);
  require(sensor && !sensor->Data().has_header() && sensor->Data().contact_size() <= 1,
          "missing native contact observation or unexpected manifold");
  o << '[';
  if (sensor->Data().contact_size()) {
    const auto &pair = sensor->Data().contact(0);
    require(!pair.has_header() && !pair.has_world() && pair.has_collision1() &&
            pair.has_collision2() &&
            matchesCollision(pair.collision1(), tire, "closed_loop_demo_model::link_4::tire") &&
            matchesCollision(pair.collision2(), floor, "ground::body::floor"),
            "unexpected watched collision identity");
    const int n = pair.position_size();
    require(n > 0 && n <= 64 && n == pair.normal_size() && n == pair.wrench_size() &&
            n == pair.depth_size(), "incomplete native point manifold");
    std::set<std::array<double, 3>> seen;
    for (int i = 0; i < n; ++i) {
      const auto p = raw(pair.position(i));
      const auto normal = raw(pair.normal(i));
      const auto &wrench = pair.wrench(i);
      require(p.IsFinite() && normal.IsFinite() && std::abs(normal.Length() - 1.) < 1e-6 &&
              std::isfinite(pair.depth(i)), "invalid world contact geometry");
      require(seen.insert({p.X(), p.Y(), p.Z()}).second, "ambiguous duplicate contact point");
      require(!wrench.has_header() && wrench.body_1_name().empty() && wrench.body_2_name().empty() &&
              wrench.body_1_id() == 0u && wrench.body_2_id() == 0u &&
              wrench.has_body_1_wrench() && wrench.has_body_2_wrench(),
              "missing native force pair");
      const auto &a = wrench.body_1_wrench();
      const auto &b = wrench.body_2_wrench();
      require(!a.has_header() && !b.has_header() && a.has_force() && b.has_force() &&
              !a.has_torque() && !b.has_torque() && !a.has_force_offset() && !b.has_force_offset(),
              "unexpected contact wrench representation");
      const Vec f1 = raw(a.force()), f2 = raw(b.force());
      require(f1.IsFinite() && f2.IsFinite() && f1.X() == -f2.X() &&
              f1.Y() == -f2.Y() && f1.Z() == -f2.Z(), "invalid opposite body forces");

      // gz-sim8 reindexes both native shapes by the watched collision; these
      // labels identify serialized slots, not independently observed DART sides.
      // Its 8.15.0 Physics::UpdateCollisions serializes no free torque channel.
      if (i) o << ',';
      o << "{\"body1\":\"closed_loop_demo_model::link_4::tire\","
           "\"body2\":\"ground::body::floor\",\"p\":";
      vector(o, p); o << ",\"n\":"; vector(o, normal);
      o << ",\"f1\":"; vector(o, f1); o << ",\"f2\":"; vector(o, f2);
      o << ",\"tau1\":null,\"depth\":" << pair.depth(i) << '}';
    }
  }
  o << ']';  // [] specifically means a present and empty ECM component.
}

struct Stamp {
  std::uint64_t step;
  std::int64_t endNs, dtNs;
};

Stamp stamp(const sim::UpdateInfo &info) {
  using namespace std::chrono;
  const auto end = duration_cast<nanoseconds>(info.simTime).count();
  const auto dt = duration_cast<nanoseconds>(info.dt).count();
  require(!info.paused && info.iterations > 0 && end >= dt && dt > 0, "invalid advancing step");
  return {info.iterations, end, dt};
}
}  // namespace

class PassiveAngularObserver final : public sim::System, public sim::ISystemConfigure,
    public sim::ISystemPreUpdate, public sim::ISystemPostUpdate {
  Entity world{sim::kNullEntity}, model{sim::kNullEntity}, tire{sim::kNullEntity}, floor{sim::kNullEntity};
  std::map<std::string, Entity> ids;
  bool passive{false}, ready{false}, failed{false};
  std::optional<Stamp> before;
  std::string pre;

  void fail(const std::exception &e) {
    failed = true;
    std::fprintf(stderr, "[duk-passive-error] %s\n", e.what());
    std::fflush(stderr);
  }

  void joint(const ECM &ecm, const std::string &name, const char *parent,
             const char *link, sdf::JointType type) const {
    const auto id = child<c::Joint>(ecm, model, name);
    require(ecm.ComponentData<c::ParentLinkName>(id) == parent &&
            ecm.ComponentData<c::ChildLinkName>(id) == link &&
            ecm.ComponentData<c::JointType>(id) == type, "unexpected native joint topology");
  }

  void roster(const ECM &ecm) const {
    require(ecm.EntitiesByComponents(c::World()).size() == 1 &&
            ecm.EntitiesByComponents(c::Model()).size() == 2 &&
            ecm.EntitiesByComponents(c::Link()).size() == 8 &&
            ecm.EntitiesByComponents(c::Collision()).size() == 2 &&
            ecm.EntitiesByComponents(c::Joint()).size() == 6 &&
            ecm.ChildrenByComponents(model, c::Link()).size() == 7 &&
            !ecm.HasComponentType(c::ExternalWorldWrenchCmd::typeId) &&
            !ecm.HasComponentType(c::JointForceCmd::typeId) &&
            !ecm.HasComponentType(c::JointVelocityCmd::typeId),
            "unexpected fixture roster or external wrench command");
    if (passive) {
      using T = sdf::JointType;
      joint(ecm, "joint_D0", "base_link", "link_0", T::FIXED);
      joint(ecm, "joint_A0", "link_0", "link_1", T::REVOLUTE);
      joint(ecm, "joint_A", "link_1", "link_2", T::REVOLUTE);
      joint(ecm, "joint_B0", "link_0", "link_3", T::REVOLUTE);
      joint(ecm, "joint_B", "link_3", "link_4", T::REVOLUTE);
      joint(ecm, "joint_C", "link_4", "dummy_link", T::REVOLUTE);
    } else {
      for (std::size_t i = 1; i < std::size(names); ++i)
        joint(ecm, std::string("reference_weld_") + names[i], "base_link", names[i],
              sdf::JointType::FIXED);
    }
  }

  void setup(ECM &ecm) {
    model = child<c::Model>(ecm, world, "closed_loop_demo_model");
    const auto ground = child<c::Model>(ecm, world, "ground");
    require(ecm.ComponentData<c::Static>(model) == false &&
            ecm.ComponentData<c::Static>(ground) == true, "expected free model and static floor");
    passive = !ecm.ChildrenByComponents(model, c::Joint(), c::Name("joint_D0")).empty();
    roster(ecm);
    for (const auto *name : names) {
      const auto id = child<c::Link>(ecm, model, name);
      ids.emplace(name, id);
      sim::Link(id).EnableVelocityChecks(ecm);
    }
    tire = child<c::Collision>(ecm, ids.at("link_4"), "tire");
    floor = child<c::Collision>(ecm, child<c::Link>(ecm, ground, "body"), "floor");
    ready = true;
  }

  void weld(std::ostream &o, const ECM &ecm) const {
    // DetachableJoint is data-bearing: EntitiesByComponents(default joint)
    // compares payload values and does not enumerate its populated instances.
    Entity live = sim::kNullEntity;
    ecm.Each<c::DetachableJoint>(
      [&](const Entity &id, const c::DetachableJoint *component) {
        require(passive && live == sim::kNullEntity && id != sim::kNullEntity,
                "unexpected detachable constraints");
        const auto &w = component->Data();
        require(w.parentLink == ids.at("link_2") && w.childLink == ids.at("dummy_link") &&
                w.jointType == "fixed", "wrong native closing weld");
        live = id;
        return true;
      });
    if (live == sim::kNullEntity) o << "null";
    else o << live;
  }

  std::string state(const ECM &ecm) const {
    auto o = json();
    o << '{';
    bool first = true;
    for (const auto &[name, id] : ids) {
      const sim::Link link(id);
      const auto inertia = ecm.ComponentData<c::Inertial>(id);
      require(inertia && link.Valid(ecm) && link.Name(ecm) == name &&
              ecm.Component<c::WorldPose>(id), "missing native link pose or named inertia");
      const auto p = link.WorldInertialPose(ecm);
      const auto v = link.WorldLinearVelocity(ecm, inertia->Pose().Pos());
      const auto w = link.WorldAngularVelocity(ecm);
      require(p && v && w, "missing native COM pose/twist");
      if (!first) o << ',';
      first = false;
      o << '"' << name << "\":{\"com\":"; vector(o, p->Pos());
      o << ",\"q\":"; quaternion(o, p->Rot());
      o << ",\"v\":"; vector(o, *v); o << ",\"w\":"; vector(o, *w); o << '}';
    }
    o << '}';
    return o.str();
  }

  void inertials(std::ostream &o, const ECM &ecm) const {
    o << '{';
    bool first = true;
    for (const auto &[name, id] : ids) {
      const auto in = ecm.ComponentData<c::Inertial>(id);
      require(in && in->MassMatrix().IsValid(), "invalid native mass tensor");
      const auto &m = in->MassMatrix();
      const double values[]{m.Ixx(), m.Iyy(), m.Izz(), m.Ixy(), m.Ixz(), m.Iyz()};
      require(std::isfinite(m.Mass()) && m.Mass() > 0, "invalid native mass");
      if (!first) o << ',';
      first = false;
      o << '"' << name << "\":{\"mass\":" << m.Mass() << ",\"I\":[";
      for (std::size_t i = 0; i < std::size(values); ++i) {
        require(std::isfinite(values[i]), "nonfinite native moment of inertia");
        if (i) o << ',';
        o << values[i];
      }
      o << "],\"com\":"; vector(o, in->Pose().Pos());
      o << ",\"q\":"; quaternion(o, in->Pose().Rot()); o << '}';
    }
    o << '}';
  }

 public:
  void Configure(const Entity &id, const std::shared_ptr<const sdf::Element> &,
                 ECM &ecm, sim::EventManager &) override {
    try {
      require(ecm.Component<c::World>(id) && ecm.ComponentData<c::Name>(id) == "duk_loop_bench",
              "observer not on named world");
      world = id;
    } catch (const std::exception &e) { fail(e); }
  }

  void PreUpdate(const sim::UpdateInfo &info, ECM &ecm) override {
    if (failed) return;
    try {
      if (!ready) setup(ecm);
      require(info.dt >= std::chrono::steady_clock::duration::zero(), "time rewind");
      if (info.paused) return;
      require(!before, "previous pre-solve phase not paired");
      before = stamp(info);
      pre = state(ecm);  // PreUpdate runs before Physics::Update.
    } catch (const std::exception &e) { fail(e); }
  }

  void PostUpdate(const sim::UpdateInfo &info, const ECM &ecm) override {
    if (failed || info.paused) return;
    try {
      const auto now = stamp(info);
      require(before && before->step == now.step && before->endNs == now.endNs &&
              before->dtNs == now.dtNs, "pre/post stamp mismatch");
      roster(ecm);
      const auto gravity = ecm.ComponentData<c::Gravity>(world);
      require(gravity.has_value(), "world gravity unavailable");
      auto o = json();
      o << "[duk-passive] {\"step\":" << now.step << ",\"sim_ns\":" << now.endNs
        << ",\"dt_ns\":" << now.dtNs << ",\"pre\":" << pre << ",\"post\":" << state(ecm)
        << ",\"gravity\":";
      vector(o, *gravity); o << ",\"topology\":\"" << (passive ? "passive" : "fixed") << "\""
        << ",\"weld\":";
      weld(o, ecm); o << ",\"collision_ids\":{\"wheel\":" << tire << ",\"floor\":" << floor << '}';
      o << ",\"inertials\":"; inertials(o, ecm);
      o << ",\"contacts\":"; contacts(o, ecm, tire, floor); o << "}\n";
      emit(o.str());
      before.reset();
    } catch (const std::exception &e) { fail(e); }
  }
};
}  // namespace duk

GZ_ADD_PLUGIN(duk::PassiveAngularObserver, gz::sim::System, gz::sim::ISystemConfigure,
              gz::sim::ISystemPreUpdate, gz::sim::ISystemPostUpdate)
