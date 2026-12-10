// Raw per-point data from exactly one collision on the public touchdown bench.
// This observer neither applies a wrench nor decides which body its sign favors.
#include <cerrno>
#include <chrono>
#include <climits>
#include <cmath>
#include <cstdio>
#include <iomanip>
#include <locale>
#include <memory>
#include <sstream>
#include <stdexcept>
#include <string>
#include <unistd.h>

#include <gz/msgs/contacts.pb.h>
#include <gz/plugin/Register.hh>
#include <gz/sim/EntityComponentManager.hh>
#include <gz/sim/Link.hh>
#include <gz/sim/System.hh>
#include <gz/sim/components/Collision.hh>
#include <gz/sim/components/ContactSensorData.hh>
#include <gz/sim/components/DetachableJoint.hh>
#include <gz/sim/components/Gravity.hh>
#include <gz/sim/components/Inertial.hh>
#include <gz/sim/components/Joint.hh>
#include <gz/sim/components/Link.hh>
#include <gz/sim/components/Model.hh>
#include <gz/sim/components/Name.hh>
#include <gz/sim/components/Static.hh>
#include <gz/sim/components/World.hh>

namespace duk {
namespace {
namespace sim = gz::sim;
namespace c = gz::sim::components;
using ECM = sim::EntityComponentManager;

void require(bool ok, const char *message) {
  if (!ok) throw std::runtime_error(message);
}

template <typename Tag>
sim::Entity child(const ECM &ecm, sim::Entity parent, const char *name) {
  const auto hits = ecm.ChildrenByComponents(parent, Tag(), c::Name(name));
  require(hits.size() == 1, "missing or ambiguous scoped entity");
  return hits.front();
}

bool finite(const gz::msgs::Vector3d &v) {
  return std::isfinite(v.x()) && std::isfinite(v.y()) && std::isfinite(v.z());
}

void writePairs(std::ostream &out, const gz::msgs::Contacts &contacts) {
  out << '[';
  for (int i = 0; i < contacts.contact_size(); ++i) {
    const auto &pair = contacts.contact(i);
    require(pair.has_collision1() && pair.has_collision2() &&
            pair.collision1().id() != sim::kNullEntity &&
            pair.collision2().id() != sim::kNullEntity, "missing collision identity");
    if (i) out << ',';
    out << "{\"collision1_id\":" << pair.collision1().id()
        << ",\"collision2_id\":" << pair.collision2().id()
        << ",\"position_count\":" << pair.position_size() << ",\"body1_force_z_n\":";
    for (const auto &point : pair.position())
      require(finite(point), "nonfinite native contact position");

    // Harmonic fills body_1_wrench.force from the physics backend's extra data.
    // Extra data is optional. Never turn a default protobuf submessage, a
    // shorter array, or an empty list of wrenches into a measured zero force.
    bool complete = pair.wrench_size() > 0 && pair.wrench_size() == pair.position_size();
    for (const auto &item : pair.wrench()) {
      if (!item.has_body_1_wrench() || !item.body_1_wrench().has_force()) {
        complete = false;
        continue;
      }
      const auto &w = item.body_1_wrench();
      require(!item.has_header() && !w.has_header() && !w.force().has_header(),
              "unexpected frame metadata on native contact wrench");
      require(finite(w.force()), "nonfinite native contact force");
    }
    if (!complete) {
      out << "null";
    } else {
      out << '[';
      for (int j = 0; j < pair.wrench_size(); ++j) {
        if (j) out << ',';
        out << pair.wrench(j).body_1_wrench().force().z();
      }
      out << ']';
    }
    out << '}';
  }
  out << ']';
}

// The frozen observer uses synchronized std::cout; its private mutex cannot
// serialize two plugins. Lock the underlying stdout FILE, flush older bytes,
// then emit exactly one bounded POSIX write on the shared Linux capture fd.
// This also keeps a line atomic when the server is run through a pipe.
void emit(const char *kind, const std::string &payload) {
  const std::string line = std::string(kind) + " " + payload + "\n";
  require(line.size() <= PIPE_BUF, "impulse record exceeds atomic log bound");
  ::flockfile(stdout);
  ssize_t bytes = -1;
  if (std::fflush(stdout) == 0) {
    do {
      bytes = ::write(::fileno(stdout), line.data(), line.size());
    } while (bytes < 0 && errno == EINTR);
  }
  ::funlockfile(stdout);
  require(bytes == static_cast<ssize_t>(line.size()), "failed to write complete impulse record");
}
}  // namespace

class ImpulseObserver final : public sim::System, public sim::ISystemConfigure,
                              public sim::ISystemPreUpdate, public sim::ISystemPostUpdate {
  sim::Entity world{sim::kNullEntity}, body{sim::kNullEntity}, tire{sim::kNullEntity},
              floor{sim::kNullEntity};
  bool ready{false}, failed{false};

  void fail(const std::exception &error) {
    failed = true;
    try {
      emit("DUK_IMPULSE_ERROR", error.what());
    } catch (const std::exception &) {
      // Even if the capture fd is broken, never resume producing valid rows.
      std::fputs("DUK_IMPULSE_ERROR failed to write observer diagnostic\n", stderr);
    }
  }

 public:
  void Configure(const sim::Entity &entity, const std::shared_ptr<const sdf::Element> &,
                 ECM &ecm, sim::EventManager &) override {
    try {
      require(ecm.Component<c::World>(entity) && ecm.ComponentData<c::Name>(entity) == "touchdown",
              "observer must be attached to the touchdown world");
      world = entity;
    } catch (const std::exception &e) { fail(e); }
  }

  void PreUpdate(const sim::UpdateInfo &, ECM &ecm) override {
    if (failed || ready) return;
    try {
      // One dynamic rigid link: its COM momentum is the whole wheel's momentum.
      require(ecm.EntitiesByComponents(c::Model()).size() == 2 &&
              ecm.EntitiesByComponents(c::Link()).size() == 2 &&
              ecm.EntitiesByComponents(c::Collision()).size() == 2,
              "unexpected model/link/collision roster for the impulse bench");
      const auto wheel = child<c::Model>(ecm, world, "wheel");
      const auto ground = child<c::Model>(ecm, world, "ground");
      require(ecm.ComponentData<c::Static>(wheel) == false &&
              ecm.ComponentData<c::Static>(ground) == true, "expected dynamic wheel and static floor");
      body = child<c::Link>(ecm, wheel, "body");
      tire = child<c::Collision>(ecm, body, "tire");
      floor = child<c::Collision>(ecm, child<c::Link>(ecm, ground, "body"), "floor");
      sim::Link(body).EnableVelocityChecks(ecm);
      ready = true;
    } catch (const std::exception &e) { fail(e); }
  }

  void PostUpdate(const sim::UpdateInfo &info, const ECM &ecm) override {
    if (failed) return;
    try {
      require(info.dt >= std::chrono::steady_clock::duration::zero(), "rewind during impulse capture");
      if (info.paused) return;
      using std::chrono::duration_cast;
      using std::chrono::nanoseconds;
      const auto ns = duration_cast<nanoseconds>(info.simTime).count();
      const auto dt = duration_cast<nanoseconds>(info.dt).count();
      require(ready && ns > 0 && dt > 0 && info.iterations > 0, "invalid advancing native tick");
      // Non-static is not sufficient: even a world joint or temporary
      // detachable joint introduces an unmeasured constraint impulse.
      // Gazebo remembers whether either type has *ever* existed in this ECM.
      require(!ecm.HasComponentType(c::Joint::typeId) &&
              !ecm.HasComponentType(c::DetachableJoint::typeId),
              "expected free wheel without joint constraints");
      const auto inertial = ecm.ComponentData<c::Inertial>(body);
      const auto gravity = ecm.ComponentData<c::Gravity>(world);
      require(inertial && inertial->Pose().Pos().IsFinite() && gravity && gravity->IsFinite(),
              "missing or invalid native COM or gravity");
      const double mass = inertial->MassMatrix().Mass();
      const auto velocity = sim::Link(body).WorldLinearVelocity(ecm, inertial->Pose().Pos());
      require(std::isfinite(mass) && mass > 0 && velocity && velocity->IsFinite(),
              "missing or invalid wheel mass or COM velocity");

      // The opposite collision and the stock transport stream would be duplicate
      // observations of this pair. Do not add either to this raw ECM snapshot.
      const auto *contacts = ecm.Component<c::ContactSensorData>(tire);
      std::ostringstream out;
      out.imbue(std::locale::classic());
      out << std::setprecision(17)
          << "{\"ns\":" << ns << ",\"dt_ns\":" << dt << ",\"iteration\":" << info.iterations
          << ",\"wheel_id\":" << tire << ",\"ground_id\":" << floor << ",\"mass_kg\":" << mass
          << ",\"com_vz_m_s\":" << velocity->Z() << ",\"gravity_z_m_s2\":" << gravity->Z()
          << ",\"component_present\":" << (contacts ? "true" : "false") << ",\"pairs\":";
      if (contacts) writePairs(out, contacts->Data()); else out << "null";
      out << '}';
      emit("DUK_IMPULSE_ECM", out.str());
    } catch (const std::exception &e) { fail(e); }
  }
};
}  // namespace duk

GZ_ADD_PLUGIN(duk::ImpulseObserver, gz::sim::System, gz::sim::ISystemConfigure,
              gz::sim::ISystemPreUpdate, gz::sim::ISystemPostUpdate)
