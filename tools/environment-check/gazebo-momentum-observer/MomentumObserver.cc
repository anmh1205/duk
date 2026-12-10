// Same-tick, read-only PostUpdate telemetry on the pinned public four-bar.
// PreUpdate enables Gazebo's optional velocity reporting, not a force or state setter.
#include <chrono>
#include <cstdlib>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <locale>
#include <map>
#include <stdexcept>
#include <string>

#include <gz/plugin/Register.hh>
#include <gz/sim/EntityComponentManager.hh>
#include <gz/sim/Link.hh>
#include <gz/sim/System.hh>
#include <gz/sim/components/Gravity.hh>
#include <gz/sim/components/Inertial.hh>
#include <gz/sim/components/Link.hh>
#include <gz/sim/components/Model.hh>
#include <gz/sim/components/Name.hh>
#include <gz/sim/components/World.hh>

namespace duk {
namespace sim = gz::sim;
namespace c = gz::sim::components;
using ECM = sim::EntityComponentManager;
using Vec = gz::math::Vector3d;

void vector(std::ostream &out, const Vec &v) {
  if (!v.IsFinite()) throw std::runtime_error("nonfinite vector");
  out << '[' << v.X() << ',' << v.Y() << ',' << v.Z() << ']';
}

class MomentumObserver final : public sim::System, public sim::ISystemPreUpdate,
                               public sim::ISystemPostUpdate {
  std::map<std::string, sim::Entity> ids;
  sim::Entity world{sim::kNullEntity};
  bool failed{false};
  std::ofstream out;
  void fail(const std::exception &e) {
    failed = true;
    if (out) out << "INVALID" << std::endl;
    std::cerr << "DUK_MOMENTUM_ERROR " << e.what() << std::endl;
  }

 public:
  void PreUpdate(const sim::UpdateInfo &, ECM &ecm) override {
    if (failed || world != sim::kNullEntity) return;
    try {
      const auto ws = ecm.EntitiesByComponents(c::World(), c::Name("duk_loop_bench"));
      if (ws.size() != 1) throw std::runtime_error("expected named world");
      world = ws.front();
      const auto models = ecm.ChildrenByComponents(world, c::Model());
      if (models.size() != 1 || ecm.ComponentData<c::Name>(models.front()) != "closed_loop_demo_model")
        throw std::runtime_error("unexpected public model");
      const auto model = models.front();
      const auto links = ecm.ChildrenByComponents(model, c::Link());
      // Explicit whitelist prevents unobserved nested links or mixed scopes.
      if (links.size() != 7 || ecm.EntitiesByComponents(c::Link()).size() != 7)
        throw std::runtime_error("expected exactly seven physical links");
      for (const auto *name : {"base_link", "link_0", "link_1", "link_2", "link_3", "link_4", "dummy_link"}) {
        const auto match = ecm.ChildrenByComponents(model, c::Link(), c::Name(name));
        if (match.size() != 1) throw std::runtime_error("link scope mismatch");
        ids[name] = match.front();
        sim::Link(ids[name]).EnableVelocityChecks(ecm);
      }
      const auto *home = std::getenv("GZ_HOMEDIR");
      if (!home || !*home) throw std::runtime_error("missing private run directory");
      out.open(std::string(home) + "/native-momentum.jsonl", std::ios::out);
      out.imbue(std::locale::classic());
      if (!out) throw std::runtime_error("cannot open telemetry");
      out << std::setprecision(17);
    } catch (const std::exception &e) { fail(e); }
  }

  void PostUpdate(const sim::UpdateInfo &info, const ECM &ecm) override {
    const auto ns = std::chrono::duration_cast<std::chrono::nanoseconds>(info.simTime).count();
    if (failed || info.paused || ns <= 0 || ns % 10000000 != 0) return;
    try {
      const auto dt = std::chrono::duration_cast<std::chrono::nanoseconds>(info.dt).count();
      const auto gravity = ecm.ComponentData<c::Gravity>(world);
      if (!out || !gravity || ids.size() != 7 || ecm.EntitiesByComponents(c::Link()).size() != 7)
        throw std::runtime_error("lost telemetry, world or link roster");
      out << "{\"ns\":" << ns << ",\"dt\":" << dt << ",\"iteration\":" << info.iterations
          << ",\"gz_sim_build\":\"" << DUK_GZ_VERSION << "\",\"gravity\":";
      vector(out, *gravity);
      const Vec probe{0.2, 0.0, 0.1};  // Virtual local point, not a wheel or a contact.
      out << ",\"probe_local_m\":"; vector(out, probe);
      out << ",\"links\":{";
      bool first = true;
      for (const auto &[name, id] : ids) {
        const sim::Link link(id);
        const auto inertial = ecm.ComponentData<c::Inertial>(id);
        if (!inertial || !link.Valid(ecm) || link.Name(ecm) != name)
          throw std::runtime_error("missing native link inertial");
        const auto p = link.WorldInertialPose(ecm);
        const auto origin = link.WorldPose(ecm);
        const auto v0 = link.WorldLinearVelocity(ecm);
        const auto v = link.WorldLinearVelocity(ecm, inertial->Pose().Pos());
        const auto vp = link.WorldLinearVelocity(ecm, probe);
        const auto w = link.WorldAngularVelocity(ecm);
        const auto I = link.WorldInertiaMatrix(ecm);
        if (!p || !origin || !v0 || !v || !vp || !w || !I)
          throw std::runtime_error("incomplete native inertial/velocity state");
        if (!first) out << ',';
        first = false;
        out << '"' << name << "\":{\"id\":" << id << ",\"mass\":" << inertial->MassMatrix().Mass()
            << ",\"r\":";
        vector(out, p->Pos()); out << ",\"r0\":"; vector(out, origin->Pos());
        out << ",\"v\":"; vector(out, *v); out << ",\"v0\":"; vector(out, *v0);
        out << ",\"vp\":"; vector(out, *vp);
        out << ",\"w\":"; vector(out, *w);
        const auto &q = p->Rot();
        out << ",\"q_wxyz\":[" << q.W() << ',' << q.X() << ',' << q.Y() << ',' << q.Z()
            << "],\"I_world\":[";
        for (int i = 0; i < 3; ++i) {
          if (i) out << ',';
          out << '[' << (*I)(i,0) << ',' << (*I)(i,1) << ',' << (*I)(i,2) << ']';
        }
        out << "]}";
      }
      out << "}}" << std::endl;
      if (!out) throw std::runtime_error("telemetry write failed");
    } catch (const std::exception &e) { fail(e); }
  }
};
}  // namespace duk

GZ_ADD_PLUGIN(duk::MomentumObserver, gz::sim::System,
              gz::sim::ISystemPreUpdate, gz::sim::ISystemPostUpdate)
