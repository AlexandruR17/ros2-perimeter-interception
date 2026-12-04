// Flashing alarm beacons of the base.
//
// The beacons are ordinary static models of the world (generate_world.py):
// a lamp visual and a point light inside, both named with <prefix>. While
// the alarm is on (gz.msgs.Boolean on <topic>, bridged from the ROS topic
// /c2/alarm/active), this world system makes them flash: the lamp glows and
// the light shines for half of every <period>, then both go dark. When the
// alarm goes off, the beacons stay dark.
//
// The changes go through the VisualCmd and LightCmd components, the same way
// as the user commands of the Gazebo GUI, so the rendering (GUI and camera
// sensors) picks them up.
//
//   <plugin filename="AlarmBeacons" name="perimeter_defense::AlarmBeacons">
//     <topic>/fob3/alarm</topic>
//     <prefix>alarm_beacon</prefix>
//     <period>0.8</period>
//   </plugin>

#include <atomic>
#include <chrono>
#include <memory>
#include <string>
#include <vector>

#include <gz/common/Console.hh>
#include <gz/math/Color.hh>
#include <gz/msgs/boolean.pb.h>
#include <gz/msgs/light.pb.h>
#include <gz/msgs/visual.pb.h>
#include <gz/plugin/Register.hh>
#include <gz/sim/Conversions.hh>
#include <gz/sim/EntityComponentManager.hh>
#include <gz/sim/System.hh>
#include <gz/sim/components/Light.hh>
#include <gz/sim/components/LightCmd.hh>
#include <gz/sim/components/Name.hh>
#include <gz/sim/components/Visual.hh>
#include <gz/sim/components/VisualCmd.hh>
#include <gz/transport/Node.hh>

namespace perimeter_defense
{
using namespace gz;
using namespace gz::sim;

class AlarmBeacons
  : public System,
    public ISystemConfigure,
    public ISystemPreUpdate
{
public:
  void Configure(const Entity &, const std::shared_ptr<const sdf::Element> &_sdf,
                 EntityComponentManager &, EventManager &) override
  {
    std::string topic = "/fob3/alarm";
    if (_sdf->HasElement("topic"))
      topic = _sdf->Get<std::string>("topic");
    if (_sdf->HasElement("prefix"))
      this->prefix = _sdf->Get<std::string>("prefix");
    if (_sdf->HasElement("period"))
      this->period = std::chrono::duration_cast<std::chrono::steady_clock::duration>(
        std::chrono::duration<double>(_sdf->Get<double>("period")));
    this->node.Subscribe(topic, &AlarmBeacons::OnAlarm, this);
    gzmsg << "AlarmBeacons: listening on " << topic << " for entities named " << this->prefix << "*\n";
  }

  void PreUpdate(const UpdateInfo &_info, EntityComponentManager &_ecm) override
  {
    if (!this->found)
      this->Find(_ecm);
    // On during the first half of each period while the alarm is on.
    bool lit = false;
    if (this->active)
    {
      const auto phase = _info.simTime.count() % this->period.count();
      lit = phase < this->period.count() / 2;
    }
    if (lit == this->lit && this->applied)
      return;
    this->lit = lit;
    this->applied = true;
    for (const Entity e : this->visuals)
      this->SetVisual(_ecm, e, lit);
    for (const Entity e : this->lights)
      this->SetLight(_ecm, e, lit);
  }

private:
  void OnAlarm(const msgs::Boolean &_msg)
  {
    this->active = _msg.data();
  }

  static bool Starts(const std::string &_name, const std::string &_prefix)
  {
    return _name.compare(0, _prefix.size(), _prefix) == 0;
  }

  void Find(EntityComponentManager &_ecm)
  {
    _ecm.Each<components::Visual, components::Name>(
      [&](const Entity &_e, const components::Visual *, const components::Name *_n) -> bool
      {
        if (Starts(_n->Data(), this->prefix))
          this->visuals.push_back(_e);
        return true;
      });
    _ecm.Each<components::Light, components::Name>(
      [&](const Entity &_e, const components::Light *, const components::Name *_n) -> bool
      {
        if (Starts(_n->Data(), this->prefix))
          this->lights.push_back(_e);
        return true;
      });
    // The world is loaded before the first update: one search is enough.
    this->found = true;
    gzmsg << "AlarmBeacons: " << this->visuals.size() << " lamp visuals, "
          << this->lights.size() << " lights\n";
  }

  static void SetColor(msgs::Color *_c, const math::Color &_v)
  {
    _c->set_r(_v.R());
    _c->set_g(_v.G());
    _c->set_b(_v.B());
    _c->set_a(_v.A());
  }

  void SetVisual(EntityComponentManager &_ecm, Entity _e, bool _lit)
  {
    msgs::Visual msg;
    msg.set_id(_e);
    auto *mat = msg.mutable_material();
    SetColor(mat->mutable_ambient(), _lit ? math::Color(1.0f, 0.15f, 0.05f) : math::Color(0.25f, 0.03f, 0.02f));
    SetColor(mat->mutable_diffuse(), _lit ? math::Color(1.0f, 0.15f, 0.05f) : math::Color(0.25f, 0.03f, 0.02f));
    SetColor(mat->mutable_emissive(), _lit ? math::Color(1.0f, 0.1f, 0.0f) : math::Color(0.0f, 0.0f, 0.0f));
    auto comp = _ecm.Component<components::VisualCmd>(_e);
    if (comp == nullptr)
      _ecm.CreateComponent(_e, components::VisualCmd(msg));
    else
      comp->Data() = msg;
    _ecm.SetChanged(_e, components::VisualCmd::typeId, ComponentState::OneTimeChange);
  }

  void SetLight(EntityComponentManager &_ecm, Entity _e, bool _lit)
  {
    auto light = _ecm.Component<components::Light>(_e);
    if (light == nullptr)
      return;
    sdf::Light data = light->Data();
    data.SetIntensity(_lit ? 6.0 : 0.0);
    data.SetDiffuse(math::Color(1.0f, 0.2f, 0.05f));
    data.SetSpecular(math::Color(0.6f, 0.1f, 0.0f));
    light->Data() = data;
    msgs::Light msg = convert<msgs::Light>(data);
    msg.set_id(_e);
    auto comp = _ecm.Component<components::LightCmd>(_e);
    if (comp == nullptr)
      _ecm.CreateComponent(_e, components::LightCmd(msg));
    else
      comp->Data() = msg;
    _ecm.SetChanged(_e, components::LightCmd::typeId, ComponentState::OneTimeChange);
  }

  transport::Node node;
  std::string prefix{"alarm_beacon"};
  std::chrono::steady_clock::duration period{std::chrono::milliseconds(800)};
  std::atomic<bool> active{false};
  std::vector<Entity> visuals;
  std::vector<Entity> lights;
  bool found{false};
  bool lit{false};
  bool applied{false};
};
}  // namespace perimeter_defense

GZ_ADD_PLUGIN(perimeter_defense::AlarmBeacons, gz::sim::System,
              perimeter_defense::AlarmBeacons::ISystemConfigure,
              perimeter_defense::AlarmBeacons::ISystemPreUpdate)
GZ_ADD_PLUGIN_ALIAS(perimeter_defense::AlarmBeacons, "perimeter_defense::AlarmBeacons")
