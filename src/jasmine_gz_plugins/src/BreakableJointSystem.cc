#include <algorithm>
#include <chrono>
#include <cmath>
#include <memory>
#include <mutex>
#include <sstream>
#include <string>

#include <gz/msgs/contacts.pb.h>
#include <gz/msgs/empty.pb.h>
#include <gz/msgs/stringmsg.pb.h>
#include <gz/msgs/visual.pb.h>
#include <gz/plugin/Register.hh>
#include <gz/sim/Model.hh>
#include <gz/sim/System.hh>
#include <gz/sim/components/Collision.hh>
#include <gz/sim/components/ContactSensorData.hh>
#include <gz/sim/components/DetachableJoint.hh>
#include <gz/sim/components/Joint.hh>
#include <gz/sim/components/JointTransmittedWrench.hh>
#include <gz/sim/components/Link.hh>
#include <gz/sim/components/Name.hh>
#include <gz/sim/components/Visual.hh>
#include <gz/sim/components/VisualCmd.hh>
#include <gz/transport/Node.hh>

namespace jasmine_gz_plugins
{

/// \brief Attaches a pluckable bud or flower via a runtime DetachableJoint and
/// detaches/cuts it cleanly ONLY when pinched between both SO-101 gripper jaws
/// with compressive force >= break_force_n (preventing wind or accidental brush snaps).
class BreakableJointSystem
  : public gz::sim::System,
    public gz::sim::ISystemConfigure,
    public gz::sim::ISystemPreUpdate,
    public gz::sim::ISystemPostUpdate
{
public:
  void Configure(
    const gz::sim::Entity &_entity,
    const std::shared_ptr<const sdf::Element> &_sdf,
    gz::sim::EntityComponentManager &_ecm,
    gz::sim::EventManager &/*_eventMgr*/) override
  {
    this->model = gz::sim::Model(_entity);
    if (!this->model.Valid(_ecm))
    {
      gzerr << "BreakableJointSystem must be attached to a model entity.\n";
      return;
    }

    auto sdf = const_cast<sdf::Element *>(_sdf.get());
    this->anchorLinkName = sdf->Get<std::string>("anchor_link", "").first;
    this->childLinkName = sdf->Get<std::string>("child_link", "").first;
    this->ftJointName = sdf->Get<std::string>("ft_joint", "").first;
    this->itemId = sdf->Get<std::string>("item_id", this->childLinkName).first;
    this->itemType = sdf->Get<std::string>("item_type", "bud").first;

    this->breakForceN = sdf->Get<double>("break_force_n", 0.35).first;
    this->breakTorqueNm = sdf->Get<double>("break_torque_nm", 0.025).first;
    this->plasticYieldN = sdf->Get<double>("plastic_yield_n", 0.15).first;
    this->fractureImpulseNs = sdf->Get<double>("fracture_impulse_ns", 0.020).first;
    this->minHoldSeconds = sdf->Get<double>("min_hold_ms", 15.0).first * 1e-3;
    this->startupGraceSeconds = sdf->Get<double>("startup_grace_s", 1.5).first;
    this->requirePinch = sdf->Get<bool>("require_pinch", true).first;

    this->detachTopic = sdf->Get<std::string>(
      "detach_topic", "/jasmine_plant/detach/" + this->itemId).first;
    this->statusTopic = sdf->Get<std::string>(
      "status_topic", "/jasmine_plant/detached_events").first;
    this->pinchTopic = sdf->Get<std::string>(
      "pinch_topic", "/jasmine_plant/pinch_state").first;

    if (this->anchorLinkName.empty() || this->childLinkName.empty())
    {
      gzerr << "BreakableJointSystem [" << this->itemId
            << "] missing <anchor_link> or <child_link>.\n";
      return;
    }

    this->node.Subscribe(this->detachTopic, &BreakableJointSystem::OnDetachMsg, this);
    this->statusPub = this->node.Advertise<gz::msgs::StringMsg>(this->statusTopic);
    this->pinchPub = this->node.Advertise<gz::msgs::StringMsg>(this->pinchTopic);

    this->anchorEntity = this->model.LinkByName(_ecm, this->anchorLinkName);
    this->childEntity = this->model.LinkByName(_ecm, this->childLinkName);
    if (!this->ftJointName.empty())
    {
      this->ftJointEntity = this->model.JointByName(_ecm, this->ftJointName);
      if (this->ftJointEntity != gz::sim::kNullEntity &&
          !_ecm.EntityHasComponentType(
            this->ftJointEntity, gz::sim::components::JointTransmittedWrench::typeId))
      {
        _ecm.CreateComponent(
          this->ftJointEntity, gz::sim::components::JointTransmittedWrench());
      }
    }

    this->configured = true;
  }

  void PreUpdate(
    const gz::sim::UpdateInfo &/*_info*/,
    gz::sim::EntityComponentManager &_ecm) override
  {
    if (!this->configured || this->detached)
      return;

    if (this->anchorEntity == gz::sim::kNullEntity)
      this->anchorEntity = this->model.LinkByName(_ecm, this->anchorLinkName);
    if (this->childEntity == gz::sim::kNullEntity)
      this->childEntity = this->model.LinkByName(_ecm, this->childLinkName);
    if (this->ftJointEntity == gz::sim::kNullEntity && !this->ftJointName.empty())
      this->ftJointEntity = this->model.JointByName(_ecm, this->ftJointName);

    if (this->anchorEntity == gz::sim::kNullEntity ||
        this->childEntity == gz::sim::kNullEntity)
      return;

    if (this->ftJointEntity != gz::sim::kNullEntity &&
        !_ecm.EntityHasComponentType(
          this->ftJointEntity, gz::sim::components::JointTransmittedWrench::typeId))
    {
      _ecm.CreateComponent(
        this->ftJointEntity, gz::sim::components::JointTransmittedWrench());
    }

    if (!this->jointCreated)
    {
      this->detachableJointEntity = _ecm.CreateEntity();
      _ecm.CreateComponent(
        this->detachableJointEntity,
        gz::sim::components::DetachableJoint({
          this->anchorEntity, this->childEntity, "fixed"
        }));
      this->jointCreated = true;
      return;
    }

    bool doDetach = false;
    double curStrain = 0.0;
    {
      std::lock_guard<std::mutex> lock(this->mutex);
      doDetach = this->manualDetachRequested || this->forceDetachTriggered;
      curStrain = this->plasticStrain;
    }

    // Apply permanent visual squeeze plasticity when bud/flower yields under jaw pinch
    if (this->childVisualEntity == gz::sim::kNullEntity &&
        this->childEntity != gz::sim::kNullEntity)
    {
      auto visuals = _ecm.ChildrenByComponents(
        this->childEntity, gz::sim::components::Visual());
      if (!visuals.empty())
        this->childVisualEntity = visuals.front();
    }
    if (this->childVisualEntity != gz::sim::kNullEntity &&
        curStrain > 0.05 && (curStrain - this->appliedVisualStrain) >= 0.05)
    {
      this->appliedVisualStrain = curStrain;
      gz::msgs::Visual vmsg;
      vmsg.set_id(this->childVisualEntity);
      auto *sc = vmsg.mutable_scale();
      sc->set_x(1.0 - 0.30 * curStrain);
      sc->set_y(1.0 - 0.30 * curStrain);
      sc->set_z(1.0 + 0.12 * curStrain);
      _ecm.SetComponentData<gz::sim::components::VisualCmd>(this->childVisualEntity, vmsg);
    }

    if (doDetach && this->detachableJointEntity != gz::sim::kNullEntity)
    {
      _ecm.RequestRemoveEntity(this->detachableJointEntity);
      this->detachableJointEntity = gz::sim::kNullEntity;
      this->detached = true;

      gz::msgs::StringMsg msg;
      std::ostringstream oss;
      oss << "{\"id\":\"" << this->itemId
          << "\",\"type\":\"" << this->itemType
          << "\",\"pinch_force_n\":" << this->lastPinchForceN
          << ",\"force_n\":" << this->lastForceN
          << ",\"torque_nm\":" << this->lastTorqueNm
          << ",\"manual\":" << (this->manualDetachRequested ? "true" : "false")
          << ",\"detached\":true}";
      msg.set_data(oss.str());
      this->statusPub.Publish(msg);
      gzmsg << "[JasmineDetach] Cut/Detached " << this->itemType << " '" << this->itemId
            << "' (PinchF=" << this->lastPinchForceN
            << " N, JointF=" << this->lastForceN << " N)\n";
    }
  }

  void PostUpdate(
    const gz::sim::UpdateInfo &_info,
    const gz::sim::EntityComponentManager &_ecm) override
  {
    if (!this->configured || this->detached || _info.paused)
      return;

    const double simSec = std::chrono::duration<double>(_info.simTime).count();
    const double dt = std::chrono::duration<double>(_info.dt).count();

    // Lazily locate this item's collision entity
    if (this->childCollisionEntity == gz::sim::kNullEntity &&
        this->childEntity != gz::sim::kNullEntity)
    {
      auto cols = _ecm.ChildrenByComponents(
        this->childEntity, gz::sim::components::Collision());
      if (!cols.empty())
        this->childCollisionEntity = cols.front();
    }

    // Lazily locate fixed_jaw / moving_jaw ContactSensorData entities (on either <sensor> or <collision>)
    if (this->fixedJawSensorEntity == gz::sim::kNullEntity ||
        this->movingJawSensorEntity == gz::sim::kNullEntity)
    {
      _ecm.Each<gz::sim::components::ContactSensorData, gz::sim::components::Name>(
        [&](const gz::sim::Entity &_e,
            const gz::sim::components::ContactSensorData *,
            const gz::sim::components::Name *_name) -> bool
        {
          const auto &nm = _name->Data();
          if (nm == "fixed_jaw_contact" || nm == "gripper_link_collision_1" ||
              nm == "gripper_left_contact" || nm == "gripper_left_collision")
            this->fixedJawSensorEntity = _e;
          else if (nm == "moving_jaw_contact" || nm == "moving_jaw_so101_v1_link_collision" ||
                   nm == "gripper_right_contact" || nm == "gripper_right_collision")
            this->movingJawSensorEntity = _e;
          if (!this->loggedSensorBinding && this->itemId == "bud_01")
          {
            gzmsg << "[JasminePinchInit] ContactSensorData entity '" << nm << "' id=" << _e << "\n";
          }
          return true;
        });
      if (this->fixedJawSensorEntity != gz::sim::kNullEntity &&
          this->movingJawSensorEntity != gz::sim::kNullEntity &&
          this->itemId == "bud_01" && !this->loggedSensorBinding)
      {
        this->loggedSensorBinding = true;
        gzmsg << "[JasminePinchInit] Bound BOTH jaw sensors cleanly! fixed="
              << this->fixedJawSensorEntity << " moving=" << this->movingJawSensorEntity << "\n";
      }
    }

    // Read joint wrench baseline during startup grace period
    double forceMag = 0.0;
    double torqueMag = 0.0;
    if (this->ftJointEntity != gz::sim::kNullEntity)
    {
      if (auto wrenchComp = _ecm.Component<gz::sim::components::JointTransmittedWrench>(
            this->ftJointEntity))
      {
        const auto &w = wrenchComp->Data();
        const double fx = w.force().x();
        const double fy = w.force().y();
        const double fz = w.force().z();
        const double tx = w.torque().x();
        const double ty = w.torque().y();
        const double tz = w.torque().z();

        if (simSec < this->startupGraceSeconds)
        {
          if (simSec > this->startupGraceSeconds * 0.6)
          {
            this->baseFx = 0.8 * this->baseFx + 0.2 * fx;
            this->baseFy = 0.8 * this->baseFy + 0.2 * fy;
            this->baseFz = 0.8 * this->baseFz + 0.2 * fz;
            this->baseTx = 0.8 * this->baseTx + 0.2 * tx;
            this->baseTy = 0.8 * this->baseTy + 0.2 * ty;
            this->baseTz = 0.8 * this->baseTz + 0.2 * tz;
            this->hasBaseline = true;
          }
          return;
        }

        const double dfx = this->hasBaseline ? (fx - this->baseFx) : fx;
        const double dfy = this->hasBaseline ? (fy - this->baseFy) : fy;
        const double dfz = this->hasBaseline ? (fz - this->baseFz) : fz;
        const double dtx = this->hasBaseline ? (tx - this->baseTx) : tx;
        const double dty = this->hasBaseline ? (ty - this->baseTy) : ty;
        const double dtz = this->hasBaseline ? (tz - this->baseTz) : tz;
        forceMag = std::sqrt(dfx * dfx + dfy * dfy + dfz * dfz);
        torqueMag = std::sqrt(dtx * dtx + dty * dty + dtz * dtz);
      }
    }

    if (simSec < this->startupGraceSeconds)
      return;

    this->lastForceN = forceMag;
    this->lastTorqueNm = torqueMag;

    // Check gripper jaw contact forces on this item (dual-jaw OR cluster/bunch anvil contact)
    double fixedJawForceN = 0.0;
    double movingJawForceN = 0.0;
    bool hitFixed = this->ReadJawForceOnItem(
      _ecm, this->fixedJawSensorEntity, this->childCollisionEntity, fixedJawForceN);
    bool hitMoving = this->ReadJawForceOnItem(
      _ecm, this->movingJawSensorEntity, this->childCollisionEntity, movingJawForceN);

    bool anyJawHit = (hitFixed || hitMoving);
    bool bothJawsHit = (hitFixed && hitMoving);
    double effForceN = bothJawsHit
      ? std::min(fixedJawForceN, movingJawForceN)
      : 0.0;
    this->lastPinchForceN = bothJawsHit
      ? effForceN
      : std::max(fixedJawForceN, movingJawForceN);

    if (anyJawHit && (simSec - this->lastDbgSec > 0.04))
    {
      this->lastDbgSec = simSec;
      gz::msgs::StringMsg pmsg;
      std::ostringstream poss;
      const double ratio = this->fractureImpulseNs > 1e-6
        ? std::min(1.0, this->plasticImpulseAccum / this->fractureImpulseNs)
        : 0.0;
      poss << "{\"id\":\"" << this->itemId
           << "\",\"type\":\"" << this->itemType
           << "\",\"hit_f\":" << (hitFixed ? "true" : "false")
           << ",\"hit_m\":" << (hitMoving ? "true" : "false")
           << ",\"Ff\":" << fixedJawForceN
           << ",\"Fm\":" << movingJawForceN
           << ",\"pinch_n\":" << effForceN
           << ",\"plastic\":" << ratio
           << "}";
      pmsg.set_data(poss.str());
      this->pinchPub.Publish(pmsg);
      gzmsg << "[JasminePinch] item=" << this->itemId
            << " hitF=" << hitFixed << " Ff=" << fixedJawForceN
            << " hitM=" << hitMoving << " Fm=" << movingJawForceN
            << " eff=" << effForceN << "\n";
    }

    bool cutCondition = false;
    if (this->requirePinch)
    {
      // Elasto-plastic stem squeeze & shear: requires bilateral compression between both jaws
      if (bothJawsHit && effForceN >= this->plasticYieldN)
      {
        this->plasticImpulseAccum += (effForceN - this->plasticYieldN) * dt;
        const double nextStrain = this->fractureImpulseNs > 1e-6
          ? std::min(1.0, this->plasticImpulseAccum / this->fractureImpulseNs)
          : 1.0;
        std::lock_guard<std::mutex> lock(this->mutex);
        this->plasticStrain = std::max(this->plasticStrain, nextStrain);
      }
      // Cut once bilateral jaw pinch exceeds breakForceN OR plastic impulse reaches ductile fracture
      cutCondition = (bothJawsHit &&
        (effForceN >= this->breakForceN || this->plasticImpulseAccum >= this->fractureImpulseNs));
    }
    else
    {
      cutCondition = (forceMag >= this->breakForceN || torqueMag >= this->breakTorqueNm);
    }

    if (cutCondition)
    {
      this->exceedAccumSeconds += dt;
      if (this->exceedAccumSeconds >= this->minHoldSeconds ||
          this->plasticImpulseAccum >= this->fractureImpulseNs)
      {
        std::lock_guard<std::mutex> lock(this->mutex);
        this->forceDetachTriggered = true;
      }
    }
    else
    {
      this->exceedAccumSeconds = 0.0;
    }
  }

private:
  bool ReadJawForceOnItem(
    const gz::sim::EntityComponentManager &_ecm,
    gz::sim::Entity _sensorEntity,
    gz::sim::Entity _itemColEntity,
    double &_outForceN) const
  {
    _outForceN = 0.0;
    if (_sensorEntity == gz::sim::kNullEntity || _itemColEntity == gz::sim::kNullEntity)
      return false;

    auto contactComp = _ecm.Component<gz::sim::components::ContactSensorData>(_sensorEntity);
    if (!contactComp)
      return false;

    bool hit = false;
    double totalForce = 0.0;
    const auto &contacts = contactComp->Data();
    for (int i = 0; i < contacts.contact_size(); ++i)
    {
      const auto &c = contacts.contact(i);
      const uint64_t id1 = c.collision1().id();
      const uint64_t id2 = c.collision2().id();
      if (id1 != _itemColEntity && id2 != _itemColEntity)
        continue;

      hit = true;
      for (int wIdx = 0; wIdx < c.wrench_size(); ++wIdx)
      {
        const auto &jw = c.wrench(wIdx);
        const auto &f1 = jw.body_1_wrench().force();
        const auto &f2 = jw.body_2_wrench().force();
        double mag1 = std::sqrt(f1.x() * f1.x() + f1.y() * f1.y() + f1.z() * f1.z());
        double mag2 = std::sqrt(f2.x() * f2.x() + f2.y() * f2.y() + f2.z() * f2.z());
        totalForce += std::max(mag1, mag2);
      }
    }
    _outForceN = totalForce;
    return hit;
  }

  void OnDetachMsg(const gz::msgs::Empty &/*_msg*/)
  {
    std::lock_guard<std::mutex> lock(this->mutex);
    this->manualDetachRequested = true;
  }

  gz::sim::Model model{gz::sim::kNullEntity};
  gz::sim::Entity anchorEntity{gz::sim::kNullEntity};
  gz::sim::Entity childEntity{gz::sim::kNullEntity};
  gz::sim::Entity childCollisionEntity{gz::sim::kNullEntity};
  gz::sim::Entity childVisualEntity{gz::sim::kNullEntity};
  gz::sim::Entity ftJointEntity{gz::sim::kNullEntity};
  gz::sim::Entity detachableJointEntity{gz::sim::kNullEntity};
  gz::sim::Entity fixedJawSensorEntity{gz::sim::kNullEntity};
  gz::sim::Entity movingJawSensorEntity{gz::sim::kNullEntity};

  std::string anchorLinkName;
  std::string childLinkName;
  std::string ftJointName;
  std::string itemId;
  std::string itemType;
  std::string detachTopic;
  std::string statusTopic;
  std::string pinchTopic;

  double breakForceN{0.35};
  double breakTorqueNm{0.025};
  double plasticYieldN{0.15};
  double fractureImpulseNs{0.020};
  double plasticImpulseAccum{0.0};
  double plasticStrain{0.0};
  double appliedVisualStrain{0.0};
  double minHoldSeconds{0.015};
  double startupGraceSeconds{1.5};
  double exceedAccumSeconds{0.0};
  bool requirePinch{true};

  double baseFx{0.0}, baseFy{0.0}, baseFz{0.0};
  double baseTx{0.0}, baseTy{0.0}, baseTz{0.0};
  double lastForceN{0.0}, lastTorqueNm{0.0}, lastPinchForceN{0.0}, lastDbgSec{-1.0};

  bool configured{false};
  bool jointCreated{false};
  bool hasBaseline{false};
  bool manualDetachRequested{false};
  bool forceDetachTriggered{false};
  bool detached{false};
  bool loggedSensorBinding{false};

  std::mutex mutex;
  gz::transport::Node node;
  gz::transport::Node::Publisher statusPub;
  gz::transport::Node::Publisher pinchPub;
};

}  // namespace jasmine_gz_plugins

GZ_ADD_PLUGIN(
  jasmine_gz_plugins::BreakableJointSystem,
  gz::sim::System,
  jasmine_gz_plugins::BreakableJointSystem::ISystemConfigure,
  jasmine_gz_plugins::BreakableJointSystem::ISystemPreUpdate,
  jasmine_gz_plugins::BreakableJointSystem::ISystemPostUpdate)
