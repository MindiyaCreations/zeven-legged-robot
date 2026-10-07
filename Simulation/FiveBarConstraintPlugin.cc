#include <gz/sim/System.hh>
#include <gz/sim/Model.hh>
#include <gz/sim/Link.hh>
#include <gz/sim/components/Name.hh>
#include <gz/sim/components/Pose.hh>
#include <gz/sim/components/LinearVelocity.hh>
#include <gz/sim/components/AngularVelocity.hh>
#include <gz/sim/Util.hh>
#include <gz/common/Console.hh>
#include <gz/plugin/Register.hh>
#include <gz/math/Vector3.hh>
#include <gz/math/Pose3.hh>
#include <vector>
#include <string>

namespace dog_robot
{
  struct LoopInfo {
    std::string link1_name;
    std::string link2_name;
    gz::math::Vector3d offset1;
    gz::math::Vector3d offset2;
    gz::sim::Entity link1_ent{gz::sim::kNullEntity};
    gz::sim::Entity link2_ent{gz::sim::kNullEntity};
  };

  class FiveBarConstraintPlugin :
    public gz::sim::System,
    public gz::sim::ISystemConfigure,
    public gz::sim::ISystemPreUpdate
  {
  public:
    void Configure(const gz::sim::Entity &_entity,
                   const std::shared_ptr<const sdf::Element> &_sdf,
                   gz::sim::EntityComponentManager &_ecm,
                   gz::sim::EventManager &/*_eventMgr*/) override
    {
      gz::sim::Model model(_entity);
      if (!model.Valid(_ecm)) {
        gzerr << "FiveBarConstraintPlugin must be attached to a model." << std::endl;
        return;
      }

      this->kp = _sdf->Get<double>("kp", 100000.0).first;
      this->kd = _sdf->Get<double>("kd", 1000.0).first;

      auto loopElem = _sdf->HasElement("loop") ? _sdf->GetElementImpl("loop") : nullptr;
      while (loopElem) {
        LoopInfo info;
        info.link1_name = loopElem->Get<std::string>("link1");
        info.link2_name = loopElem->Get<std::string>("link2");
        info.offset1 = loopElem->Get<gz::math::Vector3d>("offset1", gz::math::Vector3d::Zero).first;
        info.offset2 = loopElem->Get<gz::math::Vector3d>("offset2", gz::math::Vector3d::Zero).first;
        
        info.link1_ent = model.LinkByName(_ecm, info.link1_name);
        info.link2_ent = model.LinkByName(_ecm, info.link2_name);
        
        if (info.link1_ent != gz::sim::kNullEntity && info.link2_ent != gz::sim::kNullEntity) {
          this->loops.push_back(info);
          
          // Enable velocity checks
          gz::sim::Link link1(info.link1_ent);
          link1.EnableVelocityChecks(_ecm);
          gz::sim::Link link2(info.link2_ent);
          link2.EnableVelocityChecks(_ecm);
        } else {
          gzerr << "Could not find links " << info.link1_name << " or " << info.link2_name << std::endl;
        }

        loopElem = loopElem->GetNextElement("loop");
      }
      gzmsg << "FiveBarConstraintPlugin loaded with " << this->loops.size() << " loops." << std::endl;
    }

    void PreUpdate(const gz::sim::UpdateInfo &_info,
                   gz::sim::EntityComponentManager &_ecm) override
    {
      if (_info.paused) return;

      for (auto &loop : this->loops) {
        gz::sim::Link link1(loop.link1_ent);
        gz::sim::Link link2(loop.link2_ent);

        auto pose1 = link1.WorldPose(_ecm);
        auto pose2 = link2.WorldPose(_ecm);
        auto vel1 = link1.WorldLinearVelocity(_ecm);
        auto vel2 = link2.WorldLinearVelocity(_ecm);
        auto angVel1 = link1.WorldAngularVelocity(_ecm);
        auto angVel2 = link2.WorldAngularVelocity(_ecm);

        if (!pose1 || !pose2 || !vel1 || !vel2 || !angVel1 || !angVel2) continue;

        // Compute anchor points in world frame
        gz::math::Vector3d p1 = pose1->Rot() * loop.offset1 + pose1->Pos();
        gz::math::Vector3d p2 = pose2->Rot() * loop.offset2 + pose2->Pos();

        // Compute velocities of anchor points in world frame
        gz::math::Vector3d v1 = *vel1 + angVel1->Cross(pose1->Rot() * loop.offset1);
        gz::math::Vector3d v2 = *vel2 + angVel2->Cross(pose2->Rot() * loop.offset2);

        // Spring-damper force (pulls p2 towards p1)
        gz::math::Vector3d error = p1 - p2;
        if (error.Length() > 0.1) {
            error = error.Normalize() * 0.1;
        }
        gz::math::Vector3d error_dot = v1 - v2;
        
        gz::math::Vector3d force = this->kp * error + this->kd * error_dot;

        // Cap total force
        if (force.Length() > 5.0) {
            force = force.Normalize() * 5.0;
        }

        // Apply equal and opposite forces at the anchor points
        link1.AddWorldWrench(_ecm, -force, gz::math::Vector3d::Zero, p1);
        link2.AddWorldWrench(_ecm, force, gz::math::Vector3d::Zero, p2);
      }
    }

  private:
    std::vector<LoopInfo> loops;
    double kp;
    double kd;
  };
}

GZ_ADD_PLUGIN(
  dog_robot::FiveBarConstraintPlugin,
  gz::sim::System,
  dog_robot::FiveBarConstraintPlugin::ISystemConfigure,
  dog_robot::FiveBarConstraintPlugin::ISystemPreUpdate
)
GZ_ADD_PLUGIN_ALIAS(dog_robot::FiveBarConstraintPlugin, "dog_robot::FiveBarConstraintPlugin")
