

#include <string>
#include <Eigen/Eigen>
#include <gz/common/Profiler.hh>
#include <gz/math/Vector3.hh>
#include <gz/plugin/Register.hh>
#include <sdf/sdf.hh>

#include "gz/sim/Link.hh"
#include "gz/sim/Model.hh"

#include "Current.hh"

using namespace gz;
using namespace sim;
using namespace vrx;

class vrx::CurrentPrivate
{
  /// \brief The link entity.
  public: sim::Link link;

  /// \brief Model interface.
  public: Model model{kNullEntity};

  // \brief Current in the X direction [N].
  public: double xCurrent{0.0};

  /// \brief Current in the Y direction [N].
  public: double yCurrent{0.0};

};


  //////////////////////////////////////////////////
Current::Current()
  : dataPtr(std::make_unique<CurrentPrivate>())
{
}

//////////////////////////////////////////////////
void Current::Configure(const Entity &_entity,
    const std::shared_ptr<const sdf::Element> &_sdf,
    EntityComponentManager &_ecm,
    EventManager &/*_eventMgr*/)
{
  this->dataPtr->model = Model(_entity);

  // Parse required elements.
  if (!_sdf->HasElement("link_name"))
  {
    gzerr << "No <link_name> specified" << std::endl;
    return;
  }

  std::string linkName = _sdf->Get<std::string>("link_name");
  this->dataPtr->link = Link(this->dataPtr->model.LinkByName(_ecm, linkName));
  if (!this->dataPtr->link.Valid(_ecm))
  {
    gzerr << "Could not find link named [" << linkName
           << "] in model" << std::endl;
    return;
  }

  this->dataPtr->link.EnableVelocityChecks(_ecm);
  this->dataPtr->link.EnableAccelerationChecks(_ecm);

  this->dataPtr->xCurrent       = _sdf->Get<double>("xCurrent", 0  ).first;
  this->dataPtr->yCurrent       = _sdf->Get<double>("yCurrent", 0    ).first;


  gzdbg << "Current plugin successfully configured with the "
        << "following parameters:"                        << std::endl;
  gzdbg << "  <link_name>: " << linkName                  << std::endl;
  gzdbg << "  <xCurrent>: "     << this->dataPtr->xCurrent << std::endl;
  gzdbg << "  <yCurrent>: "     << this->dataPtr->yCurrent << std::endl;
}

//////////////////////////////////////////////////
void Current::PreUpdate(
    const sim::UpdateInfo &_info,
    sim::EntityComponentManager &_ecm)
{
  GZ_PROFILE("Current::PreUpdate");

  if (_info.paused)
    return;

  if (!this->dataPtr->link.Valid(_ecm))
    return;

  // define current forces in world frame x and y directions
  const double xCurrent = this->dataPtr->xCurrent;
  const double yCurrent = this->dataPtr->yCurrent;

  // Transform the force and torque to the world frame.
  math::Vector3d forceWorld = math::Vector3d(xCurrent, yCurrent, 0.0);
  // math::Vector3d torqueWorld = (*comPose).Rot().RotateVector(
  //   math::Vector3d(kForceSum(3), kForceSum(4), kForceSum(5)));

  // Apply the force and torque at COM.
  this->dataPtr->link.AddWorldWrench(_ecm, forceWorld, math::Vector3d::Zero);
}

GZ_ADD_PLUGIN(vrx::Current,
              sim::System,
              Current::ISystemConfigure,
              Current::ISystemPreUpdate)
              
GZ_ADD_PLUGIN_ALIAS(vrx::Current,
                    "vrx::Current")
