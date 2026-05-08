
#ifndef VRX_CURRENT_HH_
#define VRX_CURRENT_HH_

#include <memory>
#include <gz/sim/System.hh>
#include <sdf/sdf.hh>

namespace vrx
{
  // Forward declaration
  class CurrentPrivate;

  /// \brief This class provides current forces for underwater vehicles
  /// It applies constant forces in the world frame to simulate ocean currents.
  ///
  /// ## Required system parameters
  ///
  ///  * <link_name> - The link of the model that is being subject to
  ///     current forces.
  ///  * <xCurrent> - The force in the X direction [N].
  ///  * <yCurrent> - The force in the Y direction [N].
  ///
  /// # Example
  /// <plugin
  ///   filename="libCurrent.so"
  ///   name="gz::sim::systems::Current">
  ///   <link_name>base_link</link_name>
  ///   <xCurrent>500</xCurrent>
  ///   <yCurrent>0</yCurrent>
  /// </plugin>

  
  class Current
      : public gz::sim::System,
        public gz::sim::ISystemConfigure,
        public gz::sim::ISystemPreUpdate
  {
    /// \brief Constructor.
    public: Current();

    /// \brief Destructor.
    public: ~Current() override = default;

    // Documentation inherited.
    public: void Configure(const gz::sim::Entity &_entity,
                           const std::shared_ptr<const sdf::Element> &_sdf,
                           gz::sim::EntityComponentManager &_ecm,
                           gz::sim::EventManager &_eventMgr) override;

    // Documentation inherited.
    public: void PreUpdate(
                const gz::sim::UpdateInfo &_info,
                gz::sim::EntityComponentManager &_ecm) override;

    /// \brief Private data pointer.
    private: std::unique_ptr<CurrentPrivate> dataPtr;
  };
}

#endif
