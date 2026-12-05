/*
 * Copyright (C) 2021 Open Source Robotics Foundation
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 *
 *     http://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 *
 */
#include <atomic>
#include <chrono>
#include <cmath>
#include <optional>
#include <sstream>
#include <string>

#include <Eigen/Eigen>

#include <gz/msgs/vector3d.pb.h>
#include <gz/msgs/Utility.hh>

#include <gz/plugin/Register.hh>

#include "gz/sim/components/AngularVelocity.hh"
#include "gz/sim/components/Environment.hh"
#include "gz/sim/components/LinearVelocity.hh"
#include "gz/sim/components/Pose.hh"
#include "gz/sim/components/World.hh"
#include "gz/sim/Link.hh"
#include "gz/sim/Model.hh"
#include "gz/sim/System.hh"
#include "gz/sim/Util.hh"

#include "gz/transport/Node.hh"

#include "gz/sim/ocean_current/OceanCurrentSampler.hh"
#include "gz/sim/components/OceanCurrentfield.hh"
#include "gz/sim/components/WaveCoupling.hh"
#include "gz/sim/components/Wavefield.hh"
#include "gz/sim/waves/Eval.hh"

#include "Hydrodynamics.hh"
#include "HydrodynamicsUtils.hh"

using namespace gz;
using namespace sim;
using namespace maritime;
namespace hydro = gz::sim::maritime::hydrodynamics;

/// \brief Private Hydrodynamics data class.
class gz::sim::maritime::HydrodynamicsPrivateData
{
 /// \brief Contains the quadratic stability derivatives like $X_{uv}$,
  /// Y_{vv}, Y_{wv} etc.
  public: double stabilityQuadraticDerivative[216];

  /// \brief Contains the quadratic stability derivatives like $X_{u|u|},
  /// Y_{v|v|}, Y_{w|v|}$ etc.
  public: double stabilityQuadraticAbsDerivative[216];

  /// \brief Contains the linear stability derivatives like $X_u, Y_v,$ etc.
  public: double stabilityLinearTerms[36] = {0};

  /// \brief The Gazebo Transport node
  public: transport::Node node;

  /// \brief Plugin Parameter: Disable coriolis as part of equation. This is
  /// occasionally useful for testing.
  public: bool disableCoriolis = false;

  /// \brief Plugin Parameter: Disable added mass as part of equation. This is
  /// occasionally useful for testing.
  public: bool disableAddedMass = false;

  /// \brief Ocean current experienced by this body
  public: math::Vector3d currentVector {0, 0, 0};

  /// \brief Added mass of vehicle;
  /// See: https://en.wikipedia.org/wiki/Added_mass
  public: Eigen::Matrix<double, 6, 6> Ma;

  /// \brief Previous state.
  public: Eigen::Matrix<double, 6, 1> prevState;

  /// \brief Whether this is the first simulation iteration.
  public: bool firstIteration {true};

  /// \brief Whether this link has <fluid_added_mass> in SDF.
  public: bool hasFluidAddedMass {false};

  /// \brief Fluid added mass matrix (positive physical values) from SDF.
  /// Only valid when hasFluidAddedMass is true.
  public: Eigen::Matrix<double, 6, 6> fluidAddedMass;

  /// \brief Use current table if true
  public: bool useCurrentTable {false};

  /// \brief Current table xComponent
  public: std::string axisComponents[3];

  public: std::shared_ptr<gz::sim::components::EnvironmentalData>
    gridField;

  public: std::optional<gz::math::InMemorySession<double, double>> session[3];

  /// \brief Link entity
  public: Entity linkEntity;

  /// \brief The centre of pressure: the point of the link, in the link
  /// frame, the coefficients are defined about. The velocity and the
  /// current are taken there and the wrench acts there. The link origin
  /// without the tag.
  public: math::Vector3d centerOfPressure;

  /// \brief World entity, whose Environment component holds the current
  /// table
  public: Entity world {kNullEntity};

  /// \brief The world's gz-maritime ocean current, when it has one
  public: ocean_current::OceanCurrentSampler oceanCurrent;

  /// \brief Whether this plugin set a current of its own, by tag, that a
  /// world ocean current overrides; warned about once
  public: bool ownCurrentConfigured {false};

  /// \brief Warned that the world's ocean current overrides the plugin's
  public: bool warnedOverride {false};

  /// \brief A message came on the ocean current topic, which a world ocean
  /// current overrides; set on the transport thread
  public: std::atomic<bool> topicReceived {false};

  /// \brief Warned that the world's ocean current overrides the topic
  public: bool warnedTopic {false};

  /// \brief Ocean current callback
  public: void UpdateCurrent(const msgs::Vector3d &_msg);

  /////////////////////////////////////////////////
  /// \brief Sync the current table with the world's environmental data.
  /// The world's Environment component is read every step, not discovered
  /// with EachNew, which only matches it in the iteration it is created: a
  /// plugin configured after that, on a vehicle spawned at run time, would
  /// never see the table. A reload (a new data set on the component)
  /// rebuilds the lookup sessions, and a removed component clears them.
  /// \param[in] _ecm - The Entity Component Manager
  /// \param[in] _currTime - The current time
  public: void SetWaterCurrentTable(
    const EntityComponentManager &_ecm,
    const std::chrono::steady_clock::duration &_currTime)
  {
    if (kNullEntity == this->world)
      this->world = worldEntity(_ecm);
    const auto *environment =
      _ecm.Component<components::Environment>(this->world);
    if (nullptr == environment)
    {
      // No data yet, or not any more: nothing to look up.
      this->gridField.reset();
      for (auto &s : this->session)
        s.reset();
      return;
    }

    // Same data set as last time: the sessions are already built.
    if (environment->Data() == this->gridField)
      return;

    this->gridField = environment->Data();
    for (std::size_t i = 0; i < 3; i++)
    {
      this->session[i].reset();
      if (this->axisComponents[i].empty())
        continue;

      if (!this->gridField->frame.Has(this->axisComponents[i]))
      {
        gzwarn << "Hydrodynamics could not find field "
          << this->axisComponents[i] << " in the environmental data\n";
        continue;
      }

      this->session[i] =
        this->gridField->frame[this->axisComponents[i]].CreateSession();
      if (!this->gridField->staticTime)
      {
        this->session[i] =
          this->gridField->frame[this->axisComponents[i]].StepTo(
            *this->session[i],
            std::chrono::duration<double>(_currTime).count());
      }

      if (!this->session[i].has_value())
      {
        gzerr << "Exceeded time stamp." << std::endl;
      }
    }
  }

  /////////////////////////////////////////////////
  /// \brief Retrieve water current data from the environment
  /// \param[in] _ecm - The Entity Component Manager
  /// \param[in] _currTime - The current time
  /// \param[in] _position - Position of the vehicle in world coordinates.
  /// \return The current vector to be applied at this position and time.
  public: math::Vector3d GetWaterCurrentFromEnvironment(
    const EntityComponentManager &_ecm,
    const std::chrono::steady_clock::duration &_currTime,
    math::Vector3d _position)
  {
    math::Vector3d current(0, 0, 0);

    if (!this->gridField ||
        !(this->session[0].has_value() ||
          this->session[1].has_value() || this->session[2].has_value()))
    {
      return current;
    }

    for (std::size_t i = 0; i < 3; i++)
    {
      if (!this->axisComponents[i].empty())
      {
        // A field the table lacks, or one whose time ran out, has no
        // session to step.
        if (!this->session[i].has_value())
          continue;

        if (!this->gridField->staticTime)
        {
          this->session[i] =
            this->gridField->frame[this->axisComponents[i]].StepTo(
              *this->session[i],
              std::chrono::duration<double>(_currTime).count());
        }

        if (!this->session[i].has_value())
        {
          gzerr << "Time exceeded" << std::endl;
          continue;
        }

        auto position = getGridFieldCoordinates(
          _ecm, _position, this->gridField);

        if (!position.has_value())
        {
          gzerr << "Coordinate conversion failed" << std::endl;
          continue;
        }

        auto data = this->gridField->frame[this->axisComponents[i]].LookUp(
          this->session[i].value(), position.value());
        if (!data.has_value())
        {
          auto bounds =
            this->gridField->frame[this->axisComponents[i]].Bounds(
              this->session[i].value());
          gzwarn << "Failed to acquire value perhaps out of field?\n"
            << "Bounds are " << bounds.first << ", "
            << bounds.second << std::endl;
          continue;
        }

        current[i] = data.value();
      }
    }

    return current;
  }
  /// \brief Mutex
  public: std::mutex mtx;
};

/////////////////////////////////////////////////
void HydrodynamicsPrivateData::UpdateCurrent(const msgs::Vector3d &_msg)
{
  std::lock_guard<std::mutex> lock(this->mtx);
  this->currentVector = gz::msgs::Convert(_msg);
  this->topicReceived = true;
}

/////////////////////////////////////////////////
void AddAngularVelocityComponent(
  const gz::sim::Entity &_entity,
  gz::sim::EntityComponentManager &_ecm)
{
  if (!_ecm.Component<gz::sim::components::AngularVelocity>(_entity))
  {
    _ecm.CreateComponent(_entity,
      gz::sim::components::AngularVelocity());
  }

  // Create an angular velocity component if one is not present.
  if (!_ecm.Component<gz::sim::components::WorldAngularVelocity>(
      _entity))
  {
    _ecm.CreateComponent(_entity,
      gz::sim::components::WorldAngularVelocity());
  }
}

/////////////////////////////////////////////////
void AddWorldPose(
  const gz::sim::Entity &_entity,
  gz::sim::EntityComponentManager &_ecm)
{
  if (!_ecm.Component<gz::sim::components::WorldPose>(_entity))
  {
    _ecm.CreateComponent(_entity, gz::sim::components::WorldPose());
  }
}

/////////////////////////////////////////////////
void AddWorldLinearVelocity(
  const gz::sim::Entity &_entity,
  gz::sim::EntityComponentManager &_ecm)
{
  if (!_ecm.Component<gz::sim::components::WorldLinearVelocity>(
      _entity))
  {
    _ecm.CreateComponent(_entity,
      gz::sim::components::WorldLinearVelocity());
  }
}

/////////////////////////////////////////////////
/// \brief Read a point from the text of an SDF element. sdformat's own
/// conversion reports a text it cannot read as the point 0 0 0.
/// \param[in] _text The element's text.
/// \return The point, or nothing unless the text is three finite numbers.
std::optional<math::Vector3d> ParsePoint(const std::string &_text)
{
  std::istringstream stream(_text);
  double x{0}, y{0}, z{0};
  std::string rest;
  if (!(stream >> x >> y >> z) || (stream >> rest) ||
      !std::isfinite(x) || !std::isfinite(y) || !std::isfinite(z))
  {
    return std::nullopt;
  }
  return math::Vector3d(x, y, z);
}

/////////////////////////////////////////////////
double SdfParamDouble(
    const std::shared_ptr<const sdf::Element> &_sdf,
    const std::string& _field,
    double _default)
{
  return _sdf->Get<double>(_field, _default).first;
}

/////////////////////////////////////////////////
Hydrodynamics::Hydrodynamics()
{
  this->dataPtr = std::make_unique<HydrodynamicsPrivateData>();
}

/////////////////////////////////////////////////
Hydrodynamics::~Hydrodynamics()
{
  // Do nothing
}

/////////////////////////////////////////////////
void Hydrodynamics::Configure(
  const gz::sim::Entity &_entity,
  const std::shared_ptr<const sdf::Element> &_sdf,
  gz::sim::EntityComponentManager &_ecm,
  gz::sim::EventManager &/*_eventMgr*/
)
{
  // Load stability derivatives
  // Use SNAME 1950 convention to load the coeffecients.
  const auto snameConventionVel = "UVWPQR";
  const auto snameConventionMoment = "xyzkmn";

  bool warnBehaviourChange = false;
  for(auto i = 0; i < 6; i++)
  {
    for(auto j = 0; j < 6; j++)
    {
      std::string prefix = {snameConventionMoment[i]};
      prefix += snameConventionVel[j];
      this->dataPtr->stabilityLinearTerms[i*6 + j] =
        SdfParamDouble(_sdf, prefix, 0);
      for(auto k = 0; k < 6; k++)
      {
        auto fieldName = prefix + snameConventionVel[k];
        this->dataPtr->stabilityQuadraticDerivative[i*36 + j*6 + k] =
          SdfParamDouble(
            _sdf,
            fieldName,
            0);

        if (_sdf->HasElement(fieldName)) {
          warnBehaviourChange = true;
        }

        this->dataPtr->stabilityQuadraticAbsDerivative[i*36 + j*6 + k] =
          SdfParamDouble(
            _sdf,
            prefix + "abs" + snameConventionVel[k],
            0);
      }
    }
  }


  if (warnBehaviourChange)
  {
    gzwarn << "You are using parameters that may cause instabilities "
      << "in your simulation. If your simulation crashes we recommend "
      << "renaming <xUU> -> <xUabsU> and likewise for other axis "
      << "for more information see:" << std::endl
      << "\thttps://github.com/gazebosim/gz-sim/pull/1888" << std::endl;
  }


  // Added mass according to Fossen's equations (p 37)
  // Note: Adding added mass here is deprecated for DART users (prefer
  // <fluid_added_mass>), but remains required for other physics engines.
  bool addedMassSpecified = false;
  this->dataPtr->Ma = Eigen::Matrix<double, 6, 6>::Zero();
  for(auto i = 0; i < 6; i++)
  {
    for(auto j = 0; j < 6; j++)
    {
      std::string prefix = {snameConventionMoment[i]};
      prefix += "Dot";
      prefix += snameConventionVel[j];
      this->dataPtr->Ma(i, j) = SdfParamDouble(_sdf, prefix, 0);
      addedMassSpecified = (std::abs(this->dataPtr->Ma(i, j)) > 1e-6)
        || addedMassSpecified;
    }
  }

  _sdf->Get<bool>("disable_coriolis", this->dataPtr->disableCoriolis, false);
  _sdf->Get<bool>("disable_added_mass",
    this->dataPtr->disableAddedMass, false);
  // Create model object, to access convenient functions
  auto model = gz::sim::Model(_entity);

  std::string ns {""};
  std::string currentTopic {"/ocean_current"};
  if (_sdf->HasElement("namespace"))
  {
    ns = _sdf->Get<std::string>("namespace");
    currentTopic = gz::transport::TopicUtils::AsValidTopic(
        "/model/" + ns + "/ocean_current");
  }

  this->dataPtr->node.Subscribe(
    currentTopic,
    &HydrodynamicsPrivateData::UpdateCurrent,
    this->dataPtr.get());

  if (!_sdf->HasElement("link_name"))
  {
    gzerr << "You must specify a <link_name> for the hydrodynamic"
      << " plugin to act upon";
    return;
  }
  auto linkName = _sdf->Get<std::string>("link_name");
  this->dataPtr->linkEntity = model.LinkByName(_ecm, linkName);
  if (!_ecm.HasEntity(this->dataPtr->linkEntity))
  {
    gzerr << "Link name" << linkName << "does not exist";
    return;
  }

  // The centre of pressure: the link origin unless given. A value that
  // does not parse is an error and leaves the point at the link origin.
  if (_sdf->HasElement("center_of_pressure"))
  {
    const auto text = _sdf->Get<std::string>("center_of_pressure");
    if (const auto point = ParsePoint(text))
    {
      this->dataPtr->centerOfPressure = *point;
    }
    else
    {
      gzerr << "Link [" << linkName << "]: <center_of_pressure> [" << text
        << "] is not three finite numbers; it is ignored." << std::endl;
    }
  }

  // The link's components this system reads. The world pose comes first:
  // the fluid added mass below can only be read once it exists.
  AddWorldPose(this->dataPtr->linkEntity, _ecm);
  AddAngularVelocityComponent(this->dataPtr->linkEntity, _ecm);
  AddWorldLinearVelocity(this->dataPtr->linkEntity, _ecm);

  // Cache the fluid added mass matrix if present on this link.
  // This is used for the Coriolis current-velocity correction.
  {
    gz::sim::Link link(this->dataPtr->linkEntity);
    auto fluidMa = link.WorldFluidAddedMassMatrix(_ecm);
    if (fluidMa.has_value())
    {
      this->dataPtr->hasFluidAddedMass = true;
      const auto &m = fluidMa.value();
      for (int i = 0; i < 6; ++i)
        for (int j = 0; j < 6; ++j)
          this->dataPtr->fluidAddedMass(i, j) = m(i, j);
    }

    // Guard against double-counting added mass.
    // If both native <fluid_added_mass> and plugin added mass parameters are
    // active, forces are applied twice — once implicitly by the physics engine
    // and once explicitly by the plugin.
    if (fluidMa.has_value() && addedMassSpecified &&
        !this->dataPtr->disableAddedMass)
    {
      gzerr << "Link [" << linkName << "] has <fluid_added_mass> in SDF and "
        << "added mass parameters in the Hydrodynamics plugin. This will "
        << "double-count added mass forces. Either remove the plugin's added "
        << "mass parameters (<xDotU>, etc.) or set "
        << "<disable_added_mass>true</disable_added_mass> in the plugin."
        << std::endl;
    }
    // Context-dependent deprecation warning.
    // At this point, fluidMa is not set (otherwise the guard above would fire).
    else if (!this->dataPtr->disableAddedMass && addedMassSpecified)
    {
      // Plugin-only added mass — give nuanced advice covering all backends.
      gzwarn << "Plugin-based added mass has known numerical instabilities. "
        << "If using the DART physics engine, consider migrating to SDF "
        << "<fluid_added_mass> for unconditionally stable added mass "
        << "[http://sdformat.org/spec?ver=1.11&elem=link"
        << "#inertial_fluid_added_mass]. "
        << "Other physics engines (Bullet, MuJoCo) only support "
        << "plugin-based added mass." << std::endl;
    }
  }

  this->dataPtr->ownCurrentConfigured =
    _sdf->HasElement("default_current") ||
    _sdf->HasElement("lookup_current_x") ||
    _sdf->HasElement("lookup_current_y") ||
    _sdf->HasElement("lookup_current_z");

  if(_sdf->HasElement("default_current"))
  {
    this->dataPtr->currentVector = _sdf->Get<math::Vector3d>("default_current");
  }

  this->dataPtr->prevState = Eigen::Matrix<double, 6, 1>::Zero();

  if(_sdf->HasElement("lookup_current_x"))
  {
    this->dataPtr->useCurrentTable = true;
    this->dataPtr->axisComponents[0] =
      _sdf->Get<std::string>("lookup_current_x");
  }

  if(_sdf->HasElement("lookup_current_y"))
  {
    this->dataPtr->useCurrentTable = true;
    this->dataPtr->axisComponents[1] =
      _sdf->Get<std::string>("lookup_current_y");
  }

  if(_sdf->HasElement("lookup_current_z"))
  {
    this->dataPtr->useCurrentTable = true;
    this->dataPtr->axisComponents[2] =
      _sdf->Get<std::string>("lookup_current_z");
  }

}

/////////////////////////////////////////////////
void Hydrodynamics::PreUpdate(
      const gz::sim::UpdateInfo &_info,
      gz::sim::EntityComponentManager &_ecm)
{
  if (this->dataPtr->useCurrentTable)
  {
    this->dataPtr->SetWaterCurrentTable(_ecm, _info.simTime);
  }
  const bool worldCurrent = this->dataPtr->oceanCurrent.Sync(_ecm);
  if (worldCurrent && this->dataPtr->ownCurrentConfigured &&
      !this->dataPtr->warnedOverride)
  {
    gzwarn << "Hydrodynamics: the world's ocean current overrides this "
           << "plugin's <default_current> and <lookup_current_*>\n";
    this->dataPtr->warnedOverride = true;
  }
  if (worldCurrent && this->dataPtr->topicReceived &&
      !this->dataPtr->warnedTopic)
  {
    gzwarn << "Hydrodynamics: the world's ocean current overrides this "
           << "plugin's ocean current topic; its messages are ignored\n";
    this->dataPtr->warnedTopic = true;
  }

  if (_info.paused)
    return;

  // These variables follow Fossen's scheme in "Guidance and Control
  // of Ocean Vehicles." The `state` vector contains the ship's current velocity
  // in the format [x_vel, y_vel, z_vel, roll_vel, pitch_vel, yaw_vel].
  // `stateDot` consists of the first derivative in time of the state vector.
  // `Cmat` corresponds to the Centripetal matrix
  // `Dmat` is the drag matrix
  // `Ma` is the added mass.
  Eigen::Matrix<double, 6, 1> stateDot;
  Eigen::Matrix<double, 6, 1> state;
  Eigen::Matrix<double, 6, 6> Cmat = Eigen::Matrix<double, 6, 6>::Zero();
  Eigen::Matrix<double, 6, 6> Dmat = Eigen::Matrix<double, 6, 6>::Zero();

  // Get vehicle state
  gz::sim::Link baseLink(this->dataPtr->linkEntity);
  auto linearVelocity =
    _ecm.Component<components::WorldLinearVelocity>(this->dataPtr->linkEntity);
  auto rotationalVelocity = baseLink.WorldAngularVelocity(_ecm);

  if (!linearVelocity)
  {
    gzerr << "no linear vel" <<"\n";
    return;
  }

  // Transform state to local frame
  auto pose = baseLink.WorldPose(_ecm);
  const math::Vector3d &centerOfPressure = this->dataPtr->centerOfPressure;

  // From the link origin to the centre of pressure, in the world. The
  // water is asked at the centre of pressure, the point the velocity is
  // taken at, so the two make the velocity relative to the water there.
  const math::Vector3d worldArm = pose->Rot() * centerOfPressure;
  const math::Vector3d waterPosition = pose->Pos() + worldArm;

  // Get current vector
  math::Vector3d currentVector(0, 0, 0);

  if (worldCurrent)
  {
    // The world owns the current.
    currentVector = this->dataPtr->oceanCurrent.At(
      waterPosition, _info.simTime);
  }
  else if (this->dataPtr->useCurrentTable)
  {
    currentVector = this->dataPtr->GetWaterCurrentFromEnvironment(
      _ecm, _info.simTime, waterPosition);
  }
  else
  {
    std::lock_guard lock(this->dataPtr->mtx);
    currentVector = this->dataPtr->currentVector;
  }

  // In a world whose physics follows the waves, tagged by the wave
  // buoyancy, the water also moves with them: their orbital velocity at the
  // centre of pressure, fading with depth below the still water of the
  // world's current recipe, so a vehicle near the surface is carried by the
  // waves and one deep down hardly feels them. Where the waves are only
  // drawn, the vehicle floats on flat water and nothing is added.
  if (kNullEntity == this->dataPtr->world)
    this->dataPtr->world = worldEntity(_ecm);
  const Entity world = this->dataPtr->world;
  const auto *field = _ecm.Component<components::Wavefield>(world);
  if (field && field->Data().simulation &&
      _ecm.EntityHasComponentType(world, components::WaveCoupling::typeId))
  {
    double waterLevel{0.0};
    const auto *recipe = _ecm.Component<components::OceanCurrentfield>(world);
    if (recipe)
      waterLevel = recipe->Data().params.water_level;
    currentVector += waves::WaterVelocity(field->Data(), waterLevel,
        waterPosition.X(), waterPosition.Y(), waterPosition.Z(),
        std::chrono::duration<double>(_info.simTime).count());
  }

  // The velocity of the centre of pressure: the origin's plus what the
  // rotation adds there. Only the rotation of the pose matters from here
  // on, and this is where the current enters: the state is the velocity
  // relative to the water.
  const math::Vector3d pointVelocity = linearVelocity->Data() +
    rotationalVelocity->Cross(worldArm);
  auto localLinearVelocity = pose->Rot().Inverse() *
    (pointVelocity - currentVector);
  auto localRotationalVelocity = pose->Rot().Inverse() * *rotationalVelocity;

  state(0) = localLinearVelocity.X();
  state(1) = localLinearVelocity.Y();
  state(2) = localLinearVelocity.Z();

  state(3) = localRotationalVelocity.X();
  state(4) = localRotationalVelocity.Y();
  state(5) = localRotationalVelocity.Z();

  // On the first iteration, initialize prevState from the actual velocity
  // to avoid a transient spike in the acceleration estimate.
  if (this->dataPtr->firstIteration)
  {
    this->dataPtr->prevState = state;
    this->dataPtr->firstIteration = false;
  }

  auto dt = static_cast<double>(_info.dt.count())/1e9;
  stateDot = (state - this->dataPtr->prevState)/dt;

  this->dataPtr->prevState = state;

  Eigen::Matrix<double, 6, 1> kTotalWrench =
    Eigen::Matrix<double, 6, 1>::Zero();

  // The added mass
  if (!this->dataPtr->disableAddedMass)
  {
    // Negative sign signifies the behaviour change
    const Eigen::Matrix<double, 6, 1> kAmassVec =
      - this->dataPtr->Ma * stateDot;
    kTotalWrench += kAmassVec;
  }

  // Coriolis and Centripetal forces for under water vehicles (Fossen P. 37)
  // Note: this is significantly different from VRX because we need to account
  // for the under water vehicle's additional DOF. We are just considering
  // diagonal terms here. Have yet to add the cross terms here. Also note, since
  // $M_a(0,0) = \dot X_u $ , $M_a(1,1) = \dot Y_v $ and so forth, we simply
  // load the stability derivatives from $M_a$.
  //
  // A link with <fluid_added_mass> gets these terms from the physics engine,
  // so the plugin's own would count them twice.
  if (!this->dataPtr->disableCoriolis && !this->dataPtr->hasFluidAddedMass)
  {
    // kTotalWrench gathers the left hand side of Fossen's equation,
    // M_A * dv/dt + C_A(v) * v + D(v) * v, and is applied negated below,
    // so C_A * v enters it with a plus sign like the other two terms.
    Cmat = hydro::buildCoriolisMatrix(this->dataPtr->Ma, state);
    const Eigen::Matrix<double, 6, 1> kCmatVec = Cmat * state;
    kTotalWrench += kCmatVec;
  }

  // Damping forces
  Dmat = hydro::buildDampingMatrix(
    this->dataPtr->stabilityLinearTerms,
    this->dataPtr->stabilityQuadraticAbsDerivative,
    this->dataPtr->stabilityQuadraticDerivative,
    state);

  const Eigen::Matrix<double, 6, 1> kDvec = Dmat * state;

  kTotalWrench += kDvec;

  // Coriolis current-velocity correction for <fluid_added_mass>.
  //
  // DART implicitly computes C_A(v)*v using the body's absolute velocity v.
  // Fossen's equations require C_A(v_r)*v_r where v_r = v - v_current.
  // We apply a correction wrench so the net effect uses relative velocity:
  //   Applied = -kTotalWrench, so we add (Ca_rel*v_r - Ca_abs*v) to
  //   kTotalWrench, which produces external force (Ca_abs*v - Ca_rel*v_r).
  //   Combined with DART's implicit -C_A(v)*v, the total becomes -C_A(v_r)*v_r.
  //
  // That matrix belongs to the link, not to the centre of pressure, so the
  // correction is built from the velocity of the link origin and acts there.
  if (this->dataPtr->hasFluidAddedMass)
  {
    // Body-frame velocity of the link origin, absolute and relative to the
    // water. Angular velocity is unaffected by ocean current.
    const auto localAbsLinearVelocity = pose->Rot().Inverse() *
      linearVelocity->Data();
    const auto localRelLinearVelocity = pose->Rot().Inverse() *
      (linearVelocity->Data() - currentVector);
    Eigen::Matrix<double, 6, 1> absState;
    Eigen::Matrix<double, 6, 1> relState;
    absState << localAbsLinearVelocity.X(), localAbsLinearVelocity.Y(),
      localAbsLinearVelocity.Z(), state.tail<3>();
    relState << localRelLinearVelocity.X(), localRelLinearVelocity.Y(),
      localRelLinearVelocity.Z(), state.tail<3>();

    auto Ca_abs = hydro::buildFullCoriolisMatrix(
      this->dataPtr->fluidAddedMass, absState);
    auto Ca_rel = hydro::buildFullCoriolisMatrix(
      this->dataPtr->fluidAddedMass, relState);

    // kTotalWrench acts at the centre of pressure. The same wrench at the
    // link origin is the same force there, and the moment less what that
    // force makes from the point.
    Eigen::Matrix<double, 6, 1> correction =
      Ca_rel * relState - Ca_abs * absState;
    const Eigen::Vector3d arm(
      centerOfPressure.X(), centerOfPressure.Y(), centerOfPressure.Z());
    correction.tail<3>() -= arm.cross(correction.head<3>());
    kTotalWrench += correction;
  }

  math::Vector3d totalForce(
    -kTotalWrench(0),  -kTotalWrench(1), -kTotalWrench(2));
  math::Vector3d totalTorque(
    -kTotalWrench(3),  -kTotalWrench(4), -kTotalWrench(5));

  // The force acts at the centre of pressure, so the offset overload adds
  // the moment it makes about the link origin.
  baseLink.AddWorldWrench(
    _ecm,
    pose->Rot()*(totalForce),
    pose->Rot()*totalTorque,
    centerOfPressure);
}

/////////////////////////////////////////////////
void Hydrodynamics::Reset(
      const gz::sim::UpdateInfo &,
      gz::sim::EntityComponentManager &)
{
  this->dataPtr->prevState = Eigen::Matrix<double, 6, 1>::Zero();
  this->dataPtr->firstIteration = true;
}

GZ_ADD_PLUGIN(
  Hydrodynamics, System,
  Hydrodynamics::ISystemConfigure,
  Hydrodynamics::ISystemPreUpdate,
  Hydrodynamics::ISystemReset
)

GZ_ADD_PLUGIN_ALIAS(
  Hydrodynamics,
  "gz::sim::maritime::Hydrodynamics")
