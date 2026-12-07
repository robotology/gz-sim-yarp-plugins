#include <ControlBoard.hh>

#include <ControlBoardData.hh>
#include <ControlBoardDriver.hh>
#include <ControlBoardTrajectory.hh>
#include <DeviceRegistry.hh>
#include <gzyarp/Common.hh>
#include <gzyarp/ConfigurationHelpers.hh>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdlib>
#include <exception>
#include <iostream>
#include <memory>
#include <mutex>
#include <sstream>
#include <stdexcept>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>

#include <gz/math/Vector3.hh>
#include <gz/msgs/details/wrench.pb.h>
#include <gz/plugin/Register.hh>
#include <gz/sim/Entity.hh>
#include <gz/sim/EntityComponentManager.hh>
#include <gz/sim/EventManager.hh>
#include <gz/sim/Joint.hh>
#include <gz/sim/Model.hh>
#include <gz/sim/System.hh>
#include <gz/sim/Types.hh>
#include <gz/sim/Util.hh>
#include <gz/sim/components/JointForceCmd.hh>
#include <gz/sim/components/JointType.hh>
#include <sdf/Joint.hh>
#include <sdf/Element.hh>

#include <yarp/dev/Drivers.h>
#include <yarp/dev/IControlMode.h>
#include <yarp/dev/IInteractionMode.h>
#include <yarp/dev/PidEnums.h>
#include <yarp/os/Bottle.h>
#include <yarp/os/Log.h>
#include <yarp/os/LogStream.h>
#include <yarp/os/Value.h>

using namespace gz;
using namespace sim;
using namespace systems;
using yarp::os::Bottle;

namespace gzyarp
{
using gz::msgs::Wrench;

ControlBoard::ControlBoard()
    : m_deviceRegistered(false)
{
}

ControlBoard::~ControlBoard()
{
    if (m_deviceRegistered)
    {
        DeviceRegistry::getHandler()->removeDevice(*m_ecm, m_deviceId);
        m_deviceRegistered = false;
    }

    if (m_controlBoardDriver.isValid())
    {
        m_controlBoardDriver.close();
    }
}

void ControlBoard::Configure(const Entity& _entity,
                             const std::shared_ptr<const sdf::Element>& _sdf,
                             EntityComponentManager& _ecm,
                             EventManager& _eventMgr)
{
    using ControlBoardDriverCreator
        = ::yarp::dev::DriverCreatorOf<yarp::dev::gzyarp::ControlBoardDriver>;
    yarp::dev::Drivers::factory().add(
        new ControlBoardDriverCreator("gazebo_controlboard", "", "ControlBoardDriver"));

    bool wipe = false;

    gzyarp::PluginConfigureHelper configureHelper(_ecm);

    m_ecm = &_ecm;

    if (ConfigurationHelpers::loadPluginConfiguration(_sdf, m_pluginParameters))
    {
        if (!m_pluginParameters.check("yarpDeviceName"))
        {
            yError() << "gz-sim-yarp-controlboard-system : missing yarpDeviceName parameter";
            return;
        }

        yInfo() << "gz-sim-yarp-controlboard-system: configuration of device "
                << m_pluginParameters.find("yarpDeviceName").asString() << " loaded";
    } else
    {
        yError() << "gz-sim-yarp-controlboard-system : missing configuration";
        return;
    }

    std::string yarpDeviceName = m_pluginParameters.find("yarpDeviceName").asString();

    m_robotScopedName = gz::sim::scopedName(_entity, _ecm, "/");
    m_model = Model(_entity);

    m_pluginParameters.put(yarp::dev::gzyarp::YarpControlBoardScopedName.c_str(),
                           m_robotScopedName.c_str());

    m_pluginParameters.put("device", "gazebo_controlboard");

    // First check if there is the initialConfiguration element
    if (_sdf->HasElement("initialConfiguration"))
    {
        std::string initialConfiguration = _sdf->Get<std::string>("initialConfiguration");
        m_pluginParameters.put("initialConfiguration", initialConfiguration);
    }

    // Then check if there is any override for the initialConfiguration element
    std::unordered_map<std::string, std::string> overridenParameters;
    DeviceRegistry::getHandler()->getConfigurationOverrideForYARPDevice(
        _ecm, m_robotScopedName, yarpDeviceName, overridenParameters);
    if (overridenParameters.find("gzyarp-xml-element-initialConfiguration") != overridenParameters.end())
    {
        m_pluginParameters.put("initialConfiguration",
                               overridenParameters["gzyarp-xml-element-initialConfiguration"]);
    }

    if (!m_controlBoardDriver.open(m_pluginParameters))
    {
        yError() << "gz-sim-yarp-controlboard-system Plugin failed: error in opening yarp "
                    "driver";
        return;
    }

    auto& coupling_group_bottle = m_pluginParameters.findGroup("COUPLING");
    if (!coupling_group_bottle.isNull()) {
        yarp::os::Property couplingParameters;
        couplingParameters.fromString(m_pluginParameters.toString());
        couplingParameters.unput("device");
        // We need to remove the device name from the coupling parameters and set the one for the coupling driver
        // The coupling driver needs some parameters stored in the controlboard configuration, then we copy it
        auto coupling_device_str = coupling_group_bottle.find("device").asString();
        couplingParameters.put("device", coupling_device_str);
        if(!m_coupling_driver.open(couplingParameters))
        {
            yError() << "gz-sim-yarp-controlboard-system Plugin failed: error in opening yarp "
                        "coupling driver with device name " << coupling_device_str;
            return;
        }
        if(!m_coupling_driver.view(m_controlBoardData.ijointcoupling)) {
            yError() << "gz-sim-yarp-controlboard-system Plugin failed: error in getting "
                        "IJointCoupling interface from device with name " << coupling_device_str;
            return;
        }

    }

    if (!DeviceRegistry::getHandler()
             ->setDevice(_entity, _ecm, yarpDeviceName, &m_controlBoardDriver, m_deviceId))
    {
        yError() << "gz-sim-yarp-basestate-system: failed setting scopedDeviceName(="
                 << m_robotScopedName << ")";
        return;
    }

    IControlBoardData* iControlBoardData = nullptr;
    auto viewOk = m_controlBoardDriver.view(iControlBoardData);

    if (!viewOk || !iControlBoardData)
    {
        yError() << "gz-sim-yarp-controlboard-system Plugin failed: error in getting "
                    "IControlBoardData interface";
        return;
    }
    iControlBoardData->setControlBoardData(&m_controlBoardData);

    if (!setJointProperties(_ecm))
    {
        yError() << "gz-sim-yarp-controlboard-system: failed setting joint properties";
        return;
    }

    resetPositionsAndTrajectoryGenerators(_ecm);

    configureHelper.setConfigureIsSuccessful(true);
    yInfo() << "Registered YARP device with instance name:" << m_deviceId;
    m_deviceRegistered = true;
}

void ControlBoard::PreUpdate(const UpdateInfo& _info, EntityComponentManager& _ecm)
{
    if (!updateTrajectories(_info, _ecm))
    {
        yError() << "Error while updating trajectories";
    }

    if (!updateReferences(_info, _ecm))
    {
        yError() << "Error while updating control references";
    }
}

void ControlBoard::PostUpdate(const UpdateInfo& _info, const EntityComponentManager& _ecm)
{
    double dt = updateSimTime(_info);

    if (!readJointsMeasurements(_ecm, dt))
    {
        yError() << "Error while reading joints measurements";
    }

    // checkForJointsHwFault();
}

// Private methods

bool ControlBoard::setJointProperties(EntityComponentManager& _ecm)
{
    std::vector<std::string> jointNames{};
    bool paramOk = gzyarp::readVectorFromConfigFile(m_pluginParameters, "jointNames", jointNames);

    if (!paramOk)
    {
        yError() << "Error while reading jointNames parameter from plugin parameters";
        return false;
    }

    auto jointsFromConfigNum = jointNames.size();
    yInfo() << "Found " + std::to_string(jointsFromConfigNum)
                   + " joints from the plugin configuration.";

    {
        std::lock_guard<std::mutex> lock(m_controlBoardData.mutex);

        m_controlBoardData.physicalJoints.resize(jointsFromConfigNum);

        auto jointEntititesCount = m_model.JointCount(_ecm);
        yInfo() << "Found " + std::to_string(jointEntititesCount)
                       + " joints from the model description.";

        m_controlBoardData.physicalJoints.resize(jointsFromConfigNum);
        for (size_t i = 0; i < jointsFromConfigNum; i++)
        {
            std::string jointFromConfigName = jointNames[i];

            auto jointEntity = m_model.JointByName(_ecm, jointFromConfigName);
            if (!jointEntity)
            {
                yError() << "Joint " << jointFromConfigName
                         << " not found in the model description.";
                return false;
            }

            // Enable position, velocity and wrench check
            auto gzJoint = Joint(jointEntity);
            gzJoint.EnablePositionCheck(_ecm, true);
            gzJoint.EnableVelocityCheck(_ecm, true);
            gzJoint.EnableTransmittedWrenchCheck(_ecm, true);

            auto jointTypeComponent = _ecm.Component<gz::sim::components::JointType>(jointEntity);

            if (jointTypeComponent != nullptr && jointTypeComponent->Data() == sdf::JointType::PRISMATIC)
            {
                m_controlBoardData.physicalJoints[i].jointType =
                    yarp::dev::JointTypeEnum::VOCAB_JOINTTYPE_PRISMATIC;
            }
            else if (jointTypeComponent != nullptr && jointTypeComponent->Data() == sdf::JointType::REVOLUTE)
            {
                m_controlBoardData.physicalJoints[i].jointType =
                    yarp::dev::JointTypeEnum::VOCAB_JOINTTYPE_REVOLUTE;
            } 
            else 
            {
                yError() << "Joint " << jointFromConfigName
                         << " has unsupported joint type. Only PRISMATIC and REVOLUTE are supported.";
                return false;
            }

            // Initialize JointProperties object
            m_controlBoardData.physicalJoints[i].commonJointProperties.name = jointFromConfigName;
            m_gzJoints.push_back(gzJoint);

            yInfo() << "Joint " << jointFromConfigName << " added to the control board data.";
        }
        if (!m_controlBoardData.initCoupledJoints())
        {
            yError() << "Error while initializing coupled joints";
            return false;
        }

        // Let's initialize all the buffers/vectors
        if (!configureBuffers()) {
            yError() << "Error while configuring buffers";
            return false;
        }


        for (size_t i=0; i<m_controlBoardData.actuatedAxes.size(); i++)
        {
            if (m_controlBoardData.ijointcoupling) {
                bool ok = m_controlBoardData.ijointcoupling->getActuatedAxisName(i, m_controlBoardData.actuatedAxes[i].commonJointProperties.name);
                if (!ok) {
                    yError() << "Error while getting actuated axis name";
                    return false;
                }
            }
            else {
                m_controlBoardData.actuatedAxes[i].commonJointProperties.name = m_controlBoardData.physicalJoints[i].commonJointProperties.name;
            }
        }

        if (!initializeJointPositionLimits(_ecm))
        {
            yError() << "Error while setting joint position limits";
            return false;
        }

        if (!initializeJointVelocityLimits(_ecm))
        {
            yError() << "Error while setting joint velocity limits";
            return false;
        }

        if (!initializeTrajectoryGenerators())
        {
            yError() << "Error while setting trajectory generators";
            return false;
        }

        if (!initializeVelocityControlType())
        {
            yError() << "Error while setting the velocity control type";
            return false;
        }

#if (YARP_VERSION_MAJOR > 3)
       for (int i = 0; i < m_controlBoardData.physicalJoints.size(); ++i)
       {
           m_controlBoardData.physicalJoints[i].availablePids.push_back(yarp::dev::PidControlTypeEnum::VOCAB_PIDTYPE_POSITION_1);
           m_controlBoardData.physicalJoints[i].availablePids.push_back(yarp::dev::PidControlTypeEnum::VOCAB_PIDTYPE_POSITION_2);
           m_controlBoardData.physicalJoints[i].availablePids.push_back(yarp::dev::PidControlTypeEnum::VOCAB_PIDTYPE_POSITION_3);
           m_controlBoardData.physicalJoints[i].availablePids.push_back(yarp::dev::PidControlTypeEnum::VOCAB_PIDTYPE_POSITION_DIRECT_1);
           m_controlBoardData.physicalJoints[i].availablePids.push_back(yarp::dev::PidControlTypeEnum::VOCAB_PIDTYPE_POSITION_DIRECT_2);
           m_controlBoardData.physicalJoints[i].availablePids.push_back(yarp::dev::PidControlTypeEnum::VOCAB_PIDTYPE_POSITION_DIRECT_3);
           m_controlBoardData.physicalJoints[i].availablePids.push_back(yarp::dev::PidControlTypeEnum::VOCAB_PIDTYPE_VELOCITY_1);
           m_controlBoardData.physicalJoints[i].availablePids.push_back(yarp::dev::PidControlTypeEnum::VOCAB_PIDTYPE_VELOCITY_2);
           m_controlBoardData.physicalJoints[i].availablePids.push_back(yarp::dev::PidControlTypeEnum::VOCAB_PIDTYPE_VELOCITY_3);
           m_controlBoardData.physicalJoints[i].availablePids.push_back(yarp::dev::PidControlTypeEnum::VOCAB_PIDTYPE_VELOCITY_DIRECT_1);
           m_controlBoardData.physicalJoints[i].availablePids.push_back(yarp::dev::PidControlTypeEnum::VOCAB_PIDTYPE_VELOCITY_DIRECT_2);
           m_controlBoardData.physicalJoints[i].availablePids.push_back(yarp::dev::PidControlTypeEnum::VOCAB_PIDTYPE_VELOCITY_DIRECT_3);
           m_controlBoardData.physicalJoints[i].availablePids.push_back(yarp::dev::PidControlTypeEnum::VOCAB_PIDTYPE_MIXED_1);
           m_controlBoardData.physicalJoints[i].availablePids.push_back(yarp::dev::PidControlTypeEnum::VOCAB_PIDTYPE_MIXED_2);
           m_controlBoardData.physicalJoints[i].availablePids.push_back(yarp::dev::PidControlTypeEnum::VOCAB_PIDTYPE_MIXED_3);
           m_controlBoardData.physicalJoints[i].availablePids.push_back(yarp::dev::PidControlTypeEnum::VOCAB_PIDTYPE_CURRENT_1);
           m_controlBoardData.physicalJoints[i].availablePids.push_back(yarp::dev::PidControlTypeEnum::VOCAB_PIDTYPE_CURRENT_2);
           m_controlBoardData.physicalJoints[i].availablePids.push_back(yarp::dev::PidControlTypeEnum::VOCAB_PIDTYPE_CURRENT_3);
           m_controlBoardData.physicalJoints[i].availablePids.push_back(yarp::dev::PidControlTypeEnum::VOCAB_PIDTYPE_TORQUE_1);
           m_controlBoardData.physicalJoints[i].availablePids.push_back(yarp::dev::PidControlTypeEnum::VOCAB_PIDTYPE_TORQUE_2);
           m_controlBoardData.physicalJoints[i].availablePids.push_back(yarp::dev::PidControlTypeEnum::VOCAB_PIDTYPE_TORQUE_3);
           
           m_controlBoardData.physicalJoints[i].availableControlModes.push_back(yarp::dev::SelectableControlModeEnum::VOCAB_CM_IDLE);
           m_controlBoardData.physicalJoints[i].availableControlModes.push_back(yarp::dev::SelectableControlModeEnum::VOCAB_CM_TORQUE);
           m_controlBoardData.physicalJoints[i].availableControlModes.push_back(yarp::dev::SelectableControlModeEnum::VOCAB_CM_POSITION);
           m_controlBoardData.physicalJoints[i].availableControlModes.push_back(yarp::dev::SelectableControlModeEnum::VOCAB_CM_POSITION_DIRECT);
           m_controlBoardData.physicalJoints[i].availableControlModes.push_back(yarp::dev::SelectableControlModeEnum::VOCAB_CM_VELOCITY);
           m_controlBoardData.physicalJoints[i].availableControlModes.push_back(yarp::dev::SelectableControlModeEnum::VOCAB_CM_VELOCITY_DIRECT);
           m_controlBoardData.physicalJoints[i].availableControlModes.push_back(yarp::dev::SelectableControlModeEnum::VOCAB_CM_CURRENT);
           m_controlBoardData.physicalJoints[i].availableControlModes.push_back(yarp::dev::SelectableControlModeEnum::VOCAB_CM_PWM);
           m_controlBoardData.physicalJoints[i].availableControlModes.push_back(yarp::dev::SelectableControlModeEnum::VOCAB_CM_MIXED);
           m_controlBoardData.physicalJoints[i].availableControlModes.push_back(yarp::dev::SelectableControlModeEnum::VOCAB_CM_FORCE_IDLE);
        }
    
        if (!initializePIDs(yarp::dev::PidControlTypeEnum::VOCAB_PIDTYPE_POSITION_1) ||
            !initializePIDs(yarp::dev::PidControlTypeEnum::VOCAB_PIDTYPE_POSITION_2) ||
            !initializePIDs(yarp::dev::PidControlTypeEnum::VOCAB_PIDTYPE_POSITION_3))
        {
            yError() << "Error while initializing POSITION PIDs";
            return false;
        }
        if (!initializePIDs(yarp::dev::PidControlTypeEnum::VOCAB_PIDTYPE_POSITION_DIRECT_1) ||
            !initializePIDs(yarp::dev::PidControlTypeEnum::VOCAB_PIDTYPE_POSITION_DIRECT_2) ||
            !initializePIDs(yarp::dev::PidControlTypeEnum::VOCAB_PIDTYPE_POSITION_DIRECT_3))
        {
            yError() << "Error while initializing POSITION_DIRECT PIDs";
            return false;
        }
        if (!initializePIDs(yarp::dev::PidControlTypeEnum::VOCAB_PIDTYPE_VELOCITY_1) ||
            !initializePIDs(yarp::dev::PidControlTypeEnum::VOCAB_PIDTYPE_VELOCITY_2) ||
            !initializePIDs(yarp::dev::PidControlTypeEnum::VOCAB_PIDTYPE_VELOCITY_3))
        {
            yError() << "Error while initializing VELOCITY PIDs";
            return false;
        }
        if (!initializePIDs(yarp::dev::PidControlTypeEnum::VOCAB_PIDTYPE_VELOCITY_DIRECT_1) ||
            !initializePIDs(yarp::dev::PidControlTypeEnum::VOCAB_PIDTYPE_VELOCITY_DIRECT_2) ||
            !initializePIDs(yarp::dev::PidControlTypeEnum::VOCAB_PIDTYPE_VELOCITY_DIRECT_3))
        {
            yError() << "Error while initializing VELOCITY_DIRECT PIDs";
            return false;
        }
        if (!initializePIDs(yarp::dev::PidControlTypeEnum::VOCAB_PIDTYPE_MIXED_1) ||
            !initializePIDs(yarp::dev::PidControlTypeEnum::VOCAB_PIDTYPE_MIXED_2) ||
            !initializePIDs(yarp::dev::PidControlTypeEnum::VOCAB_PIDTYPE_MIXED_3))
        {
            yError() << "Error while initializing MIXED PIDs";
            return false;
        }
#else
        if (!initializePIDs(yarp::dev::PidControlTypeEnum::VOCAB_PIDTYPE_POSITION))
        {
            yError() << "Error while initializing POSITION PIDs";
            return false;
        }
        if (!initializePIDs(yarp::dev::PidControlTypeEnum::VOCAB_PIDTYPE_VELOCITY))
        {
            yError() << "Error while initializing VELOCITY PIDs";
            return false;
        }
#endif

    } // lock_guard

    return true;
}

double ControlBoard::updateSimTime(const UpdateInfo& _info)
{
    std::lock_guard<std::mutex> lock(m_controlBoardData.mutex);

    double previousSimTime = m_controlBoardData.simTime.getTime();
    m_controlBoardData.simTime.update(_info.simTime.count() / 1e9);
    return m_controlBoardData.simTime.getTime() - previousSimTime;
}

bool ControlBoard::readJointsMeasurements(const gz::sim::EntityComponentManager& _ecm, double dt)
{
    std::lock_guard<std::mutex> lock(m_controlBoardData.mutex);

    for (int i = 0; i < m_controlBoardData.physicalJoints.size(); i++)
    {
        auto& joint = m_controlBoardData.physicalJoints[i];
        auto& gzJoint = m_gzJoints[i];

        // Enabling a measurement creates its component with an empty vector.
        // Physics must populate it before the first element can be read.
        const auto position = gzJoint.Position(_ecm);
        if (position.has_value() && !position->empty())
        {
            joint.commonJointProperties.position = ControlBoardData::convertGazeboToUser(joint, position->front());
            m_physicalJointsPositionBuffer[i] = joint.commonJointProperties.position;
        } else
        {
            yError() << "Position measurement is unavailable for joint " << joint.commonJointProperties.name
                     << ". Check that gz::sim::systems::Physics is loaded in the world.";
            return false;
        }

        const auto velocity = gzJoint.Velocity(_ecm);
        if (velocity.has_value() && !velocity->empty())
        {
            auto prevVelocity = joint.commonJointProperties.velocity;
            joint.commonJointProperties.velocity = ControlBoardData::convertGazeboToUser(joint, velocity->front());
            m_physicalJointsVelocityBuffer[i] = joint.commonJointProperties.velocity;
            joint.commonJointProperties.acceleration = (joint.commonJointProperties.velocity - prevVelocity) / dt;
            m_physicalJointsAcceleratonBuffer[i] = joint.commonJointProperties.acceleration;
        } else
        {
            yError() << "Velocity measurement is unavailable for joint " << joint.commonJointProperties.name
                     << ". Check that gz::sim::systems::Physics is loaded in the world.";
            return false;
        }

        const auto wrench = gzJoint.TransmittedWrench(_ecm);
        if (wrench.has_value() && !wrench->empty())
        {
            joint.commonJointProperties.torque
                = getJointTorqueFromTransmittedWrench(gzJoint,
                                                      wrench->front(),
                                                      _ecm);
            m_physicalJointsTorqueBuffer[i] = joint.commonJointProperties.torque;
        } else
        {
            yError() << "Error while reading torque for joint " << joint.commonJointProperties.name;
            return false;
        }
    }

    if (m_controlBoardData.ijointcoupling){
        m_controlBoardData.ijointcoupling->convertFromPhysicalJointsToActuatedAxesPos(m_physicalJointsPositionBuffer, m_actuatedAxesPositionBuffer);
        m_controlBoardData.ijointcoupling->convertFromPhysicalJointsToActuatedAxesVel(m_physicalJointsPositionBuffer, m_physicalJointsVelocityBuffer, m_actuatedAxesVelocityBuffer);
        m_controlBoardData.ijointcoupling->convertFromPhysicalJointsToActuatedAxesAcc(m_physicalJointsPositionBuffer, m_physicalJointsVelocityBuffer, m_physicalJointsAcceleratonBuffer, m_actuatedAxesAcceleratonBuffer);
        m_controlBoardData.ijointcoupling->convertFromPhysicalJointsToActuatedAxesTrq(m_physicalJointsPositionBuffer, m_physicalJointsTorqueBuffer, m_actuatedAxesTorqueBuffer);

        for (int i = 0; i < m_controlBoardData.actuatedAxes.size(); i++)
        {
            m_controlBoardData.actuatedAxes[i].commonJointProperties.position = m_actuatedAxesPositionBuffer[i];
            m_controlBoardData.actuatedAxes[i].commonJointProperties.velocity = m_actuatedAxesVelocityBuffer[i];
            m_controlBoardData.actuatedAxes[i].commonJointProperties.acceleration = m_actuatedAxesAcceleratonBuffer[i];
            m_controlBoardData.actuatedAxes[i].commonJointProperties.torque = m_actuatedAxesTorqueBuffer[i];
        }
    }
    else {
        // If no coupling is present, the actuated axes are the same as the physical joints
        for (int i = 0; i < m_controlBoardData.actuatedAxes.size(); i++)
        {
            m_controlBoardData.actuatedAxes[i].commonJointProperties.position = m_controlBoardData.physicalJoints[i].commonJointProperties.position;
            m_controlBoardData.actuatedAxes[i].commonJointProperties.velocity = m_controlBoardData.physicalJoints[i].commonJointProperties.velocity;
            m_controlBoardData.actuatedAxes[i].commonJointProperties.acceleration = m_controlBoardData.physicalJoints[i].commonJointProperties.acceleration;
            m_controlBoardData.actuatedAxes[i].commonJointProperties.torque = m_controlBoardData.physicalJoints[i].commonJointProperties.torque;
        }
    }
    return true;
}

double
ControlBoard::getJointTorqueFromTransmittedWrench(const Joint& gzJoint,
                                                  const Wrench& wrench,
                                                  const gz::sim::EntityComponentManager& ecm) const
{

    auto axis = gzJoint.Axis(ecm).value()[0].Xyz();
    // TODO manage different types of joints

    // Revolute Joint
    // Motion subspace s = [0_3; axis]
    auto wrench_torque
        = gz::math::Vector3d(wrench.torque().x(), wrench.torque().y(), wrench.torque().z());
    double torque = wrench_torque.Dot(axis);
    return torque;
}

void ControlBoard::checkForJointsHwFault()
{
    std::lock_guard<std::mutex> lock(m_controlBoardData.mutex);
    for (auto& joint : m_controlBoardData.actuatedAxes)
    {
        if (joint.commonJointProperties.controlMode != VOCAB_CM_HW_FAULT && std::abs(joint.commonJointProperties.torque) > joint.commonJointProperties.maxTorqueAbs)
        {
            joint.commonJointProperties.controlMode = VOCAB_CM_HW_FAULT;
            yError() << "An hardware fault occurred on joint " << joint.commonJointProperties.name
                     << " torque too big! ( " << joint.commonJointProperties.torque << " )";
        }
    }
}

bool ControlBoard::updateTrajectories(const UpdateInfo& _info, EntityComponentManager& _ecm)
{
    std::lock_guard<std::mutex> lock(m_controlBoardData.mutex);

    // TODO: execute the following at control update time

    // Simulation time step, used to integrate the velocity references into position references
    const double dt = std::chrono::duration<double>(_info.dt).count();

    for (auto& joint : m_controlBoardData.actuatedAxes)
    {
        const auto controlMode = joint.commonJointProperties.controlMode;

        // Velocity reference (VELOCITY and MIXED): ramp to the commanded velocity, stop if no
        // command was received recently
        if ((controlMode == VOCAB_CM_VELOCITY || controlMode == VOCAB_CM_MIXED)
            && joint.speedRampHandler)
        {
            if (joint.velocityWatchdog->isExpired())
            {
                joint.speedRampHandler->stop();
            }
            joint.speedRampHandler->update();
            joint.commonJointProperties.refVelocity = joint.speedRampHandler->getCurrentValue();
        }

        switch (controlMode)
        {
        case VOCAB_CM_POSITION:
            joint.commonJointProperties.refPosition = joint.trajectoryGenerator->computeTrajectory();
            joint.isMotionDone = joint.trajectoryGenerator->isMotionDone();
            break;
        case VOCAB_CM_MIXED: {
            // Position reference = trajectory of the last positionMove + integral of the velocity
            // references of velocityMove (equivalent to gazebo-yarp-plugins, that sums the
            // trajectory steps and the velocity integral)
            const double trajectoryReference = joint.trajectoryGenerator->computeTrajectory();
            joint.mixedModeVelocityIntegral += joint.commonJointProperties.refVelocity * dt;
            joint.commonJointProperties.refPosition
                = std::clamp(trajectoryReference + joint.mixedModeVelocityIntegral,
                             joint.commonJointProperties.positionLimitMin,
                             joint.commonJointProperties.positionLimitMax);
            // anti-windup: do not keep integrating the velocity beyond the position limits
            joint.mixedModeVelocityIntegral
                = joint.commonJointProperties.refPosition - trajectoryReference;
            joint.isMotionDone = joint.trajectoryGenerator->isMotionDone();
            break;
        }
#if (YARP_VERSION_MAJOR > 3)
        case VOCAB_CM_VELOCITY_DIRECT:
            if (joint.velocityWatchdog->isExpired())
            {
                joint.commonJointProperties.refVelocity = 0;
            }
            break;
#endif
        case VOCAB_CM_VELOCITY:
            if (m_controlBoardData.velocityControlType
                == VelocityControlType::IntegratorAndPositionPid)
            {
                joint.commonJointProperties.refPosition
                    = std::clamp(joint.commonJointProperties.refPosition
                                     + joint.commonJointProperties.refVelocity * dt,
                                 joint.commonJointProperties.positionLimitMin,
                                 joint.commonJointProperties.positionLimitMax);
            }
            break;
        }
    }

    return true;
}

bool ControlBoard::updateReferences(const UpdateInfo& _info, EntityComponentManager& _ecm)
{
    std::lock_guard<std::mutex> lock(m_controlBoardData.mutex);

    double forceReference{};

    if(m_controlBoardData.ijointcoupling) {
        // If a coupling is present, we need to convert the actuated axes references to physical
        // joints references (position, velocity and torque)
        for (int i = 0; i < m_controlBoardData.actuatedAxes.size(); i++)
        {
            m_actuatedAxesPositionBuffer[i] = m_controlBoardData.actuatedAxes[i].commonJointProperties.refPosition;
            m_actuatedAxesRefVelocityBuffer[i]
                = m_controlBoardData.actuatedAxes[i].commonJointProperties.refVelocity;
            m_actuatedAxesTorqueBuffer[i] = m_controlBoardData.actuatedAxes[i].commonJointProperties.refTorque;
        }

        m_controlBoardData.ijointcoupling->convertFromActuatedAxesToPhysicalJointsPos(m_actuatedAxesPositionBuffer, m_physicalJointsPositionBuffer);
        m_controlBoardData.ijointcoupling
            ->convertFromActuatedAxesToPhysicalJointsVel(m_actuatedAxesPositionBuffer,
                                                         m_actuatedAxesRefVelocityBuffer,
                                                         m_physicalJointsRefVelocityBuffer);
        m_controlBoardData.ijointcoupling->convertFromActuatedAxesToPhysicalJointsTrq(m_actuatedAxesPositionBuffer, m_actuatedAxesTorqueBuffer, m_physicalJointsTorqueBuffer);

        for(auto i = 0; i < m_controlBoardData.physicalJoints.size(); i++)
        {
            m_controlBoardData.physicalJoints[i].commonJointProperties.refPosition = m_physicalJointsPositionBuffer[i];
            m_controlBoardData.physicalJoints[i].commonJointProperties.refVelocity
                = m_physicalJointsRefVelocityBuffer[i];
            m_controlBoardData.physicalJoints[i].commonJointProperties.refTorque = m_physicalJointsTorqueBuffer[i];
        }
    }
    else {
        // If no coupling is present, the actuated axes are the same as the physical joints
        for (int i = 0; i < m_controlBoardData.actuatedAxes.size(); i++)
        {
            m_controlBoardData.physicalJoints[i].commonJointProperties.refPosition = m_controlBoardData.actuatedAxes[i].commonJointProperties.refPosition;
            m_controlBoardData.physicalJoints[i].commonJointProperties.refVelocity = m_controlBoardData.actuatedAxes[i].commonJointProperties.refVelocity;
            m_controlBoardData.physicalJoints[i].commonJointProperties.refTorque = m_controlBoardData.actuatedAxes[i].commonJointProperties.refTorque;
        }
    }

    for (int i = 0; i < m_controlBoardData.physicalJoints.size(); i++)
    {
        auto& joint = m_controlBoardData.physicalJoints[i];

        // With integrator_and_position_pid the velocity reference has been integrated into
        // refPosition in updateTrajectories, therefore the joint is controlled as in position mode
        // (as in gazebo-yarp-plugins)
        int controlLaw = joint.commonJointProperties.controlMode;
        if (controlLaw == VOCAB_CM_VELOCITY
            && m_controlBoardData.velocityControlType
                   == VelocityControlType::IntegratorAndPositionPid)
        {
            controlLaw = VOCAB_CM_POSITION;
        }

        switch (controlLaw)
        {
        case VOCAB_CM_TORQUE:
            forceReference = joint.commonJointProperties.refTorque;
            break;
#if (YARP_VERSION_MAJOR > 3)
        case VOCAB_CM_VELOCITY_DIRECT:
        {
            auto& pid = joint.pidControllers[joint.selected_vel_dir_pid];
            forceReference = pid.Update(ControlBoardData::convertUserToGazebo(joint, joint.commonJointProperties.velocity)
                             - ControlBoardData::convertUserToGazebo(joint, joint.commonJointProperties.refVelocity),
                             _info.dt);
            break;
        }
        case VOCAB_CM_VELOCITY:
        {
            auto& pid = joint.pidControllers[joint.selected_vel_pid];
            forceReference = pid.Update(ControlBoardData::convertUserToGazebo(joint, joint.commonJointProperties.velocity)
                             - ControlBoardData::convertUserToGazebo(joint, joint.commonJointProperties.refVelocity),
                             _info.dt);
            break;
        }
        case VOCAB_CM_POSITION_DIRECT:
        {
            auto& pid = joint.pidControllers[joint.selected_pos_dir_pid];
            forceReference = pid.Update(ControlBoardData::convertUserToGazebo(joint, joint.commonJointProperties.position)
                                        - ControlBoardData::convertUserToGazebo(joint, joint.commonJointProperties.refPosition),
                                        _info.dt);
            break;
        }
        case VOCAB_CM_POSITION:
        case VOCAB_CM_MIXED: {
            // MIXED tracks the combined position reference with the position PID (as in
            // gazebo-yarp-plugins)
            auto& pid = joint.pidControllers[joint.selected_pos_pid];
            forceReference = pid.Update(ControlBoardData::convertUserToGazebo(joint, joint.commonJointProperties.position)
                                        - ControlBoardData::convertUserToGazebo(joint, joint.commonJointProperties.refPosition),
                                        _info.dt);
            break;
        }
#else
        case VOCAB_CM_VELOCITY:
        {
            auto& pid = joint.pidControllers[yarp::dev::PidControlTypeEnum::VOCAB_PIDTYPE_VELOCITY];
            forceReference = pid.Update(ControlBoardData::convertUserToGazebo(joint, joint.commonJointProperties.velocity)
                             - ControlBoardData::convertUserToGazebo(joint, joint.commonJointProperties.refVelocity),
                             _info.dt);
            break;
        }
        case VOCAB_CM_POSITION:
        case VOCAB_CM_POSITION_DIRECT:
        case VOCAB_CM_MIXED: {
            // TODO manage motor positions instead of joint positions when implemented
            auto& pid = joint.pidControllers[yarp::dev::PidControlTypeEnum::VOCAB_PIDTYPE_POSITION];
            forceReference = pid.Update(ControlBoardData::convertUserToGazebo(joint, joint.commonJointProperties.position)
                                            - ControlBoardData::convertUserToGazebo(joint, joint.commonJointProperties.refPosition),
                                        _info.dt);
            break;
        }
#endif
        case VOCAB_CM_IDLE:
        case VOCAB_CM_HW_FAULT:
            forceReference = 0.0;
            break;
        default:
            yWarning() << "Joint " << joint.commonJointProperties.name << " control mode " << joint.commonJointProperties.controlMode
                       << " is currently not implemented";
            return false;
        };

        // TODO check if joint is within limits

        std::vector<double> forceVec{forceReference};

        m_gzJoints[i].SetForce(_ecm, forceVec);
    }

    return true;
}

bool ControlBoard::initializePIDs(yarp::dev::PidControlTypeEnum pid_type)
{
    std::string pid_section;
#if (YARP_VERSION_MAJOR > 3)
    if (pid_type == yarp::dev::PidControlTypeEnum::VOCAB_PIDTYPE_POSITION_1 || 
        pid_type == yarp::dev::PidControlTypeEnum::VOCAB_PIDTYPE_POSITION_2 ||
        pid_type == yarp::dev::PidControlTypeEnum::VOCAB_PIDTYPE_POSITION_3 ||
        pid_type == yarp::dev::PidControlTypeEnum::VOCAB_PIDTYPE_POSITION_DIRECT_1 || 
        pid_type == yarp::dev::PidControlTypeEnum::VOCAB_PIDTYPE_POSITION_DIRECT_2 || 
        pid_type == yarp::dev::PidControlTypeEnum::VOCAB_PIDTYPE_POSITION_DIRECT_3 ||
        pid_type == yarp::dev::PidControlTypeEnum::VOCAB_PIDTYPE_MIXED_1 || 
        pid_type == yarp::dev::PidControlTypeEnum::VOCAB_PIDTYPE_MIXED_2 || 
        pid_type == yarp::dev::PidControlTypeEnum::VOCAB_PIDTYPE_MIXED_3)
    {
        pid_section = "POSITION_CONTROL";
    }
    else 
    if (pid_type == yarp::dev::PidControlTypeEnum::VOCAB_PIDTYPE_VELOCITY_1 || 
        pid_type == yarp::dev::PidControlTypeEnum::VOCAB_PIDTYPE_VELOCITY_2 ||
        pid_type == yarp::dev::PidControlTypeEnum::VOCAB_PIDTYPE_VELOCITY_3 ||
        pid_type == yarp::dev::PidControlTypeEnum::VOCAB_PIDTYPE_VELOCITY_DIRECT_1 || 
        pid_type == yarp::dev::PidControlTypeEnum::VOCAB_PIDTYPE_VELOCITY_DIRECT_2 || 
        pid_type == yarp::dev::PidControlTypeEnum::VOCAB_PIDTYPE_VELOCITY_DIRECT_3)
    {
        pid_section = "VELOCITY_CONTROL";
    }
    else
    {
        yError() << "Invalid PidType in initializePIDs()";
        return false;
    }   
#else
    if (pid_type == yarp::dev::PidControlTypeEnum::VOCAB_PIDTYPE_POSITION)
    {
        pid_section = "POSITION_CONTROL";
    }
    else if (pid_type == yarp::dev::PidControlTypeEnum::VOCAB_PIDTYPE_VELOCITY)
    {
        pid_section = "VELOCITY_CONTROL";
    }
    else
    {
        yError() << "Invalid PidType in initializePIDs()";
        return false;
    }
#endif

    if (!m_pluginParameters.check(pid_section))
    {
        yError() << "Group POSITION_CONTROL not found in plugin configuration";
        return false;
    }
    Bottle pidGroup = m_pluginParameters.findGroup(pid_section);

    size_t numberOfPhysicalJoints = m_controlBoardData.physicalJoints.size();
    auto cUnits = AngleUnitEnum::DEG;

    // control units block
    yarp::os::Value controlUnitsValue = pidGroup.find("controlUnits");
    if (!controlUnitsValue.isNull() && controlUnitsValue.isString())
    {
        if (controlUnitsValue.asString() == "metric_units")
        {
            cUnits = AngleUnitEnum::DEG;
        } else if (controlUnitsValue.asString() == "si_units")
        {
            cUnits = AngleUnitEnum::RAD;
        } else
        {
            yError() << "invalid controlUnits value";
            return false;
        }
    } else
    {
        yError() << pid_section << ": 'controlUnits' param missing. Cannot "
                    "continue";
        return false;
    }

    // control law block
    yarp::os::Value controlLawValue = pidGroup.find("controlLaw");
    if (!controlLawValue.isNull() && controlLawValue.isString())
    {
        if (controlLawValue.asString() == "joint_pid_gazebo_v1")
        {
            for (size_t i = 0; i < numberOfPhysicalJoints; i++)
                m_controlBoardData.physicalJoints[i].positionControlLaw = "joint_pid_gazebo_v1";
        } else
        {
            yError() << "invalid controlLaw value";
            return false;
        }
    } else
    {
        yError() << pid_section << ": 'controlLaw' parameter missing";
        return false;
    }

    std::vector<yarp::dev::Pid> yarpPIDs(numberOfPhysicalJoints);

    std::vector<std::pair<std::string, std::string>> parameters
        = {{"kp", "Pid kp parameter"},
           {"kd", "Pid kd parameter"},
           {"ki", "Pid ki parameter"},
           {"maxInt", "Pid maxInt parameter"},
           {"maxOutput", "Pid maxOutput parameter"},
           {"shift", "Pid shift parameter"},
           {"ko", "Pid ko parameter"},
           {"stictionUp", "Pid stictionUp"},
           {"stictionDwn", "Pid stictionDwn"}};

    for (const auto& param : parameters)
    {
        std::vector<double> pidParams{};
        if (!tryGetGroup(pidGroup, pidParams, param.first, param.second, numberOfPhysicalJoints))
        {
            return false;
        }
        setYarpPIDsParam(pidParams, param.first, yarpPIDs, numberOfPhysicalJoints);
    }

    setJointPIDs(cUnits, yarpPIDs, pid_type);

    return true;
}

bool ControlBoard::initializeVelocityControlType()
{
    // Same parameter as in gazebo-yarp-plugins; if it is missing, the velocity PID is used
    // directly (previous behaviour of gz-sim-yarp-plugins)
    Bottle velocityGroup = m_pluginParameters.findGroup("VELOCITY_CONTROL");
    yarp::os::Value typeValue = velocityGroup.find("velocityControlImplementationType");
    if (velocityGroup.isNull() || typeValue.isNull())
    {
        m_controlBoardData.velocityControlType = VelocityControlType::DirectVelocityPid;
        return true;
    }

    const std::string type = typeValue.asString();
    if (type == "direct_velocity_pid")
    {
        m_controlBoardData.velocityControlType = VelocityControlType::DirectVelocityPid;
    } else if (type == "integrator_and_position_pid")
    {
        m_controlBoardData.velocityControlType = VelocityControlType::IntegratorAndPositionPid;
    } else
    {
        yError() << "VELOCITY_CONTROL: unsupported value" << type
                 << "of velocityControlImplementationType; supported values are"
                 << "direct_velocity_pid and integrator_and_position_pid";
        return false;
    }
    yInfo() << "Velocity control implementation type:" << type;
    return true;
}

bool ControlBoard::tryGetGroup(const Bottle& in,
                               std::vector<double>& out,
                               const std::string& key,
                               const std::string& txt,
                               int expectedSize,
                               bool isRequired)
{
    bool vecOk = gzyarp::readVectorFromConfigFile(in, key, out);
    if (!vecOk)
    {
        if (isRequired)
        {
            yError() << key << " not found";
        }
        return false;
    }
    if (out.size() != expectedSize)
    {
        yError() << "Incorrect number of entries for group: " << key;
        return false;
    }

    return true;
}

bool ControlBoard::setYarpPIDsParam(const std::vector<double>& pidParams,
                                    const std::string& paramName,
                                    std::vector<yarp::dev::Pid>& yarpPIDs,
                                    size_t numberOfPhysicalJoints)
{

    std::unordered_map<std::string, int> pidParamNameMap = {{"kp", 0},
                                                            {"kd", 1},
                                                            {"ki", 2},
                                                            {"maxInt", 3},
                                                            {"maxOutput", 4},
                                                            {"shift", 5},
                                                            {"ko", 6},
                                                            {"stictionUp", 7},
                                                            {"stictionDwn", 8}};

    for (size_t i = 0; i < numberOfPhysicalJoints; i++)
    {
        switch (pidParamNameMap[paramName])
        {
        case 0:
            yarpPIDs[i].kp = pidParams[i];
            break;
        case 1:
            yarpPIDs[i].kd = pidParams[i];
            break;
        case 2:
            yarpPIDs[i].ki = pidParams[i];
            break;
        case 3:
            yarpPIDs[i].max_int = pidParams[i];
            break;
        case 4:
            yarpPIDs[i].max_output = pidParams[i];
            break;
        case 5:
            yarpPIDs[i].scale = pidParams[i];
            break;
        case 6:
            yarpPIDs[i].offset = pidParams[i];
            break;
        case 7:
            yarpPIDs[i].stiction_up_val = pidParams[i];
            break;
        case 8:
            yarpPIDs[i].stiction_down_val = pidParams[i];
            break;
        default:
            yError() << "Invalid parameter name";
            return false;
        }
    }

    return true;
}

void ControlBoard::setJointPIDs(AngleUnitEnum cUnits,
                                        const std::vector<yarp::dev::Pid>& yarpPIDs,
                                        yarp::dev::PidControlTypeEnum pid_type)
{
    for (size_t i = 0; i < m_controlBoardData.physicalJoints.size(); i++)
    {
        auto& jointPID = m_controlBoardData.physicalJoints[i].pidControllers[pid_type];

        if (cUnits == AngleUnitEnum::DEG)
        {
            auto& joint = m_controlBoardData.physicalJoints[i];
            jointPID.SetPGain(ControlBoardData::convertUserGainToGazeboGain(joint, yarpPIDs[i].kp)
                                      / pow(2, yarpPIDs[i].scale));
            jointPID.SetIGain(ControlBoardData::convertUserGainToGazeboGain(joint, yarpPIDs[i].ki)
                                      / pow(2, yarpPIDs[i].scale));
            jointPID.SetDGain(ControlBoardData::convertUserGainToGazeboGain(joint, yarpPIDs[i].kd)
                                      / pow(2, yarpPIDs[i].scale));
        } else if (cUnits == AngleUnitEnum::RAD)
        {
            jointPID.SetPGain(yarpPIDs[i].kp / pow(2, yarpPIDs[i].scale));
            jointPID.SetIGain(yarpPIDs[i].ki / pow(2, yarpPIDs[i].scale));
            jointPID.SetDGain(yarpPIDs[i].kd / pow(2, yarpPIDs[i].scale));
        }

        jointPID.SetIMax(yarpPIDs[i].max_int);
        jointPID.SetIMin(-yarpPIDs[i].max_int);
        jointPID.SetCmdMax(yarpPIDs[i].max_output);
        jointPID.SetCmdMin(-yarpPIDs[i].max_output);
    }
}

bool ControlBoard::initializeJointPositionLimits(const gz::sim::EntityComponentManager& ecm)
{
    if (!m_pluginParameters.check("LIMITS"))
    {
        yError() << "Group LIMITS not found in plugin configuration";
        return false;
    }

    Bottle limitsGroup = m_pluginParameters.findGroup("LIMITS");
    size_t numberOfPhysicalJoints = m_controlBoardData.physicalJoints.size();
    std::vector<double> limitMinGroup, limitMaxGroup;

    if (!(tryGetGroup(limitsGroup, limitMinGroup, "jntPosMin", "", numberOfPhysicalJoints)
          && tryGetGroup(limitsGroup, limitMaxGroup, "jntPosMax", "", numberOfPhysicalJoints)))
    {
        yError() << "Error while reading joint position limits from plugin configuration";
        return false;
    }

    for (size_t i = 0; i < numberOfPhysicalJoints; ++i)
    {
        // TODO: access gazebo joint position limits and use them to check if software limits
        // ([LIMITS] group) are consistent. In case they are not defined set them as sw limits.
        auto& joint = m_controlBoardData.physicalJoints[i];
        joint.commonJointProperties.positionLimitMin = limitMinGroup[i];
        joint.commonJointProperties.positionLimitMax = limitMaxGroup[i];
    }
    // We have also to set the actuated axes limits
    if (m_controlBoardData.ijointcoupling)
    {
        auto& couplingGroup = m_pluginParameters.findGroup("COUPLING");
        if(couplingGroup.isNull())
        {
            yError() << "Failed to get coupling group";
            return false;
        }
        std::vector<double> actuatedAxisPosLimitsMin, actuatedAxisPosLimitsMax;
        if (!(tryGetGroup(couplingGroup, actuatedAxisPosLimitsMin, "actuatedAxesPosMin", "", m_controlBoardData.actuatedAxes.size())
            && tryGetGroup(couplingGroup, actuatedAxisPosLimitsMax, "actuatedAxesPosMax", "", m_controlBoardData.actuatedAxes.size())))
        {
            yError() << "Error while reading joint position limits from plugin configuration";
            return false;
        }
        for (size_t i = 0; i< m_controlBoardData.actuatedAxes.size(); ++i)
        {
            auto& actuatedAxis = m_controlBoardData.actuatedAxes[i];
            actuatedAxis.commonJointProperties.positionLimitMin = actuatedAxisPosLimitsMin[i];
            actuatedAxis.commonJointProperties.positionLimitMax = actuatedAxisPosLimitsMax[i];
        }

    }
    else {
        // If no coupling is present, the actuated axes are the same as the physical joints
        for (size_t i = 0; i < m_controlBoardData.actuatedAxes.size(); ++i)
        {
            auto& actuatedAxis = m_controlBoardData.actuatedAxes[i];
            actuatedAxis.commonJointProperties.positionLimitMin = m_controlBoardData.physicalJoints[i].commonJointProperties.positionLimitMin;
            actuatedAxis.commonJointProperties.positionLimitMax = m_controlBoardData.physicalJoints[i].commonJointProperties.positionLimitMax;
        }
    }

    return true;
}

bool ControlBoard::initializeJointVelocityLimits(const gz::sim::EntityComponentManager& ecm)
{
    if (!m_pluginParameters.check("LIMITS"))
    {
        return true; // velocity limits are optional
    }

    Bottle limitsGroup = m_pluginParameters.findGroup("LIMITS");
    std::vector<double> limitMaxGroup;

    if (!tryGetGroup(limitsGroup, limitMaxGroup, "jntVelMax", "", m_controlBoardData.physicalJoints.size()))
    {
        return true; // velocity limits are optional
    }

    for (size_t i = 0; i < m_controlBoardData.physicalJoints.size(); ++i)
    {
        auto& joint = m_controlBoardData.physicalJoints[i];
        joint.commonJointProperties.velocityLimitMin = 0.0;
        joint.commonJointProperties.velocityLimitMax = limitMaxGroup[i];
    }

    for (size_t i = 0; i < m_controlBoardData.actuatedAxes.size(); ++i)
    {
        auto& actuatedAxis = m_controlBoardData.actuatedAxes[i];
        actuatedAxis.commonJointProperties.velocityLimitMin = m_controlBoardData.physicalJoints[i].commonJointProperties.velocityLimitMin;
        actuatedAxis.commonJointProperties.velocityLimitMax = m_controlBoardData.physicalJoints[i].commonJointProperties.velocityLimitMax;
    }

    return true;
}

bool ControlBoard::initializeTrajectoryGenerators()
{
    // Read from configuration
    auto trajectoryGeneratorsGroup = m_pluginParameters.findGroup("TRAJECTORY_GENERATION");
    bool missingConfiguration = false;
    if (trajectoryGeneratorsGroup.isNull())
    {
        yWarning() << "Group TRAJECTORY_GENERATION not found in plugin configuration. Defaults to "
                      "minimum jerk trajectory.";
        missingConfiguration = true;
    }

    auto trajectoryTypeValue = trajectoryGeneratorsGroup.find("trajectory_type");
    if (!missingConfiguration && (trajectoryTypeValue.isNull() || !trajectoryTypeValue.isString()))
    {
        yWarning() << "Group trajectoryType not found in TRAJECTORY_GENERATION group. Defaults to "
                      "minimum jerk trajectory";
        missingConfiguration = true;
    }

    yarp::dev::gzyarp::TrajectoryType trajectoryType;

    if (missingConfiguration)
    {
        trajectoryType = yarp::dev::gzyarp::TrajectoryType::TRAJECTORY_TYPE_MIN_JERK;

    } else
    {
        std::unordered_map<std::string, yarp::dev::gzyarp::TrajectoryType> trajectoryTypeMap
            = {{"constant_speed", yarp::dev::gzyarp::TrajectoryType::TRAJECTORY_TYPE_CONST_SPEED},
               {"minimum_jerk", yarp::dev::gzyarp::TrajectoryType::TRAJECTORY_TYPE_MIN_JERK},
               {"trapezoidal_speed",
                yarp::dev::gzyarp::TrajectoryType::TRAJECTORY_TYPE_TRAP_SPEED}};

        try
        {
            trajectoryType = trajectoryTypeMap.at(trajectoryTypeValue.asString());
            yInfo() << "Trajectory generator type set to " << trajectoryTypeValue.asString();
        } catch (const std::out_of_range& e)
        {
            yError() << "Invalid trajectory type " << trajectoryTypeValue.asString()
                     << " specified in trajectoryType parameter. Defaults to minimum jerk "
                        "trajectory";
        }
    }

    for (auto& joint : m_controlBoardData.actuatedAxes)
    {
        joint.trajectoryGenerator = yarp::dev::gzyarp::TrajectoryGeneratorFactory::create(trajectoryType);
        joint.speedRampHandler = std::make_unique<yarp::dev::gzyarp::RampFilter>();
        joint.velocityWatchdog = std::make_unique<yarp::dev::gzyarp::Watchdog>(0.200); //watchdog set to 200ms
    }

    if (!initializeTrajectoryGeneratorReferences(trajectoryGeneratorsGroup))
    {
        yError() << "Error while initializing trajectory generator references";
        return false;
    }

    return true;
}

bool ControlBoard::initializeTrajectoryGeneratorReferences(Bottle& trajectoryGeneratorsGroup)
{
    bool useDefaultSpeedRef{false}, useDefaultAccelerationRef{false};
    std::vector<double> refSpeedGroup, refAccelerationGroup;

    if (!trajectoryGeneratorsGroup.isNull())
    {
        bool groupIsRequired = false;
        // Read from configuration
        if (!tryGetGroup(trajectoryGeneratorsGroup,
                         refSpeedGroup,
                         "refSpeed",
                         "",
                         m_controlBoardData.physicalJoints.size(),
                         groupIsRequired))
        {
            yWarning() << "Parameter refSpeed not found in TRAJECTORY_GENERATION group. Defaults "
                          "will be applied";
            useDefaultSpeedRef = true;
        }

        if (!tryGetGroup(trajectoryGeneratorsGroup,
                         refAccelerationGroup,
                         "refAcceleration",
                         "",
                         m_controlBoardData.physicalJoints.size(),
                         groupIsRequired))
        {
            yWarning() << "Parameter refAcceleration not found in TRAJECTORY_GENERATION group. "
                          "Defaults will be applied";
            useDefaultAccelerationRef = true;
        }
    } else
    {
        // Use defaults
        yWarning() << "Group TRAJECTORY_GENERATION not found in plugin configuration. Defaults "
                      "trajectory generation reference speed and accelerations will be applied";
        useDefaultSpeedRef = true;
        useDefaultAccelerationRef = true;
    }

    // Set trajectory generation reference speed and acceleration
    // TODO: manage different joint types HERE
    for (size_t i = 0; i < m_controlBoardData.actuatedAxes.size(); ++i)
    {
        auto& joint = m_controlBoardData.actuatedAxes[i];
        if (useDefaultSpeedRef)
        {
            joint.trajectoryGenerationRefSpeed = 10.0; // [deg/s]
        } else
        {
            joint.trajectoryGenerationRefSpeed = refSpeedGroup[i];
        }

        if (useDefaultAccelerationRef)
        {
            joint.trajectoryGenerationRefAcceleration = 10.0; // [deg/s^2]
        } else
        {
            joint.trajectoryGenerationRefAcceleration = refAccelerationGroup[i];
        }

        // Clip trajectory generation reference velocities according to max joint limit
        if (joint.trajectoryGenerationRefSpeed > joint.commonJointProperties.velocityLimitMax)
        {
            joint.trajectoryGenerationRefSpeed = joint.commonJointProperties.velocityLimitMax;
        }

        yDebug() << "Joint " << joint.commonJointProperties.name
                 << " trajectory generation reference speed: " << joint.trajectoryGenerationRefSpeed
                 << " [deg/s]";
        yDebug() << "Joint " << joint.commonJointProperties.name << " trajectory generation reference acceleration: "
                 << joint.trajectoryGenerationRefAcceleration << " [deg/s^2]";
    }

    return true;
}

bool ControlBoard::parseInitialConfiguration(std::vector<double>& initialConfigurations)
{

    if (!m_pluginParameters.check("initialConfiguration"))
    {
        return false;
    }

    std::stringstream ss(m_pluginParameters.find("initialConfiguration").toString());

    double tmp{};
    size_t counter = 0;

    while (ss >> tmp)
    {
        if (counter >= m_controlBoardData.physicalJoints.size())
        {
            yWarning() << "Too many elements in initial configuration, stopping at element "
                       << (counter + 1);
            break;
        }

        initialConfigurations[counter++] = tmp;
    }

    return true;
}

void ControlBoard::resetPositionsAndTrajectoryGenerators(gz::sim::EntityComponentManager& ecm)
{
    std::lock_guard<std::mutex> lock(m_controlBoardData.mutex);
    std::vector<double> initialConfigurations(m_controlBoardData.physicalJoints.size());
    if (parseInitialConfiguration(initialConfigurations))
    {
        yInfo() << "Initial configuration found, initializing trajectory generator with it";

        for (size_t i = 0; i < m_controlBoardData.physicalJoints.size(); i++)
        {
            auto& joint = m_controlBoardData.physicalJoints[i];
            auto gzPos = initialConfigurations[i];
            auto userPos = ControlBoardData::convertGazeboToUser(joint, gzPos);
            // Reset joint properties
            joint.commonJointProperties.refPosition = userPos;
            joint.commonJointProperties.position = userPos;
            m_physicalJointsPositionBuffer[i] = userPos;
            // Reset position of gazebo joint
            // TODO(xela-95): store joint entity in JointProperties
            m_gzJoints[i].ResetPosition(ecm, std::vector<double>{gzPos});
        }
    }
    else {
        yWarning() << "No initial configuration found, initializing trajectory generator with "
                      "current values";
        for (size_t i = 0; i < m_controlBoardData.physicalJoints.size(); i++)
        {
            auto& joint = m_controlBoardData.physicalJoints[i];
            auto& gzJoint = m_gzJoints[i];
            if (gzJoint.Position(ecm).has_value() && gzJoint.Position(ecm).value().size() > 0)
            {
                auto gzPos = gzJoint.Position(ecm).value()[0];
                auto userPos = ControlBoardData::convertGazeboToUser(joint, gzPos);
                // Reset joint properties
                joint.commonJointProperties.refPosition = userPos;
                joint.commonJointProperties.position = userPos;
                m_physicalJointsPositionBuffer[i] = userPos;
            }
        }
    }

    if (m_controlBoardData.ijointcoupling) {
        auto ok = m_controlBoardData.ijointcoupling->convertFromPhysicalJointsToActuatedAxesPos(m_physicalJointsPositionBuffer, m_actuatedAxesPositionBuffer);
        if(!ok)
        {
            yError() << "Failed to convert from physical joints to actuated axes";
            return;
        }
        for(size_t i=0; i<m_controlBoardData.actuatedAxes.size(); i++)
        {
            auto& actAxis = m_controlBoardData.actuatedAxes[i];
            actAxis.trajectoryGenerationRefPosition = m_actuatedAxesPositionBuffer[i];
            actAxis.commonJointProperties.refPosition = m_actuatedAxesPositionBuffer[i];
            actAxis.commonJointProperties.position = m_actuatedAxesPositionBuffer[i];
        }

    }
    else { // With no coupling, actuated axes are the same as physical joints
        m_actuatedAxesPositionBuffer = m_physicalJointsPositionBuffer;
        for(size_t i=0; i<m_controlBoardData.actuatedAxes.size(); i++)
        {
            auto& actAxis = m_controlBoardData.actuatedAxes[i];
            auto& physJoint = m_controlBoardData.physicalJoints[i];
            actAxis.trajectoryGenerationRefPosition = physJoint.commonJointProperties.refPosition;
            actAxis.commonJointProperties.refPosition = physJoint.commonJointProperties.refPosition;
            actAxis.commonJointProperties.refVelocity = physJoint.commonJointProperties.refVelocity;
            actAxis.commonJointProperties.position = physJoint.commonJointProperties.position;
        }
    }
    for (size_t i=0; i<m_controlBoardData.actuatedAxes.size(); i++) {
        auto& joint = m_controlBoardData.actuatedAxes[i];
        auto limitMin = joint.commonJointProperties.positionLimitMin;
        auto limitMax = joint.commonJointProperties.positionLimitMax;
        joint.trajectoryGenerator->setLimits(limitMin, limitMax);
        joint.trajectoryGenerator->initTrajectory(m_actuatedAxesPositionBuffer[i],
                                                    m_actuatedAxesPositionBuffer[i],
                                                    joint.trajectoryGenerationRefSpeed,
                                                    joint.trajectoryGenerationRefAcceleration,
                                                    m_controlBoardData.controlUpdatePeriod);
    }

    // Reset control mode
    for (int i=0; i<m_controlBoardData.actuatedAxes.size(); i++)
    {
        m_controlBoardData.setControlMode(i, VOCAB_CM_POSITION);
    }
}

bool ControlBoard::configureBuffers() {
    size_t nrOfActuatedAxes{0};
    size_t nrOfPhysicalJoints{0};
    if(m_controlBoardData.ijointcoupling)
    {
        bool ok = m_controlBoardData.ijointcoupling->getNrOfActuatedAxes(nrOfActuatedAxes);
        if(!ok)
        {
            yError() << "Failed to get number of actuated axes";
            return false;
        }
        ok = m_controlBoardData.ijointcoupling->getNrOfPhysicalJoints(nrOfPhysicalJoints);
        if(!ok)
        {
            yError() << "Failed to get number of physical joints";
            return false;
        }

    }
    else {
        nrOfPhysicalJoints = m_controlBoardData.physicalJoints.size();
        nrOfActuatedAxes = nrOfPhysicalJoints;
    }
    m_controlBoardData.actuatedAxes.resize(nrOfActuatedAxes);
    m_actuatedAxesPositionBuffer.resize(nrOfActuatedAxes);
    m_actuatedAxesVelocityBuffer.resize(nrOfActuatedAxes);
    m_actuatedAxesAcceleratonBuffer.resize(nrOfActuatedAxes);
    m_actuatedAxesTorqueBuffer.resize(nrOfActuatedAxes);
    m_actuatedAxesRefVelocityBuffer.resize(nrOfActuatedAxes);
    m_physicalJointsRefVelocityBuffer.resize(nrOfPhysicalJoints);
    m_controlBoardData.physicalJoints.resize(nrOfPhysicalJoints);
    m_physicalJointsPositionBuffer.resize(nrOfPhysicalJoints);
    m_physicalJointsVelocityBuffer.resize(nrOfPhysicalJoints);
    m_physicalJointsAcceleratonBuffer.resize(nrOfPhysicalJoints);
    m_physicalJointsTorqueBuffer.resize(nrOfPhysicalJoints);
    return true;

}

} // namespace gzyarp

// Register plugin
GZ_ADD_PLUGIN(gzyarp::ControlBoard,
              gz::sim::System,
              gzyarp::ControlBoard::ISystemConfigure,
              gzyarp::ControlBoard::ISystemPreUpdate,
              gzyarp::ControlBoard::ISystemPostUpdate)
