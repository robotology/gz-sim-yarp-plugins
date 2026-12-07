#include <DeviceRegistry.hh>

#include <gtest/gtest.h>

#include <cmath>
#include <cstddef>
#include <filesystem>
#include <fstream>
#include <memory>
#include <regex>
#include <sstream>
#include <string>
#include <tuple>
#include <vector>

#include <gz/common/Console.hh>
#include <gz/sim/Entity.hh>
#include <gz/sim/EntityComponentManager.hh>
#include <gz/sim/EventManager.hh>
#include <gz/sim/ServerConfig.hh>
#include <gz/sim/TestFixture.hh>
#include <gz/sim/Types.hh>
#include <sdf/Element.hh>

#include <yarp/conf/version.h>
#include <yarp/dev/IControlMode.h>
#include <yarp/dev/IEncoders.h>
#include <yarp/dev/IPositionControl.h>
#include <yarp/dev/IVelocityControl.h>
#include <yarp/dev/PolyDriver.h>

namespace gzyarp
{
namespace test
{

namespace
{

// Reference acceleration used both by the trajectory generators and by the ramp of the velocity
// references [deg/s^2]
constexpr double kRefAcceleration{50.0};
// Simulation step of the test worlds (default physics step) [s]
constexpr double kStepTime{0.001};

// Test model: the single pendulum, or the pendulum with two joints coupled by couplingICubEye
// (requires icub-main)
enum class TestModel
{
    SinglePendulum,
    CoupledPendulum
};

struct TestModelInfo
{
    std::string sdfFile;
    // Number of actuated axes
    std::size_t axes;
    // Actuated axis commanded by the tests, the other axes must not move
    int commandedAxis;
    // Axes whose control mode changes together with the one of the commanded axis
    std::vector<int> coupledAxes;
};

TestModelInfo getTestModelInfo(TestModel model)
{
    if (model == TestModel::SinglePendulum)
    {
        return {"pendulum_joint_relative_to_parent_link.sdf", 1, 0, {0}};
    }
    // Axis 0 is the fixed base, axes 1 and 2 are coupled
    return {"coupled_pendulum_two_joints_coupled.sdf", 3, 1, {1, 2}};
}

std::string readFile(const std::filesystem::path& path)
{
    std::ifstream file(path);
    std::stringstream buffer;
    buffer << file.rdbuf();
    return buffer.str();
}

// Controlboard configuration of the single pendulum
const std::string kSinglePendulumConfiguration = R"(
    (yarpDeviceName controlboard_plugin_device)
    (jointNames (upper_joint))
    (LIMITS (jntPosMax (200.0)) (jntPosMin (-200.0)))
    (POSITION_CONTROL (controlUnits metric_units) (controlLaw joint_pid_gazebo_v1)
        (kp (3000.0)) (kd (2.0)) (ki (0.1)) (maxInt (99999)) (maxOutput (99999))
        (shift (0.0)) (ko (0.0)) (stictionUp (0.0)) (stictionDwn (0.0)))
    (VELOCITY_CONTROL (controlUnits metric_units) (controlLaw joint_pid_gazebo_v1)
        (velocityControlImplementationType VELOCITY_CONTROL_IMPLEMENTATION_TYPE)
        (kp (1.0)) (kd (0.0)) (ki (20.0)) (maxInt (9999)) (maxOutput (9999))
        (shift (0.0)) (ko (0.0)) (stictionUp (0.0)) (stictionDwn (0.0)))
    (TRAJECTORY_GENERATION (trajectory_type TRAJECTORY_TYPE)
        (refSpeed (20.0)) (refAcceleration (REF_ACCELERATION)))
)";

// Controlboard configuration of the coupled pendulum: same as
// conf/gazebo_controlboard_coupling.ini, apart from the velocity gains
const std::string kCoupledPendulumConfiguration = R"(
    (disableImplicitNetworkWrapper)
    (yarpDeviceName controlboard_plugin_device)
    (jointNames (fixed_base upper_joint lower_joint))
    (COUPLING (device couplingICubEye)
        (actuatedAxesNames (fixed_base upper_joint lower_joint))
        (actuatedAxesPosMin (0.0 -200.0 -200.0)) (actuatedAxesPosMax (0.0 200.0 200.0)))
    (LIMITS (jntPosMax (0.0 200.0 200.0)) (jntPosMin (0.0 -200.0 -200.0))
        (jntVelMax (0.0 100.0 100.0)))
    (POSITION_CONTROL (controlUnits metric_units) (controlLaw joint_pid_gazebo_v1)
        (kp (0.0 3000.0 3000.0)) (kd (0.0 2.0 2.0)) (ki (0.0 0.1 0.1))
        (maxInt (0.0 9999 9999)) (maxOutput (0.0 9999 9999)) (shift (0.0 0.0 0.0))
        (ko (0.0 0.0 0.0)) (stictionUp (0.0 0.0 0.0)) (stictionDwn (0.0 0.0 0.0)))
    (VELOCITY_CONTROL (controlUnits metric_units) (controlLaw joint_pid_gazebo_v1)
        (velocityControlImplementationType VELOCITY_CONTROL_IMPLEMENTATION_TYPE)
        (kp (0.0 1.0 1.0)) (kd (0.0 0.0 0.0)) (ki (0.0 20.0 20.0))
        (maxInt (0.0 9999 9999)) (maxOutput (0.0 9999 9999)) (shift (0.0 0.0 0.0))
        (ko (0.0 0.0 0.0)) (stictionUp (0.0 0.0 0.0)) (stictionDwn (0.0 0.0 0.0)))
    (TRAJECTORY_GENERATION (trajectory_type TRAJECTORY_TYPE)
        (refSpeed (20.0 20.0 20.0))
        (refAcceleration (REF_ACCELERATION REF_ACCELERATION REF_ACCELERATION)))
)";

// Returns the controlboard configuration of the given model, with the given velocity control
// implementation type and trajectory type.
// With direct_velocity_pid the VELOCITY_CONTROL gains act on the velocity error, with
// integrator_and_position_pid the POSITION_CONTROL gains are used.
std::string createConfiguration(TestModel model,
                                const std::string& velocityControlImplementationType,
                                const std::string& trajectoryType)
{
    std::string configuration = model == TestModel::SinglePendulum ? kSinglePendulumConfiguration
                                                                   : kCoupledPendulumConfiguration;
    configuration = std::regex_replace(configuration,
                                       std::regex("VELOCITY_CONTROL_IMPLEMENTATION_TYPE"),
                                       velocityControlImplementationType);
    configuration
        = std::regex_replace(configuration, std::regex("TRAJECTORY_TYPE"), trajectoryType);
    configuration = std::regex_replace(configuration,
                                       std::regex("REF_ACCELERATION"),
                                       std::to_string(kRefAcceleration));
    return configuration;
}

// Returns the world of the given model, with the controlboard configured inline
gz::sim::ServerConfig createServerConfig(TestModel model,
                                         const std::string& velocityControlImplementationType,
                                         const std::string& trajectoryType)
{
    const std::string world = readFile(std::filesystem::path(CMAKE_CURRENT_SOURCE_DIR)
                                       / getTestModelInfo(model).sdfFile);
    const std::string configuration
        = createConfiguration(model, velocityControlImplementationType, trajectoryType);
    const std::regex configurationFile("<yarpConfigurationFile>[\\s\\S]*?</yarpConfigurationFile>");

    gz::sim::ServerConfig serverConfig;
    serverConfig.SetSdfString(std::regex_replace(world,
                                                 configurationFile,
                                                 "<yarpConfigurationString>" + configuration
                                                     + "</yarpConfigurationString>"));
    return serverConfig;
}

// Displacement of a velocity reference that ramps from 0 to velocity with kRefAcceleration and
// is then kept constant, after the given time
double rampedVelocityDisplacement(double velocity, double time)
{
    const double rampTime = std::abs(velocity) / kRefAcceleration;
    return velocity * (time - 0.5 * rampTime);
}

} // namespace

// Parameters: model, velocityControlImplementationType, trajectory_type
using ControlBoardVelocityAndMixedParam = std::tuple<TestModel, std::string, std::string>;

class ControlBoardVelocityAndMixedFixture
    : public testing::TestWithParam<ControlBoardVelocityAndMixedParam>
{
protected:
    ControlBoardVelocityAndMixedFixture()
        : model{getTestModelInfo(std::get<0>(GetParam()))}
        , axis{model.commandedAxis}
        , jointPositions(model.axes, 0.0)
        , jointVelocities(model.axes, 0.0)
        , testFixture{createServerConfig(std::get<0>(GetParam()),
                                         std::get<1>(GetParam()),
                                         std::get<2>(GetParam()))}
    {
        gz::common::Console::SetVerbosity(4);

        testFixture
            .OnConfigure([&](const gz::sim::Entity& /*_worldEntity*/,
                             const std::shared_ptr<const sdf::Element>& /*_sdf*/,
                             gz::sim::EntityComponentManager& _ecm,
                             gz::sim::EventManager& /*_eventMgr*/) {
                auto deviceKeys = DeviceRegistry::getHandler()->getDevicesKeys(_ecm);
                ASSERT_EQ(deviceKeys.size(), 1);
                ASSERT_TRUE(DeviceRegistry::getHandler()->getDevice(_ecm, deviceKeys[0], driver));
                ASSERT_TRUE(driver != nullptr);
                ASSERT_TRUE(driver->view(iPositionControl));
                ASSERT_TRUE(driver->view(iVelocityControl));
                ASSERT_TRUE(driver->view(iControlMode));
                ASSERT_TRUE(driver->view(iEncoders));
                configured = true;
            })
            .OnPostUpdate([&](const gz::sim::UpdateInfo& /*_info*/,
                              const gz::sim::EntityComponentManager& /*_ecm*/) {
                // Stream the velocity reference, as a client would do, to keep the velocity
                // watchdog of the controlboard alive
                if (streamVelocity)
                {
                    iVelocityControl->velocityMove(axis, velocityReference);
                    streamedIterations++;
                }
                iEncoders->getEncoders(jointPositions.data());
                iEncoders->getEncoderSpeeds(jointVelocities.data());
                motionDone = checkMotionDone();
            })
            .Finalize();
    }

    bool checkMotionDone()
    {
        bool done{false};
#if YARP_VERSION_MAJOR > 3
        iPositionControl->checkMotionDone(axis, done);
#else
        iPositionControl->checkMotionDone(axis, &done);
#endif
        return done;
    }

    void run(int iterations)
    {
        testFixture.Server()->Run(/*_blocking=*/true, iterations, /*_paused=*/false);
    }

    void runUntilMotionDone()
    {
        // The first iteration updates motionDone after the new trajectory has been initialized
        run(1);
        int iterations{0};
        while (!motionDone && iterations < maxIterations)
        {
            run(100);
            iterations += 100;
        }
        ASSERT_TRUE(motionDone);
    }

    void startStreamingVelocity(double velocity)
    {
        velocityReference = velocity;
        streamedIterations = 0;
        streamVelocity = true;
        // Send the first reference immediately, as the post update callback runs after the step
        ASSERT_TRUE(iVelocityControl->velocityMove(axis, velocity));
    }

    void stopStreamingVelocity()
    {
        streamVelocity = false;
        ASSERT_TRUE(iVelocityControl->stop(axis));
    }

    void setControlMode(int mode)
    {
        ASSERT_TRUE(iControlMode->setControlMode(axis, mode));
        // With a coupling, the control mode of all the coupled axes changes
        for (int i : model.coupledAxes)
        {
            int modeSet{};
            ASSERT_TRUE(iControlMode->getControlMode(i, &modeSet));
            ASSERT_EQ(modeSet, mode) << "axis " << i;
        }
    }

    double position() const
    {
        return jointPositions[axis];
    }

    // Checks that the axes that are not commanded did not move
    void expectOtherAxesAt(const std::vector<double>& positions) const
    {
        for (std::size_t i = 0; i < model.axes; i++)
        {
            if (static_cast<int>(i) != axis)
            {
                EXPECT_NEAR(jointPositions[i], positions[i], positionTolerance) << "axis " << i;
            }
        }
    }

    const TestModelInfo model;
    const int axis;
    const int maxIterations{20000};
    const double positionTolerance{0.5}; // [deg]
    const double velocityTolerance{1.0}; // [deg/s]

    bool configured{false};
    bool streamVelocity{false};
    double velocityReference{0.0};
    int streamedIterations{0};
    std::vector<double> jointPositions;
    std::vector<double> jointVelocities;
    bool motionDone{false};

    gz::sim::TestFixture testFixture;
    yarp::dev::PolyDriver* driver{nullptr};
    yarp::dev::IPositionControl* iPositionControl{nullptr};
    yarp::dev::IVelocityControl* iVelocityControl{nullptr};
    yarp::dev::IControlMode* iControlMode{nullptr};
    yarp::dev::IEncoders* iEncoders{nullptr};
};

TEST_P(ControlBoardVelocityAndMixedFixture, VelocityControlTracksVelocityReference)
{
    ASSERT_TRUE(configured);
    ASSERT_NO_FATAL_FAILURE(setControlMode(VOCAB_CM_VELOCITY));
    run(1);
    const std::vector<double> initialPositions = jointPositions;

    const double velocity{10.0};
    ASSERT_NO_FATAL_FAILURE(startStreamingVelocity(velocity));
    run(1000);

    EXPECT_NEAR(jointVelocities[axis], velocity, velocityTolerance);
    EXPECT_NEAR(position() - initialPositions[axis],
                rampedVelocityDisplacement(velocity, streamedIterations * kStepTime),
                positionTolerance);
    expectOtherAxesAt(initialPositions);

    // After stop the joint does not move anymore
    ASSERT_NO_FATAL_FAILURE(stopStreamingVelocity());
    run(500);
    const double stoppedPosition = position();
    run(500);
    EXPECT_NEAR(jointVelocities[axis], 0.0, velocityTolerance);
    EXPECT_NEAR(position(), stoppedPosition, positionTolerance);
    expectOtherAxesAt(initialPositions);
}

TEST_P(ControlBoardVelocityAndMixedFixture, MixedControlCombinesPositionAndVelocityReferences)
{
    ASSERT_TRUE(configured);
    ASSERT_NO_FATAL_FAILURE(setControlMode(VOCAB_CM_MIXED));
    run(1);
    const std::vector<double> initialPositions = jointPositions;

    // Position only
    double target{10.0};
    ASSERT_TRUE(iPositionControl->positionMove(axis, target));
    ASSERT_NO_FATAL_FAILURE(runUntilMotionDone());
    EXPECT_NEAR(position(), target, positionTolerance);

    // Velocity only: the velocity references are integrated on top of the reached target
    const double velocity{10.0};
    ASSERT_NO_FATAL_FAILURE(startStreamingVelocity(velocity));
    run(1000);
    EXPECT_NEAR(position(),
                target + rampedVelocityDisplacement(velocity, streamedIterations * kStepTime),
                positionTolerance);

    // After stop the joint holds its position and the motion is done
    ASSERT_NO_FATAL_FAILURE(stopStreamingVelocity());
    run(500);
    const double stoppedPosition = position();
    run(500);
    EXPECT_TRUE(motionDone);
    EXPECT_NEAR(position(), stoppedPosition, positionTolerance);

    // A new position target is reached exactly, regardless of the velocity integrated before
    target = 0.0;
    ASSERT_TRUE(iPositionControl->positionMove(axis, target));
    ASSERT_NO_FATAL_FAILURE(runUntilMotionDone());
    EXPECT_NEAR(position(), target, positionTolerance);

    // Position and velocity at the same time: the velocity is integrated on top of the trajectory
    target = 20.0;
    const double mixedVelocity{-5.0};
    ASSERT_TRUE(iPositionControl->positionMove(axis, target));
    ASSERT_NO_FATAL_FAILURE(startStreamingVelocity(mixedVelocity));
    ASSERT_NO_FATAL_FAILURE(runUntilMotionDone());
    streamVelocity = false;
    const double velocityDisplacement
        = rampedVelocityDisplacement(mixedVelocity, streamedIterations * kStepTime);
    ASSERT_TRUE(iVelocityControl->stop(axis));
    run(500);
    EXPECT_NEAR(position(), target + velocityDisplacement, positionTolerance);
    expectOtherAxesAt(initialPositions);
}

std::string testParamName(const testing::TestParamInfo<ControlBoardVelocityAndMixedParam>& info)
{
    std::string model{"SinglePendulum"};
    if (std::get<0>(info.param) == TestModel::CoupledPendulum)
    {
        model = "CoupledPendulum";
    }
    return model + "_" + std::get<1>(info.param) + "_" + std::get<2>(info.param);
}

INSTANTIATE_TEST_SUITE_P(
    SinglePendulum,
    ControlBoardVelocityAndMixedFixture,
    testing::Combine(testing::Values(TestModel::SinglePendulum),
                     testing::Values("direct_velocity_pid", "integrator_and_position_pid"),
                     testing::Values("minimum_jerk", "constant_speed", "trapezoidal_speed")),
    testParamName);

#if defined GZ_SIM_YARP_PLUGINS_ENABLE_TESTS_WITH_ICUB_MAIN
INSTANTIATE_TEST_SUITE_P(CoupledPendulum,
                         ControlBoardVelocityAndMixedFixture,
                         testing::Combine(testing::Values(TestModel::CoupledPendulum),
                                          testing::Values("direct_velocity_pid",
                                                          "integrator_and_position_pid"),
                                          testing::Values("minimum_jerk")),
                         testParamName);
#endif // GZ_SIM_YARP_PLUGINS_ENABLE_TESTS_WITH_ICUB_MAIN

} // namespace test
} // namespace gzyarp
