#include <BaseStateShared.hh>
#include <DeviceRegistry.hh>
#include <gzyarp/YarpDevReturnValueCompat.h>
#include <gzyarp/Common.hh>

#include <cstddef>
#include <mutex>
#include <string>

#include <yarp/dev/DeviceDriver.h>
#include <yarp/dev/IAnalogSensor.h>
#include <yarp/dev/IPreciselyTimed.h>
#include <yarp/dev/MultipleAnalogSensorsInterfaces.h>
#include <yarp/os/Log.h>
#include <yarp/os/LogStream.h>
#include <yarp/os/Searchable.h>
#include <yarp/os/Stamp.h>
#include <yarp/sig/Vector.h>

namespace yarp
{
namespace dev
{
namespace gzyarp
{
class BaseStateDriver;
}
} // namespace dev
} // namespace yarp

const std::string YarpBaseStateScopedName = "modelScopedName";
const unsigned YarpBaseStateChannelsNumber = 18; // The BaseState sensor has 18 fixed channels

class yarp::dev::gzyarp::BaseStateDriver : public yarp::dev::DeviceDriver,
                                           public yarp::dev::IAnalogSensor,
                                           public yarp::dev::IPreciselyTimed,
                                           public yarp::dev::IPositionSensors,
                                           public yarp::dev::IOrientationSensors,
                                           public yarp::dev::ILinearVelocitySensors,
                                           public yarp::dev::IThreeAxisGyroscopes,
                                           public yarp::dev::IThreeAxisLinearAccelerometers,
                                           public yarp::dev::IThreeAxisAngularAccelerometers,
                                           public ::gzyarp::IBaseStateData
{
public:
    BaseStateDriver()
    {
    }
    virtual ~BaseStateDriver()
    {
    }

    // DeviceDriver
    bool open(yarp::os::Searchable& config) override
    {
        std::string m_modelScopedName(
            config.find(YarpBaseStateScopedName.c_str()).asString().c_str());

        std::string separator = "/";
        auto pos = config.find("baseLink").asString().find_last_of(separator);
        if (pos == std::string::npos)
        {
            m_baseLinkName = config.find("baseLink").asString();
        } else
        {
            m_baseLinkName = config.find("baseLink").asString().substr(pos + separator.size() - 1);
        }

        return true;
    }

    bool close() override
    {
        return true;
    }

    // IAnalogSensor
    int read(yarp::sig::Vector& out) override
    {
        if (out.size() != YarpBaseStateChannelsNumber)
        {
            out.resize(YarpBaseStateChannelsNumber);
        }

        {
            std::lock_guard<std::mutex> lock(m_baseLinkData->mutex);

            if (!m_baseLinkData->dataAvailable)
            {
                yWarning() << "BaseState data not available";
                return AS_ERROR;
            }

            // Pack split buffers into legacy flat vector order for IAnalogSensor (SI units)
            out[0] = m_baseLinkData->position[0];
            out[1] = m_baseLinkData->position[1];
            out[2] = m_baseLinkData->position[2];

            out[3] = m_baseLinkData->orientation[0];
            out[4] = m_baseLinkData->orientation[1];
            out[5] = m_baseLinkData->orientation[2];

            out[6] = m_baseLinkData->linVel[0];
            out[7] = m_baseLinkData->linVel[1];
            out[8] = m_baseLinkData->linVel[2];

            out[9] = m_baseLinkData->angVel[0];
            out[10] = m_baseLinkData->angVel[1];
            out[11] = m_baseLinkData->angVel[2];

            out[12] = m_baseLinkData->linAcc[0];
            out[13] = m_baseLinkData->linAcc[1];
            out[14] = m_baseLinkData->linAcc[2];

            out[15] = m_baseLinkData->angAcc[0];
            out[16] = m_baseLinkData->angAcc[1];
            out[17] = m_baseLinkData->angAcc[2];
        }

        return AS_OK;
    }

    yarp::os::Stamp getLastInputStamp() override
    {
        std::lock_guard<std::mutex> lock(m_baseLinkData->mutex);

        if (!m_baseLinkData->dataAvailable)
        {
            yDebug() << "BaseState data not available.";
        }

        return m_baseLinkData->simTimestamp;
    }

    int calibrateChannel(int ch, double v) override
    {
        return AS_OK;
    }
    int calibrateChannel(int ch) override
    {
        return AS_OK;
    }
    int calibrateSensor(const yarp::sig::Vector& value) override
    {
        return AS_OK;
    }
    int calibrateSensor() override
    {
        return AS_OK;
    }

    int getChannels() override
    {
        return YarpBaseStateChannelsNumber;
    }
    int getState(int ch) override
    {
        return AS_OK;
    }

    // MultipleAnalogSensors family implementations

    // IPositionSensors (worldBasePose.Pos())
#if defined(YARP_DEV_RETURN_VALUE_IS_GE_41)
    yarp::dev::ReturnValue getNrOfPositionSensors(size_t& num) const override
    {
        num = 1;
        return YARP_DEV_RETURN_VALUE_OK_CH41;
    }
#else
    size_t getNrOfPositionSensors() const override
    {
        return 1;
    }
#endif
    yarp::dev::MAS_status getPositionSensorStatus(size_t idx) const override
    {
        if (idx != 0)
        {
            return yarp::dev::MAS_status::MAS_ERROR;
        }
        return yarp::dev::MAS_status::MAS_OK;
    }
    YARP_DEV_RETURN_VALUE_TYPE_CH41 getPositionSensorName(size_t idx, std::string& name) const override
    {
        if (idx != 0)
        {
            return YARP_DEV_RETURN_VALUE_ERROR_INPUT_OUT_OF_BOUNDS_CH41;
        }
        name = m_baseLinkName;
        return YARP_DEV_RETURN_VALUE_OK_CH41;
    }
    YARP_DEV_RETURN_VALUE_TYPE_CH41 getPositionSensorFrameName(size_t idx, std::string& frame) const override
    {
        if (idx != 0)
        {
            return YARP_DEV_RETURN_VALUE_ERROR_INPUT_OUT_OF_BOUNDS_CH41;
        }
        frame = m_baseLinkName;
        return YARP_DEV_RETURN_VALUE_OK_CH41;
    }
    YARP_DEV_RETURN_VALUE_TYPE_CH41 getPositionSensorMeasure(size_t idx, yarp::sig::Vector& out, double& ts) const override
    {
        if (idx != 0)
        {
            return YARP_DEV_RETURN_VALUE_ERROR_INPUT_OUT_OF_BOUNDS_CH41;
        }
        out.resize(3);
        std::lock_guard<std::mutex> lock(m_baseLinkData->mutex);
        if (!m_baseLinkData->dataAvailable)
        {
            return YARP_DEV_RETURN_VALUE_ERROR_NOT_READY_CH41;
        }
        out[0] = m_baseLinkData->position[0];
        out[1] = m_baseLinkData->position[1];
        out[2] = m_baseLinkData->position[2];
        ts = m_baseLinkData->simTimestamp.getTime();
        return YARP_DEV_RETURN_VALUE_OK_CH41;
    }

    // IOrientationSensors (worldBasePose.Rot()) as roll-pitch-yaw
#if defined(YARP_DEV_RETURN_VALUE_IS_GE_41)
    yarp::dev::ReturnValue getNrOfOrientationSensors(size_t& num) const override
    {
        num = 1;
        return YARP_DEV_RETURN_VALUE_OK_CH41;
    }
#else
    size_t getNrOfOrientationSensors() const override
    {
        return 1;
    }
#endif
    yarp::dev::MAS_status getOrientationSensorStatus(size_t idx) const override
    {
        if (idx != 0)
        {
            return yarp::dev::MAS_status::MAS_ERROR;
        }
        return yarp::dev::MAS_status::MAS_OK;
    }
    YARP_DEV_RETURN_VALUE_TYPE_CH41 getOrientationSensorName(size_t idx, std::string& name) const override
    {
        if (idx != 0)
        {
            return YARP_DEV_RETURN_VALUE_ERROR_INPUT_OUT_OF_BOUNDS_CH41;
        }
        name = m_baseLinkName;
        return YARP_DEV_RETURN_VALUE_OK_CH41;
    }
    YARP_DEV_RETURN_VALUE_TYPE_CH41 getOrientationSensorFrameName(size_t idx, std::string& frame) const override
    {
        if (idx != 0)
        {
            return YARP_DEV_RETURN_VALUE_ERROR_INPUT_OUT_OF_BOUNDS_CH41;
        }
        frame = m_baseLinkName;
        return YARP_DEV_RETURN_VALUE_OK_CH41;
    }
    YARP_DEV_RETURN_VALUE_TYPE_CH41 getOrientationSensorMeasureAsRollPitchYaw(size_t idx,
                                                   yarp::sig::Vector& rpy,
                                                   double& ts) const override
    {
        if (idx != 0)
        {
            return YARP_DEV_RETURN_VALUE_ERROR_INPUT_OUT_OF_BOUNDS_CH41;
        }
        rpy.resize(3);
        std::lock_guard<std::mutex> lock(m_baseLinkData->mutex);
        if (!m_baseLinkData->dataAvailable)
        {
            return YARP_DEV_RETURN_VALUE_ERROR_NOT_READY_CH41;
        }
        // Convert from radians (Gazebo) to degrees (YARP)
        rpy[0] = ::gzyarp::convertRadiansToDegrees(m_baseLinkData->orientation[0]);
        rpy[1] = ::gzyarp::convertRadiansToDegrees(m_baseLinkData->orientation[1]);
        rpy[2] = ::gzyarp::convertRadiansToDegrees(m_baseLinkData->orientation[2]);
        ts = m_baseLinkData->simTimestamp.getTime();
        return YARP_DEV_RETURN_VALUE_OK_CH41;
    }

    // ILinearVelocitySensors (worldBaseLinVel)
#if defined(YARP_DEV_RETURN_VALUE_IS_GE_41)
    yarp::dev::ReturnValue getNrOfLinearVelocitySensors(size_t& num) const override
    {
        num = 1;
        return YARP_DEV_RETURN_VALUE_OK_CH41;
    }
#else
    size_t getNrOfLinearVelocitySensors() const override
    {
        return 1;
    }
#endif
    yarp::dev::MAS_status getLinearVelocitySensorStatus(size_t idx) const override
    {
        if (idx != 0)
        {
            return yarp::dev::MAS_status::MAS_ERROR;
        }
        return yarp::dev::MAS_status::MAS_OK;
    }
    YARP_DEV_RETURN_VALUE_TYPE_CH41 getLinearVelocitySensorName(size_t idx, std::string& name) const override
    {
        if (idx != 0)
        {
            return YARP_DEV_RETURN_VALUE_ERROR_INPUT_OUT_OF_BOUNDS_CH41;
        }
        name = m_baseLinkName;
        return YARP_DEV_RETURN_VALUE_OK_CH41;
    }
    YARP_DEV_RETURN_VALUE_TYPE_CH41 getLinearVelocitySensorFrameName(size_t idx, std::string& frame) const override
    {
        if (idx != 0)
        {
            return YARP_DEV_RETURN_VALUE_ERROR_INPUT_OUT_OF_BOUNDS_CH41;
        }
        frame = m_baseLinkName;
        return YARP_DEV_RETURN_VALUE_OK_CH41;
    }
    YARP_DEV_RETURN_VALUE_TYPE_CH41
    getLinearVelocitySensorMeasure(size_t idx, yarp::sig::Vector& out, double& ts) const override
    {
        if (idx != 0)
        {
            return YARP_DEV_RETURN_VALUE_ERROR_INPUT_OUT_OF_BOUNDS_CH41;
        }
        out.resize(3);
        std::lock_guard<std::mutex> lock(m_baseLinkData->mutex);
        if (!m_baseLinkData->dataAvailable)
        {
            return YARP_DEV_RETURN_VALUE_ERROR_NOT_READY_CH41;
        }
        out[0] = m_baseLinkData->linVel[0];
        out[1] = m_baseLinkData->linVel[1];
        out[2] = m_baseLinkData->linVel[2];
        ts = m_baseLinkData->simTimestamp.getTime();
        return YARP_DEV_RETURN_VALUE_OK_CH41;
    }

    // IThreeAxisGyroscopes (worldBaseAngVel)
#if defined(YARP_DEV_RETURN_VALUE_IS_GE_41)
    yarp::dev::ReturnValue getNrOfThreeAxisGyroscopes(size_t& num) const override
    {
        num = 1;
        return YARP_DEV_RETURN_VALUE_OK_CH41;
    }
#else
    size_t getNrOfThreeAxisGyroscopes() const override
    {
        return 1;
    }
#endif
    yarp::dev::MAS_status getThreeAxisGyroscopeStatus(size_t idx) const override
    {
        if (idx != 0)
        {
            return yarp::dev::MAS_status::MAS_ERROR;
        }
        return yarp::dev::MAS_status::MAS_OK;
    }
    YARP_DEV_RETURN_VALUE_TYPE_CH41 getThreeAxisGyroscopeName(size_t idx, std::string& name) const override
    {
        if (idx != 0)
        {
            return YARP_DEV_RETURN_VALUE_ERROR_INPUT_OUT_OF_BOUNDS_CH41;
        }
        name = m_baseLinkName;
        return YARP_DEV_RETURN_VALUE_OK_CH41;
    }
    YARP_DEV_RETURN_VALUE_TYPE_CH41 getThreeAxisGyroscopeFrameName(size_t idx, std::string& frame) const override
    {
        if (idx != 0)
        {
            return YARP_DEV_RETURN_VALUE_ERROR_INPUT_OUT_OF_BOUNDS_CH41;
        }
        frame = m_baseLinkName;
        return YARP_DEV_RETURN_VALUE_OK_CH41;
    }
    YARP_DEV_RETURN_VALUE_TYPE_CH41 getThreeAxisGyroscopeMeasure(size_t idx, yarp::sig::Vector& out, double& ts) const override
    {
        if (idx != 0)
        {
            return YARP_DEV_RETURN_VALUE_ERROR_INPUT_OUT_OF_BOUNDS_CH41;
        }
        out.resize(3);
        std::lock_guard<std::mutex> lock(m_baseLinkData->mutex);
        if (!m_baseLinkData->dataAvailable)
        {
            return YARP_DEV_RETURN_VALUE_ERROR_NOT_READY_CH41;
        }
        // Convert from rad/s to deg/s
        out[0] = ::gzyarp::convertRadiansToDegrees(m_baseLinkData->angVel[0]);
        out[1] = ::gzyarp::convertRadiansToDegrees(m_baseLinkData->angVel[1]);
        out[2] = ::gzyarp::convertRadiansToDegrees(m_baseLinkData->angVel[2]);
        ts = m_baseLinkData->simTimestamp.getTime();
        return YARP_DEV_RETURN_VALUE_OK_CH41;
    }

    // IThreeAxisLinearAccelerometers (worldBaseLinAcc)
#if defined(YARP_DEV_RETURN_VALUE_IS_GE_41)
    yarp::dev::ReturnValue getNrOfThreeAxisLinearAccelerometers(size_t& num) const override
    {
        num = 1;
        return YARP_DEV_RETURN_VALUE_OK_CH41;
    }
#else
    size_t getNrOfThreeAxisLinearAccelerometers() const override
    {
        return 1;
    }
#endif
    yarp::dev::MAS_status getThreeAxisLinearAccelerometerStatus(size_t idx) const override
    {
        if (idx != 0)
        {
            return yarp::dev::MAS_status::MAS_ERROR;
        }
        return yarp::dev::MAS_status::MAS_OK;
    }
    YARP_DEV_RETURN_VALUE_TYPE_CH41 getThreeAxisLinearAccelerometerName(size_t idx, std::string& name) const override
    {
        if (idx != 0)
        {
            return YARP_DEV_RETURN_VALUE_ERROR_INPUT_OUT_OF_BOUNDS_CH41;
        }
        name = m_baseLinkName;
        return YARP_DEV_RETURN_VALUE_OK_CH41;
    }
    YARP_DEV_RETURN_VALUE_TYPE_CH41 getThreeAxisLinearAccelerometerFrameName(size_t idx, std::string& frame) const override
    {
        if (idx != 0)
        {
            return YARP_DEV_RETURN_VALUE_ERROR_INPUT_OUT_OF_BOUNDS_CH41;
        }
        frame = m_baseLinkName;
        return YARP_DEV_RETURN_VALUE_OK_CH41;
    }
    YARP_DEV_RETURN_VALUE_TYPE_CH41 getThreeAxisLinearAccelerometerMeasure(size_t idx,
                                                yarp::sig::Vector& out,
                                                double& ts) const override
    {
        if (idx != 0)
        {
            return YARP_DEV_RETURN_VALUE_ERROR_INPUT_OUT_OF_BOUNDS_CH41;
        }
        out.resize(3);
        std::lock_guard<std::mutex> lock(m_baseLinkData->mutex);
        if (!m_baseLinkData->dataAvailable)
        {
            return YARP_DEV_RETURN_VALUE_ERROR_NOT_READY_CH41;
        }
        out[0] = m_baseLinkData->linAcc[0];
        out[1] = m_baseLinkData->linAcc[1];
        out[2] = m_baseLinkData->linAcc[2];
        ts = m_baseLinkData->simTimestamp.getTime();
        return YARP_DEV_RETURN_VALUE_OK_CH41;
    }

    // IThreeAxisAngularAccelerometers (worldBaseAngAcc)
#if defined(YARP_DEV_RETURN_VALUE_IS_GE_41)
    yarp::dev::ReturnValue getNrOfThreeAxisAngularAccelerometers(size_t& num) const override
    {
        num = 1;
        return YARP_DEV_RETURN_VALUE_OK_CH41;
    }
#else
    size_t getNrOfThreeAxisAngularAccelerometers() const override
    {
        return 1;
    }
#endif
    yarp::dev::MAS_status getThreeAxisAngularAccelerometerStatus(size_t idx) const override
    {
        if (idx != 0)
        {
            return yarp::dev::MAS_status::MAS_ERROR;
        }
        return yarp::dev::MAS_status::MAS_OK;
    }
    YARP_DEV_RETURN_VALUE_TYPE_CH41 getThreeAxisAngularAccelerometerName(size_t idx, std::string& name) const override
    {
        if (idx != 0)
        {
            return YARP_DEV_RETURN_VALUE_ERROR_INPUT_OUT_OF_BOUNDS_CH41;
        }
        name = m_baseLinkName;
        return YARP_DEV_RETURN_VALUE_OK_CH41;
    }
    YARP_DEV_RETURN_VALUE_TYPE_CH41 getThreeAxisAngularAccelerometerFrameName(size_t idx, std::string& frame) const override
    {
        if (idx != 0)
        {
            return YARP_DEV_RETURN_VALUE_ERROR_INPUT_OUT_OF_BOUNDS_CH41;
        }
        frame = m_baseLinkName;
        return YARP_DEV_RETURN_VALUE_OK_CH41;
    }
    YARP_DEV_RETURN_VALUE_TYPE_CH41 getThreeAxisAngularAccelerometerMeasure(size_t idx,
                                                 yarp::sig::Vector& out,
                                                 double& ts) const override
    {
        if (idx != 0)
        {
            return YARP_DEV_RETURN_VALUE_ERROR_INPUT_OUT_OF_BOUNDS_CH41;
        }
        out.resize(3);
        std::lock_guard<std::mutex> lock(m_baseLinkData->mutex);
        if (!m_baseLinkData->dataAvailable)
        {
            return YARP_DEV_RETURN_VALUE_ERROR_NOT_READY_CH41;
        }
        // Convert from rad/s^2 to deg/s^2
        out[0] = ::gzyarp::convertRadiansToDegrees(m_baseLinkData->angAcc[0]);
        out[1] = ::gzyarp::convertRadiansToDegrees(m_baseLinkData->angAcc[1]);
        out[2] = ::gzyarp::convertRadiansToDegrees(m_baseLinkData->angAcc[2]);
        ts = m_baseLinkData->simTimestamp.getTime();
        return YARP_DEV_RETURN_VALUE_OK_CH41;
    }

    // IBaseStateData
    void setBaseStateData(::gzyarp::BaseStateData* baseLinkData) override
    {
        m_baseLinkData = baseLinkData;
    }

private:
    ::gzyarp::BaseStateData* m_baseLinkData = nullptr;
    std::string m_baseLinkName;
};
