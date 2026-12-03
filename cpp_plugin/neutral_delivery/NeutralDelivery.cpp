#include <cmath>
#include <iomanip>
#include <iostream>
#include <locale>
#include <memory>
#include <sstream>
#include <string>

#include "UtEllipsoidalEarth.hpp"
#include "UtSphericalEarth.hpp"
#include "UtVec3.hpp"
#include "WsfApplication.hpp"
#include "WsfApplicationExtension.hpp"
#include "WsfEvent.hpp"
#include "WsfGeoPoint.hpp"
#include "WsfGroundMover.hpp"
#include "WsfPlatform.hpp"
#include "WsfPlugin.hpp"
#include "WsfRoute.hpp"
#include "WsfSimulation.hpp"
#include "WsfSimulationExtension.hpp"

namespace
{
constexpr const char* kExtension = "wsf_neutral_delivery";
constexpr const char* kVehicleName = "NEUTRAL_DELIVERY_VAN";
constexpr double kStepSeconds = 1.0;

double GroundRange(const WsfGeoPoint& first, const WsfGeoPoint& second)
{
    double firstWcs[3], secondWcs[3];
    double firstSpherical[3], secondSpherical[3], cross[3];
    first.GetLocationWCS(firstWcs);
    second.GetLocationWCS(secondWcs);
    UtEllipsoidalEarth::ConvertEllipsoidalToSpherical(firstWcs, firstSpherical);
    UtEllipsoidalEarth::ConvertEllipsoidalToSpherical(secondWcs, secondSpherical);
    UtVec3d::CrossProduct(cross, firstSpherical, secondSpherical);
    // atan2 retains the small angle near arrival, where acos(dot / norms) loses precision.
    return UtSphericalEarth::cEARTH_RADIUS *
           std::atan2(UtVec3d::Magnitude(cross), UtVec3d::DotProduct(firstSpherical, secondSpherical));
}

class DeliverySimulation final : public WsfSimulationExtension
{
    void Start() override
    {
        auto& simulation = GetSimulation();
        auto* vehicle = simulation.GetPlatformByName(kVehicleName);
        if (vehicle == nullptr || simulation.GetPlatformCount() != 1)
        {
            return;
        }
        auto* mover = dynamic_cast<WsfGroundMover*>(vehicle->GetMover());
        if (mover == nullptr || mover->GetRoute()->GetWaypoints().size() != 2)
        {
            Fail("expected one ground vehicle with two waypoints");
            return;
        }

        const auto& waypoints = mover->GetRoute()->GetWaypoints();
        mCruiseSpeedMps = waypoints.front().GetSpeed();
        if (!std::isfinite(mCruiseSpeedMps) || mCruiseSpeedMps <= 0.0 ||
            waypoints.back().GetSpeed() != mCruiseSpeedMps)
        {
            Fail("expected one positive cruise speed for both waypoints");
            return;
        }
        mOrigin.SetLocationLLA(waypoints.front().GetLat(), waypoints.front().GetLon(), 0.0);
        mDestination.SetLocationLLA(waypoints.back().GetLat(), waypoints.back().GetLon(), 0.0);
        ScheduleStep(0.0);
    }

    void ScheduleStep(double time)
    {
        GetSimulation().AddEventT<WsfOneShotEvent>(time, [this]() { Step(); });
    }

    void Step()
    {
        auto& simulation = GetSimulation();
        const double time = simulation.GetSimTime();
        auto* vehicle = simulation.GetPlatformByName(kVehicleName);
        if (vehicle == nullptr)
        {
            Fail("delivery vehicle is missing");
            return;
        }
        vehicle->Update(time);
        double lat, lon, altitude;
        vehicle->GetLocationLLA(lat, lon, altitude);
        const WsfGeoPoint location(lat, lon, altitude);
        std::ostringstream line;
        line.imbue(std::locale::classic());
        line << std::setprecision(15) << "NEUTRAL_DELIVERY state " << time << ' '
             << GroundRange(mOrigin, location) << ' ' << vehicle->GetSpeed() << ' '
             << GroundRange(mDestination, location) << ' ' << mHolding;
        std::cout << line.str() << std::endl;

        std::string action;
        if (!std::getline(std::cin, action))
        {
            simulation.RequestTermination();
            return;
        }

        auto& mover = static_cast<WsfGroundMover&>(*vehicle->GetMover());
        if (action == "HOLD")
        {
            if (!mHolding)
            {
                mover.Pause(time, simulation.GetEndTime());
                mHolding = true;
            }
        }
        else if (action == "RESUME")
        {
            if (mHolding && !mover.GoToSpeed(time, mCruiseSpeedMps, 0.0, true))
            {
                Fail("cruise resume was rejected");
                return;
            }
            mHolding = false;
        }
        else if (action != "CONTINUE")
        {
            Fail("unknown delivery action");
            return;
        }
        ScheduleStep(time + kStepSeconds);
    }

    void Fail(const char* message)
    {
        std::cout << "NEUTRAL_DELIVERY error " << message << std::endl;
        GetSimulation().RequestTermination();
    }

    WsfGeoPoint mOrigin;
    WsfGeoPoint mDestination;
    double mCruiseSpeedMps{0.0};
    bool mHolding{false};
};

class DeliveryApplication final : public WsfApplicationExtension
{
    void SimulationCreated(WsfSimulation& simulation) override
    {
        simulation.RegisterExtension(kExtension, std::make_unique<DeliverySimulation>());
    }
};
} // namespace

extern "C"
{
UT_PLUGIN_EXPORT void WsfPluginVersion(UtPluginVersion& version)
{
    version = UtPluginVersion(WSF_PLUGIN_API_MAJOR_VERSION, WSF_PLUGIN_API_MINOR_VERSION,
                              WSF_PLUGIN_API_COMPILER_STRING);
}

UT_PLUGIN_EXPORT void WsfPluginSetup(WsfApplication& application)
{
    application.RegisterExtension(kExtension, std::make_unique<DeliveryApplication>());
}
}
