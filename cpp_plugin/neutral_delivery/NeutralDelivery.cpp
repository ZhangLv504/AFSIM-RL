#include <algorithm>
#include <array>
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

using SphericalPoint = std::array<double, 3>;

SphericalPoint ToSpherical(const WsfGeoPoint& point)
{
    double wcs[3];
    SphericalPoint spherical;
    point.GetLocationWCS(wcs);
    UtEllipsoidalEarth::ConvertEllipsoidalToSpherical(wcs, spherical.data());
    return spherical;
}

double GroundRange(const SphericalPoint& first, const SphericalPoint& second)
{
    double cross[3];
    UtVec3d::CrossProduct(cross, first.data(), second.data());
    // atan2 retains the small angle near arrival, where acos(dot / norms) loses precision.
    return UtSphericalEarth::cEARTH_RADIUS *
           std::atan2(UtVec3d::Magnitude(cross), UtVec3d::DotProduct(first.data(), second.data()));
}

struct LegProjection
{
    double fraction;
    double errorSquared;
};

LegProjection ProjectOnLeg(const SphericalPoint& point, const SphericalPoint& start, const SphericalPoint& end)
{
    double direction[3], offset[3], residual[3];
    UtVec3d::Subtract(direction, end.data(), start.data());
    UtVec3d::Subtract(offset, point.data(), start.data());
    const double fraction = std::max(0.0, std::min(1.0, UtVec3d::DotProduct(offset, direction) /
                                                           UtVec3d::MagnitudeSquared(direction)));
    UtVec3d::AddProduct(residual, offset, -fraction, direction);
    return {fraction, UtVec3d::MagnitudeSquared(residual)};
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
        if (mover == nullptr)
        {
            Fail("expected one ground vehicle");
            return;
        }

        const auto& waypoints = mover->GetRoute()->GetWaypoints();
        if (waypoints.size() != 2 && waypoints.size() != 3)
        {
            Fail("expected a straight route or a route with one bend");
            return;
        }
        mCruiseSpeedMps = waypoints.front().GetSpeed();
        if (!std::isfinite(mCruiseSpeedMps) || mCruiseSpeedMps <= 0.0 ||
            std::any_of(waypoints.begin(), waypoints.end(), [this](const WsfWaypoint& waypoint) {
                return waypoint.GetSpeed() != mCruiseSpeedMps;
            }))
        {
            Fail("expected one positive cruise speed for all waypoints");
            return;
        }
        const auto position = [](const WsfWaypoint& waypoint) {
            return ToSpherical(WsfGeoPoint(waypoint.GetLat(), waypoint.GetLon(), 0.0));
        };
        mOrigin = position(waypoints.front());
        mDestination = position(waypoints.back());
        mHasBend = waypoints.size() == 3;
        if (mHasBend)
        {
            mBend = position(waypoints[1]);
            mFirstLegMeters = GroundRange(mOrigin, mBend);
            mSecondLegMeters = GroundRange(mBend, mDestination);
            if (mFirstLegMeters <= 0.0 || mSecondLegMeters <= 0.0)
            {
                Fail("expected two nonzero route legs");
                return;
            }
        }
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
        const auto location = ToSpherical(WsfGeoPoint(lat, lon, altitude));
        double progress = GroundRange(mOrigin, location);
        double remaining = GroundRange(mDestination, location);
        std::ostringstream line;
        line.imbue(std::locale::classic());
        if (mHasBend)
        {
            const auto first = ProjectOnLeg(location, mOrigin, mBend);
            const auto second = ProjectOnLeg(location, mBend, mDestination);
            const bool onSecondLeg = second.errorSquared < first.errorSquared;
            progress = onSecondLeg ? mFirstLegMeters + second.fraction * mSecondLegMeters
                                   : first.fraction * mFirstLegMeters;
            // A projection at the end of the second leg is not sufficient if the van is off route.
            remaining = std::max(remaining, mFirstLegMeters + mSecondLegMeters - progress);
            line << std::setprecision(15) << "NEUTRAL_DELIVERY_PATH " << time << ' '
                 << (onSecondLeg ? 2 : 1) << ' ' << lat << ' ' << lon << '\n';
        }
        line << std::setprecision(15) << "NEUTRAL_DELIVERY state " << time << ' '
             << progress << ' ' << vehicle->GetSpeed() << ' ' << remaining << ' ' << mHolding;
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

    SphericalPoint mOrigin{};
    SphericalPoint mBend{};
    SphericalPoint mDestination{};
    double mFirstLegMeters{0.0};
    double mSecondLegMeters{0.0};
    double mCruiseSpeedMps{0.0};
    bool mHasBend{false};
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
