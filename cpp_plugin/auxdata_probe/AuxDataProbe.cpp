#include <iostream>
#include <memory>

#include "WsfApplication.hpp"
#include "WsfApplicationExtension.hpp"
#include "WsfEvent.hpp"
#include "WsfPlatform.hpp"
#include "WsfPlugin.hpp"
#include "WsfSimulation.hpp"
#include "WsfSimulationExtension.hpp"

namespace
{
constexpr const char* kExtension = "wsf_m0a_auxdata_probe";
constexpr const char* kPlatform = "M0A_AUX_PROBE";
constexpr const char* kMarker = "m0a_diagnostic_sequence";
constexpr const char* kEchoPlatform = "M0A_AUX_ECHO_PROBE";
constexpr const char* kEchoMarker = "m0a_diagnostic_echo_sequence";
constexpr const char* kRoundtripPlatform = "M0A_AUX_ROUNDTRIP_PROBE";

void Sample(const WsfSimulation& simulation, const char* platformName)
{
    const WsfPlatform* platform = simulation.GetPlatformByName(platformName);
    if (platform == nullptr)
    {
        return;
    }

    const auto& data = platform->GetAuxDataConst();
    const auto* attribute = data.FindAttribute(kMarker);
    int sequence = 0;
    const bool hasInteger = attribute != nullptr && attribute->TryGet(sequence);
    const char* status = "missing";
    if (attribute != nullptr)
    {
        status = hasInteger ? "ok" : "wrong_type";
    }

    std::cout << "M0A_AUX_READ|source=cpp|platform=" << platformName << "|t=" << simulation.GetSimTime()
              << "|status=" << status;
    if (hasInteger)
    {
        std::cout << "|seq=" << sequence;
    }
    std::cout << std::endl;
}

void PublishEchoMarker(WsfSimulation& simulation, const char* platformName, int sequence)
{
    WsfPlatform* platform = simulation.GetPlatformByName(platformName);
    if (platform == nullptr || simulation.GetPlatformCount() != 1)
    {
        return;
    }

    platform->GetAuxData().Assign(kEchoMarker, sequence);
    std::cout << "M0A_AUX_WRITE|source=cpp|platform=" << platformName << "|t=" << simulation.GetSimTime()
              << "|status=integer|seq=" << sequence << std::endl;
}

class SimulationProbe final : public WsfSimulationExtension
{
    void Start() override
    {
        auto& simulation = GetSimulation();
        const bool singlePlatform = simulation.GetPlatformCount() == 1;
        const WsfPlatform* roundtripPlatform = simulation.GetPlatformByName(kRoundtripPlatform);
        const bool roundtrip = singlePlatform && roundtripPlatform != nullptr && roundtripPlatform->GetMover() == nullptr;
        const char* samplePlatform = roundtrip ? kRoundtripPlatform : kPlatform;
        if (simulation.GetPlatformByName(samplePlatform) != nullptr)
        {
            // Sample at times distinct from the script's publications.
            for (double time : {0.5, 1.5, 2.5})
            {
                simulation.AddEventT<WsfOneShotEvent>(time, [&simulation, samplePlatform]() {
                    Sample(simulation, samplePlatform);
                });
            }
        }
        const char* echoPlatform = roundtrip ? kRoundtripPlatform : kEchoPlatform;
        if (singlePlatform && simulation.GetPlatformByName(echoPlatform) != nullptr)
        {
            // This fixture receives only two fixed diagnostic values.
            simulation.AddEventT<WsfOneShotEvent>(1.0, [&simulation, echoPlatform]() {
                PublishEchoMarker(simulation, echoPlatform, 1);
            });
            simulation.AddEventT<WsfOneShotEvent>(2.0, [&simulation, echoPlatform]() {
                PublishEchoMarker(simulation, echoPlatform, 2);
            });
        }
    }
};

class ApplicationProbe final : public WsfApplicationExtension
{
    void SimulationCreated(WsfSimulation& simulation) override
    {
        simulation.RegisterExtension(kExtension, std::make_unique<SimulationProbe>());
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
    application.RegisterExtension(kExtension, std::make_unique<ApplicationProbe>());
}
}
