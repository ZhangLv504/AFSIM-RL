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
constexpr const char* kMotionPlatform = "M0A_MOTION_CONTRACT_PROBE";

constexpr const char* kMotionRequestSeq = "m0a_motion_request_seq";
constexpr const char* kMotionSkill = "m0a_motion_skill";
constexpr const char* kMotionRequestOwner = "m0a_motion_request_owner";
constexpr const char* kMotionAckSeq = "m0a_motion_ack_seq";
constexpr const char* kMotionAckResult = "m0a_motion_ack_result";
constexpr const char* kMotionAckReason = "m0a_motion_ack_reason";
constexpr const char* kMotionState = "m0a_motion_state";
constexpr const char* kMotionControlOwner = "m0a_motion_control_owner";
constexpr const char* kMotionActiveSeq = "m0a_motion_active_seq";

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

void PublishMotionRequest(WsfSimulation& simulation, int sequence, int skill)
{
    WsfPlatform* platform = simulation.GetPlatformByName(kMotionPlatform);
    if (platform == nullptr || simulation.GetPlatformCount() != 1)
    {
        return;
    }

    auto& data = platform->GetAuxData();
    data.Assign(kMotionSkill, skill);
    data.Assign(kMotionRequestOwner, 1); // RL_COMMAND
    // The sequence is the commit marker and must be written last.
    data.Assign(kMotionRequestSeq, sequence);
    std::cout << "M0A_MOTION_REQUEST|source=cpp|platform=" << kMotionPlatform
              << "|t=" << simulation.GetSimTime() << "|seq=" << sequence << "|skill=" << skill
              << "|owner=1" << std::endl;
}

bool ReadMotionInteger(const WsfPlatform& platform, const char* name, int& value)
{
    const auto* attribute = platform.GetAuxDataConst().FindAttribute(name);
    return attribute != nullptr && attribute->TryGet(value);
}

void SampleMotionAck(const WsfSimulation& simulation)
{
    const WsfPlatform* platform = simulation.GetPlatformByName(kMotionPlatform);
    if (platform == nullptr)
    {
        return;
    }

    int sequence = 0;
    int result = 0;
    int reason = 0;
    int state = 0;
    int owner = 0;
    int activeSequence = 0;
    const bool complete = ReadMotionInteger(*platform, kMotionAckSeq, sequence) &&
                          ReadMotionInteger(*platform, kMotionAckResult, result) &&
                          ReadMotionInteger(*platform, kMotionAckReason, reason) &&
                          ReadMotionInteger(*platform, kMotionState, state) &&
                          ReadMotionInteger(*platform, kMotionControlOwner, owner) &&
                          ReadMotionInteger(*platform, kMotionActiveSeq, activeSequence);

    std::cout << "M0A_MOTION_ACK|source=cpp|platform=" << kMotionPlatform
              << "|t=" << simulation.GetSimTime() << "|status=" << (complete ? "ok" : "missing");
    if (complete)
    {
        std::cout << "|seq=" << sequence << "|result=" << result << "|reason=" << reason
                  << "|state=" << state << "|owner=" << owner << "|active_seq=" << activeSequence;
    }
    std::cout << std::endl;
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
        if (singlePlatform && simulation.GetPlatformByName(kMotionPlatform) != nullptr)
        {
            struct Request
            {
                double time;
                int sequence;
                int skill;
            };
            for (const Request request : {Request{1.0, 1, 1}, Request{2.0, 2, 2},
                                          Request{3.0, 1, 1}, Request{4.0, 3, 99}})
            {
                simulation.AddEventT<WsfOneShotEvent>(request.time, [&simulation, request]() {
                    PublishMotionRequest(simulation, request.sequence, request.skill);
                });
            }
            for (double time : {1.5, 2.5, 3.5, 4.5})
            {
                simulation.AddEventT<WsfOneShotEvent>(time, [&simulation]() { SampleMotionAck(simulation); });
            }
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
