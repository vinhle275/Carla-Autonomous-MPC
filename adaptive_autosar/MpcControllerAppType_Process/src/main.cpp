#include "ara/core/initialization.h"
#include "ara/exec/execution_client.h"
#include "ara/log/logger.h"
#include "mpccontrollerapptype_process/aa/mpccontrollerapptype.h"
#include <csignal>

namespace {
mpccontrollerapptype_process::aa::MpcControllerAppType* g_swc = nullptr;
void SignalHandler(int)
{
    if (g_swc) g_swc->Terminate();
}
} // namespace

int main(int argc, char* argv[])
{
    bool proceed{true};
    bool araInitialized{true};

    auto appInit = ara::core::Initialize(argc, argv);
    if (!appInit.HasValue())
    {
        proceed = false;
        araInitialized = false;
    }

    if (araInitialized)
    {
        ara::log::Logger& appLogger{
            ara::log::CreateLogger("MPC_", "MpcControllerAppType main", ara::log::LogLevel::kDebug)};

        mpccontrollerapptype_process::aa::MpcControllerAppType swc;
        g_swc = &swc;
        std::signal(SIGINT, SignalHandler);
        std::signal(SIGTERM, SignalHandler);

        proceed = swc.Initialize();

        if (proceed)
        {
            swc.Start();
            auto resultExecutionClient = ara::exec::ExecutionClient::Create([&swc, &appLogger]() {
                appLogger.LogWarn() << "SIGTERM received — shutting down";
                swc.Terminate();
            });

            if (resultExecutionClient.HasValue())
            {
                auto executionClient = std::move(resultExecutionClient).Value();
                auto exec = executionClient.ReportExecutionState(ara::exec::ExecutionState::kRunning);
                if (exec.HasValue())
                {
                    appLogger.LogInfo() << "Running MpcControllerAppType under EM";
                    swc.Run();
                }
                else
                {
                    appLogger.LogError() << "Unable to report execution state";
                    araInitialized = false;
                }
            }
            else
            {
                appLogger.LogWarn() << "EM not detected (standalone mode): " << resultExecutionClient.Error().Message();
                swc.Run();
            }
        }
        else
        {
            appLogger.LogError() << "Unable to initialize MpcControllerAppType";
        }

        auto appDeinit = ara::core::Deinitialize();
        if (!appDeinit.HasValue())
        {
            araInitialized = false;
        }
    }

    return (araInitialized && proceed) ? EXIT_SUCCESS : EXIT_FAILURE;
}
