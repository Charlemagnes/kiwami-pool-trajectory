#include "config.h"
#include "game_data.h"
#include "memory.h"
#include "dx11_hook.h"
#include <Windows.h>
#include <MinHook.h>

static DWORD WINAPI Initialize(void* module) {
    kpt::InitConfig(module);
    kpt::InitLog(kpt::GetModuleDirectory() + "\\KiwamiPoolTrajectory.log");
    auto status = MH_Initialize();
    if (status != MH_OK && status != MH_ERROR_ALREADY_INITIALIZED) { kpt::LogError("MinHook initialization failed: %d", status); return 1; }
    bool hooked = false;
    for (int i = 0; i < 30 && !hooked; ++i) { hooked = kpt::InstallGameHooks(); if (!hooked) { kpt::LogInfo("Game hooks not ready (attempt %d/30)", i + 1); Sleep(250); } }
    if (!hooked) kpt::LogError("Unable to install game hooks");
    if (!kpt::InstallDX11Hooks()) { kpt::LogError("Unable to install DX11 hooks"); return 1; }
    if (hooked) kpt::LogInfo("KiwamiPoolTrajectory initialized successfully.");
    return 0;
}
BOOL WINAPI DllMain(HINSTANCE module, DWORD reason, LPVOID reserved) {
    if (reason == DLL_PROCESS_ATTACH) { DisableThreadLibraryCalls(module); HANDLE thread = CreateThread(nullptr, 0, Initialize, module, 0, nullptr); if (thread) CloseHandle(thread); }
    else if (reason == DLL_PROCESS_DETACH && !reserved) { kpt::RemoveDX11Hooks(); kpt::RemoveGameHooks(); MH_Uninitialize(); }
    return TRUE;
}
