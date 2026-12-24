#include "dx11_hook.h"
#include "config.h"
#include "memory.h"
#include "renderer.h"
#include <Windows.h>
#include <d3d11.h>
#include <MinHook.h>
#include <imgui.h>
#include <imgui_impl_dx11.h>
#include <atomic>
#include <mutex>

namespace kpt {
namespace {
using Present = HRESULT (STDMETHODCALLTYPE*)(IDXGISwapChain*, UINT, UINT);
using Resize = HRESULT (STDMETHODCALLTYPE*)(IDXGISwapChain*, UINT, UINT, UINT, DXGI_FORMAT, UINT);
Present originalPresent{}; Resize originalResize{}; void* presentAddr{}; void* resizeAddr{};
ID3D11Device* device{}; ID3D11DeviceContext* context{}; ID3D11RenderTargetView* rtv{}; HWND hwnd{};
std::mutex mutex; std::atomic_bool shuttingDown{false}; bool initialized{};
bool target(IDXGISwapChain* swap, float& w, float& h) {
 ID3D11Texture2D* buffer{}; if (FAILED(swap->GetBuffer(0, __uuidof(ID3D11Texture2D), reinterpret_cast<void**>(&buffer)))) return false;
 D3D11_TEXTURE2D_DESC desc{}; buffer->GetDesc(&desc); w=(float)desc.Width; h=(float)desc.Height;
 if (!rtv) device->CreateRenderTargetView(buffer,nullptr,&rtv); buffer->Release(); return rtv != nullptr;
}
HRESULT STDMETHODCALLTYPE present(IDXGISwapChain* swap, UINT sync, UINT flags) {
 if (shuttingDown) return originalPresent(swap,sync,flags);
 { std::lock_guard lock(mutex);
 if (!shuttingDown) {
  if (!initialized && SUCCEEDED(swap->GetDevice(__uuidof(ID3D11Device), reinterpret_cast<void**>(&device)))) {
   device->GetImmediateContext(&context); DXGI_SWAP_CHAIN_DESC desc{}; swap->GetDesc(&desc); hwnd=desc.OutputWindow;
   ImGui::CreateContext(); auto& io=ImGui::GetIO(); io.IniFilename=nullptr; io.LogFilename=nullptr;
   initialized=ImGui_ImplDX11_Init(device,context);
   LogInfo("DX11 ImGui initialized (hwnd=%p, ok=%d)", hwnd, initialized ? 1 : 0);
  }
  if (initialized) {
   static bool oldToggle{},oldReload{},oldDebug{};
   auto cfg=GetConfig(); bool foreground=GetForegroundWindow()==hwnd;
   auto edge=[foreground](int key,bool& old) { bool down=foreground && key>0 && (GetAsyncKeyState(key)&0x8000); bool pressed=down&&!old; old=down; return pressed; };
   if(edge(cfg.toggleKey,oldToggle)) { SetOverlayEnabled(!cfg.enabled); NotifyToast(cfg.enabled?"Pool Trajectory: OFF":"Pool Trajectory: ON"); }
   if(edge(cfg.reloadKey,oldReload)) { if (ReloadConfig()) NotifyToast("Pool Trajectory: Config Reloaded"); else NotifyToast("Pool Trajectory: Config Reload Error"); }
   if(edge(cfg.debugKey,oldDebug)) { SetDebugView(!cfg.debugView); NotifyToast(cfg.debugView?"Pool Trajectory Debug: OFF":"Pool Trajectory Debug: ON"); }
   float w{},h{}; if(target(swap,w,h)) {
    auto& io=ImGui::GetIO(); io.DisplaySize=ImVec2(w,h); io.DeltaTime=1.0f/60.0f;
    ImGui_ImplDX11_NewFrame(); ImGui::NewFrame(); RenderPoolOverlay(ImGui::GetBackgroundDrawList(),w,h); ImGui::Render();
    ID3D11RenderTargetView* prev{}; ID3D11DepthStencilView* depth{}; context->OMGetRenderTargets(1,&prev,&depth);
    D3D11_VIEWPORT views[D3D11_VIEWPORT_AND_SCISSORRECT_OBJECT_COUNT_PER_PIPELINE]; UINT count=D3D11_VIEWPORT_AND_SCISSORRECT_OBJECT_COUNT_PER_PIPELINE; context->RSGetViewports(&count,views);
    context->OMSetRenderTargets(1,&rtv,nullptr); ImGui_ImplDX11_RenderDrawData(ImGui::GetDrawData()); context->OMSetRenderTargets(1,&prev,depth); context->RSSetViewports(count,views); if(prev) prev->Release(); if(depth) depth->Release();
   }
  }
 } }
 return originalPresent(swap,sync,flags);
}
HRESULT STDMETHODCALLTYPE resize(IDXGISwapChain* swap, UINT n, UINT w, UINT h, DXGI_FORMAT f, UINT flags) {
 std::lock_guard lock(mutex); if(rtv){rtv->Release();rtv=nullptr;} if(initialized) ImGui_ImplDX11_InvalidateDeviceObjects(); return originalResize(swap,n,w,h,f,flags);
}
}
bool InstallDX11Hooks() {
 shuttingDown=false; WNDCLASSW wc{}; wc.lpfnWndProc=DefWindowProcW; wc.hInstance=GetModuleHandleW(nullptr); wc.lpszClassName=L"KPT_DX11_Dummy"; RegisterClassW(&wc);
 HWND window=CreateWindowW(wc.lpszClassName,L"",WS_OVERLAPPEDWINDOW,0,0,100,100,nullptr,nullptr,wc.hInstance,nullptr); if(!window) return false;
 DXGI_SWAP_CHAIN_DESC d{}; d.BufferCount=1; d.BufferDesc.Width=100; d.BufferDesc.Height=100; d.BufferDesc.Format=DXGI_FORMAT_R8G8B8A8_UNORM; d.BufferUsage=DXGI_USAGE_RENDER_TARGET_OUTPUT; d.OutputWindow=window; d.SampleDesc.Count=1; d.Windowed=TRUE; d.SwapEffect=DXGI_SWAP_EFFECT_DISCARD;
 IDXGISwapChain* swap{}; ID3D11Device* dev{}; ID3D11DeviceContext* ctx{};
 HRESULT hr=D3D11CreateDeviceAndSwapChain(nullptr,D3D_DRIVER_TYPE_HARDWARE,nullptr,0,nullptr,0,D3D11_SDK_VERSION,&d,&swap,&dev,nullptr,&ctx);
 if(FAILED(hr)) hr=D3D11CreateDeviceAndSwapChain(nullptr,D3D_DRIVER_TYPE_WARP,nullptr,0,nullptr,0,D3D11_SDK_VERSION,&d,&swap,&dev,nullptr,&ctx);
 if(SUCCEEDED(hr)){auto table=*reinterpret_cast<void***>(swap); presentAddr=table[8]; resizeAddr=table[13];} if(ctx)ctx->Release(); if(dev)dev->Release(); if(swap)swap->Release(); DestroyWindow(window); UnregisterClassW(wc.lpszClassName,wc.hInstance);
 if(FAILED(hr)) { LogError("Dummy D3D11CreateDeviceAndSwapChain failed: 0x%08X", static_cast<unsigned>(hr)); return false; }
 LogInfo("Resolved DX11 Present=%p, ResizeBuffers=%p", presentAddr, resizeAddr);
 if(MH_CreateHook(presentAddr,reinterpret_cast<void*>(&present),reinterpret_cast<void**>(&originalPresent))!=MH_OK) { LogError("MH_CreateHook(Present) failed"); return false; }
 if(MH_CreateHook(resizeAddr,reinterpret_cast<void*>(&resize),reinterpret_cast<void**>(&originalResize))!=MH_OK){LogError("MH_CreateHook(ResizeBuffers) failed"); MH_RemoveHook(presentAddr);return false;}
 if(MH_EnableHook(presentAddr)!=MH_OK || MH_EnableHook(resizeAddr)!=MH_OK){LogError("MH_EnableHook(DX11) failed"); MH_DisableHook(presentAddr);MH_DisableHook(resizeAddr);MH_RemoveHook(presentAddr);MH_RemoveHook(resizeAddr);return false;} return true;
}
void RemoveDX11Hooks(){ shuttingDown=true; if(presentAddr) MH_DisableHook(presentAddr); if(resizeAddr) MH_DisableHook(resizeAddr); std::lock_guard lock(mutex); if(initialized){ImGui_ImplDX11_Shutdown();ImGui::DestroyContext();initialized=false;} if(rtv){rtv->Release();rtv=nullptr;} if(context){context->Release();context=nullptr;} if(device){device->Release();device=nullptr;} if(presentAddr)MH_RemoveHook(presentAddr); if(resizeAddr)MH_RemoveHook(resizeAddr); }
}
