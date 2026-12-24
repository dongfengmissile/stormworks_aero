#include "hooks.h"
#include "sdk_v4.hpp"

#include <cstdint>
#include <intrin.h>

namespace {

using QueueForceFn = uintptr_t(__stdcall*)(uintptr_t, uintptr_t, uintptr_t, uintptr_t, uintptr_t, uintptr_t, uintptr_t);
using QueueForceCb = uintptr_t (*)(uintptr_t, uintptr_t, uintptr_t, uintptr_t, uintptr_t, uintptr_t, uintptr_t, uintptr_t);

using RaycastFn = uintptr_t(__stdcall*)(uintptr_t, uintptr_t, uintptr_t, uintptr_t, uintptr_t, uintptr_t);
using RaycastCb = uintptr_t (*)(uintptr_t, uintptr_t, uintptr_t, uintptr_t, uintptr_t, uintptr_t, uintptr_t);

using VoxelsFn = uintptr_t(__stdcall*)(uintptr_t, uintptr_t, uintptr_t, uintptr_t, uintptr_t);
using VoxelsCb = uintptr_t (*)(uintptr_t, uintptr_t, uintptr_t, uintptr_t, uintptr_t, uintptr_t);

using WheelTickFn = uintptr_t(__stdcall*)(
    uintptr_t, uintptr_t, uintptr_t, uintptr_t, uintptr_t, const float*,
    uintptr_t, uintptr_t, uintptr_t, uintptr_t, uintptr_t, uintptr_t,
    uintptr_t, uintptr_t, uintptr_t, uintptr_t, uintptr_t, uintptr_t,
    uintptr_t, uintptr_t, uintptr_t, uintptr_t, uintptr_t, uintptr_t, uintptr_t);
using WheelEnterCb = uint8_t (*)(uintptr_t, uintptr_t, const float*, uintptr_t*, double*);
using WheelLeaveCb = void (*)(uintptr_t, const double*);

QueueForceFn g_orig_threshold = nullptr;
QueueForceCb g_cb_threshold = nullptr;
QueueForceFn g_orig_clamped = nullptr;
QueueForceCb g_cb_clamped = nullptr;

RaycastFn g_orig_raycast = nullptr;
RaycastCb g_cb_raycast = nullptr;
VoxelsFn g_orig_voxels = nullptr;
VoxelsCb g_cb_voxels = nullptr;

WheelTickFn g_orig_wheel_tick = nullptr;
WheelEnterCb g_cb_wheel_enter = nullptr;
WheelLeaveCb g_cb_wheel_leave = nullptr;

uintptr_t __stdcall threshold_detour(uintptr_t a1, uintptr_t a2, uintptr_t a3, uintptr_t a4, uintptr_t a5, uintptr_t a6, uintptr_t a7)
{
    const uintptr_t ret = reinterpret_cast<uintptr_t>(_ReturnAddress());
    return g_cb_threshold ? g_cb_threshold(ret, a1, a2, a3, a4, a5, a6, a7)
                          : (g_orig_threshold ? g_orig_threshold(a1, a2, a3, a4, a5, a6, a7) : 0);
}

uintptr_t __stdcall clamped_detour(uintptr_t a1, uintptr_t a2, uintptr_t a3, uintptr_t a4, uintptr_t a5, uintptr_t a6, uintptr_t a7)
{
    const uintptr_t ret = reinterpret_cast<uintptr_t>(_ReturnAddress());
    return g_cb_clamped ? g_cb_clamped(ret, a1, a2, a3, a4, a5, a6, a7)
                        : (g_orig_clamped ? g_orig_clamped(a1, a2, a3, a4, a5, a6, a7) : 0);
}

uintptr_t __stdcall raycast_detour(uintptr_t obj, uintptr_t ray, uintptr_t m, uintptr_t dist, uintptr_t flip, uintptr_t colour)
{
    const uintptr_t ret = reinterpret_cast<uintptr_t>(_ReturnAddress());
    return g_cb_raycast ? g_cb_raycast(ret, obj, ray, m, dist, flip, colour)
                        : (g_orig_raycast ? g_orig_raycast(obj, ray, m, dist, flip, colour) : 0);
}

uintptr_t __stdcall voxels_detour(uintptr_t vehicle, uintptr_t seg, uintptr_t ring, uintptr_t a4, uintptr_t a5)
{
    const uintptr_t ret = reinterpret_cast<uintptr_t>(_ReturnAddress());
    return g_cb_voxels ? g_cb_voxels(ret, vehicle, seg, ring, a4, a5)
                       : (g_orig_voxels ? g_orig_voxels(vehicle, seg, ring, a4, a5) : 0);
}

uintptr_t __stdcall wheel_tick_detour(
    uintptr_t comp, uintptr_t a2, uintptr_t a3, uintptr_t a4, uintptr_t phys_obj, const float* body_origin,
    uintptr_t a7, uintptr_t a8, uintptr_t a9, uintptr_t a10, uintptr_t a11, uintptr_t a12,
    uintptr_t a13, uintptr_t a14, uintptr_t a15, uintptr_t a16, uintptr_t a17, uintptr_t a18,
    uintptr_t a19, uintptr_t a20, uintptr_t a21, uintptr_t a22, uintptr_t a23, uintptr_t a24, uintptr_t a25)
{
    if (!g_orig_wheel_tick) return 0;
    uintptr_t world_ptr = 0;
    double orig_world[16];
    const uint8_t adjusted = g_cb_wheel_enter ? g_cb_wheel_enter(comp, phys_obj, body_origin, &world_ptr, orig_world) : 0;
    const uintptr_t r = g_orig_wheel_tick(
        comp, a2, a3, a4, phys_obj, body_origin,
        a7, a8, a9, a10, a11, a12, a13, a14, a15, a16, a17, a18, a19, a20, a21, a22, a23, a24, a25);
    if (adjusted && g_cb_wheel_leave) {
        g_cb_wheel_leave(world_ptr, orig_world);
    }
    return r;
}

} // namespace

extern "C" {

bool aero_shim_install_threshold(uintptr_t live, QueueForceCb cb)
{
    g_cb_threshold = cb;
    return live && hook_address(live, reinterpret_cast<void*>(&threshold_detour), reinterpret_cast<void**>(&g_orig_threshold));
}

uintptr_t aero_shim_call_threshold(uintptr_t a1, uintptr_t a2, uintptr_t a3, uintptr_t a4, uintptr_t a5, uintptr_t a6, uintptr_t a7)
{
    return g_orig_threshold ? g_orig_threshold(a1, a2, a3, a4, a5, a6, a7) : 0;
}

bool aero_shim_install_clamped(uintptr_t live, QueueForceCb cb)
{
    g_cb_clamped = cb;
    return live && hook_address(live, reinterpret_cast<void*>(&clamped_detour), reinterpret_cast<void**>(&g_orig_clamped));
}

uintptr_t aero_shim_call_clamped(uintptr_t a1, uintptr_t a2, uintptr_t a3, uintptr_t a4, uintptr_t a5, uintptr_t a6, uintptr_t a7)
{
    return g_orig_clamped ? g_orig_clamped(a1, a2, a3, a4, a5, a6, a7) : 0;
}

bool aero_shim_install_raycast(uintptr_t live, RaycastCb cb)
{
    g_cb_raycast = cb;
    return live && hook_address(live, reinterpret_cast<void*>(&raycast_detour), reinterpret_cast<void**>(&g_orig_raycast));
}

uintptr_t aero_shim_call_raycast(uintptr_t obj, uintptr_t ray, uintptr_t m, uintptr_t dist, uintptr_t flip, uintptr_t colour)
{
    return g_orig_raycast ? g_orig_raycast(obj, ray, m, dist, flip, colour) : 0;
}

bool aero_shim_install_voxels(uintptr_t live, VoxelsCb cb)
{
    g_cb_voxels = cb;
    return live && hook_address(live, reinterpret_cast<void*>(&voxels_detour), reinterpret_cast<void**>(&g_orig_voxels));
}

uintptr_t aero_shim_call_voxels(uintptr_t vehicle, uintptr_t seg, uintptr_t ring, uintptr_t a4, uintptr_t a5)
{
    return g_orig_voxels ? g_orig_voxels(vehicle, seg, ring, a4, a5) : 0;
}

bool aero_shim_install_wheel_tick(uintptr_t live, WheelEnterCb enter, WheelLeaveCb leave)
{
    g_cb_wheel_enter = enter;
    g_cb_wheel_leave = leave;
    return live && hook_address(live, reinterpret_cast<void*>(&wheel_tick_detour), reinterpret_cast<void**>(&g_orig_wheel_tick));
}

uint32_t aero_shim_action_list(char* out, uint32_t cap)
{
    const swml_api_v4* api = swml4::api();
    if (!api || !api->action_list) return 0;
    uint32_t need = 0;
    api->action_list(swml_self(), nullptr, 0, &need);
    if (!need || !out || cap == 0) return need;
    return api->action_list(swml_self(), out, cap, &need) == SWML_OK ? need : 0;
}

}
