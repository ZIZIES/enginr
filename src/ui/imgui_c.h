/* imgui_c.h -- single include point for the C bindings to Dear ImGui.
 * Every UI translation unit includes this instead of cimgui.h directly so
 * the vec helpers and the CIMGUI define stay consistent. */
#ifndef ENGINR_IMGUI_C_H
#define ENGINR_IMGUI_C_H

#ifndef CIMGUI_DEFINE_ENUMS_AND_STRUCTS
#define CIMGUI_DEFINE_ENUMS_AND_STRUCTS
#endif

#include "cimgui.h"
#include "rlImGui.h"

static inline ImVec2 iv2(float x, float y) { ImVec2 v; v.x = x; v.y = y; return v; }
static inline ImVec4 iv4(float x, float y, float z, float w) {
    ImVec4 v; v.x = x; v.y = y; v.z = z; v.w = w; return v;
}
#define IV2_ZERO  iv2(0.0f, 0.0f)

/* Hex helper: RGB(0x1E1E1E) -> ImVec4 with alpha 1. */
static inline ImVec4 ivrgb(unsigned int hex) {
    return iv4((float)((hex >> 16) & 0xFF) / 255.0f,
               (float)((hex >> 8) & 0xFF) / 255.0f,
               (float)(hex & 0xFF) / 255.0f, 1.0f);
}
static inline ImVec4 ivrgba(unsigned int hex, float a) {
    ImVec4 v = ivrgb(hex); v.w = a; return v;
}

#endif
