#include "ui/theme.h"
#include "ui/imgui_c.h"

void ui_theme_apply(void)
{
    ImGuiStyle *s = igGetStyle();
    ImVec4 *c = s->Colors;

    /* Geometry: VS Code is square and tight. */
    s->WindowRounding    = 0.0f;
    s->ChildRounding     = 0.0f;
    s->FrameRounding     = 2.0f;
    s->PopupRounding     = 2.0f;
    s->ScrollbarRounding = 0.0f;
    s->GrabRounding      = 2.0f;
    s->TabRounding       = 0.0f;
    s->WindowBorderSize  = 1.0f;
    s->ChildBorderSize   = 1.0f;
    s->FrameBorderSize   = 0.0f;
    s->PopupBorderSize   = 1.0f;
    s->TabBarBorderSize  = 1.0f;
    s->WindowPadding     = iv2(8.0f, 8.0f);
    s->FramePadding      = iv2(6.0f, 3.0f);
    s->ItemSpacing       = iv2(6.0f, 5.0f);
    s->ItemInnerSpacing  = iv2(5.0f, 4.0f);
    s->IndentSpacing     = 16.0f;
    s->ScrollbarSize     = 12.0f;
    s->GrabMinSize       = 9.0f;
    s->WindowMenuButtonPosition = ImGuiDir_None;
    s->SeparatorTextBorderSize  = 1.0f;
    s->SeparatorTextPadding     = iv2(16.0f, 4.0f);
    s->DockingSeparatorSize     = 2.0f;

    c[ImGuiCol_Text]                  = ivrgb(THEME_TEXT);
    c[ImGuiCol_TextDisabled]          = ivrgb(THEME_TEXT_DIM);
    c[ImGuiCol_WindowBg]              = ivrgb(THEME_BG_PANEL);
    c[ImGuiCol_ChildBg]               = ivrgba(0x1E1E1E, 0.0f);
    c[ImGuiCol_PopupBg]               = ivrgb(0x252526);
    c[ImGuiCol_Border]                = ivrgb(THEME_BORDER);
    c[ImGuiCol_BorderShadow]          = ivrgba(0x000000, 0.0f);
    c[ImGuiCol_FrameBg]               = ivrgb(0x3C3C3C);
    c[ImGuiCol_FrameBgHovered]        = ivrgb(0x4A4A4A);
    c[ImGuiCol_FrameBgActive]         = ivrgb(0x565656);
    c[ImGuiCol_TitleBg]               = ivrgb(0x1E1E1E);
    c[ImGuiCol_TitleBgActive]         = ivrgb(THEME_BG_TITLE);
    c[ImGuiCol_TitleBgCollapsed]      = ivrgb(0x1E1E1E);
    c[ImGuiCol_MenuBarBg]             = ivrgb(THEME_BG_TITLE);
    c[ImGuiCol_ScrollbarBg]           = ivrgba(0x1E1E1E, 0.0f);
    c[ImGuiCol_ScrollbarGrab]         = ivrgba(0x797979, 0.45f);
    c[ImGuiCol_ScrollbarGrabHovered]  = ivrgba(0xA0A0A0, 0.60f);
    c[ImGuiCol_ScrollbarGrabActive]   = ivrgba(0xBFBFBF, 0.75f);
    c[ImGuiCol_CheckMark]             = ivrgb(0x4EC9B0);
    c[ImGuiCol_SliderGrab]            = ivrgb(0x0E639C);
    c[ImGuiCol_SliderGrabActive]      = ivrgb(0x1177BB);
    c[ImGuiCol_Button]                = ivrgb(THEME_ACCENT);
    c[ImGuiCol_ButtonHovered]         = ivrgb(THEME_ACCENT_HOT);
    c[ImGuiCol_ButtonActive]          = ivrgb(0x0A5A8C);
    c[ImGuiCol_Header]                = ivrgb(0x37373D);
    c[ImGuiCol_HeaderHovered]         = ivrgb(0x2A2D2E);
    c[ImGuiCol_HeaderActive]          = ivrgb(0x04395E);
    c[ImGuiCol_Separator]             = ivrgb(THEME_BORDER);
    c[ImGuiCol_SeparatorHovered]      = ivrgb(THEME_ACCENT);
    c[ImGuiCol_SeparatorActive]       = ivrgb(THEME_ACCENT_HOT);
    c[ImGuiCol_ResizeGrip]            = ivrgba(0xFFFFFF, 0.06f);
    c[ImGuiCol_ResizeGripHovered]     = ivrgba(0x1177BB, 0.7f);
    c[ImGuiCol_ResizeGripActive]      = ivrgb(THEME_ACCENT_HOT);
    c[ImGuiCol_Tab]                   = ivrgb(0x2D2D2D);
    c[ImGuiCol_TabHovered]            = ivrgb(0x1E1E1E);
    c[ImGuiCol_TabSelected]           = ivrgb(0x1E1E1E);
    c[ImGuiCol_TabSelectedOverline]   = ivrgb(THEME_BG_STATUS);
    c[ImGuiCol_TabDimmed]             = ivrgb(0x2D2D2D);
    c[ImGuiCol_TabDimmedSelected]     = ivrgb(0x252526);
    c[ImGuiCol_TabDimmedSelectedOverline] = ivrgba(0x007ACC, 0.4f);
    c[ImGuiCol_DockingPreview]        = ivrgba(0x007ACC, 0.45f);
    c[ImGuiCol_DockingEmptyBg]        = ivrgb(THEME_BG_EDITOR);
    c[ImGuiCol_PlotLines]             = ivrgb(0x4EC9B0);
    c[ImGuiCol_PlotLinesHovered]      = ivrgb(0xDCDCAA);
    c[ImGuiCol_PlotHistogram]         = ivrgb(0xCE9178);
    c[ImGuiCol_PlotHistogramHovered]  = ivrgb(0xF0A070);
    c[ImGuiCol_TableHeaderBg]         = ivrgb(0x2D2D2D);
    c[ImGuiCol_TableBorderStrong]     = ivrgb(THEME_BORDER);
    c[ImGuiCol_TableBorderLight]      = ivrgb(0x323232);
    c[ImGuiCol_TableRowBg]            = ivrgba(0x000000, 0.0f);
    c[ImGuiCol_TableRowBgAlt]         = ivrgba(0xFFFFFF, 0.025f);
    c[ImGuiCol_TextSelectedBg]        = ivrgba(0x264F78, 1.0f);
    c[ImGuiCol_DragDropTarget]        = ivrgb(0xDCDCAA);
    c[ImGuiCol_NavCursor]             = ivrgb(THEME_BG_STATUS);
    c[ImGuiCol_NavWindowingHighlight] = ivrgba(0xFFFFFF, 0.7f);
    c[ImGuiCol_NavWindowingDimBg]     = ivrgba(0x000000, 0.4f);
    c[ImGuiCol_ModalWindowDimBg]      = ivrgba(0x000000, 0.55f);
}
