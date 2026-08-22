#ifndef ENGINR_UI_THEME_H
#define ENGINR_UI_THEME_H

/* Applies the VS Code "Dark+" inspired ImGui style. */
void ui_theme_apply(void);

/* Palette, so panels can match without re-deriving colours. */
#define THEME_BG_EDITOR   0x1E1E1E   /* viewport / editor background     */
#define THEME_BG_PANEL    0x252526   /* side bars                        */
#define THEME_BG_TITLE    0x333333   /* tabs, title bars                 */
#define THEME_BG_STATUS   0x007ACC   /* status bar blue                  */
#define THEME_BORDER      0x3C3C3C
#define THEME_TEXT        0xCCCCCC
#define THEME_TEXT_DIM    0x858585
#define THEME_ACCENT      0x0E639C   /* button blue                      */
#define THEME_ACCENT_HOT  0x1177BB
#define THEME_GREEN       0x4EC9B0
#define THEME_YELLOW      0xDCDCAA
#define THEME_RED         0xF14C4C
#define THEME_ORANGE      0xCE9178

#endif
