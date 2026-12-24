#include "ui/file_dialog.h"
#include "ui/imgui_c.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <ctype.h>

#if defined(_WIN32)
#  include <io.h>
#  include <direct.h>
#  define PATH_SEP '\\'
#else
#  include <dirent.h>
#  include <sys/stat.h>
#  define PATH_SEP '/'
#endif

/* ------------------------------------------------------------ scanning */

static int entry_cmp(const void *a, const void *b)
{
    const FileDialogEntry *ea = (const FileDialogEntry *)a, *eb = (const FileDialogEntry *)b;
    if (ea->is_dir != eb->is_dir) return ea->is_dir ? -1 : 1;   /* folders first */
#if defined(_WIN32)
    return _stricmp(ea->name, eb->name);
#else
    return strcasecmp(ea->name, eb->name);
#endif
}

static bool has_ext(const char *name, const char *ext)
{
    if (!ext || !*ext) return true;
    size_t nl = strlen(name), el = strlen(ext);
    if (nl < el) return false;
    for (size_t i = 0; i < el; i++)
        if (tolower((unsigned char)name[nl - el + i]) != tolower((unsigned char)ext[i])) return false;
    return true;
}

static void rescan(FileDialogState *fd)
{
    fd->entry_count = 0;
    fd->error[0] = '\0';

#if defined(_WIN32)
    char pattern[1040];
    snprintf(pattern, sizeof(pattern), "%s\\*", fd->dir);
    struct _finddata_t fi;
    intptr_t h = _findfirst(pattern, &fi);
    if (h < 0) { snprintf(fd->error, sizeof(fd->error), "Cannot read this folder."); return; }
    do {
        if (strcmp(fi.name, ".") == 0) continue;
        bool is_dir = (fi.attrib & _A_SUBDIR) != 0;
        if (!is_dir && !has_ext(fi.name, fd->ext)) continue;
        if (fd->entry_count >= FILE_DIALOG_MAX_ENTRIES) break;
        FileDialogEntry *e = &fd->entries[fd->entry_count++];
        snprintf(e->name, sizeof(e->name), "%s", fi.name);
        e->is_dir = is_dir;
    } while (_findnext(h, &fi) == 0);
    _findclose(h);
#else
    DIR *d = opendir(fd->dir);
    if (!d) { snprintf(fd->error, sizeof(fd->error), "Cannot read this folder."); return; }
    struct dirent *de;
    while ((de = readdir(d)) != NULL) {
        if (strcmp(de->d_name, ".") == 0) continue;
        char full[1200];
        snprintf(full, sizeof(full), "%s/%s", fd->dir, de->d_name);
        struct stat st;
        if (stat(full, &st) != 0) continue;
        bool is_dir = (st.st_mode & S_IFDIR) != 0;
        if (!is_dir && !has_ext(de->d_name, fd->ext)) continue;
        if (fd->entry_count >= FILE_DIALOG_MAX_ENTRIES) break;
        FileDialogEntry *e = &fd->entries[fd->entry_count++];
        snprintf(e->name, sizeof(e->name), "%s", de->d_name);
        e->is_dir = is_dir;
    }
    closedir(d);
#endif

    qsort(fd->entries, (size_t)fd->entry_count, sizeof(FileDialogEntry), entry_cmp);
    fd->need_rescan = false;
}

static void enter_dir(FileDialogState *fd, const char *sub)
{
    char next[1024];
    if (strcmp(sub, "..") == 0) {
        char *slash = strrchr(fd->dir, PATH_SEP);
        if (slash && slash != fd->dir) *slash = '\0';
        else if (slash == fd->dir) fd->dir[1] = '\0';   /* keep the root separator */
        snprintf(next, sizeof(next), "%s", fd->dir);
    } else {
        snprintf(next, sizeof(next), "%s%c%s", fd->dir, PATH_SEP, sub);
    }
    snprintf(fd->dir, sizeof(fd->dir), "%s", next);
    fd->replace_name[0] = '\0';
    fd->need_rescan = true;
}

/* ------------------------------------------------------------------ API */

void file_dialog_open(FileDialogState *fd, FileDialogMode mode, const char *title,
                      const char *start_dir, const char *default_name, const char *ext)
{
    memset(fd, 0, sizeof(*fd));
    fd->open = true;
    fd->just_opened = true;
    fd->mode = mode;
    snprintf(fd->title, sizeof(fd->title), "%s", title);
    snprintf(fd->dir, sizeof(fd->dir), "%s", start_dir ? start_dir : ".");
    snprintf(fd->ext, sizeof(fd->ext), "%s", ext ? ext : "");
    snprintf(fd->filename, sizeof(fd->filename), "%s", default_name ? default_name : "");
    fd->need_rescan = true;
}

bool file_dialog_draw(FileDialogState *fd, char *out_path, size_t out_size)
{
    if (!fd->open) return false;

    if (fd->just_opened) {
        igOpenPopup_Str(fd->title, 0);
        fd->just_opened = false;
    }
    if (fd->need_rescan) rescan(fd);

    bool confirmed = false;
    igSetNextWindowSize(iv2(560.0f, 420.0f), ImGuiCond_FirstUseEver);
    if (igBeginPopupModal(fd->title, &fd->open, 0)) {
        igTextDisabled("%s", fd->dir);
        igSeparator();

        if (igBeginChild_Str("##fd_list", iv2(0.0f, -92.0f), ImGuiChildFlags_Borders, 0)) {
            if (igSelectable_Bool("..", false, ImGuiSelectableFlags_None, IV2_ZERO))
                enter_dir(fd, "..");

            for (int i = 0; i < fd->entry_count; i++) {
                FileDialogEntry *e = &fd->entries[i];
                char label[FILE_DIALOG_NAME_LEN + 4];
                snprintf(label, sizeof(label), "%s%s", e->is_dir ? ICON_FA_FOLDER "  " : ICON_FA_FILE "  ", e->name);
                bool selected = !e->is_dir && strcmp(fd->filename, e->name) == 0;
                if (igSelectable_Bool(label, selected, ImGuiSelectableFlags_AllowDoubleClick, IV2_ZERO)) {
                    if (e->is_dir) {
                        if (igIsMouseDoubleClicked_Nil(ImGuiMouseButton_Left)) enter_dir(fd, e->name);
                    } else {
                        snprintf(fd->filename, sizeof(fd->filename), "%s", e->name);
                        if (igIsMouseDoubleClicked_Nil(ImGuiMouseButton_Left)) confirmed = true;
                    }
                }
            }
            if (fd->error[0]) igTextColored(ivrgb(0xE06C75), "%s", fd->error);
        }
        igEndChild();

        bool save_mode = (fd->mode == FILE_DIALOG_SAVE);
        igSetNextItemWidth(-1.0f);
        igInputText(save_mode ? "##fd_name" : "##fd_name_ro", fd->filename, sizeof(fd->filename),
                   save_mode ? 0 : ImGuiInputTextFlags_ReadOnly, NULL, NULL);

        bool have_name = fd->filename[0] != '\0';
        /* Asking about one name is not permission to replace another. */
        bool asking = fd->replace_name[0] != '\0';
        if (asking && strcmp(fd->replace_name, fd->filename) != 0) {
            fd->replace_name[0] = '\0';
            asking = false;
        }
        if (asking) igTextColored(ivrgb(0xE5C07B), "%s", "That file already exists. Replace it?");

        const char *confirm_label = asking ? "Replace" : save_mode ? "Save" : "Open";
        if (!have_name) igBeginDisabled(true);
        bool replace = false;
        if (igButton(confirm_label, IV2_ZERO)) { confirmed = true; replace = asking; }
        if (!have_name) igEndDisabled();
        igSameLine(0.0f, 8.0f);
        if (igButton("Cancel", IV2_ZERO)) { fd->open = false; igCloseCurrentPopup(); }

        if (confirmed) {
            char name[FILE_DIALOG_NAME_LEN];
            snprintf(name, sizeof(name), "%s", fd->filename);
            if (save_mode && fd->ext[0] && !has_ext(name, fd->ext))
                snprintf(name, sizeof(name), "%s%s", fd->filename, fd->ext);

            snprintf(out_path, out_size, "%s%c%s", fd->dir, PATH_SEP, name);

            if (!save_mode) {
                /* Confirming without ever selecting a real file (a typed
                 * name, or a stale one from before navigating) should not
                 * hand the caller a path that does not exist. */
                FILE *f = fopen(out_path, "rb");
                if (!f) { confirmed = false; snprintf(fd->error, sizeof(fd->error), "No such file."); }
                else    fclose(f);
            } else if (!asking || !replace) {
                FILE *f = fopen(out_path, "rb");
                if (f) {
                    fclose(f);
                    snprintf(fd->replace_name, sizeof(fd->replace_name), "%s", fd->filename);
                    confirmed = false;
                }
            }
        }

        if (confirmed) { fd->open = false; igCloseCurrentPopup(); }
        igEndPopup();
    }

    return confirmed;
}
