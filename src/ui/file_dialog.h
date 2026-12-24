/* file_dialog.h -- an in-app Open/Save file browser.
 *
 * raylib has no native file picker, and adding one would mean a different
 * platform API for macOS, Windows and Linux each -- exactly the kind of
 * platform-specific dependency the project avoids. This is a small ImGui
 * modal that walks the real filesystem instead: still a GUI dialog (the
 * user never types a path by hand unless they want to), just drawn by us
 * so it behaves identically everywhere.
 */
#ifndef ENGINR_FILE_DIALOG_H
#define ENGINR_FILE_DIALOG_H

#include <stdbool.h>
#include <stddef.h>

#define FILE_DIALOG_MAX_ENTRIES 512
#define FILE_DIALOG_NAME_LEN    256

typedef enum FileDialogMode {
    FILE_DIALOG_OPEN = 0,
    FILE_DIALOG_SAVE
} FileDialogMode;

typedef struct FileDialogEntry {
    char name[FILE_DIALOG_NAME_LEN];
    bool is_dir;
} FileDialogEntry;

typedef struct FileDialogState {
    bool           open;
    bool           just_opened;
    FileDialogMode mode;
    char           title[64];
    char           ext[16];              /* including the dot, e.g. ".json" */
    char           dir[1024];
    char           filename[FILE_DIALOG_NAME_LEN];
    char           error[192];
    char           replace_name[FILE_DIALOG_NAME_LEN];  /* being asked about, "" if not */

    FileDialogEntry entries[FILE_DIALOG_MAX_ENTRIES];
    int             entry_count;
    bool            need_rescan;
} FileDialogState;

/* Opens the modal next frame, seeded with a starting directory and (in
 * FILE_DIALOG_SAVE mode) a default filename. `ext` filters which files are
 * listed and is appended to a save name that doesn't already end with it. */
void file_dialog_open(FileDialogState *fd, FileDialogMode mode, const char *title,
                      const char *start_dir, const char *default_name, const char *ext);

/* Draws the modal every frame while it is open. Returns true exactly the
 * frame the user confirms a choice, with the absolute path written to
 * `out_path` (truncated to `out_size`). Closes itself on Cancel. */
bool file_dialog_draw(FileDialogState *fd, char *out_path, size_t out_size);

#endif
