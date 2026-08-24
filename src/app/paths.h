/* paths.h -- where Enginr keeps its own state (never user-edited). */
#ifndef ENGINR_PATHS_H
#define ENGINR_PATHS_H

/* Returns the per-user config directory, creating it if needed.
 * macOS:  ~/Library/Application Support/Enginr
 * Linux:  $XDG_CONFIG_HOME/Enginr  (or ~/.config/Enginr)
 * Win:    %APPDATA%\Enginr
 * The returned pointer is owned by this module and stays valid. */
const char *paths_config_dir(void);

/* Path to a file inside the config dir. Returns a pointer into a small
 * rotating set of static buffers -- fine for immediate use, copy if you
 * need to keep it. */
const char *paths_config_file(const char *filename);

/* Where the Save/Open dialogs start by default, created if needed:
 * macOS:  ~/Documents/Enginr
 * Linux:  ~/Documents/Enginr (or ~/Enginr if there is no Documents)
 * Win:    %USERPROFILE%\Documents\Enginr
 * A real, findable folder rather than the hidden config directory above,
 * since project files are something a user actually wants to see again. */
const char *paths_projects_dir(void);

#endif
