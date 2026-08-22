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

#endif
