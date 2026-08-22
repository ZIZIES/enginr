#include "app/paths.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#if defined(_WIN32)
#  include <direct.h>
#  define MKDIR(p) _mkdir(p)
#else
#  include <sys/stat.h>
#  include <sys/types.h>
#  define MKDIR(p) mkdir((p), 0755)
#endif

static char g_dir[1024];
static int  g_dir_ready = 0;

/* Create every missing component of a path. */
static void make_dirs(const char *path)
{
    char tmp[1024];
    size_t len = strlen(path);
    if (len >= sizeof(tmp)) return;
    memcpy(tmp, path, len + 1);
    for (size_t i = 1; i < len; i++) {
        if (tmp[i] == '/' || tmp[i] == '\\') {
            char c = tmp[i];
            tmp[i] = '\0';
            MKDIR(tmp);
            tmp[i] = c;
        }
    }
    MKDIR(tmp);
}

const char *paths_config_dir(void)
{
    if (g_dir_ready) return g_dir;

#if defined(_WIN32)
    const char *base = getenv("APPDATA");
    if (base && *base) snprintf(g_dir, sizeof(g_dir), "%s\\Enginr", base);
    else               snprintf(g_dir, sizeof(g_dir), ".enginr");
#elif defined(__APPLE__)
    const char *home = getenv("HOME");
    if (home && *home) snprintf(g_dir, sizeof(g_dir), "%s/Library/Application Support/Enginr", home);
    else               snprintf(g_dir, sizeof(g_dir), ".enginr");
#else
    const char *xdg = getenv("XDG_CONFIG_HOME");
    const char *home = getenv("HOME");
    if (xdg && *xdg)        snprintf(g_dir, sizeof(g_dir), "%s/Enginr", xdg);
    else if (home && *home) snprintf(g_dir, sizeof(g_dir), "%s/.config/Enginr", home);
    else                    snprintf(g_dir, sizeof(g_dir), ".enginr");
#endif

    make_dirs(g_dir);
    g_dir_ready = 1;
    return g_dir;
}

const char *paths_config_file(const char *filename)
{
    static char bufs[4][1200];
    static int  next = 0;
    char *out = bufs[next];
    next = (next + 1) & 3;
#if defined(_WIN32)
    snprintf(out, sizeof(bufs[0]), "%s\\%s", paths_config_dir(), filename);
#else
    snprintf(out, sizeof(bufs[0]), "%s/%s", paths_config_dir(), filename);
#endif
    return out;
}
