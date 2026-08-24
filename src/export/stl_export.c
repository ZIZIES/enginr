#include "export/stl_export.h"
#include "export/scad_gen.h"

#include <stdio.h>
#include <string.h>

#if defined(_WIN32)
#  define POPEN(cmd)  _popen((cmd), "r")
#  define PCLOSE(p)   _pclose(p)
#else
#  define POPEN(cmd)  popen((cmd), "r")
#  define PCLOSE(p)   pclose(p)
#endif

/* Wraps `in` in single quotes for /bin/sh, escaping any embedded quote --
 * the standard POSIX trick (close the quote, escape one literal quote,
 * reopen it), so a path is passed through exactly rather than re-parsed. */
static void shell_quote(const char *in, char *out, size_t out_size)
{
    size_t o = 0;
    if (o + 1 < out_size) out[o++] = '\'';
    for (const char *c = in; *c && o + 5 < out_size; c++) {
        if (*c == '\'') {
            const char *rep = "'\\''";
            for (const char *r = rep; *r; r++) out[o++] = *r;
        } else {
            out[o++] = *c;
        }
    }
    if (o + 1 < out_size) out[o++] = '\'';
    out[o < out_size ? o : out_size - 1] = '\0';
}

static bool try_path(const char *path, char *out, size_t out_size)
{
    FILE *f = fopen(path, "rb");
    if (!f) return false;
    fclose(f);
    snprintf(out, out_size, "%s", path);
    return true;
}

static bool find_openscad(char *out, size_t out_size)
{
#if defined(_WIN32)
    FILE *p = POPEN("where openscad 2>NUL");
#else
    FILE *p = POPEN("command -v openscad 2>/dev/null");
#endif
    if (p) {
        bool found = false;
        if (fgets(out, (int)out_size, p)) {
            size_t l = strlen(out);
            while (l > 0 && (out[l - 1] == '\n' || out[l - 1] == '\r')) out[--l] = '\0';
            found = (l > 0);
        }
        PCLOSE(p);
        if (found) return true;
    }

    static const char *candidates[] = {
#if defined(__APPLE__)
        "/opt/homebrew/bin/openscad",
        "/usr/local/bin/openscad",
        "/Applications/OpenSCAD.app/Contents/MacOS/OpenSCAD",
#elif defined(_WIN32)
        "C:\\Program Files\\OpenSCAD\\openscad.exe",
        "C:\\Program Files (x86)\\OpenSCAD\\openscad.exe",
#else
        "/usr/bin/openscad",
        "/usr/local/bin/openscad",
#endif
    };
    for (size_t i = 0; i < sizeof(candidates) / sizeof(candidates[0]); i++)
        if (try_path(candidates[i], out, out_size)) return true;

    return false;
}

bool stl_export_available(void)
{
    char buf[1024];
    return find_openscad(buf, sizeof(buf));
}

ExportResult stl_export(const Scene *s, const char *scad_path, const char *stl_path,
                        char *err_msg, size_t err_size)
{
    if (err_msg && err_size) err_msg[0] = '\0';

    if (!scad_generate(s, scad_path)) {
        if (err_msg) snprintf(err_msg, err_size, "Could not write %s.", scad_path);
        return EXPORT_WRITE_FAILED;
    }

    char openscad_bin[1024];
    if (!find_openscad(openscad_bin, sizeof(openscad_bin))) {
        if (err_msg) snprintf(err_msg, err_size,
            "OpenSCAD was not found. Install it (\"brew install --cask openscad\" on "
            "macOS) or make sure it is on your PATH, then try exporting again. The "
            "OpenSCAD source was still written to %s if you want to render it "
            "yourself.", scad_path);
        return EXPORT_NO_OPENSCAD;
    }

    char q_bin[1200], q_scad[1200], q_stl[1200];
    shell_quote(openscad_bin, q_bin, sizeof(q_bin));
    shell_quote(scad_path, q_scad, sizeof(q_scad));
    shell_quote(stl_path, q_stl, sizeof(q_stl));

    char cmd[4096];
    snprintf(cmd, sizeof(cmd), "%s -o %s %s 2>&1", q_bin, q_stl, q_scad);

    FILE *p = POPEN(cmd);
    if (!p) {
        if (err_msg) snprintf(err_msg, err_size, "Could not start OpenSCAD.");
        return EXPORT_OPENSCAD_FAILED;
    }
    char out_buf[2048];
    size_t got = fread(out_buf, 1, sizeof(out_buf) - 1, p);
    out_buf[got] = '\0';
    int rc = PCLOSE(p);

    long stl_size = 0;
    FILE *check = fopen(stl_path, "rb");
    if (check) { fseek(check, 0, SEEK_END); stl_size = ftell(check); fclose(check); }

    if (rc != 0 || stl_size <= 0) {
        if (err_msg)
            snprintf(err_msg, err_size, "OpenSCAD did not produce a model.%s%s",
                    out_buf[0] ? "\n" : "", out_buf);
        return EXPORT_OPENSCAD_FAILED;
    }
    return EXPORT_OK;
}
