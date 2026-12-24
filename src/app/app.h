/* app.h -- the one struct every subsystem is handed.
 *
 * Rendering and UI read it; the simulation core deliberately does not -- it
 * only ever sees Scene and its own state, so it can run without a window. */
#ifndef ENGINR_APP_H
#define ENGINR_APP_H

#include "enginr.h"
#include "raylib.h"
#include "app/settings.h"
#include "app/undo.h"
#include "scene/scene.h"
#include "scene/viewcam.h"
#include "scene/gizmo.h"
#include "render/render.h"
#include "sim/engine.h"
#include "sim/cycle.h"
#include "sim/perf.h"
#include "sim/solve.h"
#include "sim/fitment.h"
#include "sim/drive.h"
#include "sim/atmosphere.h"
#include "sim/thermal.h"
#include "sim/balance.h"
#include "sim/validity.h"
#include "sim/dyno.h"
#include "sim/loads.h"
#include "audio/exhaust.h"
#include "ui/file_dialog.h"

/* How close two mount points have to be, in scene units, before they lock
 * together. Roughly 2.5 cm, which is a comfortable grab at working zoom. */
#define SNAP_RADIUS 2.5f

/* A rolling minute of block temperature, sampled a few times a second. */
#define THERMAL_HISTORY_LEN 240

typedef enum SimState {
    SIM_STOPPED = 0,
    SIM_RUNNING,
    SIM_PAUSED
} SimState;

/* What a confirmed FileDialogState result should actually do -- one dialog
 * instance is reused for every Open/Save/Export flow rather than one per
 * action, so this is how ui.c's confirm handler knows which. */
typedef enum PendingFileAction {
    FILE_ACTION_NONE = 0,
    FILE_ACTION_OPEN_PROJECT,
    FILE_ACTION_SAVE_PROJECT,
    FILE_ACTION_EXPORT_SCAD,
    FILE_ACTION_EXPORT_STL,
    FILE_ACTION_EXPORT_CSV
} PendingFileAction;

/* Things that throw the current project away, and so have to check for
 * unsaved work first. */
typedef enum DiscardAction {
    DISCARD_NONE = 0,
    DISCARD_NEW,
    DISCARD_PRESET,
    DISCARD_OPEN,
    DISCARD_QUIT
} DiscardAction;

/* How many numbers app.c's operating_point() boils the settings down to. */
#define OPERATING_POINT_LEN 14

/* Where the engine's speed comes from. */
typedef enum SpeedMode {
    SPEED_HELD = 0,     /* a test bench holds it at whatever rpm you pick, at full throttle */
    SPEED_FREE          /* throttle, load and inertia decide */
} SpeedMode;

typedef enum EngineRun {
    ENGINE_OFF = 0,
    ENGINE_CRANKING,
    ENGINE_ALIVE
} EngineRun;

typedef struct AppState {
    AppSettings settings;

    Scene     scene;
    UndoStack undo;
    Gizmo     gizmo;
    ViewCam   cam;
    ViewMode  view_mode;
    Renderer  renderer;

    /* Simulation transport ------------------------------------------- */
    SimState sim_state;
    bool     step_request;
    double   sim_time;
    double   crank_angle;      /* degrees, 0 .. 720 over a four-stroke cycle */
    float    rpm;              /* an input when held, a result when running free */
    float    step_degrees;     /* how far one Step advances the crank */
    double   swept_deg;        /* how far the crank turned this frame */
    EngineModel engine;

    /* Driving it, when speed_mode is SPEED_FREE ------------------------- */
    SpeedMode   speed_mode;
    EngineRun   run;
    bool        ignition_on;
    double      crank_time;       /* how long the starter has been at it, s */
    float       throttle;         /* 0 .. 1, where the slider is            */
    bool        rev_held;         /* the rev key: foot flat down            */
    double      pedal;            /* what the engine sees; feet are not instant */
    float       load_nm;
    float       idle_rpm;
    bool        limiter_on;
    float       limiter_rpm;
    DriveState  drive;
    IdleControl idle;
    double      inertia_kgm2;
    double      clutch_nm;        /* what the clutch can hold, 0 = none fitted */
    double      valve_damage;     /* 0 .. 1, builds up while the valves float  */
    bool        valve_dropped;

    /* Combustion + operating point --------------------------------------
     * `fitment` says which cylinders have everything they need. One firing
     * cylinder is solved and stands for all of them, likewise one dead one
     * if there are any; app_cylinder_cycle() picks the right trace for a
     * given cylinder and `cycle` is the one worth showing.
     * `combustion_ready` is false while there is nothing to solve
     * (no crank, or no complete cylinder), so the UI can say why instead
     * of showing stale numbers. */
    int    fuel_index;
    IgnitionMode ignition_mode;
    float  lambda;                  /* 1 = chemically correct mixture      */
    float  spark_advance_deg;       /* before firing TDC (or injection, for CI) */
    AtmosphereState  atmo;          /* full weather model arrives in M5; the
                                      * combustion cycle already needs real
                                      * intake conditions, so it consumes
                                      * this from day one instead of a fudge
                                      * factor. */
    AtmosphereResult atmo_now;

    Fitment        fitment;
    EngineSolution solution;
    EngineSpec     live;          /* fitment.spec at the current throttle and ignition */
    SolveCache     solve_cache;

    CycleInputs  cycle_in;
    CycleResult  cycle;
    PerfResult   perf;
    bool         combustion_ready;

    /* Recomputed alongside the cycle each frame: a glowing burst per firing
     * cylinder, positioned at its piston and sized by how far into its own
     * burn it currently is. */
    CombustionFlash flashes[ENGINE_MAX_CYL];
    int             flash_count;

    /* Environment ---------------------------------------------------------
     * Weather feeds the thermal model, which feeds combustion (chamber wall
     * temperature) and friction (oil viscosity) right back -- this is the
     * loop that makes "drop the temperature 30 degrees" or "turn on rain"
     * actually change what the engine does, not just redraw a sky box. */
    WeatherState  weather;
    double        block_temp_c;      /* persists across frames, real time  */
    ThermalResult thermal_now;
    double        friction_multiplier;

    /* Water ingestion: grows while an exposed, unconnected intake opening
     * faces up into falling rain, and latches a stall once it tops out --
     * a real, if simple, failure state rather than only a warning. */
    double water_ingested;           /* 0 (dry) .. 1 (hydrolocked)          */
    bool   hydrolocked;

    /* Latched once the block passes THERMAL_SEIZE_C. */
    bool   seized;

    /* Analysis, recomputed alongside combustion every frame. */
    BalanceResult   balance;
    ValidityReport  validity;

    /* Per-cylinder instantaneous rod stress fraction (0 = unloaded, 1.0 =
     * right at the material's yield), evaluated at the crank angle each
     * cylinder is actually at right now -- what the stress overlay colours
     * parts by, and what the failure check watches. */
    double rod_stress_fraction[ENGINE_MAX_CYL];

    /* Per scene-part-index overlay values, recomputed every frame: a
     * temperature estimate for every part (the heat map) and a stress
     * fraction for whichever parts are a rod, piston or crankshaft right
     * now (the stress overlay). Indexed the same as Scene.parts[]. */
    float part_temp_c[SCENE_MAX_PARTS];
    float part_stress[SCENE_MAX_PARTS];

    /* Dyno: a sweep is a deliberate user action (Simulate > Dyno Sweep),
     * not something recomputed every frame, since it takes noticeably
     * longer than one frame's budget and represents a specific rpm range
     * the user chose, not "whatever rpm the crank is at right now". */
    DynoResult dyno;
    bool       dyno_ready;
    bool       dyno_focus_once;   /* jump the Simulation Output panel to the Dyno tab once */
    float      dyno_rpm_min, dyno_rpm_max;

    /* Overlays and viewport presentation ---------------------------------- */
    OverlayMode overlay_mode;
    bool   cutaway_enabled;
    float  cutaway_position;     /* 0..1 along the crank axis                */
    float  explode_factor;       /* 0 = assembled, 1 = fully blown apart     */

    /* Failure simulation: once a rod's stress fraction crosses 1.0, that
     * rod and its piston are unlinked from the crank and given a simple
     * ballistic flight (initial velocity from the crank's own motion at
     * the instant of failure, then gravity) rather than continuing to
     * follow the joint that no longer physically exists. */
    bool     failed;
    int      fail_cylinder;
    unsigned fail_rod_uid;      /* a uid, because indices move when parts are deleted */
    double   fail_sim_time;
    Vector3  fail_rod_vel;
    Vector3  fail_rod_angvel;
    PartLink fail_saved_link;   /* the rod's joint, snapshotted so a reset can restore it exactly */
    Vector3  fail_saved_rot;

    ExhaustSynth exhaust;

    /* So the Environment panel can show the curve actually bending when the
     * weather changes rather than just a single instantaneous number. */
    float  thermal_history[THERMAL_HISTORY_LEN];
    int    thermal_history_count;
    int    thermal_history_pos;
    double thermal_history_accum;

    /* Viewport (central dock node) in window pixels ------------------- */
    Rectangle viewport;
    bool      viewport_hovered;

    /* Pulling a part back off what it is bolted to --------------------
     * A joint has to let go before a part can be moved, but it must not
     * let go the instant the part is nudged, and -- the part that matters
     * -- it must not re-grab the very mount the drag is trying to leave,
     * or the part looks welded in place no matter how far it is dragged.
     * So a drag on a jointed part behaves like a magnet: the part comes
     * free and follows the pointer, its old mount stays off the table
     * until the part has been pulled clear of it, and letting go short of
     * that snaps it back where it was.
     *
     * Joints *inside* the selection are left alone, so parts dragged
     * together stay assembled -- shift-click a piston and its rod and the
     * pair comes off the crank as one piece. Only joints that cross out
     * of the selection have to let go. */
    bool     drag_link_active;
    Vector3  drag_link_start_pos;   /* selection centre when the drag began   */
    bool     drag_broke_free;
    bool     drag_snapped;          /* the last drag frame ended on a mount   */
    Vector3  drag_snap_offset;      /* how far that snap moved the part       */
    PartLink drag_link_saved[SCENE_MAX_PARTS];  /* per part; parent_uid 0 = not ours */

    /* Dragging a part out of the library ------------------------------ */
    int          drag_def;      /* catalogue index, -1 when idle */
    PartInstance ghost;
    bool         ghost_active;
    SnapResult   snap;
    bool         snap_valid;

    /* UI ------------------------------------------------------------- */
    bool rebuild_layout;
    bool show_about;
    bool should_quit;

    /* What the user asked for while there was unsaved work, held until they
     * have answered the prompt (and finished the Save As, if it needs one). */
    DiscardAction discard_action;
    int           discard_preset;
    bool          show_discard_modal;
    double        saved_point[OPERATING_POINT_LEN];
    char status_msg[256];
    double status_msg_time;

    /* Save/Open/Export, all via the in-app file dialog (one shared
     * instance -- see PendingFileAction) -- and the small "generate a
     * case" modal, which just needs a clearance number before it can
     * call case_gen_compute()/case_gen_apply(). */
    FileDialogState   file_dialog;
    PendingFileAction file_dialog_action;
    bool              show_case_gen_modal;
    float             case_gen_clearance_mm;

    /* A status_msg is a five-second toast in the status bar -- fine for
     * "Wrote foo.csv", useless for OpenSCAD's own (possibly multi-line)
     * complaint about why it could not render an STL. That gets a modal
     * that stays up until the user closes it. */
    bool show_error_modal;
    char error_title[64];
    char error_message[1024];

    /* Checked once at startup (it is a subprocess lookup -- not something
     * to repeat every frame the File menu happens to be open). */
    bool openscad_available;
} AppState;

void app_init(AppState *app);
void app_shutdown(AppState *app);
void app_frame(AppState *app);

/* Why the engine cannot turn right now (broken rod or valve, water, seized), or NULL
 * when nothing is stopping it. Resetting the simulation clears them all. */
const char *app_blocked_reason(const AppState *app);

/* Turns the key. Starting also sets the simulation running. */
void app_engine_start(AppState *app);
void app_engine_stop(AppState *app);
void app_engine_at_rest(AppState *app);     /* off and still, for a new or reset engine */
void app_set_speed_mode(AppState *app, SpeedMode mode);

/* Moves the simulation on by dt seconds: crank, combustion, heat, loads.
 * Everything app_frame() does apart from input, sound and drawing. */
void app_tick(AppState *app, double dt);

/* Transport actions, shared by the toolbar, the menu and the shortcuts. */
void app_sim_run(AppState *app);
void app_sim_pause(AppState *app);
void app_sim_step(AppState *app);
void app_sim_reset(AppState *app);

/* New, preset, open and quit all go through here: it acts straight away when
 * nothing would be lost, and otherwise asks first. */
void app_request_discard(AppState *app, DiscardAction action, int preset_index);
void app_discard_save(AppState *app);        /* prompt: Save            */
void app_discard_proceed(AppState *app);     /* prompt: Don't Save      */
void app_discard_cancel(AppState *app);      /* prompt: Cancel          */
bool app_has_unsaved_work(const AppState *app);
void app_mark_saved(AppState *app);

/* Editing, all of which register with undo. */
void app_new_project(AppState *app);
void app_load_preset(AppState *app, int preset_index);
void app_place_part(AppState *app, int def_index, Vector3 pos);
void app_delete_selection(AppState *app);
void app_duplicate_selection(AppState *app);
void app_undo(AppState *app);
void app_redo(AppState *app);
void app_commit(AppState *app, const char *label);

/* Solves the thermodynamic cycle for the current assembly, fuel and
 * operating point. Cheap enough to call once a frame. */
void app_update_combustion(AppState *app);

/* The pressure trace cylinder `c` is following, indexed by degrees after its
 * own firing top dead centre. */
const CycleResult *app_cylinder_cycle(const AppState *app, int c);

/* Positions and sizes this frame's combustion flashes from the cycle
 * result and where the pistons actually are right now. Call after
 * app_update_combustion() and engine_apply_pose(). */
void app_update_flashes(AppState *app);

/* Advances the block temperature by one real-time step from the heat the
 * cycle and friction models just computed, folds in the weather, and
 * checks for water ingestion. Call once a frame, after app_update_combustion
 * so this frame's heat input is available, and before the next frame reuses
 * block_temp_c as the cycle's wall temperature. */
void app_update_thermal(AppState *app, float dt_s);

/* Balance analysis and the validity checklist, both cheap to recompute
 * every frame -- pure lookups and small sums over the already-built
 * EngineModel. */
void app_update_analysis(AppState *app);

/* Per-cylinder instantaneous rod stress at the crank angle each cylinder is
 * actually at right now, and the failure check that watches it. Call after
 * engine_apply_pose() and app_update_combustion() so this frame's pressure
 * trace and poses are current. */
void app_update_loads(AppState *app);

/* Per-part temperature estimate for the heat map overlay, over every part
 * currently in the scene. Cheap: category and id lookups over numbers
 * already computed elsewhere. */
void app_update_overlay_colors(AppState *app);

/* Runs a dyno sweep at the current fuel/ignition/lambda/atmosphere
 * settings across [rpm_min, rpm_max] and stores it in app->dyno. A
 * deliberate action (menu item / button), not part of the per-frame loop. */
void app_run_dyno_sweep(AppState *app, float rpm_min, float rpm_max);

/* Advances a failed rod's free-flight one step (velocity, then gravity,
 * then a fixed tumble) and pulls its still-linked piston along with it.
 * A no-op when nothing has failed. */
void app_advance_failure(AppState *app, float dt_s);

/* Clears a triggered failure and puts the flown-off rod and piston back on
 * their joints -- part of a full simulation reset. */
void app_clear_failure(AppState *app);

void app_set_view_mode(AppState *app, ViewMode mode);
void app_frame_selection(AppState *app);
void app_status(AppState *app, const char *fmt, ...);

/* A modal error dialog that stays up until the user closes it -- for a
 * failure with real detail worth reading (OpenSCAD's own stderr output),
 * as opposed to app_status()'s five-second status-bar toast. */
void app_show_error(AppState *app, const char *title, const char *fmt, ...);

/* Mouse ray through the viewport, in world space. */
Ray  app_viewport_ray(const AppState *app, Vector2 mouse);

/* How far a jointed part has to be dragged before its old mount lets go.
 * Comfortably outside SNAP_RADIUS, so once it is free the mount it came
 * off cannot immediately grab it again. */
#define DETACH_BREAKAWAY (SNAP_RADIUS * 1.6f)

typedef enum DragPhase {
    DRAG_BEGIN = 0,   /* the frame the pointer went down on the handles */
    DRAG_MOVE,
    DRAG_END          /* the frame it was released                      */
} DragPhase;

/* Runs the magnet rules above over the current selection while a translate
 * drag is in progress. Split out of the viewport input handling so it can
 * be driven straight from the self test, with positions set by hand
 * instead of by a mouse. */
void app_drag_joint_update(AppState *app, DragPhase phase);

/* ------------------------------------------- projects, export, case gen --
 * The *_dialog functions just arm app->file_dialog (ui.c draws it and
 * calls app_handle_file_dialog_result() once the user actually confirms a
 * path) -- these are safe to call from a keyboard shortcut as well as a
 * menu item, since they touch no ImGui state themselves. */
void app_open_project_dialog(AppState *app);
void app_save_project(AppState *app);            /* quick-save if a path is already known, else Save As */
void app_save_project_as_dialog(AppState *app);
void app_export_scad_dialog(AppState *app);
void app_export_stl_dialog(AppState *app);
void app_export_csv_dialog(AppState *app);

/* Called once file_dialog_draw() reports the user actually confirmed a
 * path, to perform whichever action was armed. */
void app_handle_file_dialog_result(AppState *app, const char *path);

/* Sizes and adds/refits an "engine_case" part from the current assembly's
 * swept envelope (case_gen.h). A no-op with a status message when there is
 * no crank to wrap. */
void app_generate_case(AppState *app, float clearance_mm);

#endif
