#include "export/csv_export.h"
#include "app/app.h"

#include <stdio.h>
#include <math.h>

bool csv_export_cycle(const AppState *app, const char *path)
{
    if (!app->combustion_ready) return false;

    FILE *f = fopen(path, "wb");
    if (!f) return false;

    const EngineModel *em = &app->engine;
    const CycleResult *cy = &app->cycle;

    fprintf(f, "crank_deg,cyl_pressure_kpa,cyl_temp_k,burn_fraction");
    for (int c = 0; c < em->throw_count; c++)
        fprintf(f, ",cyl%d_piston_mm,cyl%d_piston_ms,cyl%d_piston_accel_g,cyl%d_rod_force_n,cyl%d_torque_nm,cyl%d_rod_stress_frac",
               c + 1, c + 1, c + 1, c + 1, c + 1, c + 1);
    fprintf(f, "\n");

    for (int deg = 0; deg <= 720; deg++) {
        fprintf(f, "%d,%.2f,%.1f,%.4f", deg, cy->p[deg], cy->t[deg], cy->xb[deg]);

        for (int c = 0; c < em->throw_count; c++) {
            const CylinderModel *cm = &em->cyl[c];
            if (cm->rod_index < 0 || cm->piston_index < 0 || cm->rod_index >= app->scene.count) {
                fprintf(f, ",,,,,,");
                continue;
            }

            SliderState st;
            kin_solve(&cm->kin, (double)deg, app->cycle_in.rpm, &st);

            const PartInstance *rod  = &app->scene.parts[cm->rod_index];
            const PartDef *rod_def = part_inst_def(rod);
            double beam_w = part_inst_param_by_key(rod, "beam_w", 22.0f);
            double beam_t = part_inst_param_by_key(rod, "beam_t", 13.0f);
            double cross  = loads_rod_cross_section_mm2(beam_w, beam_t);
            double yield_mpa = material_info(rod_def->material)->yield_mpa;

            /* Same theta this cylinder's own combustion pressure trace is
             * indexed by, so cyl_pressure_kpa above lines up with this
             * cylinder's own crank position rather than cylinder 1's. */
            double theta_c = (double)deg - cm->firing_deg;
            while (theta_c < 0.0)    theta_c += 720.0;
            while (theta_c >= 720.0) theta_c -= 720.0;
            double p_cyl_kpa = app_cylinder_cycle(app, c)->p[(int)(theta_c + 0.5) % 721];

            RodLoadResult rl;
            loads_rod_instant(p_cyl_kpa, app->atmo_now.pressure_kpa, em->bore_mm,
                              cm->recip_mass_kg, st.accel_ms2, st.tilt_deg, cross, yield_mpa, &rl);

            /* Crank effort: the push along the rod times its lever arm
             * about the crank centre, r * sin(theta + beta), where beta is
             * how far the rod leans. force_n is tension positive and
             * tilt_deg is -beta, hence both minus signs. */
            double crank_radius_m = (em->stroke_mm * 0.5) * 0.001;
            double lever_rad = (st.angle_deg - st.tilt_deg) * (ENGINR_PI / 180.0);
            double torque_nm = -rl.force_n * sin(lever_rad) * crank_radius_m;

            fprintf(f, ",%.3f,%.3f,%.3f,%.1f,%.2f,%.4f",
                   st.pos_mm, st.vel_ms, st.accel_g, rl.force_n, torque_nm, rl.stress_fraction);
        }
        fprintf(f, "\n");
    }

    bool ok = !ferror(f);
    return (fclose(f) == 0) && ok;
}
