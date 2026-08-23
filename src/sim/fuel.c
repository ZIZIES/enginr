#include "sim/fuel.h"

#include <math.h>
#include <string.h>

/* Values are the usual published figures for pump-grade fuel. Reid vapour
 * pressure is quoted at 38 C; propane is stored liquid under its own
 * pressure, hence the enormous figure. */
static const FuelInfo FUELS[] = {
    { "gasoline", "Gasoline (95 RON)",
      43.4, 14.7, 280.0, 745.0,  95.0, 13.0,  60.0, 0.40, 350.0,
      "The default compromise: volatile enough to light cold, stubborn enough not to knock." },

    { "jeta", "Jet-A (kerosene)",
      43.0, 14.7, 210.0, 800.0,  20.0, 45.0,   0.7, 0.35, 291.0,
      "A kerosene. Almost no vapour pressure, so a spark has nothing to light; it wants "
      "compression ignition instead, where its cetane number is a real asset." },

    { "diesel", "Diesel",
      42.6, 14.5, 210.0, 832.0,  20.0, 51.0,   0.4, 0.35, 250.0,
      "Made to ignite on compression alone. Under a spark plug it is close to useless." },

    { "ethanol", "Ethanol (E100)",
      26.8,  9.0, 363.0, 789.0, 109.0,  8.0,  16.0, 0.46, 900.0,
      "Only two thirds the energy per kilogram, but it needs far less air per kilogram "
      "and cools the charge hard as it evaporates, so an engine built for it makes more power." },

    { "e85", "E85",
      29.2,  9.8, 355.0, 781.0, 105.0,  9.0,  50.0, 0.44, 760.0,
      "Ethanol blended with enough petrol to start on a cold morning." },

    { "methanol", "Methanol",
      19.9,  6.45, 464.0, 792.0, 109.0,  5.0, 32.0, 0.52, 1100.0,
      "Half the energy of petrol per kilogram and less than half the air needed, so you burn "
      "roughly twice as much of it. Enormous charge cooling and very knock resistant." },

    { "propane", "Propane (LPG)",
      46.4, 15.7, 470.0, 493.0, 112.0,  5.0, 850.0, 0.43, 426.0,
      "Already a gas, so it mixes perfectly and never wets the bores. Very knock resistant, "
      "but the charge is less dense, which costs some volumetric efficiency." },
};

#define FUEL_COUNT ((int)(sizeof(FUELS) / sizeof(FUELS[0])))

static const char *FUEL_NAMES[FUEL_COUNT];
static bool g_names_ready = false;

int fuel_count(void) { return FUEL_COUNT; }

const FuelInfo *fuel_at(int index)
{
    if (index < 0 || index >= FUEL_COUNT) return &FUELS[0];
    return &FUELS[index];
}

int fuel_index(const char *id)
{
    for (int i = 0; i < FUEL_COUNT; i++)
        if (strcmp(FUELS[i].id, id) == 0) return i;
    return -1;
}

const char *const *fuel_names(void)
{
    if (!g_names_ready) {
        for (int i = 0; i < FUEL_COUNT; i++) FUEL_NAMES[i] = FUELS[i].name;
        g_names_ready = true;
    }
    return FUEL_NAMES;
}

double fuel_spark_ignitability(const FuelInfo *f, double charge_temp_k)
{
    /* A spark can only light vapour. Vapour pressure rises steeply with
     * temperature, so warming the charge helps a heavy fuel a great deal --
     * but starting from 0.7 kPa there is a long way to go. */
    double t_c = charge_temp_k - 273.15;
    double boost = pow(2.0, (t_c - 38.0) / 20.0);      /* roughly doubles every 20 C */
    double rvp = f->rvp_kpa * boost;

    /* Map vapour pressure onto a 0..1 scale: about 5 kPa is the point where
     * a warm engine will just about run, 30 kPa and up is comfortable. */
    double v = (log10(rvp + 0.05) + 0.5) / 1.6;
    v = clampd(v, 0.0, 1.0);

    /* A fuel that self-ignites very readily also lights more willingly from
     * a spark once it is in the vapour phase. */
    double ai = clampd((500.0 - f->autoignition_c) / 300.0, 0.0, 1.0);
    return clampd(v * (0.82 + 0.18 * ai), 0.0, 1.0);
}

double fuel_ignition_delay_ms(const FuelInfo *f, double temp_k, double p_bar,
                              double mean_piston_speed)
{
    /* A simple Arrhenius-style ignition delay, anchored to one clear
     * reference point rather than reproduced from an empirical correlation's
     * fitted constants: a well-built diesel at roughly 18:1 compression
     * (about 900 K, 55 bar at the end of the stroke) with 50 cetane fuel
     * ignites in about 0.8 ms. Cetane number is, by its very definition, a
     * measure of how fast a fuel ignites under a standardised compression
     * test, so it scales the delay directly: half the cetane, roughly
     * double the wait. Temperature carries the usual exponential sensitivity
     * chemistry always shows; pressure has a smaller, near-linear effect. */
    double cetane = f->cetane;
    if (cetane < 5.0) cetane = 5.0;

    const double REF_DELAY_MS  = 0.8;
    const double REF_CETANE    = 50.0;
    const double REF_TEMP_K    = 900.0;
    const double REF_PRESS_BAR = 55.0;
    const double EA_OVER_R     = 5000.0;   /* activation temperature, K */

    double p = p_bar;
    if (p < 5.0) p = 5.0;      /* below this there is no sensible compression event to time */

    double delay = REF_DELAY_MS
                 * (REF_CETANE / cetane)
                 * (REF_PRESS_BAR / p)
                 * exp(EA_OVER_R * (1.0 / temp_k - 1.0 / REF_TEMP_K));

    delay *= clampd(1.15 - 0.01 * mean_piston_speed, 0.7, 1.3);

    return clampd(delay, 0.05, 60.0);
}

double fuel_octane_required(double compression_ratio, double intake_temp_k)
{
    /* Calibrated against the usual rules of thumb: about 87 RON at 8:1,
     * 94 at 10:1, 101 at 12:1, and a hot intake makes it worse. */
    double need = 60.0 + 3.4 * compression_ratio + 0.09 * (intake_temp_k - 293.15);
    return clampd(need, 60.0, 140.0);
}
