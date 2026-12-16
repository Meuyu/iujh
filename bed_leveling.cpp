#include "Configuration.h"
#include "bed_leveling.h"
#include <math.h>

// The grid limits and inductive-probe offsets are defined in Configuration.h
// from the supplied Wanhao D6 Plus configuration.
#define D6_MESH_X_MIN ((float)D6PLUS_MESH_MIN_X)
#define D6_MESH_X_MAX ((float)D6PLUS_MESH_MAX_X)
#define D6_MESH_Y_MIN ((float)D6PLUS_MESH_MIN_Y)
#define D6_MESH_Y_MAX ((float)D6PLUS_MESH_MAX_Y)

// These are bed coordinates measured by the probe. Printing uses nozzle XY,
// so the compensation map is evaluated at the nozzle's current XY position.
d6_bed_mesh_data_t d6_bed_mesh_data;
volatile uint8_t d6_bed_mesh_progress = 0;
volatile uint8_t d6_bed_mesh_running = 0;
volatile uint8_t d6_bed_mesh_failed = 0;
static bool d6_bed_mesh_runtime_active = false;

void d6_bed_mesh_reset()
{
    d6_bed_mesh_data.magic = D6_BED_MESH_MAGIC;
    d6_bed_mesh_data.grid_size = 3;
    d6_bed_mesh_data.valid = 0;
    d6_bed_mesh_data.enabled = 0;
    d6_bed_mesh_data.x_min = D6_MESH_X_MIN;
    d6_bed_mesh_data.x_max = D6_MESH_X_MAX;
    d6_bed_mesh_data.y_min = D6_MESH_Y_MIN;
    d6_bed_mesh_data.y_max = D6_MESH_Y_MAX;
    for (uint8_t i = 0; i < D6_BED_MESH_MAX_POINTS * D6_BED_MESH_MAX_POINTS; ++i)
        d6_bed_mesh_data.z_values[i] = 0.0f;
    d6_bed_mesh_progress = 0;
    d6_bed_mesh_running = 0;
    d6_bed_mesh_failed = 0;
    d6_bed_mesh_runtime_active = false;
}

void d6_bed_mesh_sanitize()
{
    if (d6_bed_mesh_data.magic != D6_BED_MESH_MAGIC ||
        (d6_bed_mesh_data.grid_size != 3 && d6_bed_mesh_data.grid_size != 5) ||
        d6_bed_mesh_data.valid > 1 || d6_bed_mesh_data.enabled > 1 ||
        d6_bed_mesh_data.x_min >= d6_bed_mesh_data.x_max ||
        d6_bed_mesh_data.y_min >= d6_bed_mesh_data.y_max) {
        d6_bed_mesh_reset();
        return;
    }
    for (uint8_t i = 0; i < D6_BED_MESH_MAX_POINTS * D6_BED_MESH_MAX_POINTS; ++i) {
        const float v = d6_bed_mesh_data.z_values[i];
        if (!(v == v) || v < -10.0f || v > 10.0f) {
            d6_bed_mesh_reset();
            return;
        }
    }
    d6_bed_mesh_runtime_active = false; // Reactivate only after a successful G28.
    d6_bed_mesh_running = 0;
    d6_bed_mesh_progress = 0;
    d6_bed_mesh_failed = 0;
}

void d6_bed_mesh_set_runtime_active(bool active)
{
    d6_bed_mesh_runtime_active = active && d6_bed_mesh_data.valid && d6_bed_mesh_data.enabled;
}

bool d6_bed_mesh_is_active() { return d6_bed_mesh_runtime_active; }
bool d6_bed_mesh_is_valid() { return d6_bed_mesh_data.valid != 0; }
bool d6_bed_mesh_is_enabled() { return d6_bed_mesh_data.enabled != 0; }
void d6_bed_mesh_set_enabled(bool enabled)
{
    d6_bed_mesh_data.enabled = enabled ? 1 : 0;
    // Runtime activation is separately gated by successful Z homing in Marlin_main.
    d6_bed_mesh_runtime_active = false;
}

float d6_bed_mesh_x(uint8_t col)
{
    if (d6_bed_mesh_data.grid_size < 2) return d6_bed_mesh_data.x_min;
    return d6_bed_mesh_data.x_min +
        (d6_bed_mesh_data.x_max - d6_bed_mesh_data.x_min) * col / (d6_bed_mesh_data.grid_size - 1);
}

float d6_bed_mesh_y(uint8_t row)
{
    if (d6_bed_mesh_data.grid_size < 2) return d6_bed_mesh_data.y_min;
    return d6_bed_mesh_data.y_min +
        (d6_bed_mesh_data.y_max - d6_bed_mesh_data.y_min) * row / (d6_bed_mesh_data.grid_size - 1);
}

float d6_bed_mesh_value(uint8_t row, uint8_t col)
{
    if (row >= d6_bed_mesh_data.grid_size || col >= d6_bed_mesh_data.grid_size) return 0.0f;
    return d6_bed_mesh_data.z_values[row * d6_bed_mesh_data.grid_size + col];
}

float d6_bed_mesh_z_correction(float x, float y)
{
    if (!d6_bed_mesh_runtime_active || !d6_bed_mesh_data.valid) return 0.0f;

    // The saved mesh is indexed by the bed point sampled by the probe.
    // During printing the nozzle itself is over the bed point being corrected,
    // so the planner's nozzle XY coordinates are the correct lookup coordinates.
    // Probe offsets are only used to position the sensor during G29.

    const uint8_t n = d6_bed_mesh_data.grid_size;
    if (n != 3 && n != 5) return 0.0f;

    // Clamp outside the probed rectangle to the nearest measured edge.
    if (x < d6_bed_mesh_data.x_min) x = d6_bed_mesh_data.x_min;
    if (x > d6_bed_mesh_data.x_max) x = d6_bed_mesh_data.x_max;
    if (y < d6_bed_mesh_data.y_min) y = d6_bed_mesh_data.y_min;
    if (y > d6_bed_mesh_data.y_max) y = d6_bed_mesh_data.y_max;

    const float gx = (x - d6_bed_mesh_data.x_min) * (n - 1) /
                     (d6_bed_mesh_data.x_max - d6_bed_mesh_data.x_min);
    const float gy = (y - d6_bed_mesh_data.y_min) * (n - 1) /
                     (d6_bed_mesh_data.y_max - d6_bed_mesh_data.y_min);
    uint8_t c0 = (uint8_t)gx;
    uint8_t r0 = (uint8_t)gy;
    if (c0 >= n - 1) c0 = n - 2;
    if (r0 >= n - 1) r0 = n - 2;
    const uint8_t c1 = c0 + 1;
    const uint8_t r1 = r0 + 1;
    const float fx = gx - c0;
    const float fy = gy - r0;

    const float z00 = d6_bed_mesh_value(r0, c0);
    const float z10 = d6_bed_mesh_value(r0, c1);
    const float z01 = d6_bed_mesh_value(r1, c0);
    const float z11 = d6_bed_mesh_value(r1, c1);
    const float z0 = z00 + (z10 - z00) * fx;
    const float z1 = z01 + (z11 - z01) * fx;
    return z0 + (z1 - z0) * fy;
}

void d6_bed_mesh_begin(uint8_t grid_size)
{
    if (grid_size != 3 && grid_size != 5) grid_size = 3;
    d6_bed_mesh_runtime_active = false;
    d6_bed_mesh_data.grid_size = grid_size;
    d6_bed_mesh_data.x_min = D6_MESH_X_MIN;
    d6_bed_mesh_data.x_max = D6_MESH_X_MAX;
    d6_bed_mesh_data.y_min = D6_MESH_Y_MIN;
    d6_bed_mesh_data.y_max = D6_MESH_Y_MAX;
    d6_bed_mesh_data.valid = 0;
    d6_bed_mesh_data.enabled = 0;
    d6_bed_mesh_progress = 0;
    d6_bed_mesh_running = 1;
    d6_bed_mesh_failed = 0;
    for (uint8_t i = 0; i < D6_BED_MESH_MAX_POINTS * D6_BED_MESH_MAX_POINTS; ++i)
        d6_bed_mesh_data.z_values[i] = 0.0f;
}

void d6_bed_mesh_set_point(uint8_t row, uint8_t col, float z)
{
    if (row >= d6_bed_mesh_data.grid_size || col >= d6_bed_mesh_data.grid_size) return;
    d6_bed_mesh_data.z_values[row * d6_bed_mesh_data.grid_size + col] = z;
}

void d6_bed_mesh_complete(float reference_z)
{
    const uint8_t n = d6_bed_mesh_data.grid_size;
    // Normalize every measured point to the independently probed safe-home
    // reference. The safe-home point is not necessarily the mesh center
    // (the usable probe rectangle is offset from the nozzle's travel center),
    // so do not force the center cell to zero.
    for (uint8_t i = 0; i < n * n; ++i)
        d6_bed_mesh_data.z_values[i] -= reference_z;
    d6_bed_mesh_data.valid = 1;
    d6_bed_mesh_data.enabled = 1;
    d6_bed_mesh_runtime_active = true;
    d6_bed_mesh_progress = n * n;
    d6_bed_mesh_running = 0;
    d6_bed_mesh_failed = 0;
}

void d6_bed_mesh_abort()
{
    d6_bed_mesh_data.valid = 0;
    d6_bed_mesh_data.enabled = 0;
    d6_bed_mesh_runtime_active = false;
    d6_bed_mesh_running = 0;
    d6_bed_mesh_failed = 1;
}
