#ifndef D6_BED_LEVELING_H
#define D6_BED_LEVELING_H

#include <stdint.h>

#define D6_BED_MESH_MAX_POINTS 5
#define D6_BED_MESH_MAGIC 0xD6B9

// Stored in EEPROM together with the normal Marlin settings.
// Coordinates are bed/probe coordinates (not nozzle coordinates).
typedef struct {
    uint16_t magic;
    uint8_t grid_size;
    uint8_t valid;
    uint8_t enabled;
    float x_min;
    float x_max;
    float y_min;
    float y_max;
    float z_values[D6_BED_MESH_MAX_POINTS * D6_BED_MESH_MAX_POINTS];
} d6_bed_mesh_data_t;

extern d6_bed_mesh_data_t d6_bed_mesh_data;
extern volatile uint8_t d6_bed_mesh_progress;
extern volatile uint8_t d6_bed_mesh_running;
extern volatile uint8_t d6_bed_mesh_failed;

void d6_bed_mesh_reset();
void d6_bed_mesh_sanitize();
void d6_bed_mesh_set_runtime_active(bool active);
bool d6_bed_mesh_is_active();
bool d6_bed_mesh_is_valid();
bool d6_bed_mesh_is_enabled();
void d6_bed_mesh_set_enabled(bool enabled);
float d6_bed_mesh_z_correction(float x, float y);
float d6_bed_mesh_value(uint8_t row, uint8_t col);
float d6_bed_mesh_x(uint8_t col);
float d6_bed_mesh_y(uint8_t row);
void d6_bed_mesh_begin(uint8_t grid_size);
void d6_bed_mesh_set_point(uint8_t row, uint8_t col, float z);
void d6_bed_mesh_complete(float reference_z);
void d6_bed_mesh_abort();

#endif
