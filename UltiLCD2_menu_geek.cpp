#include <avr/pgmspace.h>
#include <stdio.h>
#include <string.h>

#include "Configuration.h"
#ifdef ENABLE_ULTILCD2
#include "Marlin.h"
#include "UltiLCD2.h"
#include "UltiLCD2_hi_lib.h"
#include "UltiLCD2_menu_geek.h"
#include "UltiLCD2_menu_first_run.h"
#include "UltiLCD2_menu_material.h"
#include "UltiLCD2_menu_maintenance.h"
#include "cardreader.h"
#include "planner.h"
#include "stepper.h"
#include "temperature.h"
#include "ConfigurationStore.h"
#include "bed_leveling.h"

// The menu uses the original UltiLCD2 scroll-menu widgets and graphics.
// This module adds controls without changing the original LCD rendering code.

static void lcd_menu_geek_thermal();
static void lcd_menu_geek_live_temps();
static void lcd_menu_geek_pid_calibration();
static void lcd_menu_geek_bed_pid();
static void lcd_menu_geek_nozzle_pid();
static void lcd_menu_geek_bed_pid_details();
static void lcd_menu_geek_nozzle_pid_details();
static void lcd_menu_geek_buildplate();
static void lcd_menu_geek_axes();
static void lcd_menu_geek_motor_direction_info();
static void lcd_menu_geek_feed_cal_setup();
static void lcd_menu_geek_extruder();
static void lcd_menu_geek_motors();
static void lcd_menu_geek_bed();
static void lcd_menu_geek_eeprom();
static void lcd_menu_geek_sensor_info();
static void lcd_menu_geek_sensor_select();
static void lcd_menu_geek_sensor_confirm();
static void d6_apply_sensor_profile_and_restart();
static void lcd_menu_geek_cooldown_info();
static void lcd_menu_geek_mesh_run();
static void lcd_menu_geek_mesh_result();
static void lcd_menu_geek_feed_calibration();
static void lcd_menu_geek_feed_calibration_result();
static void feed_calibration_cancel();

static float manual_feed_length = 5.0f;
static float feed_cal_command_length = 100.0f;
static float feed_cal_actual_length = 100.0f;
static float feed_cal_temperature = 220.0f;
static bool feed_cal_test_started = false;
static bool feed_cal_test_done = false;
static float feed_cal_old_steps = 0.0f;
static float feed_cal_new_steps = 0.0f;
static float feed_cal_previous_e_position = 0.0f;

static uint8_t mesh_grid_size = 3;
static bool mesh_run_active = false;
static bool mesh_run_complete = false;
static uint16_t nozzle_heater_rated_watts = 0;
static uint16_t bed_heater_rated_watts = 0;
static float nozzle_pid_target = 200.0f;
static float bed_pid_target = 70.0f;
static int manual_hotend_target = 220;
static int manual_bed_target = 65;
static float buildplate_move_step = 10.0f;
static bool buildplate_axis_homed = false;
static bool axes_jog_homed = false;
static bool bmg_menu_return_to_advanced = false;
static uint8_t d6_pending_hotend_sensor_profile = 0;

static char* geek_main_item(uint8_t nr)
{
    if (nr == 0) strcpy_P(card.longFilename, PSTR("< RETURN"));
    else if (nr == 1) strcpy_P(card.longFilename, PSTR("Thermocontrol"));
    else if (nr == 2) strcpy_P(card.longFilename, PSTR("Extruder settings"));
    else if (nr == 3) strcpy_P(card.longFilename, PSTR("Motors XYZE"));
    else if (nr == 4) strcpy_P(card.longFilename, PSTR("Bed calibration"));
    else if (nr == 5) strcpy_P(card.longFilename, PSTR("Auto cooldown"));
    else if (nr == 6) strcpy_P(card.longFilename, PSTR("EEPROM settings"));
    else strcpy_P(card.longFilename, PSTR("???"));
    return card.longFilename;
}

static void geek_main_details(uint8_t nr)
{
    char buffer[20];
    if (nr == 1) {
        int_to_string((int)current_temperature[0], buffer, PSTR("C"));
        lcd_lib_draw_string(5, 53, buffer);
    }
    else if (nr == 2) {
        float_to_string(axis_steps_per_unit[E_AXIS], buffer, PSTR(" steps/mm"));
        lcd_lib_draw_string(5, 53, buffer);
    }
    else if (nr == 5) {
#ifdef D6PLUS_AUTO_COOLDOWN_TIMEOUT
        strcpy_P(buffer, PSTR("90 sec / idle"));
#else
        strcpy_P(buffer, PSTR("Disabled"));
#endif
        lcd_lib_draw_string(5, 53, buffer);
    }
}

void lcd_menu_geek()
{
    lcd_scroll_menu(PSTR("GEEK MODE"), 7, geek_main_item, geek_main_details);
    if (!lcd_lib_button_pressed) return;

    if (IS_SELECTED_SCROLL(0))
        lcd_change_to_menu(lcd_menu_maintenance);
    else if (IS_SELECTED_SCROLL(1))
        lcd_change_to_menu(lcd_menu_geek_thermal, 0);
    else if (IS_SELECTED_SCROLL(2))
        lcd_change_to_menu(lcd_menu_geek_extruder, 0);
    else if (IS_SELECTED_SCROLL(3))
        lcd_change_to_menu(lcd_menu_geek_motors, 0);
    else if (IS_SELECTED_SCROLL(4))
        lcd_change_to_menu(lcd_menu_geek_bed, 0);
    else if (IS_SELECTED_SCROLL(5))
        lcd_change_to_menu(lcd_menu_geek_cooldown_info, 0);
    else if (IS_SELECTED_SCROLL(6))
        lcd_change_to_menu(lcd_menu_geek_eeprom, 0);
}

// --------------------------------------------------------------------------
// Thermal control
// --------------------------------------------------------------------------
static char* geek_thermal_item(uint8_t nr)
{
    if (nr == 0) strcpy_P(card.longFilename, PSTR("< RETURN"));
    else if (nr == 1) strcpy_P(card.longFilename, PSTR("Live temperatures"));
    else if (nr == 2) strcpy_P(card.longFilename, PSTR("PID calibration"));
    else if (nr == 3) strcpy_P(card.longFilename, PSTR("Sensor profile"));
    else if (nr == 4) strcpy_P(card.longFilename, PSTR("Preheat PLA"));
    else if (nr == 5) strcpy_P(card.longFilename, PSTR("Preheat ABS"));
    else if (nr == 6) strcpy_P(card.longFilename, PSTR("Manual nozzle target"));
    else if (nr == 7) strcpy_P(card.longFilename, PSTR("Manual bed target"));
    else if (nr == 8) strcpy_P(card.longFilename, PSTR("Apply manual heating"));
    else if (nr == 9) strcpy_P(card.longFilename, PSTR("Cooldown now"));
    else strcpy_P(card.longFilename, PSTR("???"));
    return card.longFilename;
}

static void geek_thermal_details(uint8_t nr)
{
    char buffer[20];
    if (nr == 1) {
        int_to_string((int)current_temperature[0], buffer, PSTR("C/"));
        int_to_string((int)target_temperature[0], buffer + strlen(buffer), PSTR("C"));
        lcd_lib_draw_string(5, 53, buffer);
    }
    else if (nr == 2)
        lcd_lib_draw_stringP(5, 53, PSTR("Bed / nozzle PID"));
    else if (nr == 6) {
        int_to_string(manual_hotend_target, buffer, PSTR(" C target"));
        lcd_lib_draw_string(5, 53, buffer);
    }
    else if (nr == 7) {
        int_to_string(manual_bed_target, buffer, PSTR(" C target"));
        lcd_lib_draw_string(5, 53, buffer);
    }
}

static void lcd_menu_geek_thermal()
{
    lcd_scroll_menu(PSTR("THERMOCONTROL"), 10, geek_thermal_item, geek_thermal_details);
    if (!lcd_lib_button_pressed) return;

    if (IS_SELECTED_SCROLL(0))
        lcd_change_to_menu(lcd_menu_geek, 0);
    else if (IS_SELECTED_SCROLL(1))
        lcd_change_to_menu(lcd_menu_geek_live_temps, 0);
    else if (IS_SELECTED_SCROLL(2))
        lcd_change_to_menu(lcd_menu_geek_pid_calibration, 0);
    else if (IS_SELECTED_SCROLL(3))
        lcd_change_to_menu(lcd_menu_geek_sensor_select, 0);
    else if (IS_SELECTED_SCROLL(4)) {
        setTargetHotend(PLA_PREHEAT_HOTEND_TEMP, 0);
#if TEMP_SENSOR_BED != 0
        setTargetBed(PLA_PREHEAT_HPB_TEMP);
#endif
        fanSpeed = PLA_PREHEAT_FAN_SPEED;
        lcd_change_to_menu(lcd_menu_geek_thermal, SCROLL_MENU_ITEM_POS(4));
    }
    else if (IS_SELECTED_SCROLL(5)) {
        setTargetHotend(ABS_PREHEAT_HOTEND_TEMP, 0);
#if TEMP_SENSOR_BED != 0
        setTargetBed(ABS_PREHEAT_HPB_TEMP);
#endif
        fanSpeed = ABS_PREHEAT_FAN_SPEED;
        lcd_change_to_menu(lcd_menu_geek_thermal, SCROLL_MENU_ITEM_POS(5));
    }
    else if (IS_SELECTED_SCROLL(6))
        LCD_EDIT_SETTING(manual_hotend_target, "Manual nozzle target", "C", 0, HEATER_0_MAXTEMP - 15);
    else if (IS_SELECTED_SCROLL(7))
        LCD_EDIT_SETTING(manual_bed_target, "Manual bed target", "C", 0, BED_MAXTEMP - 15);
    else if (IS_SELECTED_SCROLL(8)) {
        if (IsStopped() || card.sdprinting || card.pause || printing_state != PRINT_STATE_NORMAL || lcd_user_workflow_active) {
            lcd_change_to_menu(lcd_menu_geek_thermal, SCROLL_MENU_ITEM_POS(8));
        }
        else {
            setTargetHotend(manual_hotend_target, 0);
#if TEMP_SENSOR_BED != 0
            setTargetBed(manual_bed_target);
#endif
            lcd_change_to_menu(lcd_menu_geek_thermal, SCROLL_MENU_ITEM_POS(8));
        }
    }
    else if (IS_SELECTED_SCROLL(9)) {
        doCooldown();
        lcd_change_to_menu(lcd_menu_geek_thermal, SCROLL_MENU_ITEM_POS(9));
    }
}

static char* pid_calibration_item(uint8_t nr)
{
    if (nr == 0) strcpy_P(card.longFilename, PSTR("< RETURN"));
    else if (nr == 1) strcpy_P(card.longFilename, PSTR("Bed PID"));
    else if (nr == 2) strcpy_P(card.longFilename, PSTR("Nozzle PID"));
    else strcpy_P(card.longFilename, PSTR("???"));
    return card.longFilename;
}
static void pid_calibration_details(uint8_t nr) { (void)nr; }
static void lcd_menu_geek_pid_calibration()
{
    lcd_scroll_menu(PSTR("PID CALIBRATION"), 3, pid_calibration_item, pid_calibration_details);
    if (!lcd_lib_button_pressed) return;
    if (IS_SELECTED_SCROLL(0)) lcd_change_to_menu(lcd_menu_geek_thermal, SCROLL_MENU_ITEM_POS(2));
    else if (IS_SELECTED_SCROLL(1)) lcd_change_to_menu(lcd_menu_geek_bed_pid, 0);
    else if (IS_SELECTED_SCROLL(2)) lcd_change_to_menu(lcd_menu_geek_nozzle_pid, 0);
}

static char* heater_pid_item(uint8_t nr)
{
    if (nr == 0) strcpy_P(card.longFilename, PSTR("< RETURN"));
    else if (nr == 1) strcpy_P(card.longFilename, PSTR("Rated heater power"));
    else if (nr == 2) strcpy_P(card.longFilename, PSTR("PID target temp"));
    else if (nr == 3) strcpy_P(card.longFilename, PSTR("Data / status"));
    else if (nr == 4) strcpy_P(card.longFilename, PSTR("Start PID autotune"));
    else strcpy_P(card.longFilename, PSTR("???"));
    return card.longFilename;
}
static void bed_pid_details(uint8_t nr)
{
    char buffer[20];
    if (nr == 1) {
        if (bed_heater_rated_watts == 0) strcpy_P(buffer, PSTR("NOT SET"));
        else int_to_string(bed_heater_rated_watts, buffer, PSTR(" W"));
        lcd_lib_draw_string(5, 53, buffer);
    }
    else if (nr == 2) {
        int_to_string((int)bed_pid_target, buffer, PSTR(" C"));
        lcd_lib_draw_string(5, 53, buffer);
    }
    else if (nr == 4) lcd_lib_draw_stringP(5, 53, PSTR("M303 E-1 / safety on"));
}
static void nozzle_pid_details(uint8_t nr)
{
    char buffer[20];
    if (nr == 1) {
        if (nozzle_heater_rated_watts == 0) strcpy_P(buffer, PSTR("NOT SET"));
        else int_to_string(nozzle_heater_rated_watts, buffer, PSTR(" W"));
        lcd_lib_draw_string(5, 53, buffer);
    }
    else if (nr == 2) {
        int_to_string((int)nozzle_pid_target, buffer, PSTR(" C"));
        lcd_lib_draw_string(5, 53, buffer);
    }
    else if (nr == 4) lcd_lib_draw_stringP(5, 53, PSTR("M303 E0 / safety on"));
}
static void lcd_menu_geek_bed_pid()
{
    lcd_scroll_menu(PSTR("BED PID"), 5, heater_pid_item, bed_pid_details);
    if (!lcd_lib_button_pressed) return;
    if (IS_SELECTED_SCROLL(0)) lcd_change_to_menu(lcd_menu_geek_pid_calibration, SCROLL_MENU_ITEM_POS(1));
    else if (IS_SELECTED_SCROLL(1)) LCD_EDIT_SETTING(bed_heater_rated_watts, "Bed rated power", "W", 0, 500);
    else if (IS_SELECTED_SCROLL(2)) LCD_EDIT_SETTING_FLOAT1(bed_pid_target, "Bed PID target", "C", 30, BED_MAXTEMP - 5);
    else if (IS_SELECTED_SCROLL(3)) lcd_change_to_menu(lcd_menu_geek_bed_pid_details, 0);
    else if (IS_SELECTED_SCROLL(4)) {
        char command[32];
        sprintf_P(command, PSTR("M303 E-1 S%i C5"), (int)bed_pid_target);
        enquecommand(command);
        lcd_change_to_menu(lcd_menu_geek_bed_pid, SCROLL_MENU_ITEM_POS(4));
    }
}
static void lcd_menu_geek_nozzle_pid()
{
    lcd_scroll_menu(PSTR("NOZZLE PID"), 5, heater_pid_item, nozzle_pid_details);
    if (!lcd_lib_button_pressed) return;
    if (IS_SELECTED_SCROLL(0)) lcd_change_to_menu(lcd_menu_geek_pid_calibration, SCROLL_MENU_ITEM_POS(2));
    else if (IS_SELECTED_SCROLL(1)) LCD_EDIT_SETTING(nozzle_heater_rated_watts, "Nozzle rated power", "W", 0, 150);
    else if (IS_SELECTED_SCROLL(2)) LCD_EDIT_SETTING_FLOAT1(nozzle_pid_target, "Nozzle PID target", "C", EXTRUDE_MINTEMP, HEATER_0_MAXTEMP - 15);
    else if (IS_SELECTED_SCROLL(3)) lcd_change_to_menu(lcd_menu_geek_nozzle_pid_details, 0);
    else if (IS_SELECTED_SCROLL(4)) {
        char command[32];
        sprintf_P(command, PSTR("M303 E0 S%i C5"), (int)nozzle_pid_target);
        enquecommand(command);
        lcd_change_to_menu(lcd_menu_geek_nozzle_pid, SCROLL_MENU_ITEM_POS(4));
    }
}
static void lcd_menu_geek_bed_pid_details()
{
    lcd_info_screen(lcd_menu_geek_bed_pid, NULL, PSTR("RETURN"));
    char buffer[20];
    lcd_lib_draw_string_centerP(8, PSTR("BED PID DETAILS"));
    lcd_lib_draw_stringP(4, 20, PSTR("ACTUAL / TARGET"));
    int_to_string((int)current_temperature_bed, buffer, PSTR(" / "));
    int_to_string(target_temperature_bed, buffer + strlen(buffer), PSTR(" C"));
    lcd_lib_draw_string(4, 29, buffer);
    lcd_lib_draw_stringP(4, 38, PSTR("P / I / D"));
    float_to_string(bedKp, buffer, PSTR("/"));
    float_to_string(bedKi, buffer + strlen(buffer), PSTR("/"));
    float_to_string(bedKd, buffer + strlen(buffer), PSTR(""));
    lcd_lib_draw_string(4, 47, buffer);
    lcd_lib_update_screen();
}
static void lcd_menu_geek_nozzle_pid_details()
{
    lcd_info_screen(lcd_menu_geek_nozzle_pid, NULL, PSTR("RETURN"));
    char buffer[20];
    lcd_lib_draw_string_centerP(8, PSTR("NOZZLE PID DETAILS"));
    lcd_lib_draw_stringP(4, 20, PSTR("ACTUAL / TARGET"));
    int_to_string((int)current_temperature[0], buffer, PSTR(" / "));
    int_to_string(target_temperature[0], buffer + strlen(buffer), PSTR(" C"));
    lcd_lib_draw_string(4, 29, buffer);
    lcd_lib_draw_stringP(4, 38, PSTR("P / I / D"));
    float_to_string(Kp, buffer, PSTR("/"));
    float_to_string(Ki, buffer + strlen(buffer), PSTR("/"));
    float_to_string(Kd, buffer + strlen(buffer), PSTR(""));
    lcd_lib_draw_string(4, 47, buffer);
    lcd_lib_update_screen();
}

static void lcd_menu_geek_live_temps()
{
    lcd_info_screen(lcd_menu_geek_thermal, NULL, PSTR("RETURN"));
    lcd_lib_draw_string_centerP(10, PSTR("LIVE TEMPERATURES"));
    char buffer[20];
    strcpy_P(buffer, PSTR("NOZZLE "));
    int_to_string((int)current_temperature[0], buffer + strlen(buffer), PSTR("/"));
    int_to_string((int)target_temperature[0], buffer + strlen(buffer), PSTR("C"));
    lcd_lib_draw_stringP(4, 23, PSTR("NOZZLE"));
    lcd_lib_draw_string(48, 23, buffer + 7);
    strcpy_P(buffer, PSTR("BED "));
    int_to_string((int)current_temperature_bed, buffer + strlen(buffer), PSTR("/"));
    int_to_string((int)target_temperature_bed, buffer + strlen(buffer), PSTR("C"));
    lcd_lib_draw_stringP(4, 35, PSTR("BED"));
    lcd_lib_draw_string(48, 35, buffer + 4);
    lcd_lib_draw_string_centerP(44, PSTR("TARGET / ACTUAL IN C"));
    lcd_lib_update_screen();
}

static void lcd_menu_geek_sensor_info()
{
    lcd_info_screen(lcd_menu_geek_thermal, NULL, PSTR("RETURN"));
    lcd_lib_draw_string_centerP(10, PSTR("ACTIVE HOTEND SENSOR"));
    if (d6_hotend_sensor_profile == 1)
        lcd_lib_draw_string_centerP(22, PSTR("PT100 / INA826"));
    else
        lcd_lib_draw_string_centerP(22, PSTR("NTC 100K B3950"));
    lcd_lib_draw_string_centerP(34, PSTR("BED: NTC 100K"));
    lcd_lib_draw_string_centerP(44, PSTR("SELECT PROFILE TO CHANGE"));
    lcd_lib_update_screen();
}

static char* geek_sensor_item(uint8_t nr)
{
    if (nr == 0) strcpy_P(card.longFilename, PSTR("< RETURN"));
    else if (nr == 1) strcpy_P(card.longFilename, PSTR("NTC 100K B3950"));
    else if (nr == 2) strcpy_P(card.longFilename, PSTR("PT100 / INA826"));
    else strcpy_P(card.longFilename, PSTR("???"));
    return card.longFilename;
}

static void geek_sensor_details(uint8_t nr)
{
    if (nr == 1) lcd_lib_draw_stringP(5, 53, d6_hotend_sensor_profile == 0 ? PSTR("ACTIVE PROFILE") : PSTR("SELECT NTC"));
    else if (nr == 2) lcd_lib_draw_stringP(5, 53, d6_hotend_sensor_profile == 1 ? PSTR("ACTIVE PROFILE") : PSTR("SELECT PT100"));
}

static void lcd_menu_geek_sensor_select()
{
    lcd_scroll_menu(PSTR("HOTEND SENSOR"), 3, geek_sensor_item, geek_sensor_details);
    if (!lcd_lib_button_pressed) return;
    if (IS_SELECTED_SCROLL(0))
        lcd_change_to_menu(lcd_menu_geek_thermal, SCROLL_MENU_ITEM_POS(3));
    else if (IS_SELECTED_SCROLL(1) || IS_SELECTED_SCROLL(2)) {
        // Profile changes are allowed only with heaters and motion idle.
        if (IsStopped() || card.sdprinting || card.pause || target_temperature[0] != 0 ||
            target_temperature_bed != 0 || movesplanned() || is_command_queued() ||
            printing_state != PRINT_STATE_NORMAL || lcd_user_workflow_active) {
            lcd_change_to_menu(lcd_menu_geek_sensor_info);
            return;
        }
        d6_pending_hotend_sensor_profile = IS_SELECTED_SCROLL(1) ? 0 : 1;
        if (d6_pending_hotend_sensor_profile == d6_hotend_sensor_profile) {
            lcd_change_to_menu(lcd_menu_geek_sensor_info);
            return;
        }
        lcd_change_to_menu(lcd_menu_geek_sensor_confirm);
    }
}

static void d6_apply_sensor_profile_and_restart()
{
    disable_all_heaters();
    // Do not change the live ADC interpretation. Commit the new profile and
    // activate it only after the MCU restarts and tp_init() initializes limits.
    d6_hotend_sensor_profile = d6_pending_hotend_sensor_profile;
    Config_StoreSettings();
    cli();
#ifdef __AVR__
    asm volatile("clr r30\n\t" "clr r31\n\t" "ijmp\n\t");
#else
#error Unknown chip architecture
#endif
}

static void lcd_menu_geek_sensor_confirm()
{
    lcd_question_screen(NULL, d6_apply_sensor_profile_and_restart, PSTR("YES"),
                        lcd_menu_geek_sensor_select, NULL, PSTR("NO"));
    lcd_lib_draw_string_centerP(10, PSTR("CONFIRM SENSOR CHANGE"));
    if (d6_pending_hotend_sensor_profile == 1) {
        lcd_lib_draw_string_centerP(21, PSTR("PT100 / INA826"));
        lcd_lib_draw_string_centerP(32, PSTR("CHECK ANALOG CIRCUIT"));
    } else {
        lcd_lib_draw_string_centerP(21, PSTR("NTC 100K B3950"));
        lcd_lib_draw_string_centerP(32, PSTR("CHECK SENSOR IS NTC"));
    }
    lcd_lib_draw_string_centerP(43, PSTR("SAVE + RESTART"));
    lcd_lib_update_screen();
}

// --------------------------------------------------------------------------
// BMG extruder settings and 100 mm feed calibration
// --------------------------------------------------------------------------
static char* geek_extruder_item(uint8_t nr)
{
    if (nr == 0) strcpy_P(card.longFilename, PSTR("< RETURN"));
    else if (nr == 1) strcpy_P(card.longFilename, PSTR("E steps / mm"));
    else if (nr == 2) strcpy_P(card.longFilename, PSTR("Retract length"));
    else if (nr == 3) strcpy_P(card.longFilename, PSTR("Retract speed"));
    else if (nr == 4) strcpy_P(card.longFilename, PSTR("E max speed"));
    else if (nr == 5) strcpy_P(card.longFilename, PSTR("E max accel."));
    else if (nr == 6) strcpy_P(card.longFilename, PSTR("Feed calibration"));
    else if (nr == 7) strcpy_P(card.longFilename, PSTR("Save E settings"));
    else strcpy_P(card.longFilename, PSTR("???"));
    return card.longFilename;
}

static void geek_extruder_details(uint8_t nr)
{
    char buffer[20];
    if (nr == 1) {
        float_to_string(axis_steps_per_unit[E_AXIS], buffer, PSTR(" st/mm"));
        lcd_lib_draw_string(5, 53, buffer);
    }
    else if (nr == 2) {
        float_to_string(retract_length, buffer, PSTR(" mm"));
        lcd_lib_draw_string(5, 53, buffer);
    }
    else if (nr == 3) {
        int_to_string((int)(retract_feedrate / 60.0f), buffer, PSTR(" mm/s"));
        lcd_lib_draw_string(5, 53, buffer);
    }
    else if (nr == 4) {
        int_to_string((int)max_feedrate[E_AXIS], buffer, PSTR(" mm/s"));
        lcd_lib_draw_string(5, 53, buffer);
    }
}

void lcd_menu_geek_extruder_settings()
{
    bmg_menu_return_to_advanced = true;
    lcd_menu_geek_extruder();
}

static void lcd_menu_geek_extruder()
{
    lcd_scroll_menu(PSTR("EXTRUDER SETTINGS"), 8, geek_extruder_item, geek_extruder_details);
    if (!lcd_lib_button_pressed) return;

    if (IS_SELECTED_SCROLL(0)) {
        reset_acceleration_rates();
        plan_set_e_position(current_position[E_AXIS]);
        Config_StoreSettings();
        if (bmg_menu_return_to_advanced) {
            bmg_menu_return_to_advanced = false;
            lcd_change_to_menu(lcd_menu_maintenance_advanced_menu, SCROLL_MENU_ITEM_POS(13 + BED_MENU_OFFSET + EXTRUDERS * 2));
        }
        else {
            lcd_change_to_menu(lcd_menu_geek, 0);
        }
    }
    else if (IS_SELECTED_SCROLL(1))
        LCD_EDIT_SETTING_FLOAT1(axis_steps_per_unit[E_AXIS], "E steps/mm", " steps/mm", 10, 2000);
    else if (IS_SELECTED_SCROLL(2))
        LCD_EDIT_SETTING_FLOAT001(retract_length, "Retract length", "mm", 0, 50);
    else if (IS_SELECTED_SCROLL(3))
        LCD_EDIT_SETTING_SPEED(retract_feedrate, "Retract speed", "mm/sec", 0, max_feedrate[E_AXIS] * 60);
    else if (IS_SELECTED_SCROLL(4))
        LCD_EDIT_SETTING_FLOAT1(max_feedrate[E_AXIS], "E max speed", "mm/sec", 1, 100);
    else if (IS_SELECTED_SCROLL(5))
        LCD_EDIT_SETTING(max_acceleration_units_per_sq_second[E_AXIS], "E max accel", "mm/sec^2", 100, 20000);
    else if (IS_SELECTED_SCROLL(6)) {
        feed_cal_test_started = false;
        feed_cal_test_done = false;
        feed_cal_actual_length = feed_cal_command_length;
        lcd_change_to_menu(lcd_menu_geek_feed_cal_setup, 0);
    }
    else if (IS_SELECTED_SCROLL(7)) {
        reset_acceleration_rates();
        plan_set_e_position(current_position[E_AXIS]);
        Config_StoreSettings();
        lcd_change_to_menu(lcd_menu_geek_extruder, SCROLL_MENU_ITEM_POS(7));
    }
}

static char* feed_cal_setup_item(uint8_t nr)
{
    if (nr == 0) strcpy_P(card.longFilename, PSTR("< RETURN"));
    else if (nr == 1) strcpy_P(card.longFilename, PSTR("Test length"));
    else if (nr == 2) strcpy_P(card.longFilename, PSTR("Test temperature"));
    else if (nr == 3) strcpy_P(card.longFilename, PSTR("Start 100 mm test"));
    else strcpy_P(card.longFilename, PSTR("???"));
    return card.longFilename;
}

static void feed_cal_setup_details(uint8_t nr)
{
    char buffer[20];
    if (nr == 1) {
        float_to_string(feed_cal_command_length, buffer, PSTR(" mm"));
        lcd_lib_draw_string(5, 53, buffer);
    }
    else if (nr == 2) {
        int_to_string((int)feed_cal_temperature, buffer, PSTR(" C"));
        lcd_lib_draw_string(5, 53, buffer);
    }
}

static void lcd_menu_geek_feed_cal_setup()
{
    lcd_scroll_menu(PSTR("BMG FEED CAL"), 4, feed_cal_setup_item, feed_cal_setup_details);
    if (!lcd_lib_button_pressed) return;
    if (IS_SELECTED_SCROLL(0)) {
        lcd_change_to_menu(lcd_menu_geek_extruder, SCROLL_MENU_ITEM_POS(6));
    }
    else if (IS_SELECTED_SCROLL(1)) {
        LCD_EDIT_SETTING_FLOAT1(feed_cal_command_length, "Test length", "mm", 20, 200);
    }
    else if (IS_SELECTED_SCROLL(2)) {
        LCD_EDIT_SETTING_FLOAT1(feed_cal_temperature, "Test temp", "C", EXTRUDE_MINTEMP, HEATER_0_MAXTEMP - 15);
    }
    else if (IS_SELECTED_SCROLL(3)) {
        if (card.sdprinting || card.pause || printing_state != PRINT_STATE_NORMAL || IsStopped() ||
            movesplanned() || is_command_queued()) {
            lcd_change_to_menu(lcd_menu_geek_feed_cal_setup, SCROLL_MENU_ITEM_POS(3));
            return;
        }
        feed_cal_test_started = false;
        feed_cal_test_done = false;
        feed_cal_actual_length = feed_cal_command_length;
        lcd_user_workflow_active = true;
        lcd_change_to_menu(lcd_menu_geek_feed_calibration, 0);
    }
}

static void feed_calibration_cancel()
{
    // Leaving the calibration before the measured extrusion is complete must
    // not leave the nozzle heating in the background.
    setTargetHotend(0, active_extruder);
    lcd_user_workflow_active = false;
    feed_cal_test_started = false;
    feed_cal_test_done = false;
}

static void lcd_menu_geek_feed_calibration()
{
    if (card.sdprinting || card.pause || printing_state != PRINT_STATE_NORMAL || IsStopped()) {
        feed_calibration_cancel();
        lcd_change_to_menu(lcd_menu_geek_extruder, 0);
        return;
    }
    if (!feed_cal_test_started && !feed_cal_test_done) {
        setTargetHotend(feed_cal_temperature, active_extruder);
        lcd_info_screen(lcd_menu_geek_extruder, feed_calibration_cancel, PSTR("BACK"));
        lcd_lib_draw_string_centerP(10, PSTR("BMG FEED CALIBRATION"));
        lcd_lib_draw_string_centerP(22, PSTR("HEATING NOZZLE"));
        char buffer[20];
        int_to_string((int)degHotend(active_extruder), buffer, PSTR("C / "));
        int_to_string((int)degTargetHotend(active_extruder), buffer + strlen(buffer), PSTR("C"));
        lcd_lib_draw_string_center(34, buffer);
        lcd_lib_update_screen();
        if (degHotend(active_extruder) >= feed_cal_temperature - 3 && !movesplanned() && !is_command_queued()) {
            feed_cal_old_steps = axis_steps_per_unit[E_AXIS];
            feed_cal_previous_e_position = current_position[E_AXIS];
            current_position[E_AXIS] = 0.0f;
            plan_set_e_position(0);
            current_position[E_AXIS] = feed_cal_command_length / volume_to_filament_length[active_extruder];
            plan_buffer_line(current_position[X_AXIS], current_position[Y_AXIS], current_position[Z_AXIS],
                             current_position[E_AXIS], 2.0f, active_extruder);
            feed_cal_test_started = true;
        }
        return;
    }

    if (feed_cal_test_started && !feed_cal_test_done) {
        lcd_basic_screen();
        lcd_lib_draw_string_centerP(10, PSTR("FEED TEST RUNNING"));
        lcd_lib_draw_string_centerP(24, PSTR("WAIT FOR EXTRUSION"));
        lcd_lib_draw_string_centerP(53, PSTR("PLEASE WAIT"));
        lcd_lib_update_screen();
        if (!movesplanned() && !is_command_queued()) {
            feed_cal_test_done = true;
            feed_cal_test_started = false;
            // Restore the logical E coordinate after the calibration-only 100 mm move.
            // The physical filament stays advanced; only the printer coordinate is reset.
            current_position[E_AXIS] = feed_cal_previous_e_position;
            plan_set_e_position(current_position[E_AXIS]);
            setTargetHotend(0, active_extruder);
            // Keep the material workflow marked active while the user measures
            // the actual filament length and confirms the calculated E-steps.
            // Idle cooldown becomes eligible only after leaving this result page.
        }
        return;
    }

    if (feed_cal_test_done) {
        // Keep measured length and applying the new E-steps as separate menu
        // actions, so the operator can review the calculated value first.
        lcd_menu_geek_feed_calibration_result();
    }
}

static char* feed_cal_result_item(uint8_t nr)
{
    if (nr == 0) strcpy_P(card.longFilename, PSTR("< RETURN"));
    else if (nr == 1) strcpy_P(card.longFilename, PSTR("Actual fed length"));
    else if (nr == 2) strcpy_P(card.longFilename, PSTR("Apply new E steps"));
    else strcpy_P(card.longFilename, PSTR("???"));
    return card.longFilename;
}
static void feed_cal_result_details(uint8_t nr)
{
    char buffer[20];
    if (nr == 1) {
        float_to_string(feed_cal_actual_length, buffer, PSTR(" mm"));
        lcd_lib_draw_string(5, 53, buffer);
    }
    else if (nr == 2 && feed_cal_actual_length > 0.0f && feed_cal_command_length > 0.0f) {
        feed_cal_new_steps = feed_cal_old_steps * feed_cal_command_length / feed_cal_actual_length;
        float_to_string(feed_cal_new_steps, buffer, PSTR(" steps/mm"));
        lcd_lib_draw_string(5, 53, buffer);
    }
}
static void lcd_menu_geek_feed_calibration_result()
{
    lcd_scroll_menu(PSTR("FEED CAL RESULT"), 3, feed_cal_result_item, feed_cal_result_details);
    if (!lcd_lib_button_pressed) return;
    if (IS_SELECTED_SCROLL(0)) {
        setTargetHotend(0, active_extruder);
        feed_cal_test_done = false;
        lcd_user_workflow_active = false;
        lcd_change_to_menu(lcd_menu_geek_extruder, 0);
    }
    else if (IS_SELECTED_SCROLL(1))
        LCD_EDIT_SETTING_FLOAT1(feed_cal_actual_length, "Actual feed", "mm", 1, 200);
    else if (IS_SELECTED_SCROLL(2)) {
        if (feed_cal_actual_length > 0.0f && feed_cal_command_length > 0.0f) {
            feed_cal_new_steps = feed_cal_old_steps * feed_cal_command_length / feed_cal_actual_length;
        }
        else {
            return;
        }
        if (feed_cal_new_steps >= 10.0f && feed_cal_new_steps <= 2000.0f) {
            axis_steps_per_unit[E_AXIS] = feed_cal_new_steps;
            plan_set_e_position(current_position[E_AXIS]);
            reset_acceleration_rates();
            Config_StoreSettings();
            setTargetHotend(0, active_extruder);
            feed_cal_test_done = false;
            lcd_user_workflow_active = false;
            lcd_change_to_menu(lcd_menu_geek_extruder, SCROLL_MENU_ITEM_POS(1));
        }
    }
}

// --------------------------------------------------------------------------
// XYZE motion, steps, speed and acceleration. XY current is shared on this
// board, therefore the menu deliberately exposes one XY current value.
// --------------------------------------------------------------------------
static char* geek_motor_item(uint8_t nr)
{
    if (nr == 0) strcpy_P(card.longFilename, PSTR("< RETURN"));
    else if (nr >= 1 && nr <= 4) {
        char axis = "XYZE"[nr - 1];
        sprintf_P(card.longFilename, PSTR("%c steps / mm"), axis);
    }
    else if (nr >= 5 && nr <= 8) {
        char axis = "XYZE"[nr - 5];
        sprintf_P(card.longFilename, PSTR("%c max speed"), axis);
    }
    else if (nr >= 9 && nr <= 12) {
        char axis = "XYZE"[nr - 9];
        sprintf_P(card.longFilename, PSTR("%c max accel."), axis);
    }
    else if (nr == 13) strcpy_P(card.longFilename, PSTR("Current XY"));
    else if (nr == 14) strcpy_P(card.longFilename, PSTR("Current Z"));
    else if (nr == 15) strcpy_P(card.longFilename, PSTR("Current E"));
    else if (nr == 16) strcpy_P(card.longFilename, PSTR("Motor directions"));
    else strcpy_P(card.longFilename, PSTR("???"));
    return card.longFilename;
}

static void geek_motor_details(uint8_t nr)
{
    char buffer[20];
    if (nr >= 1 && nr <= 4) {
        float_to_string(axis_steps_per_unit[nr - 1], buffer, PSTR(" st/mm"));
        lcd_lib_draw_string(5, 53, buffer);
    }
    else if (nr >= 5 && nr <= 8) {
        int_to_string((int)max_feedrate[nr - 5], buffer, PSTR(" mm/s"));
        lcd_lib_draw_string(5, 53, buffer);
    }
    else if (nr >= 9 && nr <= 12) {
        int_to_string((int)max_acceleration_units_per_sq_second[nr - 9], buffer, PSTR(" mm/s2"));
        lcd_lib_draw_string(5, 53, buffer);
    }
    else if (nr == 13) {
        int_to_string(motor_current_setting[0], buffer, PSTR(" mA XY"));
        lcd_lib_draw_string(5, 53, buffer);
    }
    else if (nr == 14) {
        int_to_string(motor_current_setting[1], buffer, PSTR(" mA Z"));
        lcd_lib_draw_string(5, 53, buffer);
    }
    else if (nr == 15) {
        int_to_string(motor_current_setting[2], buffer, PSTR(" mA E"));
        lcd_lib_draw_string(5, 53, buffer);
    }
    else if (nr == 16)
        lcd_lib_draw_stringP(5, 53, PSTR("Compile-time only"));
}

static void lcd_menu_geek_motors()
{
    lcd_scroll_menu(PSTR("MOTORS XYZE"), 17, geek_motor_item, geek_motor_details);
    if (!lcd_lib_button_pressed) return;

    if (IS_SELECTED_SCROLL(0)) {
        reset_acceleration_rates();
        plan_set_position(current_position[X_AXIS], current_position[Y_AXIS], current_position[Z_AXIS], current_position[E_AXIS]);
        digipot_current(0, motor_current_setting[0]);
        digipot_current(1, motor_current_setting[1]);
        digipot_current(2, motor_current_setting[2]);
        Config_StoreSettings();
        lcd_change_to_menu(lcd_menu_geek, 0);
    }
    else if (IS_SELECTED_SCROLL(1)) LCD_EDIT_SETTING_FLOAT1(axis_steps_per_unit[X_AXIS], "X steps/mm", " steps/mm", 1, 2000);
    else if (IS_SELECTED_SCROLL(2)) LCD_EDIT_SETTING_FLOAT1(axis_steps_per_unit[Y_AXIS], "Y steps/mm", " steps/mm", 1, 2000);
    else if (IS_SELECTED_SCROLL(3)) LCD_EDIT_SETTING_FLOAT1(axis_steps_per_unit[Z_AXIS], "Z steps/mm", " steps/mm", 1, 2000);
    else if (IS_SELECTED_SCROLL(4)) LCD_EDIT_SETTING_FLOAT1(axis_steps_per_unit[E_AXIS], "E steps/mm", " steps/mm", 1, 2000);
    else if (IS_SELECTED_SCROLL(5)) LCD_EDIT_SETTING_FLOAT1(max_feedrate[X_AXIS], "X max speed", "mm/sec", 1, 500);
    else if (IS_SELECTED_SCROLL(6)) LCD_EDIT_SETTING_FLOAT1(max_feedrate[Y_AXIS], "Y max speed", "mm/sec", 1, 500);
    else if (IS_SELECTED_SCROLL(7)) LCD_EDIT_SETTING_FLOAT1(max_feedrate[Z_AXIS], "Z max speed", "mm/sec", 1, 100);
    else if (IS_SELECTED_SCROLL(8)) LCD_EDIT_SETTING_FLOAT1(max_feedrate[E_AXIS], "E max speed", "mm/sec", 1, 100);
    else if (IS_SELECTED_SCROLL(9)) LCD_EDIT_SETTING(max_acceleration_units_per_sq_second[X_AXIS], "X max accel", "mm/sec^2", 100, 30000);
    else if (IS_SELECTED_SCROLL(10)) LCD_EDIT_SETTING(max_acceleration_units_per_sq_second[Y_AXIS], "Y max accel", "mm/sec^2", 100, 30000);
    else if (IS_SELECTED_SCROLL(11)) LCD_EDIT_SETTING(max_acceleration_units_per_sq_second[Z_AXIS], "Z max accel", "mm/sec^2", 10, 10000);
    else if (IS_SELECTED_SCROLL(12)) LCD_EDIT_SETTING(max_acceleration_units_per_sq_second[E_AXIS], "E max accel", "mm/sec^2", 10, 30000);
    else if (IS_SELECTED_SCROLL(13)) LCD_EDIT_SETTING(motor_current_setting[0], "Current XY", "mA", 400, 1300);
    else if (IS_SELECTED_SCROLL(14)) LCD_EDIT_SETTING(motor_current_setting[1], "Current Z", "mA", 400, 1300);
    else if (IS_SELECTED_SCROLL(15)) LCD_EDIT_SETTING(motor_current_setting[2], "Current E", "mA", 400, 1300);
    else if (IS_SELECTED_SCROLL(16))
        lcd_change_to_menu(lcd_menu_geek_motor_direction_info, 0);
}

static char* buildplate_item(uint8_t nr)
{
    if (nr == 0) strcpy_P(card.longFilename, PSTR("< RETURN"));
    else if (nr == 1) strcpy_P(card.longFilename, PSTR("Move step"));
    else if (nr == 2) strcpy_P(card.longFilename, PSTR("Raise buildplate"));
    else if (nr == 3) strcpy_P(card.longFilename, PSTR("Lower buildplate"));
    else if (nr == 4) strcpy_P(card.longFilename, PSTR("Home XYZ"));
    else strcpy_P(card.longFilename, PSTR("???"));
    return card.longFilename;
}
static void buildplate_details(uint8_t nr)
{
    char buffer[20];
    if (nr == 1) {
        float_to_string(buildplate_move_step, buffer, PSTR(" mm"));
        lcd_lib_draw_string(5, 53, buffer);
    }
    else if (nr == 2 || nr == 3) {
        float_to_string(current_position[Z_AXIS], buffer, PSTR(" Z"));
        lcd_lib_draw_string(5, 53, buffer);
    }
}
static void lcd_menu_geek_buildplate()
{
    lcd_scroll_menu(PSTR("BUILDPLATE / Z"), 5, buildplate_item, buildplate_details);
    if (!lcd_lib_button_pressed) return;
    if (IS_SELECTED_SCROLL(0))
        lcd_change_to_menu(lcd_menu_maintenance_advanced_menu, SCROLL_MENU_ITEM_POS(12 + BED_MENU_OFFSET + EXTRUDERS * 2));
    else if (IS_SELECTED_SCROLL(1)) LCD_EDIT_SETTING_FLOAT001(buildplate_move_step, "Move step", "mm", 0.1f, 25.0f);
    else if (IS_SELECTED_SCROLL(2) || IS_SELECTED_SCROLL(3)) {
        if (card.sdprinting || printing_state != PRINT_STATE_NORMAL || IsStopped() || movesplanned() || is_command_queued()) {
            lcd_change_to_menu(lcd_menu_geek_buildplate, SCROLL_MENU_ITEM_POS(IS_SELECTED_SCROLL(2) ? 2 : 3));
        }
        else {
            if (!buildplate_axis_homed) {
                // This firmware deliberately requires XY homing before safe
                // inductive Z homing. Establish all three axes before parking.
                enquecommand_P(PSTR("G28 X Y Z"));
                enquecommand_P(PSTR("G1 F300 Z40"));
                buildplate_axis_homed = true;
            }
            enquecommand_P(PSTR("G91"));
            char command[32];
            const int step100 = (int)(buildplate_move_step * 100.0f + 0.5f);
            // Stock Ultimaker 2 homes Z at the upper end and parks at Z40;
            // reducing the coordinate raises the buildplate toward the nozzle.
            if (IS_SELECTED_SCROLL(2))
                sprintf_P(command, PSTR("G1 F300 Z-%d.%02d"), step100 / 100, step100 % 100);
            else
                sprintf_P(command, PSTR("G1 F300 Z%d.%02d"), step100 / 100, step100 % 100);
            enquecommand(command);
            enquecommand_P(PSTR("G90"));
            lcd_change_to_menu(lcd_menu_geek_buildplate, SCROLL_MENU_ITEM_POS(IS_SELECTED_SCROLL(2) ? 2 : 3));
        }
    }
    else if (IS_SELECTED_SCROLL(4)) {
        if (!card.sdprinting && printing_state == PRINT_STATE_NORMAL && !IsStopped()) {
            enquecommand_P(PSTR("G28 X Y Z"));
            // Next jog will re-park at Z40, as the stock Raise bed action does.
            buildplate_axis_homed = false;
        }
        lcd_change_to_menu(lcd_menu_geek_buildplate, SCROLL_MENU_ITEM_POS(4));
    }
}

void lcd_menu_geek_buildplate_menu()
{
    buildplate_axis_homed = false;
    lcd_menu_geek_buildplate();
}

// Normal-mode manual jogging, using the original Ultimaker scroll-menu style.
// A single home sequence is queued before the first jog in this visit.
static char* axes_jog_item(uint8_t nr)
{
    if (nr == 0) strcpy_P(card.longFilename, PSTR("< RETURN"));
    else if (nr >= 1 && nr <= 16) {
        const uint8_t axis_index = (nr - 1) / 4;
        const uint8_t move_index = (nr - 1) % 4;
        const char axis = "XYZE"[axis_index];
        const char* direction = (move_index == 0 || move_index == 2) ? "-" : "+";
        const uint8_t distance = (move_index < 2) ? 10 : 1;
        sprintf_P(card.longFilename, PSTR("%c %s%u mm"), axis, direction, distance);
    }
    else if (nr == 17) strcpy_P(card.longFilename, PSTR("HOME XYZ"));
    else strcpy_P(card.longFilename, PSTR("???"));
    return card.longFilename;
}

static void axes_jog_details(uint8_t nr)
{
    if (nr == 17) lcd_lib_draw_stringP(5, 53, PSTR("Home all motion axes"));
    else if (nr > 0) lcd_lib_draw_stringP(5, 53, PSTR("Disabled while printing"));
}

static void lcd_menu_geek_axes()
{
    lcd_scroll_menu(PSTR("MOVE AXES XYZE"), 18, axes_jog_item, axes_jog_details);
    if (!lcd_lib_button_pressed) return;

    if (IS_SELECTED_SCROLL(0)) {
        lcd_change_to_menu(lcd_menu_maintenance_advanced_menu,
                           SCROLL_MENU_ITEM_POS(15 + BED_MENU_OFFSET + EXTRUDERS * 2));
        return;
    }

    if (card.sdprinting || card.pause || printing_state != PRINT_STATE_NORMAL || IsStopped() ||
        movesplanned() || is_command_queued()) {
        lcd_change_to_menu(lcd_menu_geek_axes, SCROLL_MENU_ITEM_POS(lcd_lib_encoder_pos / ENCODER_TICKS_PER_SCROLL_MENU_ITEM));
        return;
    }

    if (IS_SELECTED_SCROLL(17)) {
        enquecommand_P(PSTR("G28 X Y Z"));
        // Explicit HOME leaves the machine at its endstops. The first later
        // jog will re-home and park at a centered, bidirectional-safe point.
        axes_jog_homed = false;
        lcd_change_to_menu(lcd_menu_geek_axes, SCROLL_MENU_ITEM_POS(17));
        return;
    }

    const uint8_t selected = (uint8_t)(lcd_lib_encoder_pos / ENCODER_TICKS_PER_SCROLL_MENU_ITEM);
    if (selected < 1 || selected > 16) return;
    const uint8_t axis_index = (selected - 1) / 4;
    const uint8_t move_index = (selected - 1) % 4;
    const char axis = "XYZE"[axis_index];
    const int distance = (move_index < 2) ? 10 : 1;
    const bool positive = (move_index == 1 || move_index == 3);
    const int feedrate = (axis == 'X' || axis == 'Y') ? 3000 : (axis == 'Z' ? 300 : 300);

    if (!axes_jog_homed && axis != 'E') {
        enquecommand_P(PSTR("G28 X Y Z"));
        char park[40];
        sprintf_P(park, PSTR("G1 F3000 X%d Y%d"), int(X_MAX_LENGTH / 2), int(Y_MAX_LENGTH / 2));
        enquecommand(park);
        enquecommand_P(PSTR("G1 F300 Z40"));
        axes_jog_homed = true;
    }
    enquecommand_P(PSTR("G91"));
    char command[24];
    sprintf_P(command, PSTR("G1 F%d %c%c%d"), feedrate, axis, positive ? '+' : '-', distance);
    enquecommand(command);
    enquecommand_P(PSTR("G90"));
    lcd_change_to_menu(lcd_menu_geek_axes, SCROLL_MENU_ITEM_POS(selected));
}

void lcd_menu_geek_axes_menu()
{
    axes_jog_homed = false;
    lcd_menu_geek_axes();
}

void lcd_menu_geek_bed_return()
{
    lcd_menu_geek_bed();
}

static void lcd_menu_geek_motor_direction_info()
{
    lcd_info_screen(lcd_menu_geek_motors, NULL, PSTR("RETURN"));
    lcd_lib_draw_string_centerP(10, PSTR("MOTOR DIRECTION"));
    if (INVERT_X_DIR) lcd_lib_draw_stringP(4, 22, PSTR("X: INVERTED"));
    else lcd_lib_draw_stringP(4, 22, PSTR("X: NORMAL"));
    if (INVERT_Y_DIR) lcd_lib_draw_stringP(4, 31, PSTR("Y: INVERTED"));
    else lcd_lib_draw_stringP(4, 31, PSTR("Y: NORMAL"));
    if (INVERT_Z_DIR) lcd_lib_draw_stringP(68, 22, PSTR("Z: INVERTED"));
    else lcd_lib_draw_stringP(68, 22, PSTR("Z: NORMAL"));
    if (INVERT_E0_DIR) lcd_lib_draw_stringP(68, 31, PSTR("E: INVERTED"));
    else lcd_lib_draw_stringP(68, 31, PSTR("E: NORMAL"));
    lcd_lib_draw_string_centerP(43, PSTR("EDIT IN CONFIG / REBUILD"));
    lcd_lib_update_screen();
}

// --------------------------------------------------------------------------
// Automatic 3x3 / 5x5 inductive-probe bilinear mesh and SD export.
// The separate paper-based Z-offset wizard remains available below.
// --------------------------------------------------------------------------
static char* geek_bed_item(uint8_t nr)
{
    if (nr == 0) strcpy_P(card.longFilename, PSTR("< RETURN"));
    else if (nr == 1) strcpy_P(card.longFilename, PSTR("Probe mesh 3 x 3"));
    else if (nr == 2) strcpy_P(card.longFilename, PSTR("Probe mesh 5 x 5"));
    else if (nr == 3) strcpy_P(card.longFilename, PSTR("Mesh progress"));
    else if (nr == 4) strcpy_P(card.longFilename, PSTR("Export probe mesh to SD"));
    else if (nr == 5) strcpy_P(card.longFilename, PSTR("Paper Z-offset calibration"));
    else if (nr == 6) strcpy_P(card.longFilename, PSTR("Z offset value"));
    else if (nr == 7) strcpy_P(card.longFilename, PSTR("Save Z offset"));
    else if (nr == 8) strcpy_P(card.longFilename, PSTR("Home XYZ"));
    else if (nr == 9) strcpy_P(card.longFilename, PSTR("Mesh compensation ON/OFF"));
    else strcpy_P(card.longFilename, PSTR("???"));
    return card.longFilename;
}

static void geek_bed_details(uint8_t nr)
{
    char buffer[20];
    if (nr == 3) {
        if (d6_bed_mesh_is_valid() && !d6_bed_mesh_running) strcpy_P(buffer, PSTR("COMPLETE"));
        else if (d6_bed_mesh_running) {
            int_to_string(d6_bed_mesh_progress, buffer, PSTR(" points"));
        }
        else strcpy_P(buffer, PSTR("NOT DONE"));
        lcd_lib_draw_string(5, 53, buffer);
    }
    else if (nr == 4) {
        strcpy_P(buffer, d6_bed_mesh_is_valid() ? PSTR("READY") : PSTR("NO DATA"));
        lcd_lib_draw_string(5, 53, buffer);
    }
    else if (nr == 6) {
        float_to_string(add_homing[Z_AXIS], buffer, PSTR(" mm"));
        lcd_lib_draw_string(5, 53, buffer);
    }
    else if (nr == 9) {
        if (!d6_bed_mesh_is_valid()) strcpy_P(buffer, PSTR("NO MESH"));
        else strcpy_P(buffer, d6_bed_mesh_is_enabled() ? PSTR("ON") : PSTR("OFF"));
        lcd_lib_draw_string(5, 53, buffer);
    }
}

static void lcd_menu_geek_bed()
{
    lcd_scroll_menu(PSTR("BED CALIBRATION"), 10, geek_bed_item, geek_bed_details);
    if (!lcd_lib_button_pressed) return;

    if (IS_SELECTED_SCROLL(0))
        lcd_change_to_menu(lcd_menu_geek, 0);
    else if (IS_SELECTED_SCROLL(1) || IS_SELECTED_SCROLL(2)) {
        mesh_grid_size = IS_SELECTED_SCROLL(1) ? 3 : 5;
        mesh_run_active = false;
        mesh_run_complete = false;
        // Keep the previous valid mesh until G29 has successfully completed.
        lcd_change_to_menu(lcd_menu_geek_mesh_run, 0);
    }
    else if (IS_SELECTED_SCROLL(3))
        lcd_change_to_menu(lcd_menu_geek_mesh_result, 0);
    else if (IS_SELECTED_SCROLL(4)) {
#ifndef SDSUPPORT
        lcd_change_to_menu(lcd_menu_geek_bed, SCROLL_MENU_ITEM_POS(4));
#else
        if (!d6_bed_mesh_is_valid() || !card.isOk() || !card.sdInserted || card.sdprinting) {
            lcd_change_to_menu(lcd_menu_geek_mesh_result, 0);
        }
        else {
            char buffer[96];
            card.openFile("D6MESH.TXT", false);
            if (!card.saving) {
                lcd_change_to_menu(lcd_menu_geek_mesh_result, 0);
            }
            else {
                sprintf_P(buffer, PSTR("# Wanhao D6 Plus inductive-probe bilinear mesh\r\nGRID=%u x %u\r\nPROBE_OFFSET_X=%d\r\nPROBE_OFFSET_Y=%d\r\nPAPER_Z_OFFSET_x1000=%ld\r\nCOMPENSATION=%s\r\nPOINT,PROBE_X_mm_x10,PROBE_Y_mm_x10,Z_CORRECTION_mm_x100\r\n"),
                          d6_bed_mesh_data.grid_size, d6_bed_mesh_data.grid_size,
                          D6PLUS_PROBE_X_OFFSET, D6PLUS_PROBE_Y_OFFSET,
                          (long)(add_homing[Z_AXIS] * 1000.0f + (add_homing[Z_AXIS] >= 0 ? 0.5f : -0.5f)),
                          d6_bed_mesh_is_enabled() ? "ON" : "OFF");
                bool write_error = card.write_string(buffer);
                for (uint8_t row = 0; row < d6_bed_mesh_data.grid_size; row++) {
                    for (uint8_t col = 0; col < d6_bed_mesh_data.grid_size; col++) {
                        const uint8_t idx = row * d6_bed_mesh_data.grid_size + col;
                        const int z100 = (int)(d6_bed_mesh_value(row, col) * 100.0f + (d6_bed_mesh_value(row, col) >= 0 ? 0.5f : -0.5f));
                        const int x10 = (int)(d6_bed_mesh_x(col) * 10.0f + 0.5f);
                        const int y10 = (int)(d6_bed_mesh_y(row) * 10.0f + 0.5f);
                        sprintf_P(buffer, PSTR("%u,%d,%d,%d\r\n"), idx + 1, x10, y10, z100);
                        if (card.write_string(buffer)) write_error = true;
                    }
                }
                card.closefile();
                if (write_error) lcd_change_to_menu(lcd_menu_geek_bed, SCROLL_MENU_ITEM_POS(4));
                else lcd_change_to_menu(lcd_menu_geek_mesh_result, 0);
            }
        }
#endif
    }
    else if (IS_SELECTED_SCROLL(5)) {
        // Reuse the original Ultimaker paper-based three-point leveling wizard,
        // with a one-shot return route to this GEEK calibration menu.
        lcd_start_bed_leveling_wizard(lcd_menu_geek_bed_return);
    }
    else if (IS_SELECTED_SCROLL(6)) {
        if (!card.sdprinting && printing_state == PRINT_STATE_NORMAL && !IsStopped())
            LCD_EDIT_SETTING_FLOAT001(add_homing[Z_AXIS], "Z offset", "mm", -5.0f, 5.0f);
        else
            lcd_change_to_menu(lcd_menu_geek_bed, SCROLL_MENU_ITEM_POS(6));
    }
    else if (IS_SELECTED_SCROLL(7)) {
        if (!card.sdprinting && printing_state == PRINT_STATE_NORMAL && !IsStopped()) {
            Config_StoreSettings();
            enquecommand_P(PSTR("G28 Z"));
        }
        lcd_change_to_menu(lcd_menu_geek_bed, SCROLL_MENU_ITEM_POS(7));
    }
    else if (IS_SELECTED_SCROLL(8)) {
        if (!card.sdprinting && printing_state == PRINT_STATE_NORMAL && !IsStopped())
            enquecommand_P(PSTR("G28 X Y Z"));
        lcd_change_to_menu(lcd_menu_geek_bed, SCROLL_MENU_ITEM_POS(8));
    }
    else if (IS_SELECTED_SCROLL(9)) {
        if (!d6_bed_mesh_is_valid() || card.sdprinting || card.pause ||
            printing_state != PRINT_STATE_NORMAL || IsStopped() || lcd_user_workflow_active) {
            lcd_change_to_menu(lcd_menu_geek_bed, SCROLL_MENU_ITEM_POS(9));
        }
        else {
            const bool enable_mesh = !d6_bed_mesh_is_enabled();
            char command[16];
            sprintf_P(command, PSTR("M420 S%u"), enable_mesh ? 1 : 0);
            enquecommand(command);
            lcd_change_to_menu(lcd_menu_geek_bed, SCROLL_MENU_ITEM_POS(9));
        }
    }
}

static void lcd_menu_geek_mesh_run()
{
    if (!mesh_run_active && !mesh_run_complete) {
        if (!card.sdprinting && !card.pause && printing_state == PRINT_STATE_NORMAL && !IsStopped() &&
            !movesplanned() && !is_command_queued()) {
            mesh_run_active = true;
            lcd_user_workflow_active = true;
            char command[16];
            sprintf_P(command, PSTR("G29 S%u"), mesh_grid_size);
            enquecommand(command);
        }
        else {
            lcd_user_workflow_active = false;
            mesh_run_active = false;
            d6_bed_mesh_abort();
            lcd_change_to_menu(lcd_menu_geek_bed, 0);
            return;
        }
    }

    if (IsStopped() || d6_bed_mesh_failed) {
        lcd_user_workflow_active = false;
        mesh_run_active = false;
        lcd_change_to_menu(lcd_menu_geek_bed, 0);
        return;
    }

    if (!d6_bed_mesh_running && d6_bed_mesh_is_valid()) {
        mesh_run_active = false;
        mesh_run_complete = true;
        lcd_user_workflow_active = false;
    }

    lcd_basic_screen();
    if (mesh_run_complete) {
        lcd_lib_draw_string_centerP(10, PSTR("MESH COMPLETE"));
        lcd_lib_draw_string_centerP(25, PSTR("COMPENSATION ENABLED"));
        lcd_lib_draw_string_centerP(53, PSTR("CLICK TO RETURN"));
        lcd_lib_update_screen();
        if (lcd_lib_button_pressed)
            lcd_change_to_menu(lcd_menu_geek_bed, SCROLL_MENU_ITEM_POS(3));
        return;
    }

    char buffer[24];
    sprintf_P(buffer, PSTR("PROBE MESH %ux%u"), mesh_grid_size, mesh_grid_size);
    lcd_lib_draw_string_center(0, buffer);
    int_to_string(d6_bed_mesh_progress, buffer, PSTR(" / "));
    int_to_string(mesh_grid_size * mesh_grid_size, buffer + strlen(buffer), PSTR(" POINTS"));
    lcd_lib_draw_string_center(12, buffer);
    if (d6_bed_mesh_running) {
        lcd_lib_draw_string_centerP(28, PSTR("INDUCTIVE PROBE"));
        lcd_lib_draw_string_centerP(42, PSTR("DO NOT TOUCH BED"));
    }
    else {
        lcd_lib_draw_string_centerP(28, PSTR("STARTING PROBE"));
        lcd_lib_draw_string_centerP(42, PSTR("HOMING XYZ"));
    }
    lcd_lib_draw_string_centerP(55, PSTR("PLEASE WAIT"));
    lcd_lib_update_screen();
}

static void lcd_menu_geek_mesh_result()
{
    lcd_info_screen(lcd_menu_geek_bed, NULL, PSTR("RETURN"));
    lcd_lib_draw_string_centerP(10, PSTR("PROBE MESH DATA"));
    if (d6_bed_mesh_is_valid()) {
        char buffer[20];
        strcpy_P(buffer, PSTR("GRID "));
        int_to_string(d6_bed_mesh_data.grid_size, buffer + strlen(buffer), PSTR(" x "));
        int_to_string(d6_bed_mesh_data.grid_size, buffer + strlen(buffer), PSTR(" READY"));
        lcd_lib_draw_string_center(22, buffer);
        lcd_lib_draw_string_centerP(34, PSTR("D6MESH.TXT ON SD"));
        lcd_lib_draw_string_centerP(45, d6_bed_mesh_is_enabled() ? PSTR("COMPENSATION ON") : PSTR("COMPENSATION OFF"));
    }
    else if (mesh_run_active || d6_bed_mesh_running) {
        char buffer[20];
        int_to_string(d6_bed_mesh_progress, buffer, PSTR(" / "));
        int_to_string(mesh_grid_size * mesh_grid_size, buffer + strlen(buffer), PSTR(" POINTS"));
        lcd_lib_draw_string_center(22, buffer);
    }
    else {
        lcd_lib_draw_string_centerP(25, PSTR("NO COMPLETED DATA"));
    }
    lcd_lib_update_screen();
}

// --------------------------------------------------------------------------
// Auto cooldown explanation and status. Timeout action itself is in the
// temperature manager, not in this UI code.
// --------------------------------------------------------------------------
static void lcd_menu_geek_cooldown_info()
{
    lcd_info_screen(lcd_menu_geek, NULL, PSTR("RETURN"));
    lcd_lib_draw_string_centerP(10, PSTR("AUTO COOLDOWN"));
#ifdef D6PLUS_AUTO_COOLDOWN_TIMEOUT
    lcd_lib_draw_string_centerP(22, PSTR("90 SEC IDLE"));
    lcd_lib_draw_string_centerP(34, PSTR("HEATERS OFF"));
#else
    lcd_lib_draw_string_centerP(22, PSTR("DISABLED IN CONFIG"));
#endif
    lcd_lib_draw_string_centerP(44, PSTR("PRINT / MATERIAL SAFE"));
    lcd_lib_update_screen();
}

// --------------------------------------------------------------------------
// EEPROM settings
// --------------------------------------------------------------------------
static char* geek_eeprom_item(uint8_t nr)
{
    if (nr == 0) strcpy_P(card.longFilename, PSTR("< RETURN"));
    else if (nr == 1) strcpy_P(card.longFilename, PSTR("Save settings M500"));
    else if (nr == 2) strcpy_P(card.longFilename, PSTR("Load settings M501"));
    else if (nr == 3) strcpy_P(card.longFilename, PSTR("Factory defaults M502"));
    else strcpy_P(card.longFilename, PSTR("???"));
    return card.longFilename;
}
static void geek_eeprom_details(uint8_t nr) { (void)nr; }
static void lcd_menu_geek_eeprom()
{
    lcd_scroll_menu(PSTR("EEPROM"), 4, geek_eeprom_item, geek_eeprom_details);
    if (!lcd_lib_button_pressed) return;
    if (IS_SELECTED_SCROLL(0)) lcd_change_to_menu(lcd_menu_geek, 0);
    else if (IS_SELECTED_SCROLL(1)) { Config_StoreSettings(); lcd_change_to_menu(lcd_menu_geek_eeprom, SCROLL_MENU_ITEM_POS(1)); }
    else if (IS_SELECTED_SCROLL(2)) { Config_RetrieveSettings(); lcd_change_to_menu(lcd_menu_geek_eeprom, SCROLL_MENU_ITEM_POS(2)); }
    else if (IS_SELECTED_SCROLL(3)) { Config_ResetDefault(); Config_StoreSettings(); lcd_change_to_menu(lcd_menu_geek_eeprom, SCROLL_MENU_ITEM_POS(3)); }
}

// --------------------------------------------------------------------------
// Manual filament control under the MATERIAL menu (the automatic material
// change remains the original UltiLCD2 workflow).
// --------------------------------------------------------------------------
static char* manual_feed_item(uint8_t nr)
{
    if (nr == 0) strcpy_P(card.longFilename, PSTR("< RETURN"));
    else if (nr == 1) strcpy_P(card.longFilename, PSTR("Feed step length"));
    else if (nr == 2) strcpy_P(card.longFilename, PSTR("Feed forward"));
    else if (nr == 3) strcpy_P(card.longFilename, PSTR("Retract"));
    else if (nr == 4) strcpy_P(card.longFilename, PSTR("Purge nozzle 5 mm"));
    else if (nr == 5) strcpy_P(card.longFilename, PSTR("Heat to material"));
    else strcpy_P(card.longFilename, PSTR("???"));
    return card.longFilename;
}
static void manual_feed_details(uint8_t nr)
{
    if (nr == 1) {
        char buffer[20];
        float_to_string(manual_feed_length, buffer, PSTR(" mm"));
        lcd_lib_draw_string(5, 53, buffer);
    }
    else if (nr == 2 || nr == 3 || nr == 4) {
        char buffer[20];
        int_to_string((int)degHotend(active_extruder), buffer, PSTR("C / "));
        int_to_string((int)degTargetHotend(active_extruder), buffer + strlen(buffer), PSTR("C"));
        lcd_lib_draw_string(5, 53, buffer);
    }
}

void lcd_menu_geek_manual_feed()
{
    lcd_scroll_menu(PSTR("MANUAL FEED"), 6, manual_feed_item, manual_feed_details);
    if (!lcd_lib_button_pressed) return;
    if (IS_SELECTED_SCROLL(0)) {
        lcd_user_workflow_active = false;
        lcd_change_to_menu(lcd_menu_material);
    }
    else if (IS_SELECTED_SCROLL(1))
        LCD_EDIT_SETTING_FLOAT1(manual_feed_length, "Feed step", "mm", 1, 50);
    else if (IS_SELECTED_SCROLL(2) || IS_SELECTED_SCROLL(3) || IS_SELECTED_SCROLL(4)) {
        const bool forward = IS_SELECTED_SCROLL(2) || IS_SELECTED_SCROLL(4);
        const float requested_length = IS_SELECTED_SCROLL(4) ? 5.0f : manual_feed_length;
        if (card.sdprinting || card.pause || printing_state != PRINT_STATE_NORMAL || IsStopped()) {
            lcd_change_to_menu(lcd_menu_geek_manual_feed, SCROLL_MENU_ITEM_POS(forward ? (IS_SELECTED_SCROLL(4) ? 4 : 2) : 3));
        }
        else if (degHotend(active_extruder) < EXTRUDE_MINTEMP) {
            setTargetHotend(material[active_extruder].temperature, active_extruder);
            lcd_change_to_menu(lcd_menu_geek_manual_feed, SCROLL_MENU_ITEM_POS(forward ? (IS_SELECTED_SCROLL(4) ? 4 : 2) : 3));
        }
        else if (!movesplanned() && !is_command_queued()) {
            float delta = requested_length / volume_to_filament_length[active_extruder];
            if (!forward) delta = -delta;
            current_position[E_AXIS] += delta;
            plan_buffer_line(current_position[X_AXIS], current_position[Y_AXIS], current_position[Z_AXIS],
                             current_position[E_AXIS], 2.0f, active_extruder);
            lcd_change_to_menu(lcd_menu_geek_manual_feed, SCROLL_MENU_ITEM_POS(forward ? (IS_SELECTED_SCROLL(4) ? 4 : 2) : 3));
        }
    }
    else if (IS_SELECTED_SCROLL(5)) {
        setTargetHotend(material[active_extruder].temperature, active_extruder);
        lcd_change_to_menu(lcd_menu_geek_manual_feed, SCROLL_MENU_ITEM_POS(5));
    }
}

// --------------------------------------------------------------------------
// Shared extrusion calibration result helper is deliberately kept separate
// from the editor interaction so the operator must confirm the new E steps.
// --------------------------------------------------------------------------

#endif // ENABLE_ULTILCD2
