/*
 * Copyright 1996-2024 Cyberbotics Ltd.
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 *
 *     https://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 */

/*
 * Description:   Autonoumous vehicle controller example
 */

#include <webots/camera.h>
#include <webots/device.h>
#include <webots/display.h>
#include <webots/gps.h>
#include <webots/gyro.h>
#include <webots/keyboard.h>
#include <webots/lidar.h>
#include <webots/robot.h>
#include <webots/vehicle/driver.h>
#include <webots/joystick.h>
#include <math.h>
#include <stdio.h>
#include <string.h>
#include <time.h>
#include <stdbool.h>
#include <stdlib.h>

// to be used as array indices
enum { X, Y, Z };

#define TIME_STEP 50
#define UNKNOWN 99999.99
#define CRF_BMW_WHEELBASE_M 2.995  // Webots BmwX5 PROTO wheelbase (m)
#define CRF_FAULT_DETECTION_TIMEOUT_SEC 10.0
#define CRF_RECOVERY_TIMEOUT_SEC 20.0

// Line following PID
#define KP 0.25
#define KI 0.006
#define KD 2

bool PID_need_reset = false;

// Size of the yellow line angle filter
#define FILTER_SIZE 3

// enabe various 'features'
bool enable_collision_avoidance = false;
bool enable_display = false;
bool has_gps = false;
bool has_camera = false;
bool has_gyro = false;

// camera
WbDeviceTag camera;
int camera_width = -1;
int camera_height = -1;
double camera_fov = -1.0;

// SICK laser
WbDeviceTag sick;
int sick_width = -1;
double sick_range = -1.0;
double sick_fov = -1.0;

// speedometer
WbDeviceTag display;
int display_width = 0;
int display_height = 0;
WbImageRef speedometer_image = NULL;

// GPS
WbDeviceTag gps;
double gps_coords[3] = {0.0, 0.0, 0.0};
double gps_speed = 0.0;

// Gyroscope angular velocity in the sensor X/Y/Z axes (rad/s).
WbDeviceTag gyro;
double crf_gyro_x = 0.0;
double crf_gyro_y = 0.0;
double crf_gyro_z = 0.0;
// Phase II yaw reference and residual; shadow monitor only.
double crf_expected_yaw_rate = 0.0;
double crf_yaw_residual = 0.0;

// misc variables
double speed = 0.0;
double steering_angle = 0.0;
int manual_steering = 0;
bool autodrive = true;
// COGNITIVE RECOVERY FRAMEWORK (CRF)

// Fault monitoring
bool crf_fault_injected = false;
bool crf_fault_detected = false;
bool crf_recovery_active = false;
bool crf_safe_state = false;

// Steering monitoring
double crf_requested_steering = 0.0;
double crf_applied_steering = 0.0;
double crf_steering_threshold = 0.05;

// Recovery monitoring
double crf_fault_start_time = -1.0;
double crf_detection_time = -1.0;
double crf_recovery_start_time = -1.0;
double crf_stop_start_time = -1.0;

// Recovery strategy
int crf_recovery_strategy = 0;
// CRF: Experimental trial counter
int crf_trial_number = 0;
bool crf_trial_active = false;
double crf_safe_state_time = -1.0;

// Resolve CRF output files through CRF_DATA_DIR. If the environment
// variable is not set, files are written to the controller working directory.
// Use the same CRF_DATA_DIR when launching the Python dashboard.
static bool crf_build_data_path(char *path, size_t path_size, const char *filename) {
  const char *data_dir = getenv("CRF_DATA_DIR");
  if (data_dir == NULL || data_dir[0] == '\0')
    data_dir = ".";

  const size_t dir_len = strlen(data_dir);
  const char *separator = (dir_len > 0 &&
      (data_dir[dir_len - 1] == '/' || data_dir[dir_len - 1] == '\\')) ? "" : "/";
  const int written = snprintf(path, path_size, "%s%s%s", data_dir, separator, filename);
  return written >= 0 && (size_t)written < path_size;
}

// CRF: Record a successfully completed experimental trial.
// Trial numbers continue from the existing CSV file after controller restarts.
void crf_record_trial(double safe_state_time) {
  char results_path[1024];
  if (!crf_build_data_path(results_path, sizeof(results_path), "experiment_results.csv")) {
    printf("[CRF] ERROR: Results path is too long. Check CRF_DATA_DIR.\n");
    return;
  }

  FILE *log = fopen(results_path, "a+");
  if (log == NULL) {
    printf("[CRF] ERROR: Could not save experiment results.\n");
    return;
  }

  // Create the header for a new results file.
  fseek(log, 0, SEEK_END);
  if (ftell(log) == 0) {
    fprintf(log,
            "Trial,Fault_Time,Detection_Time,Detection_Latency,"
            "Recovery_Start,Safe_State_Time,Recovery_Duration,"
            "Total_Response_Time,Final_Speed,Result\n");
    fflush(log);
  }

  // Count existing lines so trial numbering remains unique across runs.
  rewind(log);
  char line[512];
  int existing_lines = 0;
  while (fgets(line, sizeof(line), log) != NULL) {
    if (line[0] != '\n' && line[0] != '\r')
      existing_lines++;
  }
  crf_trial_number = existing_lines;  // Includes the header row.

  const double detection_latency =
      crf_detection_time - crf_fault_start_time;
  const double recovery_duration =
      safe_state_time - crf_recovery_start_time;
  const double total_response_time =
      safe_state_time - crf_fault_start_time;

  // Append the completed trial after counting existing rows.
  fseek(log, 0, SEEK_END);
  fprintf(log,
          "%d,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,SUCCESS\n",
          crf_trial_number,
          crf_fault_start_time,
          crf_detection_time,
          detection_latency,
          crf_recovery_start_time,
          safe_state_time,
          recovery_duration,
          total_response_time,
          gps_speed);

  fflush(log);
  fclose(log);

  printf("[CRF] EXPERIMENTAL TRIAL %d RECORDED.\n", crf_trial_number);
}

// Phase II: Record every fault-injection attempt, not only verified successes.
// This is deliberately separate from experiment_results.csv so historical
// Phase I records and their schema remain untouched.
bool crf_record_trial_outcome(const char *result, double end_time, const char *notes) {
  char outcomes_path[1024];
  if (!crf_build_data_path(outcomes_path, sizeof(outcomes_path), "trial_outcomes.csv")) {
    printf("[CRF] ERROR: Trial outcome path is too long. Check CRF_DATA_DIR.\n");
    return false;
  }
  FILE *log = fopen(outcomes_path, "a+");
  if (log == NULL) {
    printf("[CRF] ERROR: Could not save trial outcome to %s.\n", outcomes_path);
    return false;
  }

  fseek(log, 0, SEEK_END);
  if (ftell(log) == 0) {
    fprintf(log,
        "Trial,Fault_Time,Detection_Time,Detection_Latency,Recovery_Start,"
        "Safe_State_Time,Recovery_Elapsed_Time,Total_Elapsed_Time,"
        "Final_Speed,Result,End_Time,Notes\n");
    fflush(log);
  }

  // Count the header and existing data rows to assign a persistent trial ID.
  rewind(log);
  char line[1024];
  int line_count = 0;
  while (fgets(line, sizeof(line), log) != NULL) {
    if (line[0] != '\n' && line[0] != '\r')
      line_count++;
  }
  const int trial_id = line_count;  // Header is row 1; first trial is ID 1.

  const bool has_detection = crf_detection_time >= 0.0;
  const bool has_recovery = crf_recovery_start_time >= 0.0;
  const bool has_safe_state = crf_safe_state_time >= 0.0;
  const double detection_latency = has_detection
      ? crf_detection_time - crf_fault_start_time : 0.0;
  const double recovery_elapsed = has_recovery
      ? end_time - crf_recovery_start_time : 0.0;
  const double total_elapsed = end_time - crf_fault_start_time;

  fseek(log, 0, SEEK_END);
  fprintf(log, "%d,%.3f,", trial_id, crf_fault_start_time);
  if (has_detection)
    fprintf(log, "%.3f,%.3f,", crf_detection_time, detection_latency);
  else
    fprintf(log, ",,");

  if (has_recovery)
    fprintf(log, "%.3f,", crf_recovery_start_time);
  else
    fprintf(log, ",");

  if (has_safe_state)
    fprintf(log, "%.3f,", crf_safe_state_time);
  else
    fprintf(log, ",");

  if (has_recovery)
    fprintf(log, "%.3f,", recovery_elapsed);
  else
    fprintf(log, ",");

  fprintf(log, "%.3f,%.3f,%s,%.3f,\"%s\"\n",
      total_elapsed, gps_speed, result, end_time, notes);
  fflush(log);
  fclose(log);

  crf_trial_number = trial_id;
  crf_trial_active = false;
  printf("[CRF] TRIAL %d OUTCOME RECORDED: %s\n", trial_id, result);
  return true;
}

// Close an attempt if its expected terminal condition is not reached in time.
// These classifications only affect the experiment log; shadow yaw monitoring
// remains observational and does not initiate or alter recovery.
void crf_check_trial_timeouts(double current_time) {
  if (!crf_trial_active)
    return;

  if (!crf_fault_detected && crf_fault_start_time >= 0.0 &&
      current_time - crf_fault_start_time >= CRF_FAULT_DETECTION_TIMEOUT_SEC) {
    if (crf_record_trial_outcome("FAULT_NOT_DETECTED", current_time,
                                 "No steering discrepancy threshold crossing within detection timeout")) {
      // End this injected attempt cleanly after recording a missed detection.
      crf_fault_injected = false;
      crf_applied_steering = crf_requested_steering;
      wbu_driver_set_steering_angle(crf_applied_steering);
      printf("[CRF] Detection timeout: fault injection disabled; no recovery was triggered.\n");
    }
    return;
  }

  if (crf_fault_detected && crf_recovery_active &&
      crf_recovery_start_time >= 0.0 &&
      current_time - crf_recovery_start_time >= CRF_RECOVERY_TIMEOUT_SEC) {
    crf_record_trial_outcome("RECOVERY_TIMEOUT", current_time,
        "Safe state was not verified within the recovery timeout; recovery control remains active");
    printf("[CRF] RECOVERY TIMEOUT RECORDED. Existing braking logic remains active.\n");
  }
}

void print_help() {
  printf("You can drive this car!\n");
  printf("Select the 3D window and then use the cursor keys to:\n");
  printf("[LEFT]/[RIGHT] - steer\n");
  printf("[UP]/[DOWN] - accelerate/slow down\n");
}

void set_autodrive(bool onoff) {
  if (autodrive == onoff)
    return;
  autodrive = onoff;
  switch (autodrive) {
    case false:
      printf("switching to manual drive...\n");
      printf("hit [A] to return to auto-drive.\n");
      break;
    case true:
      if (has_camera)
        printf("switching to auto-drive...\n");
      else
        printf("impossible to switch auto-drive on without camera...\n");
      break;
  }
}

// set target speed
void set_speed(double kmh) {
  // max speed
  if (kmh > 250.0)
    kmh = 250.0;

  speed = kmh;

  printf("setting speed to %g km/h\n", kmh);
  wbu_driver_set_cruising_speed(kmh);
}

// positive: turn right, negative: turn left
void set_steering_angle(double wheel_angle) {

    // Limit steering change per control cycle
    if (wheel_angle - steering_angle > 0.1)
        wheel_angle = steering_angle + 0.1;

    if (wheel_angle - steering_angle < -0.1)
        wheel_angle = steering_angle - 0.1;

    // Limit steering angle
    if (wheel_angle > 0.5)
        wheel_angle = 0.5;
    else if (wheel_angle < -0.5)
        wheel_angle = -0.5;

    // Store requested steering command
    steering_angle = wheel_angle;
    crf_requested_steering = wheel_angle;

    // Simulate steering actuator degradation
    if (crf_fault_injected) {
        crf_applied_steering = wheel_angle * 0.2;
    }
    else {
        crf_applied_steering = wheel_angle;
    }

    // Send applied command to Webots vehicle
    wbu_driver_set_steering_angle(crf_applied_steering);
}
// CRF: Steering fault detection
void crf_detect_fault() {
  

    if (crf_fault_injected && !crf_fault_detected) {

        double steering_error =
            fabs(crf_requested_steering - crf_applied_steering);

        if (steering_error > crf_steering_threshold) {

            crf_fault_detected = true;
            crf_detection_time = wb_robot_get_time();

            printf("\n");
            printf("====================================\n");
            printf("[CRF] STEERING FAULT DETECTED!\n");
            printf("[CRF] Diagnosis: Reduced steering response\n");
            printf("[CRF] Requested steering: %.3f\n",
                   crf_requested_steering);
            printf("[CRF] Applied steering: %.3f\n",
                   crf_applied_steering);
            printf("[CRF] Steering error: %.3f\n",
                   steering_error);
            printf("====================================\n");
        }
    }
}

// CRF: Automatic recovery and safe-stop verification
void crf_execute_recovery() {


    if (!crf_fault_detected) {
        crf_stop_start_time = -1.0;
        return;
    }

    double current_time = wb_robot_get_time();

    // Stage 1: Select recovery strategy
    if (!crf_recovery_active && !crf_safe_state) {

        crf_recovery_active = true;
        crf_recovery_strategy = 1;
        crf_recovery_start_time = current_time;

        printf("\n[CRF] RECOVERY INITIATED\n");
        printf("[CRF] Strategy: CONTROLLED SAFE STOP\n");
    }

    // Stage 2: Execute controlled braking
    if (crf_recovery_active && !crf_safe_state) {

        wbu_driver_set_cruising_speed(0.0);
        wbu_driver_set_brake_intensity(0.8);

        // Stage 3: Verify safe stop using GPS
        if (has_gps && gps_speed < 0.5) {

            if (crf_stop_start_time < 0.0)
                crf_stop_start_time = current_time;

            if (current_time - crf_stop_start_time >= 1.0) {

                crf_safe_state = true;
                crf_recovery_active = false;

                printf("\n[CRF] SAFE STOP VERIFIED\n");
                printf("[CRF] Final speed: %.2f km/h\n", gps_speed);
                printf("[CRF] Recovery duration: %.2f seconds\n",
                       current_time - crf_recovery_start_time);
                crf_safe_state_time = current_time;
                // Keep the legacy success-only table, and also record every
                // attempt in the Phase II outcome ledger.
                if (crf_trial_active &&
                    crf_record_trial_outcome("SUCCESS", current_time,
                                             "Safe state verified and held for one second")) {
                    crf_record_trial(current_time);
                }
            }
        }
        else {
            crf_stop_start_time = -1.0;
        }
    }

    // Maintain braking after recovery
    if (crf_safe_state) {
        wbu_driver_set_cruising_speed(0.0);
        wbu_driver_set_brake_intensity(1.0);
    }
}

void change_manual_steer_angle(int inc) {
  set_autodrive(false);

  double new_manual_steering = manual_steering + inc;
  if (new_manual_steering <= 25.0 && new_manual_steering >= -25.0) {
    manual_steering = new_manual_steering;
    set_steering_angle(manual_steering * 0.02);
  }

  if (manual_steering == 0)
    printf("going straight\n");
  else
    printf("turning %.2f rad (%s)\n", steering_angle, steering_angle < 0 ? "left" : "right");
}

void check_keyboard() {
  int key = wb_keyboard_get_key();
  switch (key) {
    case WB_KEYBOARD_UP:
      set_speed(speed + 5.0);
      break;
    case WB_KEYBOARD_DOWN:
      set_speed(speed - 5.0);
      break;
    case WB_KEYBOARD_RIGHT:
      change_manual_steer_angle(+1);
      break;
    case WB_KEYBOARD_LEFT:
      change_manual_steer_angle(-1);
      break;
    case 'A':
      set_autodrive(true);
      break;
      case 'F':
    if (!crf_fault_injected && !crf_trial_active && !crf_safe_state) {
        crf_fault_injected = true;
        crf_trial_active = true;
        crf_fault_start_time = wb_robot_get_time();
        crf_detection_time = -1.0;
        crf_recovery_start_time = -1.0;
        crf_safe_state_time = -1.0;
        crf_stop_start_time = -1.0;
        printf("\n[CRF] STEERING FAULT INJECTED. TRIAL STARTED.\n");
    }
    break;

case 'R': {
    const double reset_time = wb_robot_get_time();
    if (crf_trial_active) {
        if (crf_safe_state && crf_safe_state_time >= 0.0) {
            if (crf_record_trial_outcome("SUCCESS", crf_safe_state_time,
                                         "Safe state was verified before operator reset")) {
                crf_record_trial(crf_safe_state_time);
            }
        } else {
            crf_record_trial_outcome("OPERATOR_INTERRUPTED", reset_time,
                "Operator pressed R before safe-state verification");
        }
    }

    crf_fault_injected = false;
    crf_fault_detected = false;
    crf_recovery_active = false;
    crf_safe_state = false;

    crf_fault_start_time = -1.0;
    crf_detection_time = -1.0;
    crf_recovery_start_time = -1.0;
    crf_safe_state_time = -1.0;
    crf_recovery_strategy = 0;
    crf_stop_start_time = -1.0;

    // Restore normal vehicle operation
    wbu_driver_set_brake_intensity(0.0);
    wbu_driver_set_cruising_speed(speed);

    printf("\n[CRF] SYSTEM RESET. NORMAL OPERATION RESTORED.\n");
    break;
}
  }
}

// compute rgb difference
int color_diff(const unsigned char a[3], const unsigned char b[3]) {
  int i, diff = 0;
  for (i = 0; i < 3; i++) {
    int d = a[i] - b[i];
    diff += d > 0 ? d : -d;
  }
  return diff;
}

// returns approximate angle of yellow road line
// or UNKNOWN if no pixel of yellow line visible
double process_camera_image(const unsigned char *image) {
  int num_pixels = camera_height * camera_width;  // number of pixels in the image
  const unsigned char REF[3] = {95, 187, 203};    // road yellow (BGR format)
  int sumx = 0;                                   // summed x position of pixels
  int pixel_count = 0;                            // yellow pixels count

  const unsigned char *pixel = image;
  int x;
  for (x = 0; x < num_pixels; x++, pixel += 4) {
    if (color_diff(pixel, REF) < 30) {
      sumx += x % camera_width;
      pixel_count++;  // count yellow pixels
    }
  }

  // if no pixels was detected...
  if (pixel_count == 0)
    return UNKNOWN;

  return ((double)sumx / pixel_count / camera_width - 0.5) * camera_fov;
}

// filter angle of the yellow line (simple average)
double filter_angle(double new_value) {
  static bool first_call = true;
  static double old_value[FILTER_SIZE];
  int i;

  if (first_call || new_value == UNKNOWN) {  // reset all the old values to 0.0
    first_call = false;
    for (i = 0; i < FILTER_SIZE; ++i)
      old_value[i] = 0.0;
  } else {  // shift old values
    for (i = 0; i < FILTER_SIZE - 1; ++i)
      old_value[i] = old_value[i + 1];
  }

  if (new_value == UNKNOWN)
    return UNKNOWN;
  else {
    old_value[FILTER_SIZE - 1] = new_value;
    double sum = 0.0;
    for (i = 0; i < FILTER_SIZE; ++i)
      sum += old_value[i];
    return (double)sum / FILTER_SIZE;
  }
}

// returns approximate angle of obstacle
// or UNKNOWN if no obstacle was detected
double process_sick_data(const float *sick_data, double *obstacle_dist) {
  const int HALF_AREA = 20;  // check 20 degrees wide middle area
  int sumx = 0;
  int collision_count = 0;
  int x;
  *obstacle_dist = 0.0;
  for (x = sick_width / 2 - HALF_AREA; x < sick_width / 2 + HALF_AREA; x++) {
    float range = sick_data[x];
    if (range < 20.0) {
      sumx += x;
      collision_count++;
      *obstacle_dist += range;
    }
  }

  // if no obstacle was detected...
  if (collision_count == 0)
    return UNKNOWN;

  *obstacle_dist = *obstacle_dist / collision_count;
  return ((double)sumx / collision_count / sick_width - 0.5) * sick_fov;
}

void update_display() {
  const double NEEDLE_LENGTH = 50.0;

  // display background
  wb_display_image_paste(display, speedometer_image, 0, 0, false);

  // draw speedometer needle
  double current_speed = wbu_driver_get_current_speed();
  if (isnan(current_speed))
    current_speed = 0.0;
  double alpha = current_speed / 260.0 * 3.72 - 0.27;
  int x = -NEEDLE_LENGTH * cos(alpha);
  int y = -NEEDLE_LENGTH * sin(alpha);
  wb_display_draw_line(display, 100, 95, 100 + x, 95 + y);

  // draw text
  char txt[64];
  sprintf(txt, "GPS coords: %.1f %.1f", gps_coords[X], gps_coords[Z]);
  wb_display_draw_text(display, txt, 10, 130);
  sprintf(txt, "GPS speed:  %.1f", gps_speed);
  wb_display_draw_text(display, txt, 10, 140);
}

void compute_gps_speed() {
  const double *coords = wb_gps_get_values(gps);
  const double speed_ms = wb_gps_get_speed(gps);
  // store into global variables
  gps_speed = speed_ms * 3.6;  // convert from m/s to km/h
  memcpy(gps_coords, coords, sizeof(gps_coords));
}

// Phase II: kinematic bicycle-model yaw reference.
// SHADOW MODE ONLY: this records expected yaw and residual; it does not
// trigger fault detection, braking, or recovery. The reference uses requested
// steering so reduced actuator response can be evaluated against vehicle motion.
void crf_update_yaw_reference() {
  if (!has_gps || !has_gyro) {
    crf_expected_yaw_rate = 0.0;
    crf_yaw_residual = 0.0;
    return;
  }

  const double speed_ms = gps_speed / 3.6;
  crf_expected_yaw_rate =
      -(speed_ms / CRF_BMW_WHEELBASE_M) * tan(crf_requested_steering);
  crf_yaw_residual = crf_gyro_z - crf_expected_yaw_rate;
}

double applyPID(double yellow_line_angle) {
  static double oldValue = 0.0;
  static double integral = 0.0;

  if (PID_need_reset) {
    oldValue = yellow_line_angle;
    integral = 0.0;
    PID_need_reset = false;
  }

  // anti-windup mechanism
  if (signbit(yellow_line_angle) != signbit(oldValue))
    integral = 0.0;

  double diff = yellow_line_angle - oldValue;

  // limit integral
  if (integral < 30 && integral > -30)
    integral += yellow_line_angle;

  oldValue = yellow_line_angle;
  return KP * yellow_line_angle + KI * integral + KD * diff;
}

int main(int argc, char **argv) {
  wbu_driver_init();
  wb_joystick_enable(50);
  // check if there is a SICK and a display
  int j = 0;
  for (j = 0; j < wb_robot_get_number_of_devices(); ++j) {
    WbDeviceTag device = wb_robot_get_device_by_index(j);
    const char *name = wb_device_get_name(device);
    if (strcmp(name, "Sick LMS 291") == 0)
      enable_collision_avoidance = true;
    else if (strcmp(name, "display") == 0)
      enable_display = true;
    else if (strcmp(name, "gps") == 0)
      has_gps = true;
    else if (strcmp(name, "camera") == 0)
      has_camera = true;
    else if (strcmp(name, "gyro") == 0)
      has_gyro = true;
  }

  // camera device
  if (has_camera) {
    camera = wb_robot_get_device("camera");
    wb_camera_enable(camera, TIME_STEP);
    camera_width = wb_camera_get_width(camera);
    camera_height = wb_camera_get_height(camera);
    camera_fov = wb_camera_get_fov(camera);
  }

  // SICK sensor
  if (enable_collision_avoidance) {
    sick = wb_robot_get_device("Sick LMS 291");
    wb_lidar_enable(sick, TIME_STEP);
    sick_width = wb_lidar_get_horizontal_resolution(sick);
    sick_range = wb_lidar_get_max_range(sick);
    sick_fov = wb_lidar_get_fov(sick);
  }

  // initialize gps
  if (has_gps) {
    gps = wb_robot_get_device("gps");
    wb_gps_enable(gps, TIME_STEP);
  }

  // initialize gyroscope for independent angular-velocity telemetry
  if (has_gyro) {
    gyro = wb_robot_get_device("gyro");
    wb_gyro_enable(gyro, TIME_STEP);
    printf("[CRF] Gyro sensor enabled; recording X/Y/Z angular velocity.\n");
  } else {
    printf("[CRF] WARNING: Gyro device named \"gyro\" was not found.\n");
  }

  // initialize display (speedometer)
  if (enable_display) {
    display = wb_robot_get_device("display");
    speedometer_image = wb_display_image_load(display, "speedometer.png");
  }

  // start engine
  if (has_camera)
    set_speed(50.0);  // km/h
  wbu_driver_set_hazard_flashers(true);
  wbu_driver_set_dipped_beams(true);
  wbu_driver_set_antifog_lights(true);
  wbu_driver_set_wiper_mode(SLOW);

  print_help();

  // allow to switch to manual control
  wb_keyboard_enable(TIME_STEP);
  // CRF: Open live dashboard telemetry file
char telemetry_path[1024];
FILE *crf_log = NULL;
if (crf_build_data_path(telemetry_path, sizeof(telemetry_path), "crf_telemetry.csv"))
    crf_log = fopen(telemetry_path, "w");
else
    printf("[CRF] ERROR: Telemetry path is too long. Check CRF_DATA_DIR.\n");

if (crf_log != NULL) {
    fprintf(crf_log,
        "time,speed,requested_steering,applied_steering,steering_error,"
        "gyro_x,gyro_y,gyro_z,expected_yaw_rate,yaw_residual,"
        "fault_detected,recovery_active,safe_state,event\n"
    );
    fflush(crf_log);
    printf("[CRF] Dashboard telemetry connected.\n");
    printf("[CRF] Trial outcome ledger: trial_outcomes.csv\n");
    printf("[CRF] Detection timeout: %.1f s | Recovery timeout: %.1f s\n",
           CRF_FAULT_DETECTION_TIMEOUT_SEC, CRF_RECOVERY_TIMEOUT_SEC);
} else {
    printf("[CRF] ERROR: Could not open dashboard telemetry file.\n");
}

  // main loop
  while (wbu_driver_step() != -1) {
    // get user input
    check_keyboard();
    if (wb_joystick_is_connected()) {
  printf("Axes: %d | Axis 0: %d | Axis 1: %d\n",
         wb_joystick_get_number_of_axes(),
         wb_joystick_get_axis_value(0),
         wb_joystick_get_axis_value(1));
}
    static int i = 0;

    // updates sensors only every TIME_STEP milliseconds
    if (i % (int)(TIME_STEP / wb_robot_get_basic_time_step()) == 0) {
      // read sensors
      const unsigned char *camera_image = NULL;
      const float *sick_data = NULL;
      if (has_camera)
        camera_image = wb_camera_get_image(camera);
      if (enable_collision_avoidance)
        sick_data = wb_lidar_get_range_image(sick);

      if (autodrive && has_camera && !crf_recovery_active && !crf_safe_state) {
        double yellow_line_angle = filter_angle(process_camera_image(camera_image));
        double obstacle_dist;
        double obstacle_angle;
        if (enable_collision_avoidance)
          obstacle_angle = process_sick_data(sick_data, &obstacle_dist);
        else {
          obstacle_angle = UNKNOWN;
          obstacle_dist = 0;
        }

        // avoid obstacles and follow yellow line
        if (enable_collision_avoidance && obstacle_angle != UNKNOWN) {
          // an obstacle has been detected
          wbu_driver_set_brake_intensity(0.0);
          // compute the steering angle required to avoid the obstacle
          double obstacle_steering = steering_angle;
          if (obstacle_angle > 0.0 && obstacle_angle < 0.4)
            obstacle_steering = steering_angle + (obstacle_angle - 0.25) / obstacle_dist;
          else if (obstacle_angle > -0.4)
            obstacle_steering = steering_angle + (obstacle_angle + 0.25) / obstacle_dist;
          double steer = steering_angle;
          // if we see the line we determine the best steering angle to both avoid obstacle and follow the line
          if (yellow_line_angle != UNKNOWN) {
            const double line_following_steering = applyPID(yellow_line_angle);
            if (obstacle_steering > 0 && line_following_steering > 0)
              steer = obstacle_steering > line_following_steering ? obstacle_steering : line_following_steering;
            else if (obstacle_steering < 0 && line_following_steering < 0)
              steer = obstacle_steering < line_following_steering ? obstacle_steering : line_following_steering;
          } else
            PID_need_reset = true;
          // apply the computed required angle
          set_steering_angle(steer);
        } else if (yellow_line_angle != UNKNOWN) {
          // no obstacle has been detected, simply follow the line
          wbu_driver_set_brake_intensity(0.0);
          set_steering_angle(applyPID(yellow_line_angle));
        } else {
          // no obstacle has been detected but we lost the line => we brake and hope to find the line again
          wbu_driver_set_brake_intensity(0.4);
          PID_need_reset = true;
        }
      }

      // CRF fault monitoring
crf_detect_fault();

if (has_gps)
    compute_gps_speed();

// Read all three Gyro axes. The vehicle yaw axis will be identified
// experimentally from turning manoeuvres before it is used for detection.
if (has_gyro) {
    const double *gyro_values = wb_gyro_get_values(gyro);
    if (gyro_values != NULL) {
        crf_gyro_x = gyro_values[0];
        crf_gyro_y = gyro_values[1];
        crf_gyro_z = gyro_values[2];
    }
}

// Calculate model-based yaw reference and residual for offline validation.
// This does NOT alter the existing Phase I detection/recovery logic.
crf_update_yaw_reference();

crf_execute_recovery();
crf_check_trial_timeouts(wb_robot_get_time());
// CRF: Send live telemetry to dashboard
if (crf_log != NULL) {

    const char *event = "NORMAL";

    if (crf_safe_state)
        event = "SAFE_STATE";
    else if (crf_recovery_active)
        event = "RECOVERY";
    else if (crf_fault_detected)
        event = "FAULT_DETECTED";
    else if (crf_trial_active && crf_fault_injected)
        event = "FAULT_INJECTED";

    fprintf(crf_log,
        "%.3f,%.3f,%.3f,%.3f,%.3f,%.6f,%.6f,%.6f,%.6f,%.6f,%d,%d,%d,%s\n",
        wb_robot_get_time(),
        has_gps ? gps_speed : 0.0,
        crf_requested_steering,
        crf_applied_steering,
        fabs(crf_requested_steering - crf_applied_steering),
        has_gyro ? crf_gyro_x : 0.0,
        has_gyro ? crf_gyro_y : 0.0,
        has_gyro ? crf_gyro_z : 0.0,
        has_gps && has_gyro ? crf_expected_yaw_rate : 0.0,
        has_gps && has_gyro ? crf_yaw_residual : 0.0,
        crf_fault_detected,
        crf_recovery_active,
        crf_safe_state,
        event
    );

    fflush(crf_log);
}

if (enable_display)
    update_display();
    }

    ++i;
  }

  // Preserve attempts that were still active when the controller stopped.
  if (crf_trial_active) {
    crf_record_trial_outcome("SIMULATION_INTERRUPTED", wb_robot_get_time(),
        "Controller stopped before a terminal trial outcome was reached");
  }

  // CRF: Close dashboard telemetry file
if (crf_log != NULL) {
    fclose(crf_log);
    printf("[CRF] Dashboard telemetry file closed.\n");
}
  wbu_driver_cleanup();

  return 0;  // ignored
}
