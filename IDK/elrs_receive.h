/*
 * elrs_receive.h
 *
 *  Created on: Jul 5, 2025
 *      Author: larsdietzel
 */

#ifndef INC_ELRS_RECEIVE_H_
#define INC_ELRS_RECEIVE_H_

#ifndef DEG2RAD
#define DEG2RAD (M_PI / 180.0f)
#endif
#ifndef RAD2DEG
#define RAD2DEG (180.0f / M_PI)
#endif

void print_crsf_to_dshot_values(void);

void init_elrs_receive(void);

uint16_t crsf_to_dshot(uint16_t crsf_val);

extern uint16_t crsf_channels[];

// Define CRSF channel value constants
#define CRSF_MIN_VALUE      172.0f
#define CRSF_CENTER_VALUE   992.0f
#define CRSF_MAX_VALUE      1811.0f

// Define desired maximum angles/rates for control
#define MAX_ROLL_PITCH_ANGLE_DEG 30.0f // Max angle for roll/pitch in degrees
#define MAX_YAW_RATE_DEG_S       200.0f // Max yaw rate in degrees/second

/**
 * @brief Maps a value from one range to another.
 * @param value The input value to map.
 * @param in_min The minimum value of the input range.
 * @param in_max The maximum value of the input range.
 * @param out_min The minimum value of the output range.
 * @param out_max The maximum value of the output range.
 * @return The mapped value.
 */
float map_crsf_channel(float value, float in_min, float in_max, float out_min, float out_max);

/**
 * @brief Converts CRSF channel value for Roll or Pitch into radians.
 * Maps CRSF_MIN_VALUE to -MAX_ROLL_PITCH_ANGLE_DEG_RAD,
 * CRSF_CENTER_VALUE to 0, CRSF_MAX_VALUE to +MAX_ROLL_PITCH_ANGLE_DEG_RAD.
 * @param crsf_value The raw 16-bit CRSF channel value.
 * @return The angle in radians.
 */
float convert_crsf_roll_pitch(uint16_t crsf_value);

/**
 * @brief Converts CRSF channel value for Yaw into radians/second.
 * Maps CRSF_MIN_VALUE to -MAX_YAW_RATE_DEG_S_RAD_S,
 * CRSF_CENTER_VALUE to 0, CRSF_MAX_VALUE to +MAX_YAW_RATE_DEG_S_RAD_S.
 * @param crsf_value The raw 16-bit CRSF channel value.
 * @return The angular velocity in radians/second.
 */
float convert_crsf_yaw(uint16_t crsf_value);

/**
 * @brief Converts CRSF channel value for Throttle into a 0.0 to 1.0 range.
 * Maps CRSF_MIN_VALUE to 0.0, CRSF_MAX_VALUE to 1.0.
 * @param crsf_value The raw 16-bit CRSF channel value.
 * @return The normalized throttle value (0.0 to 1.0).
 */
float convert_crsf_throttle(uint16_t crsf_value);

uint8_t crc8(const uint8_t *data, uint8_t len);

#endif /* INC_ELRS_RECEIVE_H_ */
