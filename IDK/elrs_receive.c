#include <stdio.h>
#include <stdint.h>
#include <math.h>

#include "Drivers/elrs_receive.h"
#include "main.h"
#include "stm32f4xx_hal.h"
#include "stm32f4xx_hal_uart.h"
#include "stm32f4xx_hal_dma.h"

#include <string.h>

extern UART_HandleTypeDef huart1;

#define CRSF_DMA_BUFFER_SIZE 64

uint8_t crsf_dma_buffer[CRSF_DMA_BUFFER_SIZE];

uint16_t crsf_channels[12];

void init_elrs_receive(void)
{
	HAL_UART_Receive_DMA(&huart1, crsf_dma_buffer, CRSF_DMA_BUFFER_SIZE);
	__HAL_UART_ENABLE_IT(&huart1, UART_IT_IDLE);
}

void parse_channels(const uint8_t *payload) {
  crsf_channels[0]  = (payload[0] | ((uint16_t)payload[1] << 8)) & 0x07FF;
  crsf_channels[1]  = ((payload[1] >> 3) | ((uint16_t)payload[2] << 5)) & 0x07FF;
  crsf_channels[2]  = ((payload[2] >> 6) | ((uint16_t)payload[3] << 2) | ((uint16_t)payload[4] << 10)) & 0x07FF;
  crsf_channels[3]  = ((payload[4] >> 1) | ((uint16_t)payload[5] << 7)) & 0x07FF;
  crsf_channels[4]  = ((payload[5] >> 4) | ((uint16_t)payload[6] << 4)) & 0x07FF;
  crsf_channels[5]  = ((payload[6] >> 7) | ((uint16_t)payload[7] << 1) | ((uint16_t)payload[8] << 9)) & 0x07FF;
  crsf_channels[6]  = ((payload[8] >> 2) | ((uint16_t)payload[9] << 6)) & 0x07FF;
  crsf_channels[7]  = ((payload[9] >> 5) | ((uint16_t)payload[10] << 3)) & 0x07FF;
  crsf_channels[8]  = (payload[11] | ((uint16_t)payload[12] << 8)) & 0x07FF;
  crsf_channels[9]  = ((payload[12] >> 3) | ((uint16_t)payload[13] << 5)) & 0x07FF;
  crsf_channels[10] = ((payload[13] >> 6) | ((uint16_t)payload[14] << 2) | ((uint16_t)payload[15] << 10)) & 0x07FF;
  crsf_channels[11] = ((payload[15] >> 1) | ((uint16_t)payload[16] << 7)) & 0x07FF;
}

uint8_t crc8(const uint8_t *data, uint8_t len) {
  uint8_t crc = 0;
  for (uint8_t i = 0; i < len; i++) {
	  crc ^= data[i];
	  for (uint8_t j = 0; j < 8; j++) {
		  if (crc & 0x80)
			  crc = (crc << 1) ^ 0xD5;
		  else
			  crc <<= 1;
	  }
  }
  return crc;
}


uint16_t crsf_to_dshot(uint16_t crsf_val) {
    if (crsf_val < 172) crsf_val = 172;
    if (crsf_val > 1811) crsf_val = 1811;

    return 48 + ((crsf_val - 172) * (2047 - 48)) / (1811 - 172);
}

void parse_crsf_dma_buffer(uint8_t *buf, uint8_t len)
{
    for (int i = 0; i < len; /* i incremented inside */ ) {
        if (i + 1 >= len) break; // Not enough bytes for Sync + Length

        if (buf[i] == 0xC8) { // SYNC byte found
            uint8_t frame_length = buf[i + 1]; // Length field (Type + Payload + CRC)

            if (frame_length < 2 || frame_length > 64) { // Invalid length
                i++;
                continue;
            }

            uint16_t total_frame_size = 1 + 1 + frame_length; // Sync + Length + (Type+Payload+CRC)

            if (i + total_frame_size > len) { // Frame doesn't fit buffer
                break;
            }

            uint8_t type_byte = buf[i + 2];

            if (type_byte == 0x16) { // RC Channels frame
                uint8_t *crc_calc_start_ptr = &buf[i + 2]; // Type byte start for CRC
                uint8_t crc_calc_len = frame_length - 1;   // Length for CRC (Type + Payload)

                uint8_t crc_expected = buf[i + total_frame_size - 1]; // Last byte is CRC

                if (crc8(crc_calc_start_ptr, crc_calc_len) == crc_expected) {
                    uint8_t *channels_payload_ptr = &buf[i + 3];

                    parse_channels(channels_payload_ptr);

                    i += total_frame_size; // Move past this frame
                    continue;
                }
            }
            i++; // CRC mismatch or not type 0x16, move to next byte to resync
        } else {
            i++; // Not a SYNC byte, move to next
        }
    }
}


void CRSF_UART_IdleHandler(void) {
    if (__HAL_UART_GET_FLAG(&huart1, UART_FLAG_IDLE)) {
        __HAL_UART_CLEAR_IDLEFLAG(&huart1);
        HAL_UART_DMAStop(&huart1);
        int len = CRSF_DMA_BUFFER_SIZE - __HAL_DMA_GET_COUNTER(huart1.hdmarx);
        parse_crsf_dma_buffer(crsf_dma_buffer, len);
        HAL_UART_Receive_DMA(&huart1, crsf_dma_buffer, CRSF_DMA_BUFFER_SIZE);
    }
}


void print_crsf_to_dshot_values(void) {
    for (int i = 0; i < 6; i++) {
        uint16_t dshot_val = crsf_to_dshot(crsf_channels[i]);
        printf("CH%02d: %4d -> DShot: %4d\r\n", i + 1, crsf_channels[i], dshot_val);
    }
    printf("\r\n");
}


// --- Helper Mapping Function ---
float map_crsf_channel(float value, float in_min, float in_max, float out_min, float out_max) {
    // Clamp the input value to its defined range to prevent out-of-bounds mapping
    value = fmaxf(in_min, fminf(in_max, value));
    return (value - in_min) * (out_max - out_min) / (in_max - in_min) + out_min;
}

// --- CRSF Channel Conversion Functions ---

float convert_crsf_roll_pitch(uint16_t crsf_value) {
    // Map from CRSF range (172-1811) to angle range (-MAX_ROLL_PITCH_ANGLE_RAD to +MAX_ROLL_PITCH_ANGLE_RAD)
    // Note: Roll/Pitch are typically centered, so 992 maps to 0.
    float mapped_value = map_crsf_channel(
        (float)crsf_value,
        CRSF_MIN_VALUE,
        CRSF_MAX_VALUE,
        -MAX_ROLL_PITCH_ANGLE_DEG * DEG2RAD, // Output min: negative max angle in radians
        MAX_ROLL_PITCH_ANGLE_DEG * DEG2RAD   // Output max: positive max angle in radians
    );
    return mapped_value;
}

float convert_crsf_yaw(uint16_t crsf_value) {
    // Map from CRSF range (172-1811) to angular rate range (-MAX_YAW_RATE_RAD_S to +MAX_YAW_RATE_RAD_S)
    // Note: Yaw rate is also centered, so 992 maps to 0.
    float mapped_value = map_crsf_channel(
        (float)crsf_value,
        CRSF_MIN_VALUE,
        CRSF_MAX_VALUE,
        -MAX_YAW_RATE_DEG_S * DEG2RAD, // Output min: negative max rate in radians/second
        MAX_YAW_RATE_DEG_S * DEG2RAD   // Output max: positive max rate in radians/second
    );
    return mapped_value;
}

float convert_crsf_throttle(uint16_t crsf_value) {
    // Map from CRSF range (172-1811) to throttle range (0.0 to 1.0)
    // Note: Throttle is usually from min stick to max stick, not centered.
    float mapped_value = map_crsf_channel(
        (float)crsf_value,
        CRSF_MIN_VALUE,
        CRSF_MAX_VALUE,
        0.0f, // Output min: 0.0 (motors off)
        1.0f  // Output max: 1.0 (full throttle)
    );
    return mapped_value;
}

