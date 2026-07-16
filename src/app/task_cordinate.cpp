#include "task.h"
#include "app_context.h"
#include "app_types.h"
#include "app_parameters.h"

// Helper function to check if a timestamp is fresh based on the current time and a timeout
static bool isFresh(uint32_t now_ms, uint32_t timestamp_ms, uint32_t timeout_ms)
{
    if (timestamp_ms == 0) return false;
    return static_cast<uint32_t>(now_ms - timestamp_ms) <= timeout_ms;
}

// Helper function to wrap an angle in radians to the range [-pi, pi]
static float wrapPi(float a)
{
    while (a > static_cast<float>(M_PI)) {
        a -= static_cast<float>(2.0 * M_PI);
    }
    while (a < static_cast<float>(-M_PI)) {
        a += static_cast<float>(2.0 * M_PI);
    }
    return a;
}

// Apply GPS correction to the estimated position based on the GPS data and whether encoder delta was used
static void applyGpsCorrection(
    float& est_x_mm,
    float& est_y_mm,
    const GpsData& gps_data,
    bool used_encoder_delta
)
{
    const float gps_x = static_cast<float>(gps_data.x_mm);
    const float gps_y = static_cast<float>(gps_data.y_mm);

    const float dx = gps_x - est_x_mm;
    const float dy = gps_y - est_y_mm;
    const float err = sqrtf(dx * dx + dy * dy);

    // If the encoder delta was not used or deviation between GPPS and estimated position exceeds the threshold, snap to GPS position
    if (!used_encoder_delta || err > GPS_SNAP_ERROR_MM) {
        est_x_mm = gps_x;
        est_y_mm = gps_y;
        return;
    }

    est_x_mm += GPS_CORRECTION_GAIN * dx;
    est_y_mm += GPS_CORRECTION_GAIN * dy;
}

void taskCordinate(void *pvParameters)
{
    const TickType_t xDelay = pdMS_TO_TICKS(100);
    TickType_t xLastWakeTime = xTaskGetTickCount();

    static constexpr bool ALLOW_ZERO_ORIGIN_WITHOUT_GPS = false;
    
    bool estimate_valid = false;

    float est_x_mm = 0.0f;
    float est_y_mm = 0.0f;
    float est_heading_rad = 0.0f;

    bool have_prev_encoder = false;
    EncoderData prev_encoder = {};

    uint32_t last_sensor_used_ms = 0;
    uint32_t observed_origin_revision = coordinate_origin_revision;
    Attitude last_attitude = Unknown;
    const AttitudeData initial_attitude{Unknown, 0};
    xQueueOverwrite(mbx_attitude, &initial_attitude);

    while (true)
    {
        vTaskDelayUntil(&xLastWakeTime, xDelay);

        const uint32_t now_ms = millis();

        if (observed_origin_revision != coordinate_origin_revision) {
            observed_origin_revision = coordinate_origin_revision;
            estimate_valid = false;
            est_x_mm = 0.0f;
            est_y_mm = 0.0f;
            est_heading_rad = 0.0f;
            have_prev_encoder = false;
            prev_encoder = EncoderData{};
            last_sensor_used_ms = 0;
            xQueueReset(mbx_cordinate);
            continue;
        }

        GpsData gps_data = {};
        HeadingData heading_data = {};
        EncoderData encoder_data = {};
        SensorData sensor_data = {};

        const bool has_gps_queue = xQueuePeek(mbx_gps_data, &gps_data, 0) == pdTRUE;

        const bool has_heading_queue = xQueuePeek(mbx_can_heading, &heading_data, 0) == pdTRUE;

        const bool has_encoder_queue = xQueuePeek(mbx_can_encoder, &encoder_data, 0) == pdTRUE;

        const bool sensor_valid =
            xQueuePeek(mbx_can_sensor, &sensor_data, 0) == pdTRUE &&
            isFresh(now_ms, sensor_data.timestamp_ms, SENSOR_DATA_TIMEOUT_MS) &&
            isfinite(sensor_data.acc_z);

        if (sensor_valid) {
            AttitudeData attitude_data{};
            // 加速度はg単位。中間帯では前回値を維持して表裏のチャタリングを防ぐ。
            if (sensor_data.acc_z >= ATTITUDE_Z_THRESHOLD_G)
                last_attitude = UpRight;
            else if (sensor_data.acc_z <= -ATTITUDE_Z_THRESHOLD_G)
                last_attitude = UpInverted;
            attitude_data.attitude = last_attitude;
            attitude_data.timestamp_ms = sensor_data.timestamp_ms;
            xQueueOverwrite(mbx_attitude, &attitude_data);
        }

        const bool gps_valid =
            has_gps_queue &&
            gps_data.is_valid &&
            isFresh(now_ms, gps_data.last_update_time, GPS_DATA_TIMEOUT_MS);

        const bool heading_valid =
            has_heading_queue &&
            isFresh(now_ms, heading_data.timestamp_ms, HEADING_TIMEOUT_MS) &&
            isfinite(heading_data.heading_rad);

        const bool encoder_valid =
            has_encoder_queue &&
            isFresh(now_ms, encoder_data.timestamp_ms, ENCODER_DATA_TIMEOUT_MS);

        uint8_t source_flags = CORD_SRC_NONE;

        if (gps_valid)     source_flags |= CORD_SRC_GPS;
        if (heading_valid) source_flags |= CORD_SRC_HEADING;
        if (encoder_valid) source_flags |= CORD_SRC_ENCODER;

        // first time estimate
        if (!estimate_valid)
        {
            if (gps_valid) {
                est_x_mm = static_cast<float>(gps_data.x_mm);
                est_y_mm = static_cast<float>(gps_data.y_mm);
                est_heading_rad = heading_valid ? wrapPi(heading_data.heading_rad) : 0.0f;
                estimate_valid = true;
                last_sensor_used_ms = now_ms;
            }
            // not using GPS, but allow zero origin if encoder or heading is valid
            // use testing where GPS is not available
            else if(ALLOW_ZERO_ORIGIN_WITHOUT_GPS && (encoder_valid || heading_valid)) {
                est_x_mm = 0.0f;
                est_y_mm = 0.0f;
                est_heading_rad = heading_valid ? wrapPi(heading_data.heading_rad) : 0.0f;
                estimate_valid = true;
                last_sensor_used_ms = now_ms;
            }
            else {
                // no valid data to initialize estimate, skip this iteration
                continue;
            }
            // initialize previous encoder data if available
            if (encoder_valid) {
                prev_encoder = encoder_data;
                have_prev_encoder = true;
            }
        }

        if (heading_valid) {
            est_heading_rad = wrapPi(heading_data.heading_rad);
            last_sensor_used_ms = now_ms;
        }

        bool used_encoder_delta = false;

        if (encoder_valid)
        {
            // first time encoder data, just store it for next iteration
            if (!have_prev_encoder) {
                prev_encoder = encoder_data;
                have_prev_encoder = true;
            }
            else if (encoder_data.timestamp_ms != prev_encoder.timestamp_ms)
            {
                const uint32_t enc_dt_ms = static_cast<uint32_t>(encoder_data.timestamp_ms - prev_encoder.timestamp_ms);
                const int32_t d_left_mm = encoder_data.left_mm - prev_encoder.left_mm;
                const int32_t d_right_mm = encoder_data.right_mm - prev_encoder.right_mm;

                // Check if the encoder delta is plausible based on time and distance thresholds
                const bool delta_plausible = 
                    enc_dt_ms <= MAX_ENCODER_DT_MS &&
                    abs(d_left_mm) <= MAX_ENCODER_DELTA_MM &&
                    abs(d_right_mm) <= MAX_ENCODER_DELTA_MM;

                // If the encoder delta is plausible, update the estimated position and heading
                if (delta_plausible)
                {
                    const float d_center_mm = 0.5f * (static_cast<float>(d_left_mm) + static_cast<float>(d_right_mm));
                    // If heading is valid, use it to update position.
                    if (heading_valid)
                    {
                        est_x_mm += d_center_mm * cosf(est_heading_rad);
                        est_y_mm += d_center_mm * sinf(est_heading_rad);
                    }
                    // If heading is not valid, use encoder delta to estimate 
                    else
                    {
                        const float d_theta = (static_cast<float>(d_right_mm) - static_cast<float>(d_left_mm)) / CORD_TRACK_WIDTH_MM;
                        const float heading_mid = wrapPi(est_heading_rad + 0.5f * d_theta);
                        est_x_mm += d_center_mm * cosf(heading_mid);
                        est_y_mm += d_center_mm * sinf(heading_mid);
                        est_heading_rad = wrapPi(est_heading_rad + d_theta);
                    }
                    used_encoder_delta = true;
                    last_sensor_used_ms = now_ms;
                }
                prev_encoder = encoder_data;
            }
        }
        else
        {
            have_prev_encoder = false;
        }
        // If GPS is valid, apply GPS correction to the estimated position
        if (gps_valid)
        {
            applyGpsCorrection(est_x_mm, est_y_mm, gps_data, used_encoder_delta);
            last_sensor_used_ms = now_ms;
        }
        // If neither GPS nor heading is valid, and encoder delta was not used, check if we should hold the last known position
        if (!gps_valid && !heading_valid && !used_encoder_delta)
        {
            if (static_cast<uint32_t>(now_ms - last_sensor_used_ms) > HOLD_OUTPUT_MS) {
                continue;
            }
            source_flags |= CORD_SRC_HOLD;
        }

        Cordinate out = {};
        out.x_mm = static_cast<int32_t>(lroundf(est_x_mm));
        out.y_mm = static_cast<int32_t>(lroundf(est_y_mm));
        out.heading_rad = wrapPi(est_heading_rad);
        out.source_flags = source_flags;
        out.gps_x_mm = gps_valid ? gps_data.x_mm : 0;
        out.gps_y_mm = gps_valid ? gps_data.y_mm : 0;
        out.encoder_left_mm = encoder_valid ? encoder_data.left_mm : 0;
        out.encoder_right_mm = encoder_valid ? encoder_data.right_mm : 0;
        out.timestamp_ms = now_ms;

        xQueueOverwrite(mbx_cordinate, &out);
    }
}
