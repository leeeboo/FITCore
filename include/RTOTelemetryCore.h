#ifndef RTO_TELEMETRY_CORE_H
#define RTO_TELEMETRY_CORE_H

/* Swift's value facade uses this internal adapter. The public plug-in ABI in
 * RTOCoreBridge.h remains frozen. Sessions are immutable and share the existing
 * rto_session_retain_v1 / rto_session_release_v1 ownership contract. */
#include "RTOCoreBridge.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef enum RTOCoreSampleFlagV1 {
    RTO_SAMPLE_RECORDING_GAP = 1u << 0,
    RTO_SAMPLE_SYNTHETIC_DISTANCE = 1u << 1,
    RTO_SAMPLE_SOURCE_ALTITUDE = 1u << 2,
    RTO_SAMPLE_ALTITUDE_SEGMENT = 1u << 3,
    RTO_SAMPLE_STARTUP_GCT_TARGET = 1u << 4,
    RTO_SAMPLE_CADENCE_IS_RPM = 1u << 5,
    RTO_SAMPLE_WEATHER_TEMPERATURE = 1u << 6,
    RTO_SAMPLE_WEATHER_HUMIDITY = 1u << 7,
    RTO_SAMPLE_WEATHER_SUMMARY = 1u << 8
} RTOCoreSampleFlagV1;

typedef struct RTOCoreSampleV1 {
    RTOTelemetrySnapshotV6 telemetry;
    uint32_t flags;
    int64_t altitude_segment;
    double source_altitude_m;
    double startup_gct_target_ms;
    int32_t weather_temperature_celsius;
    int32_t weather_humidity_percent;
    /* Input is borrowed only for the call. Output is borrowed from the session
     * and stays valid until that session is released. Copy before releasing. */
    const char *weather_summary;
    size_t weather_summary_byte_count;
} RTOCoreSampleV1;

typedef struct RTOCoreCaloriePointV1 { double elapsed_seconds; double calories; } RTOCoreCaloriePointV1;
typedef struct RTOCoreGeoBoundsV1 {
    double min_latitude; double max_latitude;
    double min_longitude; double max_longitude;
} RTOCoreGeoBoundsV1;
typedef struct RTOCoreParseOptionsV1 {
    bool validate_crc;
    size_t maximum_file_size_bytes;
    size_t maximum_message_count;
} RTOCoreParseOptionsV1;

/* fit_error_kind is 0 on success; otherwise one plus FITErrorKind's documented
 * order: too-small, too-large, nonregular, header-size, signature, truncated,
 * header-CRC, file-CRC, malformed, missing-definition, record-limit,
 * duration-limit, no-records. Offsets/counts contain no user content. */
typedef struct RTOCoreDetailedErrorV1 {
    RTOCoreErrorV1 error;
    uint32_t fit_error_kind;
    size_t offset;
    size_t expected;
    size_t actual;
} RTOCoreDetailedErrorV1;

typedef struct RTOCoreStartupCorrectionV1 {
    double stabilization_elapsed; double target_speed; double ramp_duration;
} RTOCoreStartupCorrectionV1;
typedef struct RTOCoreMotionCorrectionV1 {
    double anchor_elapsed; double stabilization_elapsed;
    double base_speed; double target_speed; double ramp_duration;
} RTOCoreMotionCorrectionV1;

RTO_CORE_EXPORT RTOTelemetrySession *rto_core_parse_bytes_v1(
    const uint8_t *bytes, size_t count, const RTOCoreParseOptionsV1 *options,
    RTOCoreDetailedErrorV1 *out_error);
RTO_CORE_EXPORT RTOTelemetrySession *rto_core_parse_file_v1(
    const char *utf8_path, const RTOCoreParseOptionsV1 *options,
    RTOCoreDetailedErrorV1 *out_error);
/* First valid session sport in file order. Generic (0) is a valid sport. */
RTO_CORE_EXPORT bool rto_series_sport_v1(const RTOTelemetrySession *session, uint8_t *out_sport);
/* Pauses are ordered by recording time. For a wall-clock start, add the
 * durations of all previous pauses to the active start. */
RTO_CORE_EXPORT size_t rto_series_pause_count_v1(const RTOTelemetrySession *session);
RTO_CORE_EXPORT bool rto_series_copy_pause_v1(const RTOTelemetrySession *session,
    size_t index, double *out_active_start, double *out_duration);
/* Empty input creates a valid empty value series, unlike parsing an empty FIT.
 * Normalization and all subsequent sampling remain in the common C++ core. */
RTO_CORE_EXPORT RTOTelemetrySession *rto_series_create_v1(
    const RTOCoreSampleV1 *samples, size_t sample_count,
    const RTOCoreCaloriePointV1 *calorie_points, size_t calorie_count,
    bool estimate_startup_contact_time, RTOCoreErrorV1 *out_error);
RTO_CORE_EXPORT size_t rto_series_sample_count_v1(const RTOTelemetrySession *session);
RTO_CORE_EXPORT bool rto_series_copy_sample_v1(const RTOTelemetrySession *session,
    size_t index, RTOCoreSampleV1 *out_sample);
/* Value-series sampling preserves endpoint elapsed and internal metadata. The
 * old plug-in rto_session_sample_v* clamp contract is unaffected. */
RTO_CORE_EXPORT bool rto_series_sample_v1(const RTOTelemetrySession *session,
    double elapsed, RTOCoreSampleV1 *out_sample);
RTO_CORE_EXPORT double rto_series_duration_v1(const RTOTelemetrySession *session);
RTO_CORE_EXPORT bool rto_series_activity_start_v1(const RTOTelemetrySession *session, double *out_unix_seconds);
RTO_CORE_EXPORT bool rto_series_date_v1(const RTOTelemetrySession *session, double elapsed, double *out_unix_seconds);
RTO_CORE_EXPORT bool rto_series_bounds_v1(const RTOTelemetrySession *session, RTOCoreGeoBoundsV1 *out_bounds);
RTO_CORE_EXPORT bool rto_series_equal_v1(const RTOTelemetrySession *lhs, const RTOTelemetrySession *rhs);
RTO_CORE_EXPORT RTOTelemetrySession *rto_series_trim_v1(const RTOTelemetrySession *session,
    double start_seconds, double end_seconds, bool has_end, RTOCoreErrorV1 *out_error);
RTO_CORE_EXPORT RTOTelemetrySession *rto_series_smooth_altitude_v1(const RTOTelemetrySession *session,
    RTOCoreErrorV1 *out_error);
RTO_CORE_EXPORT RTOTelemetrySession *rto_series_with_utc_offset_v1(const RTOTelemetrySession *session,
    int32_t offset_seconds, bool has_offset, RTOCoreErrorV1 *out_error);
/* Regression-facing value operations call the same functions used by parsing. */
RTO_CORE_EXPORT RTOTelemetrySession *rto_series_correct_running_decelerations_v1(
    const RTOCoreSampleV1 *samples, size_t count, RTOCoreErrorV1 *out_error);
RTO_CORE_EXPORT bool rto_series_startup_correction_v1(const RTOCoreSampleV1 *samples,
    size_t count, RTOCoreStartupCorrectionV1 *out_correction);
RTO_CORE_EXPORT size_t rto_series_motion_corrections_v1(const RTOCoreSampleV1 *samples,
    size_t count, RTOCoreMotionCorrectionV1 *out_corrections, size_t capacity);
RTO_CORE_EXPORT uint16_t rto_fit_crc_v1(const uint8_t *bytes, size_t count);
RTO_CORE_EXPORT bool rto_fit_number_v1(const uint8_t *bytes, size_t count,
    uint8_t base_type, bool big_endian, double *out_value);
RTO_CORE_EXPORT double rto_fit_scaled_value_v1(double value, double scale, double offset);

#ifdef __cplusplus
}
#endif
#endif
