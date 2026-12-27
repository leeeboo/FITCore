#ifndef RTO_CORE_BRIDGE_H
#define RTO_CORE_BRIDGE_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#if defined(_WIN32)
#define RTO_CORE_EXPORT __declspec(dllexport)
#else
#define RTO_CORE_EXPORT __attribute__((visibility("default")))
#endif

#ifdef __cplusplus
extern "C" {
#endif

#define RTO_CORE_ABI_VERSION 1u
#define RTO_CORE_SNAPSHOT_ABI_VERSION_V2 2u
#define RTO_CORE_SNAPSHOT_ABI_VERSION_V3 3u
#define RTO_CORE_SNAPSHOT_ABI_VERSION_V4 4u
#define RTO_CORE_SNAPSHOT_ABI_VERSION_V5 5u
#define RTO_CORE_SNAPSHOT_ABI_VERSION_V6 6u
#define RTO_CORE_SNAPSHOT_ABI_VERSION_V7 7u
#define RTO_CORE_ERROR_MESSAGE_CAPACITY 256u

typedef struct RTOTelemetrySession RTOTelemetrySession;

typedef enum RTOValidFieldV1 {
    RTO_VALID_ELAPSED_SECONDS = UINT64_C(1) << 0,
    RTO_VALID_SPEED_MPS = UINT64_C(1) << 1,
    RTO_VALID_DISTANCE_M = UINT64_C(1) << 2,
    RTO_VALID_LATITUDE = UINT64_C(1) << 3,
    RTO_VALID_LONGITUDE = UINT64_C(1) << 4,
    RTO_VALID_HEART_RATE_BPM = UINT64_C(1) << 5,
    RTO_VALID_CADENCE_SPM = UINT64_C(1) << 6,
    /* Cadence uses the existing cadence_spm slot, with exactly one unit bit.
       Old readers ignore RPM rather than interpreting it as SPM. No ABI resize. */
    RTO_VALID_CADENCE_RPM = UINT64_C(1) << 26,
    RTO_VALID_POWER_WATTS = UINT64_C(1) << 7,
    RTO_VALID_ALTITUDE_M = UINT64_C(1) << 8,
    RTO_VALID_TOTAL_ASCENT_M = UINT64_C(1) << 9
} RTOValidFieldV1;

typedef struct RTOTelemetrySnapshotV1 {
    uint32_t abi_version;
    uint32_t struct_size;
    uint64_t valid_fields;
    double elapsed_seconds;
    double speed_mps;
    double distance_m;
    double latitude;
    double longitude;
    double altitude_m;
    double total_ascent_m;
    int32_t heart_rate_bpm;
    int32_t cadence_spm;
    int32_t power_watts;
    int32_t reserved_i32;
} RTOTelemetrySnapshotV1;

/* V2 additions. V1 symbols and layout stay frozen. */
typedef enum RTOValidFieldV2 {
    RTO_VALID_TOTAL_CALORIES = UINT64_C(1) << 10,
    RTO_VALID_TIMESTAMP_UNIX_SECONDS = UINT64_C(1) << 11
} RTOValidFieldV2;

/* Prefix matches RTOTelemetrySnapshotV1 byte for byte; V2 appends fields. */
typedef struct RTOTelemetrySnapshotV2 {
    uint32_t abi_version;
    uint32_t struct_size;
    uint64_t valid_fields;
    double elapsed_seconds;
    double speed_mps;
    double distance_m;
    double latitude;
    double longitude;
    double altitude_m;
    double total_ascent_m;
    int32_t heart_rate_bpm;
    int32_t cadence_spm;
    int32_t power_watts;
    int32_t reserved_i32;
    double total_calories;
    double timestamp_unix_seconds;
} RTOTelemetrySnapshotV2;

/* V3 appends the standard FIT record temperature. V1/V2 stay frozen. */
typedef enum RTOValidFieldV3 {
    RTO_VALID_TEMPERATURE_CELSIUS = UINT64_C(1) << 12
} RTOValidFieldV3;

typedef struct RTOTelemetrySnapshotV3 {
    uint32_t abi_version;
    uint32_t struct_size;
    uint64_t valid_fields;
    double elapsed_seconds;
    double speed_mps;
    double distance_m;
    double latitude;
    double longitude;
    double altitude_m;
    double total_ascent_m;
    int32_t heart_rate_bpm;
    int32_t cadence_spm;
    int32_t power_watts;
    int32_t reserved_i32;
    double total_calories;
    double timestamp_unix_seconds;
    int32_t temperature_celsius;
    int32_t reserved_i32_v3;
} RTOTelemetrySnapshotV3;

/* V4 appends running dynamics and Stryd developer fields. Bits 13 and 14 are
 * intentionally unused here because existing renderer code reserves them. */
typedef enum RTOValidFieldV4 {
    RTO_VALID_VERTICAL_OSCILLATION_CM = UINT64_C(1) << 15,
    RTO_VALID_GROUND_CONTACT_TIME_MS = UINT64_C(1) << 16,
    RTO_VALID_GROUND_CONTACT_TIME_PERCENT = UINT64_C(1) << 17,
    RTO_VALID_GROUND_CONTACT_TIME_BALANCE_PERCENT = UINT64_C(1) << 18,
    RTO_VALID_VERTICAL_RATIO_PERCENT = UINT64_C(1) << 19,
    RTO_VALID_RESPIRATION_RATE_BREATHS_PER_MINUTE = UINT64_C(1) << 20,
    RTO_VALID_STEP_SPEED_LOSS_PERCENT = UINT64_C(1) << 21,
    RTO_VALID_FORM_POWER_WATTS = UINT64_C(1) << 22,
    RTO_VALID_AIR_POWER_WATTS = UINT64_C(1) << 23,
    RTO_VALID_LEG_SPRING_STIFFNESS_KN_PER_M = UINT64_C(1) << 24
} RTOValidFieldV4;

/* Prefix matches RTOTelemetrySnapshotV3 byte for byte; V4 appends fields. */
typedef struct RTOTelemetrySnapshotV4 {
    uint32_t abi_version;
    uint32_t struct_size;
    uint64_t valid_fields;
    double elapsed_seconds;
    double speed_mps;
    double distance_m;
    double latitude;
    double longitude;
    double altitude_m;
    double total_ascent_m;
    int32_t heart_rate_bpm;
    int32_t cadence_spm;
    int32_t power_watts;
    int32_t reserved_i32;
    double total_calories;
    double timestamp_unix_seconds;
    int32_t temperature_celsius;
    int32_t reserved_i32_v3;
    double vertical_oscillation_cm;
    double ground_contact_time_ms;
    double ground_contact_time_percent;
    double ground_contact_time_balance_percent;
    double vertical_ratio_percent;
    double respiration_rate_breaths_per_minute;
    double step_speed_loss_percent;
    int32_t form_power_watts;
    int32_t air_power_watts;
    double leg_spring_stiffness_kn_per_m;
} RTOTelemetrySnapshotV4;

/* V5 appends the standard FIT record step length. V1-V4 stay frozen. */
typedef enum RTOValidFieldV5 {
    RTO_VALID_STEP_LENGTH_M = UINT64_C(1) << 25
} RTOValidFieldV5;

/* Prefix matches RTOTelemetrySnapshotV4 byte for byte; V5 appends fields. */
typedef struct RTOTelemetrySnapshotV5 {
    uint32_t abi_version;
    uint32_t struct_size;
    uint64_t valid_fields;
    double elapsed_seconds;
    double speed_mps;
    double distance_m;
    double latitude;
    double longitude;
    double altitude_m;
    double total_ascent_m;
    int32_t heart_rate_bpm;
    int32_t cadence_spm;
    int32_t power_watts;
    int32_t reserved_i32;
    double total_calories;
    double timestamp_unix_seconds;
    int32_t temperature_celsius;
    int32_t reserved_i32_v3;
    double vertical_oscillation_cm;
    double ground_contact_time_ms;
    double ground_contact_time_percent;
    double ground_contact_time_balance_percent;
    double vertical_ratio_percent;
    double respiration_rate_breaths_per_minute;
    double step_speed_loss_percent;
    int32_t form_power_watts;
    int32_t air_power_watts;
    double leg_spring_stiffness_kn_per_m;
    double step_length_m;
} RTOTelemetrySnapshotV5;

/* V6 appends separately identified Stryd power. V1-V5 stay frozen. */
typedef enum RTOValidFieldV6 {
    RTO_VALID_STRYD_POWER_WATTS = UINT64_C(1) << 27
} RTOValidFieldV6;

typedef struct RTOTelemetrySnapshotV6 {
    uint32_t abi_version;
    uint32_t struct_size;
    uint64_t valid_fields;
    double elapsed_seconds;
    double speed_mps;
    double distance_m;
    double latitude;
    double longitude;
    double altitude_m;
    double total_ascent_m;
    int32_t heart_rate_bpm;
    int32_t cadence_spm;
    int32_t power_watts;
    int32_t reserved_i32;
    double total_calories;
    double timestamp_unix_seconds;
    int32_t temperature_celsius;
    int32_t reserved_i32_v3;
    double vertical_oscillation_cm;
    double ground_contact_time_ms;
    double ground_contact_time_percent;
    double ground_contact_time_balance_percent;
    double vertical_ratio_percent;
    double respiration_rate_breaths_per_minute;
    double step_speed_loss_percent;
    int32_t form_power_watts;
    int32_t air_power_watts;
    double leg_spring_stiffness_kn_per_m;
    double step_length_m;
    int32_t stryd_power_watts;
    int32_t reserved_i32_v6;
} RTOTelemetrySnapshotV6;

/* V7 retains the standard record temperature and appends both Stryd readings. */
typedef enum RTOValidFieldV7 {
    RTO_VALID_STRYD_TEMPERATURE_CELSIUS = UINT64_C(1) << 28,
    RTO_VALID_STRYD_HUMIDITY_PERCENT = UINT64_C(1) << 29
} RTOValidFieldV7;

typedef struct RTOTelemetrySnapshotV7 {
    uint32_t abi_version;
    uint32_t struct_size;
    uint64_t valid_fields;
    double elapsed_seconds;
    double speed_mps;
    double distance_m;
    double latitude;
    double longitude;
    double altitude_m;
    double total_ascent_m;
    int32_t heart_rate_bpm;
    int32_t cadence_spm;
    int32_t power_watts;
    int32_t reserved_i32;
    double total_calories;
    double timestamp_unix_seconds;
    int32_t temperature_celsius;
    int32_t reserved_i32_v3;
    double vertical_oscillation_cm;
    double ground_contact_time_ms;
    double ground_contact_time_percent;
    double ground_contact_time_balance_percent;
    double vertical_ratio_percent;
    double respiration_rate_breaths_per_minute;
    double step_speed_loss_percent;
    int32_t form_power_watts;
    int32_t air_power_watts;
    double leg_spring_stiffness_kn_per_m;
    double step_length_m;
    int32_t stryd_power_watts;
    int32_t reserved_i32_v6;
    int32_t stryd_temperature_celsius;
    int32_t stryd_humidity_percent;
} RTOTelemetrySnapshotV7;

typedef struct RTORoutePointV1 {
    double elapsed_seconds;
    double latitude;
    double longitude;
} RTORoutePointV1;

typedef enum RTOAltitudePointValidFieldV1 {
    RTO_ALTITUDE_POINT_VALID_ALTITUDE_M = UINT32_C(1) << 0
} RTOAltitudePointValidFieldV1;

/* Wall elapsed includes timer pauses; active elapsed matches snapshot sampling. */
typedef struct RTOAltitudePointV1 {
    double wall_elapsed_seconds;
    double active_elapsed_seconds;
    double altitude_m;
    uint32_t valid_fields;
    uint32_t reserved_u32;
} RTOAltitudePointV1;

typedef enum RTOAltitudePointValidFieldV2 {
    RTO_ALTITUDE_POINT_V2_VALID_ALTITUDE_M = UINT32_C(1) << 0,
    RTO_ALTITUDE_POINT_V2_VALID_DISTANCE_M = UINT32_C(1) << 1
} RTOAltitudePointValidFieldV2;

/* V2 preserves the complete 32-byte V1 prefix and appends normalized
 * cumulative distance for the altitude profile's horizontal axis. */
typedef struct RTOAltitudePointV2 {
    double wall_elapsed_seconds;
    double active_elapsed_seconds;
    double altitude_m;
    uint32_t valid_fields;
    uint32_t reserved_u32;
    double distance_m;
} RTOAltitudePointV2;

typedef enum RTOCoreErrorCodeV1 {
    RTO_CORE_ERROR_NONE = 0,
    RTO_CORE_ERROR_INVALID_ARGUMENT = 1,
    RTO_CORE_ERROR_FILE_MISSING = 2,
    RTO_CORE_ERROR_PERMISSION_DENIED = 3,
    RTO_CORE_ERROR_INVALID_FIT = 4,
    RTO_CORE_ERROR_CRC_MISMATCH = 5,
    RTO_CORE_ERROR_NO_USABLE_RECORDS = 6,
    RTO_CORE_ERROR_MESSAGE_LIMIT = 7,
    RTO_CORE_ERROR_DURATION_LIMIT = 8,
    RTO_CORE_ERROR_CHAINED_FIT = 9,
    RTO_CORE_ERROR_INTERNAL = 100
} RTOCoreErrorCodeV1;

typedef struct RTOCoreErrorV1 {
    uint32_t abi_version;
    uint32_t struct_size;
    int32_t code;
    char message[RTO_CORE_ERROR_MESSAGE_CAPACITY];
} RTOCoreErrorV1;

RTO_CORE_EXPORT RTOTelemetrySession *rto_session_create_v1(
    const char *utf8_path,
    RTOCoreErrorV1 *out_error);
/* Synchronously parses borrowed bytes; the caller keeps them valid until this
 * call returns. No filesystem access. Same 128 MiB, FIT bounds and CRC checks
 * as file loading. Null bytes are invalid; empty input is invalid FIT. */
RTO_CORE_EXPORT RTOTelemetrySession *rto_session_create_from_bytes_v1(
    const uint8_t *bytes,
    size_t byte_count,
    RTOCoreErrorV1 *out_error);
RTO_CORE_EXPORT void rto_session_retain_v1(RTOTelemetrySession *session);
RTO_CORE_EXPORT void rto_session_release_v1(RTOTelemetrySession *session);
RTO_CORE_EXPORT double rto_session_duration_v1(
    const RTOTelemetrySession *session);
/* Union of validity bits present anywhere in the normalized FIT session.
 * Query once when acquiring a FIT, never per frame. */
RTO_CORE_EXPORT uint64_t rto_session_available_fields_v1(
    const RTOTelemetrySession *session);
/* Sparse, current FIT weather_conditions at an absolute timestamp. The returned
 * mask uses RTO_VALID_TEMPERATURE_CELSIUS and RTO_VALID_FIT_HUMIDITY_PERCENT.
 * A missing reading clears its bit. V1-V7 snapshot layouts stay frozen. */
/* V7 retains the legacy SPM slot. This additional flag indicates the
 * conversion is inferred, so new readers can show the original cadence. */
#define RTO_CADENCE_SPORT_UNSPECIFIED (UINT64_C(1) << 31)
/* Metadata only, returned by rto_session_available_fields_v1. */
#define RTO_SESSION_INDEX_TIME (UINT64_C(1) << 32)
#define RTO_SESSION_PARTIAL_TIME (UINT64_C(1) << 33)
#define RTO_VALID_FIT_HUMIDITY_PERCENT (UINT64_C(1) << 30)
RTO_CORE_EXPORT uint64_t rto_session_fit_weather_v1(
    const RTOTelemetrySession *session, double timestamp_unix_seconds,
    int32_t *out_temperature_celsius, int32_t *out_humidity_percent);
/* The nearest reading for each field within one hour. Timestamps are UTC Unix
 * seconds and zero when absent. The V1 six-hour compatibility window is unchanged. */
RTO_CORE_EXPORT uint64_t rto_session_fit_weather_v2(
    const RTOTelemetrySession *session, double timestamp_unix_seconds,
    int32_t *out_temperature_celsius, int32_t *out_humidity_percent,
    double *out_temperature_timestamp, double *out_humidity_timestamp);
RTO_CORE_EXPORT bool rto_session_sample_v1(
    const RTOTelemetrySession *session,
    double elapsed_seconds,
    RTOTelemetrySnapshotV1 *out_snapshot,
    RTOCoreErrorV1 *out_error);

RTO_CORE_EXPORT bool rto_session_sample_v2(
    const RTOTelemetrySession *session,
    double elapsed_seconds,
    RTOTelemetrySnapshotV2 *out_snapshot,
    RTOCoreErrorV1 *out_error);

RTO_CORE_EXPORT bool rto_session_sample_v3(
    const RTOTelemetrySession *session,
    double elapsed_seconds,
    RTOTelemetrySnapshotV3 *out_snapshot,
    RTOCoreErrorV1 *out_error);

RTO_CORE_EXPORT bool rto_session_sample_v4(
    const RTOTelemetrySession *session,
    double elapsed_seconds,
    RTOTelemetrySnapshotV4 *out_snapshot,
    RTOCoreErrorV1 *out_error);

RTO_CORE_EXPORT bool rto_session_sample_v5(
    const RTOTelemetrySession *session,
    double elapsed_seconds,
    RTOTelemetrySnapshotV5 *out_snapshot,
    RTOCoreErrorV1 *out_error);

RTO_CORE_EXPORT bool rto_session_sample_v6(
    const RTOTelemetrySession *session,
    double elapsed_seconds,
    RTOTelemetrySnapshotV6 *out_snapshot,
    RTOCoreErrorV1 *out_error);

RTO_CORE_EXPORT bool rto_session_sample_v7(
    const RTOTelemetrySession *session,
    double elapsed_seconds,
    RTOTelemetrySnapshotV7 *out_snapshot,
    RTOCoreErrorV1 *out_error);

/* Same V7 layout. Both times are relative to activity start, before clip
 * trimming. The wall clock selects the side of a collapsed timer pause. */
RTO_CORE_EXPORT bool rto_session_sample_mapped_v7(
    const RTOTelemetrySession *session, double active_seconds, double wall_seconds,
    RTOTelemetrySnapshotV7 *out_snapshot, RTOCoreErrorV1 *out_error);

/* Route points contain only samples whose latitude and longitude are both
 * valid and finite, in non-decreasing elapsed order. Copy once when a session
 * is acquired; do not call per frame. */
RTO_CORE_EXPORT size_t rto_session_route_point_count_v1(
    const RTOTelemetrySession *session);

/* Sets *out_count to the total point count even when the copy fails so the
 * caller can size a retry buffer. Fails unless capacity covers every point;
 * an empty route succeeds without a buffer. */
RTO_CORE_EXPORT bool rto_session_copy_route_points_v1(
    const RTOTelemetrySession *session,
    RTORoutePointV1 *out_points,
    size_t capacity,
    size_t *out_count,
    RTOCoreErrorV1 *out_error);

/* Wall duration and altitude timeline are copied once when a session is
 * acquired. Pause-end hold points map wall time back to active time without
 * interpolation across pauses; V2 additionally provides cumulative distance
 * for distance-axis altitude profiles. */
RTO_CORE_EXPORT double rto_session_wall_duration_v1(
    const RTOTelemetrySession *session);
/* Activity-local UTC offset in seconds, copied once at load. Returns false
 * for missing/invalid metadata or arguments; zero is a valid UTC offset.
 * Clears a non-null output on failure. Existing snapshot layouts are unchanged. */
RTO_CORE_EXPORT bool rto_session_file_utc_offset_v1(
    const RTOTelemetrySession *session, int32_t *out_offset_seconds);
RTO_CORE_EXPORT size_t rto_session_altitude_point_count_v1(
    const RTOTelemetrySession *session);
RTO_CORE_EXPORT bool rto_session_copy_altitude_points_v1(
    const RTOTelemetrySession *session,
    RTOAltitudePointV1 *out_points,
    size_t capacity,
    size_t *out_count,
    RTOCoreErrorV1 *out_error);
RTO_CORE_EXPORT bool rto_session_copy_altitude_points_v2(
    const RTOTelemetrySession *session,
    RTOAltitudePointV2 *out_points,
    size_t capacity,
    size_t *out_count,
    RTOCoreErrorV1 *out_error);

#ifdef __cplusplus
}
#endif

#endif
