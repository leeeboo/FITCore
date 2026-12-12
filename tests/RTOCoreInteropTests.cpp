#include "RTOTelemetryCore.h"

#include <array>
#include <cassert>
#include <cmath>
#include <chrono>
#include <filesystem>
#include <fstream>
#include <cstdint>
#include <cstring>
#include <iostream>
#include <string>
#include <thread>
#include <vector>

namespace {

struct SessionOwner {
    RTOTelemetrySession *value;
    explicit SessionOwner(RTOTelemetrySession *session) : value(session) { assert(value); }
    ~SessionOwner() { rto_session_release_v1(value); }
    SessionOwner(const SessionOwner &) = delete;
    SessionOwner &operator=(const SessionOwner &) = delete;
};

RTOCoreSampleV1 sample(double elapsed, double distance = 0.0, double speed = 3.0) {
    RTOCoreSampleV1 result{};
    auto &v = result.telemetry;
    v.abi_version = RTO_CORE_SNAPSHOT_ABI_VERSION_V6;
    v.struct_size = sizeof(v);
    v.valid_fields = RTO_VALID_ELAPSED_SECONDS | RTO_VALID_DISTANCE_M | RTO_VALID_SPEED_MPS;
    v.elapsed_seconds = elapsed;
    v.distance_m = distance;
    v.speed_mps = speed;
    return result;
}

void close(double actual, double expected, double tolerance = 1e-8) {
    assert(std::isfinite(actual));
    assert(std::abs(actual - expected) <= tolerance);
}

RTOCoreSampleV1 at(const SessionOwner &session, double elapsed) {
    RTOCoreSampleV1 result{};
    assert(rto_series_sample_v1(session.value, elapsed, &result));
    return result;
}

void append16(std::vector<std::uint8_t> &bytes, std::uint16_t value) {
    bytes.push_back(static_cast<std::uint8_t>(value & 0xffu));
    bytes.push_back(static_cast<std::uint8_t>(value >> 8u));
}
void append32(std::vector<std::uint8_t> &bytes, std::uint32_t value) {
    append16(bytes, static_cast<std::uint16_t>(value & 0xffffu));
    append16(bytes, static_cast<std::uint16_t>(value >> 16u));
}

std::vector<std::uint8_t> fit(std::vector<std::uint8_t> content) {
    std::vector<std::uint8_t> result{14, 0x10, 0, 0};
    append32(result, static_cast<std::uint32_t>(content.size()));
    result.insert(result.end(), {'.', 'F', 'I', 'T'});
    append16(result, rto_fit_crc_v1(result.data(), result.size()));
    result.insert(result.end(), content.begin(), content.end());
    append16(result, rto_fit_crc_v1(result.data(), result.size()));
    return result;
}

std::vector<std::uint8_t> developerFit(const std::string &name) {
    assert(name.size() < 254);
    const auto size = static_cast<std::uint8_t>(name.size() + 1);
    std::vector<std::uint8_t> content{0x41, 0, 0, 206, 0, 4,
        0, 1, 2, 1, 1, 2, 2, 1, 2, 3, size, 7,
        1, 0, 0, 0x88};
    content.insert(content.end(), name.begin(), name.end());
    content.push_back(0);
    const std::uint8_t definition[]{0x60, 0, 0, 20, 0, 2, 253, 4, 0x86, 3, 1, 2, 1, 0, 4, 0};
    content.insert(content.end(), std::begin(definition), std::end(definition));
    content.push_back(0);
    append32(content, 1000);
    content.push_back(150);
    append32(content, 0x41a00000u); // 20.0f
    return fit(std::move(content));
}

void testEmptyAndNonzeroTimeline() {
    RTOCoreErrorV1 error{};
    SessionOwner empty(rto_series_create_v1(nullptr, 0, nullptr, 0, true, &error));
    assert(error.code == RTO_CORE_ERROR_NONE);
    assert(rto_series_sample_count_v1(empty.value) == 0);
    close(rto_series_duration_v1(empty.value), 0);
    const auto missing = at(empty, -3);
    close(missing.telemetry.elapsed_seconds, -3);
    assert(missing.telemetry.valid_fields == RTO_VALID_ELAPSED_SECONDS);
    double date = 0;
    assert(!rto_series_activity_start_v1(empty.value, &date));
    RTOCoreGeoBoundsV1 bounds{};
    assert(!rto_series_bounds_v1(empty.value, &bounds));

    auto first = sample(5, 15);
    auto last = sample(10, 30);
    for (auto *s : {&first, &last}) {
        s->telemetry.valid_fields |= RTO_VALID_TIMESTAMP_UNIX_SECONDS | RTO_VALID_LATITUDE | RTO_VALID_LONGITUDE;
        s->telemetry.timestamp_unix_seconds = 1000 + s->telemetry.elapsed_seconds;
        s->telemetry.latitude = s == &first ? 35.0 : 36.0;
        s->telemetry.longitude = 139.0;
    }
    const std::array<RTOCoreSampleV1, 2> input{first, last};
    SessionOwner series(rto_series_create_v1(input.data(), input.size(), nullptr, 0, true, &error));
    close(rto_series_duration_v1(series.value), 5);
    close(at(series, -3).telemetry.elapsed_seconds, 5);
    close(at(series, 14).telemetry.elapsed_seconds, 10);
    assert(rto_series_activity_start_v1(series.value, &date));
    close(date, 1000);
    assert(rto_series_date_v1(series.value, -3, &date));
    close(date, 997);
    assert(rto_series_date_v1(series.value, 14, &date));
    close(date, 1014);
    assert(rto_series_bounds_v1(series.value, &bounds));
    close(bounds.min_latitude, 35);
    close(bounds.max_latitude, 36);
    assert(!rto_series_sample_v1(series.value, std::nan(""), &first));
}

void testFullStateAndWeatherOwnership() {
    auto first = sample(0, 0);
    first.flags = RTO_SAMPLE_SOURCE_ALTITUDE | RTO_SAMPLE_ALTITUDE_SEGMENT
        | RTO_SAMPLE_STARTUP_GCT_TARGET | RTO_SAMPLE_SYNTHETIC_DISTANCE
        | RTO_SAMPLE_WEATHER_TEMPERATURE | RTO_SAMPLE_WEATHER_HUMIDITY | RTO_SAMPLE_WEATHER_SUMMARY;
    first.source_altitude_m = 123.4;
    first.altitude_segment = 4;
    first.startup_gct_target_ms = 160;
    first.weather_temperature_celsius = 0;
    first.weather_humidity_percent = 80;
    std::string weather("sun\0rain", 8);
    first.weather_summary = weather.data();
    first.weather_summary_byte_count = weather.size();
    RTOCoreErrorV1 error{};
    SessionOwner raw(rto_series_correct_running_decelerations_v1(&first, 1, &error));
    weather.assign("changed");
    RTOCoreSampleV1 copied{};
    assert(rto_series_copy_sample_v1(raw.value, 0, &copied));
    assert(copied.flags == first.flags);
    close(copied.source_altitude_m, 123.4);
    assert(copied.altitude_segment == 4);
    close(copied.startup_gct_target_ms, 160);
    assert(copied.weather_temperature_celsius == 0);
    assert(copied.weather_summary_byte_count == 8);
    assert(std::string(copied.weather_summary, copied.weather_summary_byte_count) == std::string("sun\0rain", 8));

    // A reconstruction gets new ownership but preserves exact value semantics.
    SessionOwner equal(rto_series_correct_running_decelerations_v1(&copied, 1, &error));
    assert(rto_series_equal_v1(raw.value, equal.value));
    SessionOwner offset(rto_series_with_utc_offset_v1(raw.value, 19800, true, &error));
    assert(!rto_series_equal_v1(raw.value, offset.value));
    std::int32_t utc = 0;
    assert(rto_session_file_utc_offset_v1(offset.value, &utc) && utc == 19800);

    std::array<std::thread, 4> readers;
    for (auto &reader : readers) reader = std::thread([&] {
        for (int iteration = 0; iteration < 500; ++iteration) {
            const auto value = at(raw, 0.25);
            assert(value.weather_summary_byte_count == 8);
            assert(std::memcmp(value.weather_summary, "sun\0rain", 8) == 0);
        }
    });
    for (auto &reader : readers) reader.join();
}

void testTrimCaloriesAndNoGCTReestimate() {
    std::vector<RTOCoreSampleV1> input;
    for (int second = 0; second <= 10; ++second) {
        auto value = sample(second, 100 + 3 * second, 3);
        value.telemetry.valid_fields |= RTO_VALID_HEART_RATE_BPM | RTO_VALID_TIMESTAMP_UNIX_SECONDS
            | RTO_VALID_ALTITUDE_M | RTO_VALID_GROUND_CONTACT_TIME_MS;
        value.telemetry.heart_rate_bpm = 150;
        value.telemetry.timestamp_unix_seconds = 1000 + second;
        value.telemetry.altitude_m = 100 + second;
        value.telemetry.ground_contact_time_ms = 160;
        value.flags = RTO_SAMPLE_SOURCE_ALTITUDE | RTO_SAMPLE_ALTITUDE_SEGMENT;
        value.source_altitude_m = value.telemetry.altitude_m;
        value.altitude_segment = 1;
        input.push_back(value);
    }
    input[0].flags |= RTO_SAMPLE_STARTUP_GCT_TARGET;
    input[0].startup_gct_target_ms = 160;
    input[0].telemetry.ground_contact_time_ms = 0;
    const std::array<RTOCoreCaloriePointV1, 3> calories{{{0, 0}, {5.25, 50}, {10, 120}}};
    RTOCoreErrorV1 error{};
    SessionOwner source(rto_series_create_v1(input.data(), input.size(), calories.data(), calories.size(), false, &error));
    SessionOwner trimmed(rto_series_trim_v1(source.value, 2, 8, true, &error));
    close(rto_series_duration_v1(trimmed.value), 6);
    const auto first = at(trimmed, 0);
    const auto last = at(trimmed, 6);
    close(first.telemetry.distance_m, 0);
    close(last.telemetry.distance_m, 18);
    close(first.telemetry.total_calories, 0);
    close(last.telemetry.total_calories, (50 + (70.0 * 2.75 / 4.75)) - (50.0 * 2.0 / 5.25));
    close(first.telemetry.ground_contact_time_ms, 160);
    assert((first.flags & RTO_SAMPLE_STARTUP_GCT_TARGET) == 0);
    assert((first.flags & RTO_SAMPLE_SOURCE_ALTITUDE) != 0);
    assert(first.altitude_segment == 1);
    close(first.telemetry.total_ascent_m, 0);
    close(last.telemetry.total_ascent_m, 6);
    double date = 0;
    assert(rto_series_activity_start_v1(trimmed.value, &date));
    close(date, 1002);
    // V1's frozen flags have no distance bit, even when the V2 view has distance.
    const auto altitudeCount = rto_session_altitude_point_count_v1(trimmed.value);
    std::vector<RTOAltitudePointV1> altitude(altitudeCount);
    std::size_t copiedCount = 0;
    assert(rto_session_copy_altitude_points_v1(trimmed.value, altitude.data(), altitude.size(), &copiedCount, &error));
    assert(copiedCount == altitudeCount && altitudeCount > 0);
    for (const auto &point : altitude) assert(point.valid_fields == RTO_ALTITUDE_POINT_VALID_ALTITUDE_M);

    // One calorie point has no interpolated visible effect but is part of value equality.
    const RTOCoreCaloriePointV1 a{0, 20};
    const RTOCoreCaloriePointV1 b{0, 30};
    SessionOwner lhs(rto_series_create_v1(input.data(), input.size(), &a, 1, false, &error));
    SessionOwner rhs(rto_series_create_v1(input.data(), input.size(), &b, 1, false, &error));
    assert(!rto_series_equal_v1(lhs.value, rhs.value));
}

void testFileErrorClassification() {
    const auto folder = std::filesystem::temp_directory_path() / ("rto-core-interop-"
        + std::to_string(std::chrono::steady_clock::now().time_since_epoch().count()));
    assert(std::filesystem::create_directory(folder));
    struct Cleanup { std::filesystem::path path; ~Cleanup() { std::error_code error; std::filesystem::remove_all(path, error); } } cleanup{folder};
    RTOCoreDetailedErrorV1 error{};
    const auto missing = (folder / "missing.fit").u8string();
    assert(!rto_core_parse_file_v1(missing.c_str(), nullptr, &error));
    assert(error.error.code == RTO_CORE_ERROR_FILE_MISSING && error.fit_error_kind == 0);
    const auto directory = folder.u8string();
    assert(!rto_core_parse_file_v1(directory.c_str(), nullptr, &error));
    assert(error.error.code == RTO_CORE_ERROR_INVALID_FIT && error.fit_error_kind == 3);
    const auto loopA = folder / "loop-a";
    const auto loopB = folder / "loop-b";
    std::error_code symlinkAError;
    std::error_code symlinkBError;
    std::filesystem::create_symlink("loop-b", loopA, symlinkAError);
    std::filesystem::create_symlink("loop-a", loopB, symlinkBError);
    // Windows may require an unavailable symlink privilege; classification is
    // still exercised on hosts that permit constructing the structural failure.
    if (!symlinkAError && !symlinkBError) {
        const auto loopPath = loopA.u8string();
        assert(!rto_core_parse_file_v1(loopPath.c_str(), nullptr, &error));
        assert(error.error.code == RTO_CORE_ERROR_INTERNAL && error.fit_error_kind == 0);
    }
    const auto file = folder / std::filesystem::u8path(u8"遥测.fit");
    const auto bytes = developerFit("Air Power");
    {
        std::ofstream stream(file, std::ios::binary);
        stream.write(reinterpret_cast<const char *>(bytes.data()), static_cast<std::streamsize>(bytes.size()));
        assert(stream.good());
    }
    const auto utf8Path = file.u8string();
    SessionOwner healthy(rto_core_parse_file_v1(utf8Path.c_str(), nullptr, &error));
    assert(error.error.code == RTO_CORE_ERROR_NONE && error.fit_error_kind == 0);
    assert(at(healthy, 0).telemetry.air_power_watts == 20);
}

void testDetailedErrorsAndUnicodeDeveloperField() {
    RTOCoreDetailedErrorV1 error{};
    assert(!rto_core_parse_bytes_v1(nullptr, 0, nullptr, &error));
    assert(error.fit_error_kind == 1);
    assert(error.actual == 0 && error.expected == 14);
    const auto valid = developerFit("Air Power");
    SessionOwner known(rto_core_parse_bytes_v1(valid.data(), valid.size(), nullptr, &error));
    assert(error.error.code == RTO_CORE_ERROR_NONE);
    assert((at(known, 0).telemetry.valid_fields & RTO_VALID_AIR_POWER_WATTS) != 0);
    assert(at(known, 0).telemetry.air_power_watts == 20);
    const auto unknown = developerFit(u8"Air Pöwer");
    SessionOwner unicode(rto_core_parse_bytes_v1(unknown.data(), unknown.size(), nullptr, &error));
    assert((at(unicode, 0).telemetry.valid_fields & RTO_VALID_AIR_POWER_WATTS) == 0);
    assert(at(unicode, 0).telemetry.heart_rate_bpm == 150);
    RTOCoreParseOptionsV1 options{true, valid.size() - 1, 250000};
    assert(!rto_core_parse_bytes_v1(valid.data(), valid.size(), &options, &error));
    assert(error.fit_error_kind == 2 && error.expected == valid.size() - 1 && error.actual == valid.size());
    options = {true, 1024 * 1024, 1};
    assert(!rto_core_parse_bytes_v1(valid.data(), valid.size(), &options, &error));
    assert(error.fit_error_kind == 11 && error.expected == 1 && error.actual == 2);
    auto missingDefinition = fit({3});
    assert(!rto_core_parse_bytes_v1(missingDefinition.data(), missingDefinition.size(), nullptr, &error));
    assert(error.fit_error_kind == 10 && error.actual == 3);

    std::array<std::uint8_t, 4> nan{{0, 0, 0xc0, 0x7f}};
    double value = 0;
    assert(!rto_fit_number_v1(nan.data(), nan.size(), 0x88, false, &value));
    close(rto_fit_scaled_value_v1(100, 2, 3), 47);
}

} // namespace

int main() {
    testEmptyAndNonzeroTimeline();
    testFullStateAndWeatherOwnership();
    testTrimCaloriesAndNoGCTReestimate();
    testDetailedErrorsAndUnicodeDeveloperField();
    testFileErrorClassification();
    std::cout << "Shared-core value interop tests passed.\n";
}
