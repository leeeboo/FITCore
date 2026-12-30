#include "RTOCoreBridge.h"
#include "RTOTelemetryCore.h"

#include "fit/FITCRC.hpp"
#include "fit/FITParser.hpp"
#include "StrydFITFixture.hpp"

#include <algorithm>
#include <array>
#include <cassert>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <limits>
#include <string>
#include <tuple>
#include <vector>

namespace {

using rto::fit::FITFieldDefinition;

void appendUInt16(std::vector<std::uint8_t> &bytes, std::uint16_t value) {
    bytes.push_back(static_cast<std::uint8_t>(value & 0xFF));
    bytes.push_back(static_cast<std::uint8_t>((value >> 8) & 0xFF));
}

void appendUInt32(std::vector<std::uint8_t> &bytes, std::uint32_t value) {
    bytes.push_back(static_cast<std::uint8_t>(value & 0xFF));
    bytes.push_back(static_cast<std::uint8_t>((value >> 8) & 0xFF));
    bytes.push_back(static_cast<std::uint8_t>((value >> 16) & 0xFF));
    bytes.push_back(static_cast<std::uint8_t>((value >> 24) & 0xFF));
}

std::vector<std::uint8_t> makeFIT(const std::vector<std::uint8_t> &data);

void checkFileTimeZoneMetadata() {
    const auto records = [] {
        std::vector<std::uint8_t> data{0x40, 0, 0, 20, 0, 2, 253, 4, 0x86, 4, 1, 2, 0};
        appendUInt32(data, 1'000'000);
        data.push_back(90);
        return data;
    };
    const auto check = [](const std::vector<std::uint8_t> &data, std::optional<int32_t> expected) {
        const auto file = makeFIT(data);
        const auto parsed = rto::fit::FITParser().parse({file.data(), file.size()});
        assert(parsed.fileUTCOffsetSeconds == expected);
        auto *session = rto_session_create_from_bytes_v1(file.data(), file.size(), nullptr);
        assert(session);
        int32_t offset = 99;
        assert(rto_session_file_utc_offset_v1(session, &offset) == expected.has_value());
        assert(offset == expected.value_or(0));
        assert(!rto_session_file_utc_offset_v1(session, nullptr));
        RTOTelemetrySnapshotV2 snapshot{};
        assert(rto_session_sample_v2(session, 0, &snapshot, nullptr));
        assert(snapshot.timestamp_unix_seconds == 632'065'600);
        rto_session_release_v1(session);
    };
    int32_t offset = 99;
    assert(!rto_session_file_utc_offset_v1(nullptr, &offset) && offset == 0);
    assert(!rto_session_file_utc_offset_v1(nullptr, nullptr));
    check(records(), std::nullopt);
    for (int32_t delta : {-43201, -43200, -28800, 0, 19800, 20700, 28800, 50400, 50401}) {
        auto data = records();
        data.insert(data.end(), {0x41, 0, 0, 34, 0, 2, 5, 4, 0x86, 253, 4, 0x86, 1});
        appendUInt32(data, static_cast<std::uint32_t>(1'000'010 + delta));
        appendUInt32(data, 1'000'010);
        check(data, delta >= -43200 && delta <= 50400 ? std::optional<int32_t>(delta) : std::nullopt);
    }
    for (auto times : {std::pair{UINT32_MAX, 1'000'000U}, std::pair{1'000'000U, UINT32_MAX},
                       std::pair{1U, UINT32_MAX - 1}}) {
        auto data = records();
        data.insert(data.end(), {0x41, 0, 0, 34, 0, 2, 253, 4, 0x86, 5, 4, 0x86, 1});
        appendUInt32(data, times.first);
        appendUInt32(data, times.second);
        check(data, std::nullopt);
    }
    for (auto entry : std::vector<std::tuple<std::uint8_t, std::vector<std::uint8_t>, std::optional<int32_t>>>{
             {1, {32, 22}, 19800}, {0, {224, 32}, -28800}, {0, {0}, 0},
             {255, {23}, 20700}, {255, {32, 36}, std::nullopt},
             {2, {32, 36}, std::nullopt}, {0, {127}, std::nullopt},
             {0, {57}, std::nullopt}, {0, {207}, std::nullopt}}) {
        auto data = records();
        const auto &[active, offsets, expected] = entry;
        std::vector<std::uint8_t> settings{0x41, 0, 0, 2, 0, 2, 5,
            static_cast<std::uint8_t>(offsets.size()), 1, 0, 1, 2, 1};
        settings.insert(settings.end(), offsets.begin(), offsets.end());
        settings.push_back(active);
        data.insert(data.end(), settings.begin(), settings.end());
        check(data, expected);
        data.insert(data.end(), {0x42, 0, 0, 34, 0, 2, 253, 4, 0x86, 5, 4, 0x86, 2});
        appendUInt32(data, 1'000'010);
        appendUInt32(data, 1'000'010);
        check(data, 0);
        data.insert(data.end(), settings.begin(), settings.end());
        check(data, 0);
    }
}

void appendRecordDefinition(std::vector<std::uint8_t> &data,
                            const std::vector<FITFieldDefinition> &fields) {
    data.push_back(0x40); // definition, local message 0
    data.push_back(0);
    data.push_back(0); // little endian
    appendUInt16(data, 20); // record message
    data.push_back(static_cast<std::uint8_t>(fields.size()));
    for (const FITFieldDefinition &field : fields) {
        data.push_back(field.number);
        data.push_back(field.size);
        data.push_back(field.baseType);
    }
}

void appendSessionDefinition(std::vector<std::uint8_t> &data) {
    data.push_back(0x41); // definition, local message 1
    data.push_back(0);
    data.push_back(0); // little endian
    appendUInt16(data, 18); // session message
    data.push_back(2);
    data.push_back(253);
    data.push_back(4);
    data.push_back(6); // timestamp, uint32
    data.push_back(11);
    data.push_back(2);
    data.push_back(4); // total calories, uint16
}

void appendPauseEventDefinition(std::vector<std::uint8_t> &data) {
    data.push_back(0x41); // definition, local message 1
    data.push_back(0);
    data.push_back(0);
    appendUInt16(data, 21); // event message
    data.push_back(3);
    data.push_back(253); data.push_back(4); data.push_back(6); // timestamp
    data.push_back(0); data.push_back(1); data.push_back(2); // timer event
    data.push_back(1); data.push_back(1); data.push_back(2); // event type
}

void appendPauseSessionDefinition(std::vector<std::uint8_t> &data) {
    data.push_back(0x42); // definition, local message 2
    data.push_back(0);
    data.push_back(0);
    appendUInt16(data, 18); // session message
    data.push_back(6);
    data.push_back(253); data.push_back(4); data.push_back(6); // timestamp
    data.push_back(2); data.push_back(4); data.push_back(6); // start time
    data.push_back(7); data.push_back(4); data.push_back(6); // elapsed ms
    data.push_back(8); data.push_back(4); data.push_back(6); // timer ms
    data.push_back(9); data.push_back(4); data.push_back(6); // distance / 100
    data.push_back(11); data.push_back(2); data.push_back(4); // calories
}

void appendSessionTailDefinition(std::vector<std::uint8_t> &data, bool includeDistance) {
    data.push_back(0x42); // definition, local message 2
    data.push_back(0);
    data.push_back(0);
    appendUInt16(data, 18); // session message
    data.push_back(includeDistance ? 5 : 4);
    data.push_back(253); data.push_back(4); data.push_back(6); // timestamp
    data.push_back(2); data.push_back(4); data.push_back(6); // start time
    data.push_back(7); data.push_back(4); data.push_back(6); // elapsed ms
    data.push_back(8); data.push_back(4); data.push_back(6); // timer ms
    if (includeDistance) {
        data.push_back(9); data.push_back(4); data.push_back(6); // distance / 100
    }
}

void appendLapSummaryDefinition(std::vector<std::uint8_t> &data, std::uint8_t localMessageType) {
    data.push_back(static_cast<std::uint8_t>(0x40 | localMessageType));
    data.push_back(0);
    data.push_back(0);
    appendUInt16(data, 19); // lap message
    data.push_back(6);
    data.push_back(253); data.push_back(4); data.push_back(6); // timestamp
    data.push_back(2); data.push_back(4); data.push_back(6); // start time
    data.push_back(7); data.push_back(4); data.push_back(6); // elapsed ms
    data.push_back(8); data.push_back(4); data.push_back(6); // timer ms
    data.push_back(9); data.push_back(4); data.push_back(6); // distance / 100
    data.push_back(11); data.push_back(2); data.push_back(4); // calories
}

void appendLapTimingCaloriesDefinition(std::vector<std::uint8_t> &data,
                                       std::uint8_t localMessageType) {
    data.push_back(static_cast<std::uint8_t>(0x40 | localMessageType));
    data.push_back(0);
    data.push_back(0);
    appendUInt16(data, 19); // lap message
    data.push_back(3);
    data.push_back(2); data.push_back(4); data.push_back(6); // start time
    data.push_back(7); data.push_back(4); data.push_back(0x85); // signed elapsed ms
    data.push_back(11); data.push_back(2); data.push_back(4); // calories
}

void appendTailSession(std::vector<std::uint8_t> &data, std::uint32_t timestamp,
                       std::uint32_t start, std::uint32_t elapsedMilliseconds,
                       std::uint32_t timerMilliseconds, std::uint32_t distanceRaw,
                       bool includeDistance) {
    data.push_back(2);
    appendUInt32(data, timestamp);
    appendUInt32(data, start);
    appendUInt32(data, elapsedMilliseconds);
    appendUInt32(data, timerMilliseconds);
    if (includeDistance) {
        appendUInt32(data, distanceRaw);
    }
}

void appendLapSummary(std::vector<std::uint8_t> &data, std::uint8_t localMessageType,
                      std::uint32_t timestamp, std::uint32_t start,
                      std::uint32_t elapsedMilliseconds, std::uint32_t timerMilliseconds,
                      std::uint32_t distanceRaw, std::uint16_t calories) {
    data.push_back(localMessageType);
    appendUInt32(data, timestamp);
    appendUInt32(data, start);
    appendUInt32(data, elapsedMilliseconds);
    appendUInt32(data, timerMilliseconds);
    appendUInt32(data, distanceRaw);
    appendUInt16(data, calories);
}

void appendLapTimingCalories(std::vector<std::uint8_t> &data, std::uint8_t localMessageType,
                              std::uint32_t start, std::int32_t elapsedMilliseconds,
                              std::uint16_t calories) {
    data.push_back(localMessageType);
    appendUInt32(data, start);
    appendUInt32(data, static_cast<std::uint32_t>(elapsedMilliseconds));
    appendUInt16(data, calories);
}

void appendTimerEvent(std::vector<std::uint8_t> &data, std::uint32_t timestamp,
                      std::uint8_t eventType) {
    data.push_back(1); // local event message
    appendUInt32(data, timestamp);
    data.push_back(0); // timer event
    data.push_back(eventType);
}

void appendPauseRecord(std::vector<std::uint8_t> &data, std::uint32_t timestamp,
                       std::uint32_t latitude, std::uint32_t longitude,
                       std::uint16_t altitudeRaw, std::uint32_t distanceRaw,
                       std::uint8_t heartRate, std::uint8_t cadence) {
    data.push_back(0); // local record message
    appendUInt32(data, timestamp);
    appendUInt32(data, latitude);
    appendUInt32(data, longitude);
    appendUInt16(data, altitudeRaw);
    data.push_back(heartRate);
    data.push_back(cadence);
    appendUInt32(data, distanceRaw);
    appendUInt32(data, 3'000);
    appendUInt16(data, 200);
    data.push_back(20);
    appendUInt32(data, 10'000);
}

void appendSparseFullRecord(std::vector<std::uint8_t> &data, std::uint32_t timestamp,
                            std::uint32_t latitude, std::uint32_t longitude,
                            std::uint16_t altitudeRaw, std::uint8_t heartRate,
                            std::uint8_t cadence, std::uint32_t distanceRaw,
                            std::uint32_t speedRaw, std::uint16_t power,
                            std::uint8_t temperature) {
    data.push_back(0); // local record message
    appendUInt32(data, timestamp);
    appendUInt32(data, latitude);
    appendUInt32(data, longitude);
    appendUInt16(data, altitudeRaw);
    data.push_back(heartRate);
    data.push_back(cadence);
    appendUInt32(data, distanceRaw);
    appendUInt32(data, speedRaw);
    appendUInt16(data, power);
    data.push_back(temperature);
}

void appendTimestampOnlyRecord(std::vector<std::uint8_t> &data, std::uint32_t timestamp) {
    data.push_back(0); // local record message
    appendUInt32(data, timestamp);
}

std::vector<std::uint8_t> makePausedFIT(std::uint8_t stopEventType = 1, std::uint32_t pauseSeconds = 10) {
    std::vector<std::uint8_t> data;
    appendRecordDefinition(data, {
        {253, 4, 6}, {0, 4, 0x85}, {1, 4, 0x85}, {2, 2, 4}, {3, 1, 2},
        {4, 1, 2}, {5, 4, 6}, {6, 4, 6}, {7, 2, 4}, {13, 1, 1}, {85, 4, 6},
    });
    appendPauseEventDefinition(data);
    appendPauseSessionDefinition(data);
    appendTimerEvent(data, 1'000, 0);
    appendPauseRecord(data, 1'000, 417'566'265, 1'658'847'204, 3'000, 120'000, 150, 80);
    appendPauseRecord(data, 1'002, 417'568'651, 1'658'849'590, 3'005, 120'600, 152, 81);
    appendTimerEvent(data, 1'002, stopEventType);
    appendTimerEvent(data, 1'002 + pauseSeconds, 0);
    appendPauseRecord(data, 1'003 + pauseSeconds, 417'569'844, 1'658'850'783, 3'010, 120'900, 153, 82);
    data.push_back(2); // local session message
    appendUInt32(data, 1'003 + pauseSeconds);
    appendUInt32(data, 1'000);
    appendUInt32(data, (3 + pauseSeconds) * 1'000);
    appendUInt32(data, 3'000);
    appendUInt32(data, 120'900);
    appendUInt16(data, 7);
    return makeFIT(data);
}

enum class SparseTimerPauses { one, two, terminalSecond };

void appendSparseTimerPauseRecord(std::vector<std::uint8_t> &bytes, std::uint32_t wall, std::uint32_t active) {
    bytes.push_back(0);
    appendUInt32(bytes, 1'000 + wall);
    bytes.push_back(150);
    appendUInt16(bytes, static_cast<std::uint16_t>(3'000 + active * 5));
    appendUInt32(bytes, active * 300);
}

std::vector<std::uint8_t> makeSparseTimerPauseFIT(SparseTimerPauses pauses) {
    std::vector<std::uint8_t> bytes;
    appendRecordDefinition(bytes, {{253, 4, 6}, {3, 1, 2}, {2, 2, 4}, {5, 4, 6}});
    appendPauseEventDefinition(bytes);
    appendTimerEvent(bytes, 1'000, 0);
    appendTimerEvent(bytes, 1'010, 1);
    appendTimerEvent(bytes, 1'070, 0);
    const bool twice = pauses != SparseTimerPauses::one;
    const bool terminal = pauses == SparseTimerPauses::terminalSecond;
    if (twice) {
        appendTimerEvent(bytes, 1'072, 1);
        if (!terminal) appendTimerEvent(bytes, 1'092, 0);
    }
    const std::uint32_t lastWall = twice ? 94 : 74;
    const std::uint32_t lastActive = terminal ? 12 : 14;
    for (const std::uint32_t wall : {0U, 4U, lastWall}) {
        appendSparseTimerPauseRecord(bytes, wall, wall == lastWall ? lastActive : wall);
    }
    return makeFIT(bytes);
}

std::vector<std::uint8_t> makeSummaryAfterResumeFIT(bool withLap = false) {
    std::vector<std::uint8_t> bytes;
    appendRecordDefinition(bytes, {{253, 4, 6}, {3, 1, 2}, {2, 2, 4}, {5, 4, 6}});
    appendPauseEventDefinition(bytes);
    appendPauseSessionDefinition(bytes);
    appendTimerEvent(bytes, 1000, 0);
    for (unsigned i = 0; i <= 10; ++i) appendSparseTimerPauseRecord(bytes, i, i);
    appendTimerEvent(bytes, 1010, 1);
    appendTimerEvent(bytes, 1070, 0);
    appendTimerEvent(bytes, 1074, 1);
    if (withLap) {
        appendLapSummaryDefinition(bytes, 3);
        appendLapSummary(bytes, 3, 1074, 1000, 74000, 14000, 4200, 7);
    }
    appendLapSummary(bytes, 2, 1074, 1000, 74000, 14000, 4200, 7);
    return makeFIT(bytes);
}

std::vector<std::uint8_t> makeSparseTerminalDuplicateStopFIT() {
    std::vector<std::uint8_t> bytes;
    appendRecordDefinition(bytes, {{253, 4, 6}, {3, 1, 2}, {2, 2, 4}, {5, 4, 6}});
    appendPauseEventDefinition(bytes);
    appendTimerEvent(bytes, 1'000, 0);
    appendSparseTimerPauseRecord(bytes, 0, 0);
    appendSparseTimerPauseRecord(bytes, 5, 5);
    appendTimerEvent(bytes, 1'011, 1);
    appendSparseTimerPauseRecord(bytes, 48, 11);
    appendTimerEvent(bytes, 1'080, 1);
    return makeFIT(bytes);
}

std::vector<std::uint8_t> makeMultiSessionCaloriesFIT(bool reverse = false, std::uint16_t secondCalories = 200) {
    std::vector<std::uint8_t> data;
    appendRecordDefinition(data, {{253, 4, 6}, {5, 4, 6}, {6, 2, 4}});
    appendPauseSessionDefinition(data);
    appendLapSummaryDefinition(data, 3);
    for (int second = 0; second <= 20; ++second) {
        data.push_back(0);
        appendUInt32(data, 1000 + second);
        appendUInt32(data, second * 300);
        appendUInt16(data, 3000);
    }
    for (int i = 0; i < 2; ++i) {
        const int part = reverse ? 1 - i : i;
        appendLapSummary(data, 3, 1010 + part * 10, 1000 + part * 10,
                         10000, 10000, 3000, 0xFFFF); // Lap calories unavailable.
        appendLapSummary(data, 2, 1010 + part * 10, 1000 + part * 10,
                         10000, 10000, 3000, part == 0 ? 100 : secondCalories);
    }
    return makeFIT(data);
}

struct CalorieLapFixture {
    std::uint32_t duration;
    std::uint16_t calories;
};

std::vector<std::uint8_t> makePartialLapCaloriesFIT(const std::vector<CalorieLapFixture> &laps,
        std::uint16_t total, bool appendCompleteSession) {
    std::vector<std::uint8_t> bytes;
    appendRecordDefinition(bytes, {{253, 4, 6}});
    appendPauseSessionDefinition(bytes);
    appendLapSummaryDefinition(bytes, 3);
    std::uint32_t elapsed = 0;
    for (const auto &[duration, calories] : laps) {
        const std::uint32_t start = 1'000 + elapsed;
        elapsed += duration;
        appendLapSummary(bytes, 3, 1'000 + elapsed, start, duration * 1'000, duration * 1'000, 0, calories);
    }
    appendLapSummary(bytes, 2, 1'000 + elapsed, 1'000, elapsed * 1'000, elapsed * 1'000, 0, total);
    if (appendCompleteSession) {
        const std::uint32_t start = 1'000 + elapsed;
        appendLapSummary(bytes, 3, start + 5, start, 5'000, 5'000, 0, 7);
        appendLapSummary(bytes, 3, start + 10, start + 5, 5'000, 5'000, 0, 7);
        appendLapSummary(bytes, 2, start + 10, start, 10'000, 10'000, 0, 14);
        elapsed += 10;
    }
    for (std::uint32_t second = 0; second <= elapsed; ++second) {
        appendTimestampOnlyRecord(bytes, 1'000 + second);
    }
    return makeFIT(bytes);
}

std::vector<std::uint8_t> makeOverlongTimelineFIT() {
    std::vector<std::uint8_t> data;
    appendRecordDefinition(data, {{253, 4, 6}, {5, 4, 6}});
    data.push_back(0);
    appendUInt32(data, 1'000);
    appendUInt32(data, 0);
    data.push_back(0);
    appendUInt32(data, 251'001);
    appendUInt32(data, 100);
    return makeFIT(data);
}

std::vector<std::uint8_t> makeSparseFieldsFIT() {
    std::vector<std::uint8_t> data;
    const std::vector<FITFieldDefinition> fullFields = {
        {253, 4, 6}, {0, 4, 0x85}, {1, 4, 0x85}, {2, 2, 4}, {3, 1, 2},
        {4, 1, 2}, {5, 4, 6}, {6, 4, 6}, {7, 2, 4}, {13, 1, 1},
    };
    appendRecordDefinition(data, fullFields);
    appendSparseFullRecord(data, 1'000, 0, 0, 2'500, 0, 0, 0, 0, 0, 0);

    appendRecordDefinition(data, {{253, 4, 6}, {0, 4, 0x85}});
    data.push_back(0); // local record message
    appendUInt32(data, 1'002);
    appendUInt32(data, 0); // incomplete position: latitude only

    appendRecordDefinition(data, fullFields);
    appendSparseFullRecord(data, 1'004, 119'304'647, 238'609'294, 2'550,
        100, 100, 1'000, 5'000, 250, 20);
    return makeFIT(data);
}

std::vector<std::uint8_t> makeFractionalCadenceFIT() {
    std::vector<std::uint8_t> data;
    appendRecordDefinition(data, {{253, 4, 6}, {4, 1, 2}, {53, 1, 2}});
    data.push_back(0); appendUInt32(data, 1'000); data.push_back(0); data.push_back(0);
    data.push_back(0); appendUInt32(data, 1'001); data.push_back(80); data.push_back(64);
    return makeFIT(data);
}

std::vector<std::uint8_t> makeCadenceDropoutFIT(bool rpm = false) {
    std::vector<std::uint8_t> data{0x41, 0, 0, 18, 0, 2, 2, 4, 0x86, 5, 1, 0, 1};
    appendUInt32(data, 1'000);
    data.push_back(rpm ? 2 : 1);
    appendRecordDefinition(data, {{253, 4, 6}, {4, 1, 2}, {6, 2, 0x84}});
    for (std::uint32_t second = 0; second <= 4; ++second) {
        data.push_back(0);
        appendUInt32(data, 1'000 + second);
        data.push_back(second == 2 ? 255 : 90);
        appendUInt16(data, 3'000);
    }
    return makeFIT(data);
}

void checkCadenceDropoutEndpoints() {
    for (bool rpm : {false, true}) {
        const auto bytes = makeCadenceDropoutFIT(rpm);
        auto *session = rto_session_create_from_bytes_v1(bytes.data(), bytes.size(), nullptr);
        assert(session);
        for (double elapsed : {0.0, 0.25, 0.5, 0.75, 1.0, 1.25, 1.5, 1.75,
                               2.0, 2.25, 2.5, 2.75, 3.0, 3.25, 4.0, 1.0}) {
            RTOTelemetrySnapshotV5 sample{};
            assert(rto_session_sample_v5(session, elapsed, &sample, nullptr));
            const auto bit = rpm ? RTO_VALID_CADENCE_RPM : RTO_VALID_CADENCE_SPM;
            const bool valid = elapsed <= 1 || elapsed >= 3;
            assert(((sample.valid_fields & bit) != 0) == valid);
            if (valid) assert(sample.cadence_spm == (rpm ? 90 : 180));
        }
        rto_session_release_v1(session);
    }
}

std::vector<std::uint8_t> makeTimestampOnlyFIT() {
    std::vector<std::uint8_t> data;
    appendRecordDefinition(data, {{253, 4, 6}});
    appendTimestampOnlyRecord(data, 1'000);
    appendTimestampOnlyRecord(data, 1'002);
    return makeFIT(data);
}

std::vector<std::uint8_t> makeTimestampFreeFIT() {
    std::vector<std::uint8_t> data;
    // Keep this byte layout in lockstep with makeTimestampFreeFITFile() in
    // RTOCoreBridgeV2Tests.swift: neither fixture has a record timestamp.
    appendRecordDefinition(data, {
        {0, 4, 0x85}, {1, 4, 0x85}, {5, 4, 0x86},
        {6, 2, 0x84}, {3, 1, 0x02}, {4, 1, 0x02},
    });
    for (const auto &[distance, speed, heartRate, cadence] :
         std::array<std::tuple<std::uint32_t, std::uint16_t, std::uint8_t, std::uint8_t>, 2>{
             {{std::uint32_t{120'000}, std::uint16_t{3'000}, std::uint8_t{151}, std::uint8_t{84}},
              {std::uint32_t{120'600}, std::uint16_t{3'400}, std::uint8_t{154}, std::uint8_t{86}}}}) {
        data.push_back(0);
        appendUInt32(data, 417'566'265); // 35° FIT semicircles
        appendUInt32(data, 1'658'847'204); // 139° FIT semicircles
        appendUInt32(data, distance);
        appendUInt16(data, speed);
        data.push_back(heartRate);
        data.push_back(cadence);
    }
    return makeFIT(data);
}

std::vector<std::uint8_t> makeLapCaloriesFIT(bool middleRecord = true, std::uint32_t endSeconds = 10) {
    std::vector<std::uint8_t> data;
    appendRecordDefinition(data, {{253, 4, 6}});
    appendLapSummaryDefinition(data, 1);
    appendTimestampOnlyRecord(data, 1'000);
    if (middleRecord) appendTimestampOnlyRecord(data, 1'005);
    appendTimestampOnlyRecord(data, 1'000 + endSeconds);
    appendLapSummary(data, 1, 1'005, 1'000, 5'000, 5'000, 0, 50);
    appendLapSummary(data, 1, 1'000 + endSeconds, 1'005,
        (endSeconds - 5) * 1'000, (endSeconds - 5) * 1'000, 0, 70);
    return makeFIT(data);
}

std::vector<std::uint8_t> makeTimestampOrderedLapCaloriesFIT() {
    std::vector<std::uint8_t> data;
    appendRecordDefinition(data, {{253, 4, 6}});
    appendLapSummaryDefinition(data, 1);
    appendTimestampOnlyRecord(data, 1'000);
    appendTimestampOnlyRecord(data, 1'005);
    appendTimestampOnlyRecord(data, 1'010);
    // Swift sorts these by message timestamp, not derived end elapsed. This
    // first lap therefore contributes 70 kcal at t=10 before the second lap
    // contributes 50 kcal at t=5.
    appendLapSummary(data, 1, 1'000, 1'005, 5'000, 5'000, 0, 70);
    appendLapSummary(data, 1, 1'005, 1'000, 5'000, 5'000, 0, 50);
    return makeFIT(data);
}

std::vector<std::uint8_t> makeNegativeElapsedLapCaloriesFIT() {
    std::vector<std::uint8_t> data;
    appendRecordDefinition(data, {{253, 4, 6}});
    appendLapTimingCaloriesDefinition(data, 1);
    appendTimestampOnlyRecord(data, 1'000);
    appendTimestampOnlyRecord(data, 1'005);
    // FIT permits a hostile field definition to declare elapsed time as sint32.
    // The parser retains -5 s; Swift adds its 50 kcal before discarding the
    // negative point, so the following valid lap resolves to 120 kcal.
    appendLapTimingCalories(data, 1, 1'000, -5'000, 50);
    appendLapTimingCalories(data, 1, 1'000, 5'000, 70);
    return makeFIT(data);
}

std::vector<std::uint8_t> makeSessionCaloriesFallbackFIT(std::uint16_t calories) {
    std::vector<std::uint8_t> data;
    appendRecordDefinition(data, {{253, 4, 6}});
    appendTimestampOnlyRecord(data, 1'000);
    appendTimestampOnlyRecord(data, 1'010);
    appendSessionDefinition(data);
    data.push_back(1); // local session message
    appendUInt32(data, 1'010);
    appendUInt16(data, calories);
    return makeFIT(data);
}

std::vector<std::uint8_t> makeSpeedCorrectionFIT(bool preserveReportedHighSpeed) {
    std::vector<std::uint8_t> data;
    appendRecordDefinition(data, {{253, 4, 6}, {5, 4, 6}, {6, 4, 6}});
    const std::uint32_t distanceStep = preserveReportedHighSpeed ? 10'000 : 1'000;
    const std::uint32_t reportedSpeed = preserveReportedHighSpeed ? 50'000 : 0;
    for (std::uint32_t index = 0; index < 3; ++index) {
        data.push_back(0);
        appendUInt32(data, 1'000 + (index * 2));
        appendUInt32(data, 5'000 + (index * distanceStep));
        appendUInt32(data, reportedSpeed);
    }
    return makeFIT(data);
}

std::vector<std::uint8_t> makeSessionTailFIT() {
    std::vector<std::uint8_t> data;
    appendRecordDefinition(data, {{253, 4, 6}, {5, 4, 6}, {6, 4, 6}});
    data.push_back(0);
    appendUInt32(data, 1'000);
    appendUInt32(data, 10'000);
    appendUInt32(data, 0);
    data.push_back(0);
    appendUInt32(data, 1'001);
    appendUInt32(data, 10'100);
    appendUInt32(data, 0);
    appendPauseSessionDefinition(data);
    data.push_back(2);
    appendUInt32(data, 1'005);
    appendUInt32(data, 1'000);
    appendUInt32(data, 5'000);
    appendUInt32(data, 5'000);
    appendUInt32(data, 10'500);
    appendUInt16(data, 50);
    return makeFIT(data);
}

std::vector<std::uint8_t> makeMultiSessionDistanceFIT(bool reverse, bool overlapping,
        std::uint32_t resetAt = UINT32_MAX) {
    std::vector<std::uint8_t> bytes;
    appendRecordDefinition(bytes, {{253, 4, 6}, {5, 4, 6}, {6, 4, 6}});
    for (std::uint32_t second = 0; second <= 29; ++second) {
        bytes.push_back(0);
        appendUInt32(bytes, 1'000 + second);
        appendUInt32(bytes, (second >= resetAt ? second - 10 : second) * 1'000);
        appendUInt32(bytes, 10'000);
    }
    appendPauseSessionDefinition(bytes);
    for (const bool firstPart : {reverse, !reverse}) {
        const bool spansWholeActivity = !firstPart && overlapping;
        const std::uint32_t start = firstPart || spansWholeActivity ? 1'000 : 1'010;
        const std::uint32_t end = firstPart ? 1'010 : 1'030;
        const std::uint32_t duration = (end - start) * 1'000;
        const std::uint32_t distance = firstPart ? 10'000 : spansWholeActivity ? 30'000 : 20'000;
        appendLapSummary(bytes, 2, end, start, duration, duration, distance, UINT16_MAX);
    }
    return makeFIT(bytes);
}

std::vector<std::uint8_t> makeTrailingMissingSpeedFIT() {
    std::vector<std::uint8_t> data;
    appendRecordDefinition(data, {{253, 4, 6}, {5, 4, 6}, {6, 4, 6}});
    data.push_back(0);
    appendUInt32(data, 1'000'000);
    appendUInt32(data, 0);
    appendUInt32(data, 5'525);
    data.push_back(0);
    appendUInt32(data, 1'000'184);
    appendUInt32(data, 99'500);
    appendUInt32(data, 5'525);

    // The final record has distance but no speed field, matching the COROS
    // tail shape that used to turn the derived end pace into a false slope.
    appendRecordDefinition(data, {{253, 4, 6}, {5, 4, 6}});
    data.push_back(0);
    appendUInt32(data, 1'000'185);
    appendUInt32(data, 100'109);
    return makeFIT(data);
}

std::vector<std::uint8_t> makeSameTimeDistanceTailFIT() {
    std::vector<std::uint8_t> data;
    appendRecordDefinition(data, {{253, 4, 6}, {5, 4, 6}, {6, 4, 6}});
    for (std::uint32_t second = 0; second <= 10; ++second) {
        data.push_back(0);
        appendUInt32(data, 1'000 + second);
        appendUInt32(data, std::min(second, 5U) * 600U);
        appendUInt32(data, second <= 5 ? 6'000U : 0U);
    }
    appendSessionTailDefinition(data, true);
    appendTailSession(data, 1'010, 1'000, 10'000, 10'000, 3'500, true);
    return makeFIT(data);
}

std::vector<std::uint8_t> makeSubsecondSessionTailFIT() {
    std::vector<std::uint8_t> data;
    appendRecordDefinition(data, {{253, 4, 6}, {5, 4, 6}, {6, 4, 6}});
    data.push_back(0); appendUInt32(data, 1'000); appendUInt32(data, 10'000); appendUInt32(data, 3'000);
    data.push_back(0); appendUInt32(data, 1'001); appendUInt32(data, 10'300); appendUInt32(data, 3'000);
    appendSessionTailDefinition(data, true);
    appendTailSession(data, 1'001, 1'000, 1'200, 1'200, 11'000, true);
    return makeFIT(data);
}

std::vector<std::uint8_t> makeLaterPartialSessionFIT() {
    std::vector<std::uint8_t> data;
    appendRecordDefinition(data, {{253, 4, 6}, {5, 4, 6}, {6, 4, 6}});
    data.push_back(0); appendUInt32(data, 1'000); appendUInt32(data, 10'000); appendUInt32(data, 1'000);
    data.push_back(0); appendUInt32(data, 1'001); appendUInt32(data, 10'100); appendUInt32(data, 1'000);
    appendSessionTailDefinition(data, true);
    appendTailSession(data, 1'005, 1'000, 5'000, 5'000, 10'500, true);
    appendSessionTailDefinition(data, false);
    appendTailSession(data, 1'006, 1'000, 6'000, 6'000, 0, false);
    return makeFIT(data);
}

std::vector<std::uint8_t> makeStartupCatchUpFIT() {
    std::vector<std::uint8_t> data;
    appendRecordDefinition(data, {{253, 4, 6}, {5, 4, 6}, {6, 4, 6}});
    constexpr std::array<std::uint32_t, 7> distance{0, 0, 400, 700, 1'100, 1'500, 1'900};
    constexpr std::array<std::uint32_t, 7> speed{0, 1'000, 2'000, 4'000, 4'000, 4'000, 4'000};
    for (std::size_t index = 0; index < distance.size(); ++index) {
        data.push_back(0);
        appendUInt32(data, 1'000 + static_cast<std::uint32_t>(index));
        appendUInt32(data, distance[index]);
        appendUInt32(data, speed[index]);
    }
    return makeFIT(data);
}

std::vector<std::uint8_t> makeTailInheritanceFIT() {
    std::vector<std::uint8_t> data;
    appendRecordDefinition(data, {{253, 4, 6}, {3, 1, 2}, {4, 1, 2}, {5, 4, 6}, {6, 4, 6}});
    for (std::uint32_t index = 0; index < 2; ++index) {
        data.push_back(0); appendUInt32(data, 1'000 + index);
        data.push_back(static_cast<std::uint8_t>(100 + index));
        data.push_back(static_cast<std::uint8_t>(80 + index));
        appendUInt32(data, index * 300); appendUInt32(data, 3'000);
    }
    appendRecordDefinition(data, {{253, 4, 6}, {5, 4, 6}, {6, 4, 6}});
    data.push_back(0); appendUInt32(data, 1'002); appendUInt32(data, 600); appendUInt32(data, 3'000);
    return makeFIT(data);
}

std::vector<std::uint8_t> makeStartupCadenceFIT() {
    std::vector<std::uint8_t> data;
    const std::vector<FITFieldDefinition> cadenceFields = {
        {253, 4, 6}, {4, 1, 2}, {5, 4, 6}, {6, 4, 6},
    };
    appendRecordDefinition(data, cadenceFields);
    data.push_back(0); appendUInt32(data, 1'000); data.push_back(0); appendUInt32(data, 0); appendUInt32(data, 0);
    // A real FIT record can omit cadence on the next definition; retain this
    // distinction through resampling until a device cadence actually arrives.
    appendRecordDefinition(data, {{253, 4, 6}, {5, 4, 6}, {6, 4, 6}});
    data.push_back(0); appendUInt32(data, 1'002); appendUInt32(data, 400); appendUInt32(data, 2'000);
    appendRecordDefinition(data, cadenceFields);
    data.push_back(0); appendUInt32(data, 1'006); data.push_back(180); appendUInt32(data, 1'200); appendUInt32(data, 3'000);
    data.push_back(0); appendUInt32(data, 1'007); data.push_back(165); appendUInt32(data, 1'500); appendUInt32(data, 3'000);
    return makeFIT(data);
}

std::vector<std::uint8_t> makeResumeCatchUpFIT() {
    std::vector<std::uint8_t> data;
    appendRecordDefinition(data, {{253, 4, 6}, {3, 1, 2}, {4, 1, 2}, {5, 4, 6}, {6, 4, 6}});
    appendPauseEventDefinition(data);
    appendTimerEvent(data, 1'000, 0);
    for (std::uint32_t index = 0; index <= 6; ++index) {
        data.push_back(0); appendUInt32(data, 1'000 + index); data.push_back(150); data.push_back(160);
        appendUInt32(data, index * 300); appendUInt32(data, 3'000);
    }
    appendTimerEvent(data, 1'006, 1);
    appendTimerEvent(data, 1'016, 0);
    constexpr std::array<std::uint32_t, 10> distance{1'800, 1'800, 1'800, 1'800, 1'800, 1'800, 3'000, 3'800, 4'200, 4'600};
    constexpr std::array<std::uint32_t, 10> speed{0, 0, 0, 0, 0, 1'000, 2'000, 4'000, 4'000, 4'000};
    for (std::size_t index = 0; index < distance.size(); ++index) {
        data.push_back(0); appendUInt32(data, 1'016 + static_cast<std::uint32_t>(index)); data.push_back(150); data.push_back(170);
        appendUInt32(data, distance[index]); appendUInt32(data, speed[index]);
    }
    return makeFIT(data);
}

std::vector<std::uint8_t> makeLeadingStaleSpeedPlateauFIT() {
    std::vector<std::uint8_t> data;
    appendRecordDefinition(data, {{253, 4, 6}, {5, 4, 6}, {6, 4, 6}});
    constexpr std::array<std::uint32_t, 4> distance{0, 300, 600, 1'200};
    constexpr std::array<std::uint32_t, 4> speed{3'000, 3'000, 3'000, 6'000};
    for (std::size_t index = 0; index < distance.size(); ++index) {
        data.push_back(0);
        appendUInt32(data, 1'000 + static_cast<std::uint32_t>(index));
        appendUInt32(data, distance[index]);
        appendUInt32(data, speed[index]);
    }
    return makeFIT(data);
}

std::vector<std::uint8_t> makeTrailingStaleSpeedPlateauFIT(bool freezeDistance) {
    std::vector<std::uint8_t> data;
    appendRecordDefinition(data, {{253, 4, 6}, {5, 4, 6}, {6, 4, 6}});
    for (std::uint32_t second = 0; second <= 18; ++second) {
        data.push_back(0);
        appendUInt32(data, 1'000 + second);
        const std::uint32_t distance = freezeDistance ? std::min(second, 15U) * 600U : second * 600U;
        appendUInt32(data, distance);
        const std::uint32_t speed = second < 16 ? 6'000U : (freezeDistance ? 50'000U : 3'000U);
        appendUInt32(data, speed);
    }
    return makeFIT(data);
}

std::vector<std::uint8_t> makeSubsecondLapAnchorPlateauFIT() {
    std::vector<std::uint8_t> data;
    appendRecordDefinition(data, {{253, 4, 6}, {5, 4, 6}, {6, 4, 6}});
    appendLapSummaryDefinition(data, 1);
    appendSessionTailDefinition(data, true);
    for (std::uint32_t second = 0; second <= 17; ++second) {
        data.push_back(0);
        appendUInt32(data, 1'000 + second);
        appendUInt32(data, second * 600U);
        appendUInt32(data, second < 16 ? 6'000U : 5'000U);
    }
    // The authoritative anchor is 0.2 s after the regular record and is close
    // enough to be accepted, but its synthetic segment must not count as speed
    // evidence for a tail plateau.
    appendLapSummary(data, 1, 1'017, 1'000, 17'200, 17'200, 12'000, 10);
    appendTailSession(data, 1'018, 1'000, 17'500, 17'500, 11'000, true);
    return makeFIT(data);
}

std::vector<std::uint8_t> makeLapAnchorStandstillFIT(std::uint32_t lapMilliseconds = 25'050) {
    std::vector<std::uint8_t> data;
    appendRecordDefinition(data, {{253, 4, 6}, {5, 4, 6}, {6, 4, 6}});
    appendLapSummaryDefinition(data, 1);
    appendPauseSessionDefinition(data);
    for (std::uint32_t second = 0; second <= 30; ++second) {
        data.push_back(0);
        appendUInt32(data, 1'000 + second);
        appendUInt32(data, std::min(second, 20U) * 500U);
        appendUInt32(data, second <= 20 ? 5'000U : 0U);
    }
    appendLapSummary(data, 1, 1'025, 1'000, lapMilliseconds, lapMilliseconds, 10'061, 20);
    data.push_back(2);
    appendUInt32(data, 1'030); appendUInt32(data, 1'000);
    appendUInt32(data, 30'000); appendUInt32(data, 30'000);
    appendUInt32(data, 10'061); appendUInt16(data, 20);
    return makeFIT(data);
}

std::vector<std::uint8_t> makeDecelerationFIT(std::uint8_t sport, const std::string &variation) {
    std::vector<std::uint8_t> data{0x41, 0, 0, 18, 0, 2, 2, 4, 6, 5, 1, 0, 1};
    appendUInt32(data, 1'000);
    data.push_back(sport);
    appendRecordDefinition(data, {{253, 4, 6}, {5, 4, 6}, {6, 4, 6}});
    const auto speed = [](int second) { return std::clamp(5.0 - (second - 29) * 0.5, 1.0, 5.0); };
    double distance = 0.0;
    for (int second = 0; second <= 60; ++second) {
        if (second > 0) { distance += speed(second); }
        data.push_back(0);
        appendUInt32(data, 1'000 + second + (variation == "gap" && second >= 34 ? 10 : 0));
        appendUInt32(data, variation == "missing distance" && second == 34 ? UINT32_MAX
            : variation == "distance reset" && second == 34 ? 0U : static_cast<std::uint32_t>(distance * 100));
        appendUInt32(data, variation == "missing speed" && second == 34 ? UINT32_MAX
            : variation == "new acceleration" && second == 40 ? 5'000U
            : variation == "stop with distance" && second >= 37 ? 0U
            : static_cast<std::uint32_t>(speed(second - 3) * 1'000));
    }
    return makeFIT(data);
}


std::vector<std::uint8_t> makeLapBeyondSessionFIT() {
    std::vector<std::uint8_t> data;
    appendRecordDefinition(data, {{253, 4, 6}, {5, 4, 6}, {6, 4, 6}});
    appendLapSummaryDefinition(data, 1);
    appendSessionTailDefinition(data, true);
    const std::array<std::uint32_t, 3> timestamps{1'000, 1'100, 1'101};
    const std::array<std::uint32_t, 3> distance{0, 40'000, 40'400};
    for (std::size_t index = 0; index < timestamps.size(); ++index) {
        data.push_back(0); appendUInt32(data, timestamps[index]);
        appendUInt32(data, distance[index]); appendUInt32(data, 4'000);
    }
    appendLapSummary(data, 1, 1'101, 1'000, 101'000, 101'000, 41'000, 20);
    appendTailSession(data, 1'101, 1'000, 101'500, 101'500, 40'500, true);
    return makeFIT(data);
}

std::vector<std::uint8_t> makeContinuousLapAnchorFIT() {
    std::vector<std::uint8_t> data;
    appendRecordDefinition(data, {{253, 4, 6}, {5, 4, 6}, {6, 4, 6}});
    appendLapSummaryDefinition(data, 1);
    const std::array<std::uint32_t, 4> timestamps{1'000, 1'182, 1'183, 1'184};
    const std::array<std::uint32_t, 4> distance{0, 99'300, 99'750, 100'200};
    for (std::size_t index = 0; index < timestamps.size(); ++index) {
        data.push_back(0); appendUInt32(data, timestamps[index]);
        appendUInt32(data, distance[index]); appendUInt32(data, 4'500);
    }
    appendLapSummary(data, 1, 1'183, 1'000, 182'680, 182'680, 100'000, 42);
    return makeFIT(data);
}

std::vector<std::uint8_t> makeFIT(const std::vector<std::uint8_t> &data) {
    std::vector<std::uint8_t> file(14, 0);
    file[0] = 14;
    file[1] = 0x10;
    file[4] = static_cast<std::uint8_t>(data.size() & 0xFF);
    file[5] = static_cast<std::uint8_t>((data.size() >> 8) & 0xFF);
    file[6] = static_cast<std::uint8_t>((data.size() >> 16) & 0xFF);
    file[7] = static_cast<std::uint8_t>((data.size() >> 24) & 0xFF);
    file[8] = '.';
    file[9] = 'F';
    file[10] = 'I';
    file[11] = 'T';
    const std::uint16_t headerCRC = rto::fit::computeFITCRC(file.data(), 12);
    file[12] = static_cast<std::uint8_t>(headerCRC & 0xFF);
    file[13] = static_cast<std::uint8_t>(headerCRC >> 8);
    file.insert(file.end(), data.begin(), data.end());
    const std::uint16_t fileCRC = rto::fit::computeFITCRC(file.data(), file.size());
    appendUInt16(file, fileCRC);
    return file;
}

std::vector<std::uint8_t> makeSyntheticFIT() {
    std::vector<std::uint8_t> data;
    appendRecordDefinition(data, {
        {253, 4, 6}, // timestamp, uint32
        {0, 4, 0x85}, // latitude, sint32
        {1, 4, 0x85}, // longitude, sint32
        {2, 2, 4}, // altitude / 5 - 500
        {3, 1, 2}, // heart rate
        {4, 1, 2}, // cadence
        {5, 4, 6}, // distance / 100
        {6, 4, 6}, // speed / 1000
        {7, 2, 4}, // power
        {13, 1, 1}, // temperature
        {85, 4, 6}, // step length / 10000
    });

    data.push_back(0);
    appendUInt32(data, 1'000);
    appendUInt32(data, 0); // legal 0° latitude
    appendUInt32(data, 0); // legal 0° longitude
    appendUInt16(data, 2'500); // legal 0 m altitude
    data.push_back(0); // legal 0 bpm
    data.push_back(0); // legal 0 cadence
    appendUInt32(data, 0); // legal 0 m distance
    appendUInt32(data, 0); // legal 0 m/s speed
    appendUInt16(data, 0); // legal 0 W
    data.push_back(0); // legal 0°C
    appendUInt32(data, 10'000); // 1 m

    data.push_back(0);
    appendUInt32(data, 1'010);
    appendUInt32(data, 119'304'647); // 10° latitude in FIT semicircles
    appendUInt32(data, 238'609'294); // 20° longitude in FIT semicircles
    appendUInt16(data, 2'550); // 10 m altitude
    data.push_back(100);
    data.push_back(170);
    appendUInt32(data, 1'000); // 10 m distance
    appendUInt32(data, 5'000); // 5 m/s
    appendUInt16(data, 250);
    data.push_back(20);
    appendUInt32(data, 20'000); // 2 m

    appendSessionDefinition(data);
    data.push_back(1);
    appendUInt32(data, 1'010);
    appendUInt16(data, 123);
    return makeFIT(data);
}

class TemporaryFIT final {
public:
    explicit TemporaryFIT(const std::vector<std::uint8_t> &bytes = makeSyntheticFIT(),
                          const char *name = "rto-core-bridge-windows-synthetic.fit") {
        path_ = std::filesystem::temp_directory_path()
            / name;
        std::ofstream stream(path_, std::ios::binary | std::ios::trunc);
        assert(stream);
        stream.write(reinterpret_cast<const char *>(bytes.data()),
            static_cast<std::streamsize>(bytes.size()));
        assert(stream);
    }

    ~TemporaryFIT() {
        std::error_code ignored;
        std::filesystem::remove(path_, ignored);
    }

    std::string utf8Path() const {
        return path_.u8string();
    }

private:
    std::filesystem::path path_;
};

void checkCreateAndSamples(RTOTelemetrySession *session) {
    RTOCoreErrorV1 error{};
    assert(rto_session_duration_v1(session) == 10.0);
    const std::uint64_t available = rto_session_available_fields_v1(session);
    assert((available & RTO_VALID_ELAPSED_SECONDS) != 0);
    assert((available & RTO_VALID_SPEED_MPS) != 0);
    assert((available & RTO_VALID_STEP_LENGTH_M) != 0);
    assert((available & RTO_VALID_TOTAL_CALORIES) != 0);
    assert((available & RTO_VALID_TOTAL_ASCENT_M) != 0);

    RTOTelemetrySnapshotV1 v1{};
    assert(rto_session_sample_v1(session, -1.0, &v1, &error));
    assert(v1.abi_version == RTO_CORE_ABI_VERSION);
    assert(v1.struct_size == sizeof(v1));
    assert(v1.elapsed_seconds == 0.0);
    assert(std::abs(v1.speed_mps - 0.35) < 0.000001);
    assert(v1.distance_m == 0.0);
    assert(v1.altitude_m == 0.0);
    assert((v1.valid_fields & RTO_VALID_SPEED_MPS) != 0);
    assert((v1.valid_fields & RTO_VALID_DISTANCE_M) != 0);
    assert((v1.valid_fields & RTO_VALID_LATITUDE) != 0);
    assert((v1.valid_fields & RTO_VALID_LONGITUDE) != 0);
    assert((v1.valid_fields & RTO_VALID_ALTITUDE_M) != 0);
    assert((v1.valid_fields & RTO_VALID_HEART_RATE_BPM) != 0);
    assert((v1.valid_fields & RTO_VALID_CADENCE_SPM) != 0);
    assert((v1.valid_fields & RTO_VALID_POWER_WATTS) != 0);
    assert((v1.valid_fields & RTO_VALID_TOTAL_ASCENT_M) != 0);
    assert(v1.total_ascent_m == 0.0);

    RTOTelemetrySnapshotV5 v5{};
    assert(rto_session_sample_v5(session, 5.0, &v5, &error));
    assert(v5.abi_version == RTO_CORE_SNAPSHOT_ABI_VERSION_V5);
    assert(v5.struct_size == sizeof(v5));
    assert(std::abs(v5.speed_mps - 2.007742815) < 0.000001);
    assert(std::abs(v5.distance_m - 5.0) < 0.000001);
    assert(std::abs(v5.altitude_m - 5.0) < 0.000001);
    assert(std::abs(v5.latitude - 5.0) < 0.000001);
    assert(std::abs(v5.longitude - 10.0) < 0.000001);
    assert(v5.cadence_spm == 170); // normalized SPM with a legal zero follows Swift's rounded interpolation.
    assert((v5.valid_fields & RTO_VALID_CADENCE_SPM) != 0);
    assert(std::abs(v5.step_length_m - 1.5) < 0.000001); // Double channels interpolate linearly.
    assert((v5.valid_fields & RTO_VALID_STEP_LENGTH_M) != 0);
    assert(std::abs(v5.total_ascent_m - 5.0) < 0.000001);
    assert((v5.valid_fields & RTO_VALID_TOTAL_ASCENT_M) != 0);

    RTOTelemetrySnapshotV2 v2{};
    RTOTelemetrySnapshotV3 v3{};
    RTOTelemetrySnapshotV4 v4{};
    assert(rto_session_sample_v2(session, 100.0, &v2, &error));
    assert(v2.elapsed_seconds == 10.0);
    assert(std::abs(v2.total_calories - 123.0) < 0.000001);
    assert((v2.valid_fields & RTO_VALID_TOTAL_CALORIES) != 0);
    assert(rto_session_sample_v3(session, 0.0, &v3, &error));
    assert((v3.valid_fields & RTO_VALID_TEMPERATURE_CELSIUS) != 0);
    assert(rto_session_sample_v4(session, 0.0, &v4, &error));
    assert(v4.abi_version == RTO_CORE_SNAPSHOT_ABI_VERSION_V4);
}

void checkRouteAndAltitude(RTOTelemetrySession *session) {
    RTOCoreErrorV1 error{};
    std::size_t count = 0;
    assert(rto_session_route_point_count_v1(session) == 11);
    assert(!rto_session_copy_route_points_v1(session, nullptr, 0, &count, &error));
    assert(count == 11);
    assert(error.code == RTO_CORE_ERROR_INVALID_ARGUMENT);
    std::array<RTORoutePointV1, 11> route{};
    assert(rto_session_copy_route_points_v1(session, route.data(), route.size(), &count, &error));
    assert(count == route.size());
    assert(route.front().latitude == 0.0);
    assert(route.front().longitude == 0.0);

    assert(rto_session_altitude_point_count_v1(session) == 11);
    std::array<RTOAltitudePointV1, 1> tooSmall{};
    assert(!rto_session_copy_altitude_points_v1(
        session, tooSmall.data(), tooSmall.size(), &count, &error));
    assert(count == 11);
    std::array<RTOAltitudePointV2, 11> altitude{};
    assert(rto_session_copy_altitude_points_v2(
        session, altitude.data(), altitude.size(), &count, &error));
    assert(count == altitude.size());
    assert(altitude.front().wall_elapsed_seconds == 0.0);
    assert(altitude.back().wall_elapsed_seconds == 10.0);
    assert(altitude.back().active_elapsed_seconds == 10.0);
    assert((altitude.front().valid_fields & RTO_ALTITUDE_POINT_V2_VALID_ALTITUDE_M) != 0);
    assert((altitude.front().valid_fields & RTO_ALTITUDE_POINT_V2_VALID_DISTANCE_M) != 0);
    assert(rto_session_wall_duration_v1(session) == 10.0);
}

void checkPauseBoundary(RTOTelemetrySession *session, double pauseSeconds) {
    RTOCoreErrorV1 error{};
    for (const auto &[elapsed, wall] : std::array<std::pair<double, double>, 3>{
             {{1.999, 1'001.999}, {2.0, 1'002.0 + pauseSeconds}, {2.001, 1'002.001 + pauseSeconds}}}) {
        RTOTelemetrySnapshotV2 sample{};
        assert(rto_session_sample_v2(session, elapsed, &sample, &error));
        assert(std::abs(sample.timestamp_unix_seconds - (631'065'600.0 + wall)) < 0.000001);
        assert(std::abs(sample.distance_m - elapsed * 3.0) < 0.000001);
    }
}

void checkPauseResumeC1() {
    const std::vector<std::uint8_t> fixture = makePausedFIT();
    TemporaryFIT file(fixture, "rto-core-bridge-windows-paused.fit");
    RTOCoreErrorV1 error{};
    RTOTelemetrySession *session = rto_session_create_v1(file.utf8Path().c_str(), &error);
    assert(session != nullptr);
    assert(rto_session_duration_v1(session) == 3.0);
    assert(rto_session_wall_duration_v1(session) == 13.0);
    checkPauseBoundary(session, 10.0);

    const std::array<int, 4> expectedWallTimestamps{1'000, 1'001, 1'012, 1'013};
    for (int elapsed = 0; elapsed <= 3; ++elapsed) {
        RTOTelemetrySnapshotV2 sample{};
        assert(rto_session_sample_v2(session, static_cast<double>(elapsed), &sample, &error));
        assert(sample.elapsed_seconds == elapsed);
        assert(std::abs(sample.distance_m - (elapsed * 3.0)) < 0.000001);
        assert((sample.valid_fields & RTO_VALID_DISTANCE_M) != 0);
        assert(std::abs(sample.timestamp_unix_seconds
            - (631'065'600.0 + expectedWallTimestamps[static_cast<std::size_t>(elapsed)])) < 0.000001);
    }
    RTOTelemetrySnapshotV1 clamped{};
    assert(rto_session_sample_v1(session, -10, &clamped, &error));
    assert(clamped.elapsed_seconds == 0.0 && clamped.distance_m == 0.0);
    assert(rto_session_sample_v1(session, 99, &clamped, &error));
    assert(clamped.elapsed_seconds == 3.0 && clamped.distance_m == 9.0);

    std::array<RTORoutePointV1, 4> route{};
    std::size_t count = 0;
    std::array<RTORoutePointV1, 3> routeTooSmall{};
    assert(!rto_session_copy_route_points_v1(
        session, routeTooSmall.data(), routeTooSmall.size(), &count, &error));
    assert(count == route.size());
    assert(error.code == RTO_CORE_ERROR_INVALID_ARGUMENT);
    assert(rto_session_copy_route_points_v1(session, route.data(), route.size(), &count, &error));
    assert(count == route.size());
    for (std::size_t index = 0; index < route.size(); ++index) {
        assert(route[index].elapsed_seconds == static_cast<double>(index));
        assert(std::isfinite(route[index].latitude));
        assert(std::isfinite(route[index].longitude));
    }

    std::array<RTOAltitudePointV2, 5> altitude{};
    assert(rto_session_copy_altitude_points_v2(session, altitude.data(), altitude.size(), &count, &error));
    assert(count == altitude.size());
    assert(altitude[2].wall_elapsed_seconds == 2.0 && altitude[2].active_elapsed_seconds == 2.0);
    assert(altitude[3].wall_elapsed_seconds == 12.0 && altitude[3].active_elapsed_seconds == 2.0);
    assert(altitude[3].altitude_m == altitude[2].altitude_m);
    assert(altitude[2].distance_m == 6.0 && altitude[3].distance_m == 6.0);
    assert((altitude[3].valid_fields & RTO_ALTITUDE_POINT_V2_VALID_ALTITUDE_M) != 0);
    assert((altitude[3].valid_fields & RTO_ALTITUDE_POINT_V2_VALID_DISTANCE_M) != 0);
    RTOTelemetrySnapshotV1 summary{};
    assert(rto_session_sample_v1(session, 3.0, &summary, &error));
    assert(summary.total_ascent_m == 2.0);
    assert((summary.valid_fields & RTO_VALID_TOTAL_ASCENT_M) != 0);
    rto_session_release_v1(session);
}

std::vector<std::uint8_t> makeMappedPauseFIT(unsigned lead, unsigned delay, unsigned last = 120) {
    std::vector<std::uint8_t> data;
    appendRecordDefinition(data, {
        {253,4,6}, {0,4,0x85}, {1,4,0x85}, {2,2,4}, {3,1,2}, {4,1,2},
        {5,4,6}, {6,4,6}, {7,2,4}, {13,1,1}});
    appendPauseEventDefinition(data);
    appendTimerEvent(data, 1000, 0);
    appendTimerEvent(data, 1030, 1);
    appendTimerEvent(data, 1090, 0);
    for (unsigned t = 0; t <= last; ++t) {
        if (t > 30 - lead && t < 90 + delay) continue;
        const bool before = t <= 30;
        appendSparseFullRecord(data, 1000 + t, before ? 1000000 : 8000000, 1200000, 3000,
            before ? 162 : 102, before ? 80 : 70, (before ? t : t - 60) * 300,
            3000, before ? 310 : 55, 20);
    }
    return makeFIT(data);
}

void checkMappedPauseReadings() {
    // A stop and a restart share an active timestamp. Exercise the two sides
    // in reverse order so a previous frame cannot supply the held reading.
    for (unsigned lead : {1U, 0U, 5U}) for (unsigned delay : {0U, 1U, 2U}) {
        const auto bytes = makeMappedPauseFIT(lead, delay);
        auto *session = rto_session_create_from_bytes_v1(bytes.data(), bytes.size(), nullptr);
        assert(session);
        for (int frame = 30 * 94; frame >= 30 * 24; --frame) {
            const double wall = frame / 30.0;
            const double active = wall - std::clamp(wall - 30.0, 0.0, 60.0);
            RTOTelemetrySnapshotV7 out{}, legacy{};
            assert(rto_session_sample_mapped_v7(session, active, wall, &out, nullptr));
            assert(rto_session_sample_v7(session, active, &legacy, nullptr));
            // An existing stop record already wins at the collapsed timestamp.
            // The original sampler owns that case and all post-record frames.
            if (lead == 0 || wall <= 30 - lead || wall >= 90 + delay) {
                assert(std::memcmp(&legacy, &out, sizeof(out)) == 0);
            }
            if (lead != 0 || wall < 90) {
                const bool before = wall < 90 + delay;
                assert(out.heart_rate_bpm == (before ? 162 : 102));
                assert(out.power_watts == (before ? 310 : 55));
                assert(out.cadence_spm == (before ? 160 : 140));
                assert((out.valid_fields & RTO_VALID_LATITUDE) && (out.latitude < 0.25) == before);
            }
            assert(out.elapsed_seconds == legacy.elapsed_seconds);
            assert(out.distance_m == legacy.distance_m && out.altitude_m == legacy.altitude_m);
            assert(out.timestamp_unix_seconds == legacy.timestamp_unix_seconds);
        }
        RTOCoreErrorV1 error{};
        RTOTelemetrySnapshotV7 invalid{};
        assert(!rto_session_sample_mapped_v7(
            session, 30, std::numeric_limits<double>::quiet_NaN(), &invalid, &error));
        assert(error.code == RTO_CORE_ERROR_INVALID_ARGUMENT);
        rto_session_release_v1(session);
    }

    // A last record at restart can collapse into the exact stop sample.
    // If the recording ends there, keep the existing end-of-activity result.
    const auto bytes = makeMappedPauseFIT(0, 0, 90);
    auto *session = rto_session_create_from_bytes_v1(bytes.data(), bytes.size(), nullptr);
    assert(session && rto_session_wall_duration_v1(session) == 30);
    RTOTelemetrySnapshotV7 out{}, legacy{};
    assert(rto_session_sample_mapped_v7(session, 30, 30, &out, nullptr));
    assert(rto_session_sample_v7(session, 30, &legacy, nullptr));
    assert(std::memcmp(&legacy, &out, sizeof(out)) == 0);
    rto_session_release_v1(session);
}

void checkMappedSensorGaps() {
    enum class Missing { records, both, heartRate, power, paused, trend, edges, steady, duplicate };
    const auto makeSession = [](unsigned span, Missing kind) {
        std::vector<std::uint8_t> data;
        appendRecordDefinition(data, {
            {253,4,6}, {0,4,0x85}, {1,4,0x85}, {2,2,4}, {3,1,2}, {4,1,2},
            {5,4,6}, {6,4,6}, {7,2,4}, {13,1,1}});
        appendPauseEventDefinition(data);
        appendTimerEvent(data, 1000, 0);
        if (kind == Missing::paused) {
            appendTimerEvent(data, 1060, 1);
            appendTimerEvent(data, 1061, 0);
        }
        for (unsigned t = 0; t <= 120; ++t) {
            const bool gap = t > 59 && t < 59 + span;
            if (gap && (kind == Missing::records || kind == Missing::paused)) continue;
            std::uint8_t hr = t <= 59 ? 155 : 130;
            std::uint16_t power = t <= 59 ? 270 : 0;
            if (kind == Missing::steady) {
                hr = 155;
                power = 0;
            }
            if (kind == Missing::trend && t < 59) hr = 160;
            if (kind == Missing::edges) {
                if (t < 3 || t > 117) {
                    hr = 255;
                    power = 65535;
                }
            } else if (gap) {
                if (kind != Missing::power) hr = 255;
                if (kind != Missing::heartRate) power = 65535;
            }
            appendSparseFullRecord(data, 1000 + t, 1000000, 1200000, 3000,
                hr, 80, t * 300, 3000, power, 20);
            if (kind == Missing::duplicate && t == 59) {
                appendSparseFullRecord(data, 1000 + t, 1000000, 1200000, 3000,
                    150, 80, t * 300, 3000, 260, 20);
            }
        }
        const auto bytes = makeFIT(data);
        auto *session = rto_session_create_from_bytes_v1(bytes.data(), bytes.size(), nullptr);
        assert(session);
        return session;
    };

    for (auto kind : {Missing::records, Missing::both, Missing::heartRate, Missing::power, Missing::edges}) {
        for (unsigned span : {1U, 2U, 3U, 4U, 6U, 10U, 11U}) {
            auto *session = makeSession(span, kind);
            // Query backwards at video frame times, including the original endpoints.
            for (int frame = 120 * 30; frame >= 0; --frame) {
                const double t = frame / 30.0;
                RTOTelemetrySnapshotV7 actual{}, expected{};
                assert(rto_session_sample_mapped_v7(session, t, t, &actual, nullptr));
                assert(rto_session_sample_v7(session, t, &expected, nullptr));
                if (kind != Missing::edges && span > 1 && t > 59 && t < 59 + span) {
                    const double x = (t - 59) / span;
                    const double weight = x * x * (3 - 2 * x);
                    if (kind != Missing::power && span <= 10) {
                        expected.heart_rate_bpm = static_cast<int>(std::lround(155 - 25 * weight));
                        expected.valid_fields |= RTO_VALID_HEART_RATE_BPM;
                    }
                    if (kind != Missing::heartRate && span <= 3) {
                        expected.power_watts = static_cast<int>(std::lround(270 - 270 * weight));
                        expected.valid_fields |= RTO_VALID_POWER_WATTS;
                    }
                }
                assert(std::memcmp(&actual, &expected, sizeof(actual)) == 0);
            }
            rto_session_release_v1(session);
        }
    }

    // The preceding downward slope contributes to the curve, but the flat
    // right neighbor stops it at 130. A short stop must break both channels.
    auto *trend = makeSession(6, Missing::trend);
    auto *paused = makeSession(3, Missing::paused);
    RTOTelemetrySnapshotV7 out{};
    assert(rto_session_sample_mapped_v7(trend, 62, 62, &out, nullptr));
    assert(out.heart_rate_bpm == 139);
    for (double wall : {60.5, 59.75, 61.5, 60.0, 61.0}) {
        const double active = wall - std::clamp(wall - 60.0, 0.0, 1.0);
        assert(rto_session_sample_mapped_v7(paused, active, wall, &out, nullptr));
        assert(out.heart_rate_bpm == 155 && out.power_watts == 270);
    }
    rto_session_release_v1(trend);
    rto_session_release_v1(paused);

    auto *steady = makeSession(3, Missing::steady);
    auto *duplicate = makeSession(3, Missing::duplicate);
    for (double t : {60.0, 61.5, 60.25, 61.0, 60.0}) {
        assert(rto_session_sample_mapped_v7(steady, t, t, &out, nullptr));
        assert((out.valid_fields & RTO_VALID_HEART_RATE_BPM) && out.heart_rate_bpm == 155);
        assert((out.valid_fields & RTO_VALID_POWER_WATTS) && out.power_watts == 0);
        RTOTelemetrySnapshotV7 original{};
        assert(rto_session_sample_mapped_v7(duplicate, t, t, &out, nullptr));
        assert(rto_session_sample_v7(duplicate, t, &original, nullptr));
        assert(std::memcmp(&out, &original, sizeof(out)) == 0);
    }
    rto_session_release_v1(steady);
    rto_session_release_v1(duplicate);
}

void checkSparseTimerPauseBoundaries() {
    for (const bool withLap : {false, true}) {
        const auto bytes = makeSummaryAfterResumeFIT(withLap);
        auto *session = rto_session_create_from_bytes_v1(bytes.data(), bytes.size(), nullptr);
        assert(session && rto_session_duration_v1(session) == 14);
        assert(rto_session_wall_duration_v1(session) == 74);
        rto_session_release_v1(session);
    }
    for (const bool twice : {false, true}) {
        const auto bytes = makeSparseTimerPauseFIT(twice ? SparseTimerPauses::two : SparseTimerPauses::one);
        auto *session = rto_session_create_from_bytes_v1(bytes.data(), bytes.size(), nullptr);
        assert(session);
        assert(rto_session_duration_v1(session) == 14);
        assert(rto_session_wall_duration_v1(session) == (twice ? 94 : 74));
        std::vector<RTOAltitudePointV2> points(rto_session_altitude_point_count_v1(session));
        std::size_t written = 0;
        assert(rto_session_copy_altitude_points_v2(session, points.data(), points.size(), &written, nullptr));
        assert(written == points.size());
        double previousWall = -1.0;
        double previousActive = -1.0;
        for (const auto &point : points) {
            const double wall = point.wall_elapsed_seconds;
            const double expectedActive = wall - std::clamp(wall - 10, 0.0, 60.0)
                - (twice ? std::clamp(wall - 72, 0.0, 20.0) : 0.0);
            assert(std::abs(point.active_elapsed_seconds - expectedActive) < 0.000001);
            assert(wall > previousWall && point.active_elapsed_seconds >= previousActive);
            previousWall = wall;
            previousActive = point.active_elapsed_seconds;
        }
        const auto checkHold = [&](double stop, double resume, double active) {
            for (const double boundary : {stop, resume}) {
                const auto point = std::find_if(points.begin(), points.end(), [boundary](const auto &value) {
                    return value.wall_elapsed_seconds == boundary;
                });
                assert(point != points.end() && point->active_elapsed_seconds == active);
                assert(point->distance_m == active * 3.0 && point->altitude_m == 100.0 + active);
            }
        };
        checkHold(10, 70, 10);
        if (twice) checkHold(72, 92, 12);
        for (const double active : {12.1, 9.5, 10.0, 10.25, 11.999, 12.0, 7.0, 9.5}) {
            RTOTelemetrySnapshotV6 sample{};
            assert(rto_session_sample_v6(session, active, &sample, nullptr));
            const double elapsedWall = active + (active >= 10 ? 60.0 : 0.0)
                + (twice && active >= 12 ? 20.0 : 0.0);
            assert(std::abs(sample.timestamp_unix_seconds - (631'066'600.0 + elapsedWall)) < 0.000001);
            assert(std::abs(sample.distance_m - active * 3.0) < 0.000001);
        }
        auto *trimmed = rto_series_trim_v1(session, 8, 13, true, nullptr);
        assert(trimmed && rto_session_wall_duration_v1(trimmed) == (twice ? 85 : 65));
        RTOTelemetrySnapshotV6 trimmedSnapshot{};
        assert(rto_session_sample_v6(trimmed, 1.5, &trimmedSnapshot, nullptr));
        assert(trimmedSnapshot.timestamp_unix_seconds == 631'066'609.5);
        assert(rto_session_sample_v6(trimmed, 2, &trimmedSnapshot, nullptr));
        assert(trimmedSnapshot.timestamp_unix_seconds == 631'066'670);
        rto_session_release_v1(trimmed);
        rto_session_release_v1(session);
    }
}

void checkTerminalTimerPauseBoundaries() {
    struct HeartRateRecord {
        std::uint32_t wall;
        std::uint8_t heartRate;
    };
    const auto check = [](std::uint32_t stop, bool extraStop,
                          const std::vector<HeartRateRecord> &records,
                          double expectedWall) {
        std::vector<std::uint8_t> bytes;
        appendRecordDefinition(bytes, {{253, 4, 6}, {3, 1, 2}});
        appendPauseEventDefinition(bytes);
        appendTimerEvent(bytes, 1'000, 0);
        appendTimerEvent(bytes, 1'000 + stop, 1);
        if (extraStop) appendTimerEvent(bytes, 1'200, 1);
        for (const auto &[wall, heartRate] : records) {
            bytes.push_back(0);
            appendUInt32(bytes, 1'000 + wall);
            bytes.push_back(heartRate);
        }
        const auto fit = makeFIT(bytes);
        auto *session = rto_session_create_from_bytes_v1(fit.data(), fit.size(), nullptr);
        assert(session && rto_session_wall_duration_v1(session) == expectedWall);
        std::vector<RTOAltitudePointV2> points(rto_session_altitude_point_count_v1(session));
        std::size_t written = 0;
        assert(rto_session_copy_altitude_points_v2(session, points.data(), points.size(), &written, nullptr));
        assert(written == points.size() && points.back().wall_elapsed_seconds == expectedWall);
        double previous = -1;
        for (const auto &point : points) {
            assert(point.wall_elapsed_seconds > previous);
            assert(point.active_elapsed_seconds == std::min(point.wall_elapsed_seconds, static_cast<double>(stop)));
            previous = point.wall_elapsed_seconds;
        }
        if (expectedWall > stop) {
            assert(rto_session_duration_v1(session) == stop);
            assert(std::any_of(points.begin(), points.end(), [stop](const auto &point) {
                return point.wall_elapsed_seconds == stop && point.active_elapsed_seconds == stop;
            }));
            RTOTelemetrySnapshotV6 sample{};
            assert(rto_session_sample_v6(session, 9.5, &sample, nullptr));
            assert(sample.timestamp_unix_seconds == 631'066'609.5);
        }
        rto_session_release_v1(session);
    };
    for (const bool extraStop : {false, true}) {
        check(10, extraStop, {{0, 140}, {4, 146}, {74, 150}}, 74);
    }
    check(10, true, {{0, 140}, {4, 146}, {10, 150}, {74, 150}}, 74);
    check(100, false, {{0, 140}, {4, 146}}, 4);
    check(10, true, {{0, 140}, {4, 146}, {74, UINT8_MAX}}, 9);
}

void checkPauseDisableEventTypes() {
    for (const std::uint8_t eventType : {std::uint8_t{8}, std::uint8_t{9}}) {
        TemporaryFIT file(
            makePausedFIT(eventType),
            "rto-core-bridge-windows-paused-disable.fit");
        RTOCoreErrorV1 error{};
        RTOTelemetrySession *session =
            rto_session_create_v1(file.utf8Path().c_str(), &error);
        assert(session != nullptr);
        assert(rto_session_duration_v1(session) == 3.0);
        assert(rto_session_wall_duration_v1(session) == 13.0);
        assert(rto_series_pause_count_v1(session) == 1);
        double start = -1.0, duration = -1.0;
        assert(rto_series_copy_pause_v1(session, 0, &start, &duration));
        assert(start == 2 && duration == 10);
        assert(!rto_series_copy_pause_v1(session, 1, &start, &duration));
        assert(!rto_series_copy_pause_v1(session, 0, nullptr, &duration));
        assert(!rto_series_copy_pause_v1(nullptr, 0, &start, &duration));
        RTOTelemetrySnapshotV2 resumed{};
        assert(rto_session_sample_v2(session, 3.0, &resumed, &error));
        assert(resumed.elapsed_seconds == 3.0);
        assert(std::abs(resumed.timestamp_unix_seconds
            - (631'065'600.0 + 1'013.0)) < 0.000001);
        rto_session_release_v1(session);
    }
}

void checkSpeedCorrectionAndSessionTail() {
    RTOCoreErrorV1 error{};
    TemporaryFIT derived(makeSpeedCorrectionFIT(false), "rto-core-bridge-windows-derived-speed.fit");
    RTOTelemetrySession *derivedSession = rto_session_create_v1(derived.utf8Path().c_str(), &error);
    assert(derivedSession != nullptr);
    RTOTelemetrySnapshotV1 derivedSnapshot{};
    assert(rto_session_sample_v1(derivedSession, 2.0, &derivedSnapshot, &error));
    assert(std::abs(derivedSnapshot.distance_m - 10.0) < 0.000001);
    assert(std::abs(derivedSnapshot.speed_mps - 5.0) < 0.000001);
    assert((derivedSnapshot.valid_fields & RTO_VALID_SPEED_MPS) != 0);
    rto_session_release_v1(derivedSession);

    TemporaryFIT highSpeed(makeSpeedCorrectionFIT(true), "rto-core-bridge-windows-high-speed.fit");
    RTOTelemetrySession *highSpeedSession = rto_session_create_v1(highSpeed.utf8Path().c_str(), &error);
    assert(highSpeedSession != nullptr);
    RTOTelemetrySnapshotV1 highSpeedSnapshot{};
    assert(rto_session_sample_v1(highSpeedSession, 2.0, &highSpeedSnapshot, &error));
    assert(std::abs(highSpeedSnapshot.speed_mps - 50.0) < 0.000001);
    rto_session_release_v1(highSpeedSession);

    TemporaryFIT tail(makeSessionTailFIT(), "rto-core-bridge-windows-session-tail.fit");
    RTOTelemetrySession *tailSession = rto_session_create_v1(tail.utf8Path().c_str(), &error);
    assert(tailSession != nullptr);
    assert(rto_session_duration_v1(tailSession) == 5.0);
    RTOTelemetrySnapshotV2 tailSnapshot{};
    assert(rto_session_sample_v2(tailSession, 5.0, &tailSnapshot, &error));
    assert(std::abs(tailSnapshot.distance_m - 5.0) < 0.000001);
    assert(std::abs(tailSnapshot.speed_mps - 1.0) < 0.000001);
    assert(std::abs(tailSnapshot.total_calories - 50.0) < 0.000001);
    assert((tailSnapshot.valid_fields & (RTO_VALID_DISTANCE_M | RTO_VALID_SPEED_MPS
        | RTO_VALID_TOTAL_CALORIES)) == (RTO_VALID_DISTANCE_M | RTO_VALID_SPEED_MPS
        | RTO_VALID_TOTAL_CALORIES));
    rto_session_release_v1(tailSession);

    TemporaryFIT missingSpeed(
        makeTrailingMissingSpeedFIT(), "rto-core-bridge-windows-trailing-missing-speed.fit");
    RTOTelemetrySession *missingSpeedSession =
        rto_session_create_v1(missingSpeed.utf8Path().c_str(), &error);
    assert(missingSpeedSession != nullptr);
    RTOTelemetrySnapshotV1 missingSpeedSnapshot{};
    assert(rto_session_sample_v1(missingSpeedSession, 185.0, &missingSpeedSnapshot, &error));
    assert(std::abs(missingSpeedSnapshot.speed_mps - 5.525) < 0.000001);
    rto_session_release_v1(missingSpeedSession);

    TemporaryFIT subsecond(makeSubsecondSessionTailFIT(), "rto-core-bridge-windows-subsecond-tail.fit");
    RTOTelemetrySession *subsecondSession = rto_session_create_v1(subsecond.utf8Path().c_str(), &error);
    assert(subsecondSession != nullptr);
    assert(std::abs(rto_session_duration_v1(subsecondSession) - 1.2) < 0.000001);
    RTOTelemetrySnapshotV1 subsecondSnapshot{};
    assert(rto_session_sample_v1(subsecondSession, 1.2, &subsecondSnapshot, &error));
    // The 0.2 s summary tail must retain the device speed, not manufacture a spike.
    assert(std::abs(subsecondSnapshot.speed_mps - 3.0) < 0.000001);
    rto_session_release_v1(subsecondSession);

    TemporaryFIT sameTime(makeSameTimeDistanceTailFIT(), "rto-core-same-time-distance-tail.fit");
    auto *sameTimeSession = rto_session_create_v1(sameTime.utf8Path().c_str(), &error);
    assert(sameTimeSession);
    assert(rto_session_duration_v1(sameTimeSession) == 10.0);
    assert(rto_session_wall_duration_v1(sameTimeSession) == 10.0);
    RTOTelemetrySnapshotV2 sameTimeTail{};
    assert(rto_session_sample_v2(sameTimeSession, 10.0, &sameTimeTail, &error));
    assert(sameTimeTail.distance_m == 35.0);
    assert(sameTimeTail.timestamp_unix_seconds == 631'066'610.0);
    // A distance-only summary update must not turn the final standing record
    // or the preceding standing record into a distance-derived speed spike.
    assert(sameTimeTail.speed_mps == 0.0 && (sameTimeTail.valid_fields & RTO_VALID_SPEED_MPS));
    assert(rto_session_sample_v2(sameTimeSession, 9.0, &sameTimeTail, &error));
    assert(sameTimeTail.distance_m == 30.0 && sameTimeTail.speed_mps == 0.0);
    rto_session_release_v1(sameTimeSession);

    TemporaryFIT laterPartial(makeLaterPartialSessionFIT(), "rto-core-bridge-windows-later-partial-session.fit");
    RTOTelemetrySession *laterPartialSession = rto_session_create_v1(laterPartial.utf8Path().c_str(), &error);
    assert(laterPartialSession != nullptr);
    // A later session without total_distance is not allowed to override the complete one.
    assert(rto_session_duration_v1(laterPartialSession) == 5.0);
    RTOTelemetrySnapshotV1 laterPartialSnapshot{};
    assert(rto_session_sample_v1(laterPartialSession, 5.0, &laterPartialSnapshot, &error));
    assert(std::abs(laterPartialSnapshot.distance_m - 5.0) < 0.000001);
    rto_session_release_v1(laterPartialSession);
}

void checkC3CatchUpAndTailParity() {
    RTOCoreErrorV1 error{};
    TemporaryFIT startup(makeStartupCatchUpFIT(), "rto-core-bridge-windows-startup-catch-up.fit");
    RTOTelemetrySession *startupSession = rto_session_create_v1(startup.utf8Path().c_str(), &error);
    assert(startupSession != nullptr);
    RTOTelemetrySnapshotV1 first{};
    RTOTelemetrySnapshotV1 early{};
    RTOTelemetrySnapshotV1 stable{};
    assert(rto_session_sample_v1(startupSession, 0.0, &first, &error));
    assert(rto_session_sample_v1(startupSession, 2.0, &early, &error));
    assert(rto_session_sample_v1(startupSession, 4.0, &stable, &error));
    assert(std::abs(first.speed_mps - 0.35) < 0.000001);
    assert(early.speed_mps > first.speed_mps && early.speed_mps < 4.0);
    assert(std::abs(stable.speed_mps - 4.0) < 0.000001);
    rto_session_release_v1(startupSession);

    TemporaryFIT resume(makeResumeCatchUpFIT(), "rto-core-bridge-windows-resume-catch-up.fit");
    RTOTelemetrySession *resumeSession = rto_session_create_v1(resume.utf8Path().c_str(), &error);
    assert(resumeSession != nullptr);
    RTOTelemetrySnapshotV1 resumeAnchor{};
    RTOTelemetrySnapshotV1 resumeStable{};
    assert(rto_session_sample_v1(resumeSession, 11.0, &resumeAnchor, &error));
    assert(rto_session_sample_v1(resumeSession, 13.0, &resumeStable, &error));
    // The pre-run anchor begins the ramp; distance catch-up must not flash at rest.
    assert(resumeAnchor.speed_mps < 2.0);
    assert(std::abs(resumeStable.speed_mps - 4.0) < 0.000001);
    rto_session_release_v1(resumeSession);

    TemporaryFIT tail(makeTailInheritanceFIT(), "rto-core-bridge-windows-tail-inheritance.fit");
    RTOTelemetrySession *tailSession = rto_session_create_v1(tail.utf8Path().c_str(), &error);
    assert(tailSession != nullptr);
    RTOTelemetrySnapshotV1 tailSnapshot{};
    assert(rto_session_sample_v1(tailSession, 2.0, &tailSnapshot, &error));
    assert(tailSnapshot.heart_rate_bpm == 101 && tailSnapshot.cadence_spm == 162);
    assert((tailSnapshot.valid_fields & (RTO_VALID_HEART_RATE_BPM | RTO_VALID_CADENCE_SPM))
        == (RTO_VALID_HEART_RATE_BPM | RTO_VALID_CADENCE_SPM));
    rto_session_release_v1(tailSession);
}

void checkEdgeSpeedPlateauParity() {
    RTOCoreErrorV1 error{};

    TemporaryFIT leading(makeLeadingStaleSpeedPlateauFIT(), "rto-core-bridge-windows-leading-plateau.fit");
    RTOTelemetrySession *leadingSession = rto_session_create_v1(leading.utf8Path().c_str(), &error);
    assert(leadingSession != nullptr);
    RTOTelemetrySnapshotV1 leadingMiddle{};
    RTOTelemetrySnapshotV1 leadingDistance{};
    assert(rto_session_sample_v1(leadingSession, 1.0, &leadingMiddle, &error));
    assert(rto_session_sample_v1(leadingSession, 2.0, &leadingDistance, &error));
    // A stable startup reading is redrawn toward the next higher speed only
    // because the one-second distance segment disagrees by the 1.6x gate.
    assert(leadingMiddle.speed_mps > 3.0 && leadingMiddle.speed_mps < 6.0);
    assert(leadingDistance.speed_mps > leadingMiddle.speed_mps && leadingDistance.speed_mps < 6.0);
    assert(std::abs(leadingDistance.distance_m - 6.0) < 0.000001);
    assert((leadingDistance.valid_fields & (RTO_VALID_SPEED_MPS | RTO_VALID_DISTANCE_M))
        == (RTO_VALID_SPEED_MPS | RTO_VALID_DISTANCE_M));
    rto_session_release_v1(leadingSession);

    TemporaryFIT trailing(makeTrailingStaleSpeedPlateauFIT(false), "rto-core-bridge-windows-trailing-plateau.fit");
    RTOTelemetrySession *trailingSession = rto_session_create_v1(trailing.utf8Path().c_str(), &error);
    assert(trailingSession != nullptr);
    RTOTelemetrySnapshotV1 trailingSnapshot{};
    assert(rto_session_sample_v1(trailingSession, 17.0, &trailingSnapshot, &error));
    assert(std::abs(trailingSnapshot.speed_mps - 6.0) < 0.000001);
    assert(std::abs(trailingSnapshot.distance_m - 102.0) < 0.000001);
    rto_session_release_v1(trailingSession);

    TemporaryFIT frozen(makeTrailingStaleSpeedPlateauFIT(true), "rto-core-bridge-windows-frozen-tail-plateau.fit");
    RTOTelemetrySession *frozenSession = rto_session_create_v1(frozen.utf8Path().c_str(), &error);
    assert(frozenSession != nullptr);
    RTOTelemetrySnapshotV1 frozenSnapshot{};
    assert(rto_session_sample_v1(frozenSession, 17.0, &frozenSnapshot, &error));
    // A legitimate high platform has no positive distance target/evidence when
    // the distance channel is frozen, so it remains untouched.
    assert(std::abs(frozenSnapshot.speed_mps - 50.0) < 0.000001);
    rto_session_release_v1(frozenSession);

    TemporaryFIT subsecond(makeSubsecondLapAnchorPlateauFIT(), "rto-core-bridge-windows-subsecond-lap-plateau.fit");
    RTOTelemetrySession *subsecondSession = rto_session_create_v1(subsecond.utf8Path().c_str(), &error);
    assert(subsecondSession != nullptr);
    RTOTelemetrySnapshotV1 subsecondSnapshot{};
    assert(rto_session_sample_v1(subsecondSession, 17.0, &subsecondSnapshot, &error));
    // The 0.2 s lap-anchor segment has a large apparent distance speed, but is
    // deliberately excluded from the >= 1 s evidence gate.
    assert(std::abs(subsecondSnapshot.speed_mps - 5.0) < 0.000001);
    rto_session_release_v1(subsecondSession);
}

void checkStartupCadenceParity() {
    TemporaryFIT fixture(makeStartupCadenceFIT(), "rto-core-bridge-windows-startup-cadence.fit");
    RTOCoreErrorV1 error{};
    RTOTelemetrySession *session = rto_session_create_v1(fixture.utf8Path().c_str(), &error);
    assert(session != nullptr);

    const std::array<int, 7> expectedCadence{0, 60, 120, 180, 240, 300, 360};
    for (std::size_t elapsed = 0; elapsed < expectedCadence.size(); ++elapsed) {
        RTOTelemetrySnapshotV1 sample{};
        assert(rto_session_sample_v1(session, static_cast<double>(elapsed), &sample, &error));
        assert(sample.cadence_spm == expectedCadence[elapsed]);
        assert((sample.valid_fields & RTO_VALID_CADENCE_SPM) != 0);
    }
    RTOTelemetrySnapshotV1 existing{};
    assert(rto_session_sample_v1(session, 7.0, &existing, &error));
    // The first positive cadence ends enrichment; later device readings remain exact.
    assert(existing.cadence_spm == 330);
    rto_session_release_v1(session);
}

void checkConservativeRunningDeceleration() {
    RTOCoreErrorV1 error{};
    for (const std::string variation : {"", "missing distance", "missing speed", "gap", "distance reset",
                                        "new acceleration", "stop with distance"}) {
        TemporaryFIT running(makeDecelerationFIT(1, variation), "rto-deceleration-running.fit");
        TemporaryFIT cycling(makeDecelerationFIT(2, variation), "rto-deceleration-control.fit");
        auto *session = rto_session_create_v1(running.utf8Path().c_str(), &error);
        auto *control = rto_session_create_v1(cycling.utf8Path().c_str(), &error);
        assert(session && control);
        double previousSpeed = 5.0;
        for (int elapsed = 0; elapsed <= 60; ++elapsed) {
            RTOTelemetrySnapshotV2 sample{}, original{};
            assert(rto_session_sample_v2(session, elapsed, &sample, &error));
            assert(rto_session_sample_v2(control, elapsed, &original, &error));
            assert(sample.distance_m == original.distance_m);
            assert(sample.timestamp_unix_seconds == original.timestamp_unix_seconds);
            if (!variation.empty() || elapsed < 30 || elapsed > 45) {
                assert(sample.speed_mps == original.speed_mps);
            } else {
                assert(sample.speed_mps <= previousSpeed);
                bool onDeviceCurve = false;
                for (int lead = 0; lead <= 2; ++lead) {
                    RTOTelemetrySnapshotV2 future{};
                    assert(rto_session_sample_v2(control, elapsed + lead, &future, &error));
                    onDeviceCurve |= sample.speed_mps == future.speed_mps;
                }
                assert(onDeviceCurve);
                if (elapsed == 34) { assert(sample.speed_mps == 3.0 && original.speed_mps == 4.0); }
            }
            previousSpeed = sample.speed_mps;
        }
        rto_session_release_v1(session);
        rto_session_release_v1(control);
    }
}

void checkLapDistanceAnchors() {
    RTOCoreErrorV1 error{};

    TemporaryFIT standstill(makeLapAnchorStandstillFIT(), "rto-core-bridge-windows-lap-standstill.fit");
    RTOTelemetrySession *standstillSession = rto_session_create_v1(standstill.utf8Path().c_str(), &error);
    assert(standstillSession != nullptr);
    RTOTelemetrySnapshotV1 anchor{};
    assert(rto_session_sample_v1(standstillSession, 25.0, &anchor, &error));
    assert(std::abs(anchor.distance_m - 100.61) < 0.01);
    // The 25.05 s lap summary merges into the 25 s standing record rather than
    // creating a short distance-derived segment speed.
    for (int elapsed = 21; elapsed <= 30; ++elapsed) {
        RTOTelemetrySnapshotV1 sample{};
        assert(rto_session_sample_v1(standstillSession, static_cast<double>(elapsed), &sample, &error));
        assert(sample.speed_mps == 0.0);
        if (elapsed >= 25) assert(std::abs(sample.distance_m - 100.61) < 0.000001);
    }
    rto_session_release_v1(standstillSession);

    TemporaryFIT inserted(makeLapAnchorStandstillFIT(25'500), "rto-core-lap-inserted-standstill.fit");
    standstillSession = rto_session_create_v1(inserted.utf8Path().c_str(), &error);
    assert(standstillSession);
    for (double elapsed = 23.0; elapsed <= 28.0; elapsed += 0.25) {
        RTOTelemetrySnapshotV1 sample{};
        assert(rto_session_sample_v1(standstillSession, elapsed, &sample, &error));
        assert(sample.speed_mps == 0.0);
    }
    rto_session_release_v1(standstillSession);

    TemporaryFIT overrun(makeLapBeyondSessionFIT(), "rto-core-bridge-windows-lap-overrun.fit");
    RTOTelemetrySession *overrunSession = rto_session_create_v1(overrun.utf8Path().c_str(), &error);
    assert(overrunSession != nullptr);
    RTOTelemetrySnapshotV1 beforeTail{};
    RTOTelemetrySnapshotV1 sessionTail{};
    assert(rto_session_sample_v1(overrunSession, 101.0, &beforeTail, &error));
    assert(rto_session_sample_v1(overrunSession, 101.5, &sessionTail, &error));
    assert(std::abs(beforeTail.distance_m - 404.0) < 0.01);
    assert(std::abs(sessionTail.distance_m - 405.0) < 0.01);
    assert(sessionTail.speed_mps <= 12.0);
    RTOTelemetrySnapshotV2 datedTail{};
    assert(rto_session_sample_v2(overrunSession, 101.5, &datedTail, &error));
    assert(std::abs(datedTail.timestamp_unix_seconds - 631'066'701.5) < 0.000001);
    rto_session_release_v1(overrunSession);

    TemporaryFIT continuous(makeContinuousLapAnchorFIT(), "rto-core-bridge-windows-lap-continuous.fit");
    RTOTelemetrySession *continuousSession = rto_session_create_v1(continuous.utf8Path().c_str(), &error);
    assert(continuousSession != nullptr);
    RTOTelemetrySnapshotV1 split{};
    assert(rto_session_sample_v1(continuousSession, 182.68, &split, &error));
    assert(std::abs(split.distance_m - 1'000.0) < 0.01);
    rto_session_release_v1(continuousSession);
}

void checkLongTimerPauseIsNotRecordingGap() {
    TemporaryFIT file(makePausedFIT(1, 300), "rto-core-long-pause.fit");
    RTOCoreErrorV1 error{};
    RTOTelemetrySession *session = rto_session_create_v1(file.utf8Path().c_str(), &error);
    assert(session != nullptr);
    checkPauseBoundary(session, 300.0);
    assert(rto_session_duration_v1(session) == 3.0);
    assert(rto_session_wall_duration_v1(session) == 303.0);
    for (double time : {1.5, 2.0, 2.5}) {
        RTOTelemetrySnapshotV5 sample{};
        assert(rto_session_sample_v5(session, time, &sample, &error));
        const auto fields = RTO_VALID_HEART_RATE_BPM | RTO_VALID_SPEED_MPS | RTO_VALID_DISTANCE_M;
        assert((sample.valid_fields & fields) == fields);
    }
    rto_session_release_v1(session);
}

std::vector<std::uint8_t> makeRecordingGapFIT(std::uint32_t gap) {
    std::vector<std::uint8_t> bytes;
    appendRecordDefinition(bytes, {{253, 4, 6}, {3, 1, 2}, {5, 4, 6}, {6, 2, 4}});
    for (std::uint32_t elapsed : {0U, 1U, gap + 1U, gap + 2U}) {
        bytes.push_back(0);
        appendUInt32(bytes, 1'000 + elapsed);
        bytes.push_back(160);
        appendUInt32(bytes, elapsed * 300);
        appendUInt16(bytes, 3'000);
    }
    return makeFIT(bytes);
}

void checkRecordingGapValidity() {
    for (std::uint32_t gap : {30U, 31U, 300U}) {
        TemporaryFIT file(makeRecordingGapFIT(gap), "rto-core-recording-gap.fit");
        RTOCoreErrorV1 error{};
        RTOTelemetrySession *session = rto_session_create_v1(file.utf8Path().c_str(), &error);
        assert(session != nullptr);
        for (double time : {1.001, 1.0 + gap / 2.0, gap + 0.999}) {
            RTOTelemetrySnapshotV5 sample{};
            assert(rto_session_sample_v5(session, time, &sample, &error));
            const auto telemetry = RTO_VALID_HEART_RATE_BPM | RTO_VALID_SPEED_MPS | RTO_VALID_DISTANCE_M;
            if (gap > 30) {
                assert((sample.valid_fields & telemetry) == 0);
            } else {
                assert((sample.valid_fields & telemetry) == telemetry);
            }
            assert((sample.valid_fields & RTO_VALID_TIMESTAMP_UNIX_SECONDS) != 0);
            assert(std::abs(sample.timestamp_unix_seconds - (631'066'600.0 + time)) < 0.000001);
        }
        for (double time : {0.0, 1.0, gap + 1.0, gap + 2.0}) {
            RTOTelemetrySnapshotV5 sample{};
            assert(rto_session_sample_v5(session, time, &sample, &error));
            assert((sample.valid_fields & RTO_VALID_HEART_RATE_BPM) != 0);
            assert(sample.heart_rate_bpm == 160);
        }
        rto_session_release_v1(session);
    }
}

void checkSparseFieldValidityAndInterpolation() {
    TemporaryFIT file(makeSparseFieldsFIT(), "rto-core-bridge-windows-sparse.fit");
    RTOCoreErrorV1 error{};
    RTOTelemetrySession *session = rto_session_create_v1(file.utf8Path().c_str(), &error);
    assert(session != nullptr);
    assert(rto_session_duration_v1(session) == 4.0);

    const std::uint64_t available = rto_session_available_fields_v1(session);
    assert((available & RTO_VALID_LATITUDE) != 0);
    assert((available & RTO_VALID_LONGITUDE) != 0);
    assert((available & RTO_VALID_CADENCE_SPM) != 0);

    RTOTelemetrySnapshotV5 zero{};
    assert(rto_session_sample_v5(session, 0.0, &zero, &error));
    assert(zero.altitude_m == 0.0 && zero.distance_m == 0.0);
    assert(std::abs(zero.speed_mps - 0.625) < 0.000001);
    assert(zero.heart_rate_bpm == 0 && zero.cadence_spm == 0 && zero.power_watts == 0);
    assert((zero.valid_fields & RTO_VALID_ALTITUDE_M) != 0);
    assert((zero.valid_fields & RTO_VALID_DISTANCE_M) != 0);
    assert((zero.valid_fields & RTO_VALID_SPEED_MPS) != 0);
    assert((zero.valid_fields & RTO_VALID_HEART_RATE_BPM) != 0);
    assert((zero.valid_fields & RTO_VALID_CADENCE_SPM) != 0);
    assert((zero.valid_fields & RTO_VALID_POWER_WATTS) != 0);

    RTOTelemetrySnapshotV5 held{};
    assert(rto_session_sample_v5(session, 1.0, &held, &error));
    assert(held.altitude_m == 0.0 && held.distance_m == 2.5);
    assert(held.speed_mps == 2.5);
    assert((held.valid_fields & RTO_VALID_ALTITUDE_M) != 0);
    assert((held.valid_fields & RTO_VALID_DISTANCE_M) != 0);
    // A wholly missing/zero startup prefix is deliberately enriched from the
    // first real cadence at 4 s, without changing the source's legal zero at 0 s.
    assert(held.cadence_spm == 50);
    assert((held.valid_fields & RTO_VALID_CADENCE_SPM) != 0);

    RTOTelemetrySnapshotV5 missing{};
    assert(rto_session_sample_v5(session, 2.0, &missing, &error));
    assert(missing.cadence_spm == 100);
    assert((missing.valid_fields & RTO_VALID_CADENCE_SPM) != 0);
    assert(missing.distance_m == 5.0);
    assert(std::abs(missing.speed_mps - 2.886219214) < 0.000001);
    assert((missing.valid_fields & (RTO_VALID_SPEED_MPS | RTO_VALID_DISTANCE_M
        | RTO_VALID_LATITUDE | RTO_VALID_LONGITUDE | RTO_VALID_ALTITUDE_M
        | RTO_VALID_HEART_RATE_BPM | RTO_VALID_POWER_WATTS)) ==
        (RTO_VALID_SPEED_MPS | RTO_VALID_DISTANCE_M | RTO_VALID_LATITUDE
        | RTO_VALID_LONGITUDE | RTO_VALID_ALTITUDE_M | RTO_VALID_HEART_RATE_BPM | RTO_VALID_POWER_WATTS));

    RTOTelemetrySnapshotV5 interpolated{};
    assert(rto_session_sample_v5(session, 3.0, &interpolated, &error));
    assert(interpolated.altitude_m == 10.0 && interpolated.distance_m == 7.5);
    assert(std::abs(interpolated.speed_mps - 3.754829928) < 0.000001 && interpolated.heart_rate_bpm == 100);
    assert((interpolated.valid_fields & RTO_VALID_ALTITUDE_M) != 0);
    assert((interpolated.valid_fields & RTO_VALID_DISTANCE_M) != 0);
    assert((interpolated.valid_fields & RTO_VALID_SPEED_MPS) != 0);
    assert((interpolated.valid_fields & RTO_VALID_HEART_RATE_BPM) != 0);
    assert(interpolated.cadence_spm == 150);
    assert((interpolated.valid_fields & RTO_VALID_CADENCE_SPM) != 0);
    assert((interpolated.valid_fields & RTO_VALID_LATITUDE) != 0);
    assert((interpolated.valid_fields & RTO_VALID_LONGITUDE) != 0);
    rto_session_release_v1(session);
}

void checkFractionalCadenceParity() {
    TemporaryFIT file(makeFractionalCadenceFIT(), "rto-core-bridge-windows-fractional-cadence.fit");
    RTOCoreErrorV1 error{};
    RTOTelemetrySession *session = rto_session_create_v1(file.utf8Path().c_str(), &error);
    assert(session != nullptr);

    RTOTelemetrySnapshotV1 legalZero{};
    assert(rto_session_sample_v1(session, 0.0, &legalZero, &error));
    assert(legalZero.cadence_spm == 0);
    assert((legalZero.valid_fields & RTO_VALID_CADENCE_SPM) != 0);

    RTOTelemetrySnapshotV1 fractional{};
    assert(rto_session_sample_v1(session, 1.0, &fractional, &error));
    assert(fractional.cadence_spm == 161);
    assert((fractional.valid_fields & RTO_VALID_CADENCE_SPM) != 0);
    rto_session_release_v1(session);
}

void checkMissingFieldAvailabilityAndAltitudeValidity() {
    TemporaryFIT file(makeTimestampOnlyFIT(), "rto-core-bridge-windows-timestamp-only.fit");
    RTOCoreErrorV1 error{};
    RTOTelemetrySession *session = rto_session_create_v1(file.utf8Path().c_str(), &error);
    assert(session != nullptr);
    assert(rto_session_available_fields_v1(session)
        == (RTO_VALID_ELAPSED_SECONDS | RTO_VALID_TIMESTAMP_UNIX_SECONDS));
    assert(rto_session_route_point_count_v1(session) == 0);

    RTOTelemetrySnapshotV2 sample{};
    assert(rto_session_sample_v2(session, 1.0, &sample, &error));
    assert(sample.valid_fields == (RTO_VALID_ELAPSED_SECONDS | RTO_VALID_TIMESTAMP_UNIX_SECONDS));

    std::size_t count = 0;
    std::array<RTOAltitudePointV2, 2> tooSmall{};
    assert(!rto_session_copy_altitude_points_v2(
        session, tooSmall.data(), tooSmall.size(), &count, &error));
    assert(count == 3);
    assert(error.code == RTO_CORE_ERROR_INVALID_ARGUMENT);
    std::array<RTOAltitudePointV2, 3> altitude{};
    assert(rto_session_copy_altitude_points_v2(
        session, altitude.data(), altitude.size(), &count, &error));
    assert(count == altitude.size());
    for (const RTOAltitudePointV2 &point : altitude) {
        assert(point.valid_fields == 0);
    }
    rto_session_release_v1(session);
}

void checkTimestampFreeRecordsKeepIndexElapsedAndNoClockTime() {
    TemporaryFIT file(makeTimestampFreeFIT(), "rto-core-bridge-windows-timestamp-free.fit");
    RTOCoreErrorV1 error{};
    RTOTelemetrySession *session = rto_session_create_v1(file.utf8Path().c_str(), &error);
    assert(session != nullptr);
    assert(rto_session_duration_v1(session) == 1.0);

    RTOTelemetrySnapshotV1 v1{};
    RTOTelemetrySnapshotV2 v2{};
    assert(rto_session_sample_v1(session, 0.5, &v1, &error));
    assert(rto_session_sample_v2(session, 0.5, &v2, &error));
    assert(v1.elapsed_seconds == 0.5);
    assert(v2.elapsed_seconds == 0.5);
    assert(v1.valid_fields == v2.valid_fields);
    assert((v2.valid_fields & RTO_VALID_TIMESTAMP_UNIX_SECONDS) == 0);
    assert((v2.valid_fields & RTO_VALID_TOTAL_CALORIES) == 0);
    assert(v2.timestamp_unix_seconds == 0.0);
    rto_session_release_v1(session);
}

void checkLapCaloriesAndSessionFallback() {
    RTOCoreErrorV1 error{};
    for (bool reverse : {false, true}) {
        for (std::uint16_t secondCalories : std::array<std::uint16_t, 2>{200, 0}) {
            const auto bytes = makeMultiSessionCaloriesFIT(reverse, secondCalories);
            auto *session = rto_session_create_from_bytes_v1(bytes.data(), bytes.size(), &error);
            assert(session);
            for (const auto &[time, expected] : std::array<std::pair<double, double>, 5>{
                     {{20, 100.0 + secondCalories}, {5, 50}, {10, 100},
                      {15, 100.0 + secondCalories / 2.0}, {0, 0}}}) {
                RTOTelemetrySnapshotV5 snapshot{};
                assert(rto_session_sample_v5(session, time, &snapshot, &error));
                assert((snapshot.valid_fields & RTO_VALID_TOTAL_CALORIES) != 0);
                assert(std::abs(snapshot.total_calories - expected) < 0.000001);
            }
            rto_session_release_v1(session);
        }
    }
    for (bool middleRecord : {true, false}) {
        TemporaryFIT laps(makeLapCaloriesFIT(middleRecord), "rto-core-bridge-windows-lap-calories.fit");
        RTOTelemetrySession *session = rto_session_create_v1(laps.utf8Path().c_str(), &error);
        assert(session != nullptr);
        for (const auto &[elapsed, expected] : std::array<std::pair<double, double>, 5>{
                 {{0.0, 0.0}, {2.0, 20.0}, {5.0, 50.0}, {7.0, 78.0}, {10.0, 120.0}}}) {
            RTOTelemetrySnapshotV2 sample{};
            assert(rto_session_sample_v2(session, elapsed, &sample, &error));
            assert(std::abs(sample.total_calories - expected) < 0.000001);
            assert((sample.valid_fields & RTO_VALID_TOTAL_CALORIES) != 0);
        }
        rto_session_release_v1(session);
    }
    TemporaryFIT gap(makeLapCaloriesFIT(false, 40), "rto-core-lap-calories-gap.fit");
    RTOTelemetrySession *gapSession = rto_session_create_v1(gap.utf8Path().c_str(), &error);
    assert(gapSession);
    RTOTelemetrySnapshotV2 missing{};
    assert(rto_session_sample_v2(gapSession, 5.0, &missing, &error));
    assert((missing.valid_fields & RTO_VALID_TOTAL_CALORIES) == 0 && missing.total_calories == 0.0);
    assert(rto_session_sample_v2(gapSession, 40.0, &missing, &error));
    assert((missing.valid_fields & RTO_VALID_TOTAL_CALORIES) != 0 && missing.total_calories == 120.0);
    rto_session_release_v1(gapSession);

    // FIT uint16 reserves 0xFFFF for missing. A reported zero is valid.
    for (const std::uint16_t calories : std::array<std::uint16_t, 3>{120, 0, 0xFFFF}) {
        TemporaryFIT fallback(makeSessionCaloriesFallbackFIT(calories), "rto-core-bridge-windows-session-calories.fit");
        auto *session = rto_session_create_v1(fallback.utf8Path().c_str(), &error);
        assert(session != nullptr);
        RTOTelemetrySnapshotV2 sample{};
        assert(rto_session_sample_v2(session, 5.0, &sample, &error));
        if (calories == 0xFFFF) {
            assert((sample.valid_fields & RTO_VALID_TOTAL_CALORIES) == 0);
        } else {
            assert((sample.valid_fields & RTO_VALID_TOTAL_CALORIES) != 0);
            assert(std::abs(sample.total_calories - calories / 2.0) < 0.000001);
        }
        rto_session_release_v1(session);
    }
}

void checkTrailingLapCalories() {
    // The record clock reaches 32 s. The session timer can finish slightly
    // earlier than the last lap timer, even with exactly matching totals.
    const auto makeSession = [](std::uint32_t timerMs, std::uint16_t total,
                                std::uint32_t lastStart, std::uint16_t lastCalories) {
        std::vector<std::uint8_t> bytes;
        appendRecordDefinition(bytes, {{253, 4, 6}});
        appendPauseSessionDefinition(bytes);
        appendLapSummaryDefinition(bytes, 3);
        for (unsigned t = 0; t <= 32; ++t) appendTimestampOnlyRecord(bytes, 1000 + t);
        if (lastStart) {
            appendLapSummary(bytes, 3, 1008, 1000, 8000, 8000, 0, 4);
            appendLapSummary(bytes, 3, 1016, 1008, 8000, 8000, 0, 26);
        }
        const auto lastMs = (32 - lastStart) * 1000;
        appendLapSummary(bytes, 3, 1032, 1000 + lastStart, lastMs, lastMs, 0, lastCalories);
        appendLapSummary(bytes, 2, 1032, 1000, 32000, timerMs, 0, total);
        const auto fit = makeFIT(bytes);
        auto *session = rto_session_create_from_bytes_v1(fit.data(), fit.size(), nullptr);
        assert(session && rto_session_duration_v1(session) == 32);
        return session;
    };
    const auto check = [](const RTOTelemetrySession *session, double t, double expected) {
        RTOTelemetrySnapshotV7 sample{};
        assert(rto_session_sample_mapped_v7(session, t, t, &sample, nullptr));
        assert(sample.valid_fields & RTO_VALID_TOTAL_CALORIES);
        assert(std::abs(sample.total_calories - expected) < 0.000001);
    };
    for (auto ms : {32000U, 31999U, 31500U, 30100U}) {
        const double end = ms / 1000.0;
        auto *single = makeSession(ms, 50, 0, 50);
        auto *split = makeSession(ms, 50, 16, 20);
        for (int frame = 32 * 30; frame >= 0; --frame) {
            const double t = std::min(frame / 30.0, end);
            check(single, frame / 30.0, 50 * t / end);
            check(split, frame / 30.0, t <= 8 ? t / 2 : t <= 16 ? 4 + 26 * (t - 8) / 8
                                                               : 30 + 20 * (t - 16) / (end - 16));
        }
        check(split, end, 50);
        rto_session_release_v1(single);
        rto_session_release_v1(split);
    }
    // The summary is not a ceiling for complete, normally timed laps.
    auto *complete = makeSession(32000, 49, 16, 20);
    check(complete, 16, 30);
    check(complete, 24, 40);
    check(complete, 32, 50);
    rto_session_release_v1(complete);
    // A rounded total still covers the tail when the lap ends late.
    auto *rounded = makeSession(31500, 49, 16, 20);
    check(rounded, 16, 30);
    check(rounded, 31.5, 49);
    check(rounded, 32, 49);
    rto_session_release_v1(rounded);
    // A separate lap starting at the session boundary is not covered.
    auto *outside = makeSession(24000, 40, 24, 20);
    check(outside, 24, 40);
    check(outside, 32, 60);
    rto_session_release_v1(outside);
    // No positive supplement means the reported last lap must still count.
    for (const std::uint16_t total : std::array<std::uint16_t, 3>{0xffff, 30, 25}) {
        auto *session = makeSession(31500, total, 16, 20);
        check(session, 32, 50);
        rto_session_release_v1(session);
    }
}

void checkPartialLapCalorieOverlap() {
    constexpr std::uint16_t missing = UINT16_MAX;
    const auto makeSession = [](std::uint32_t extraMs, std::uint16_t middle, std::uint16_t last,
                                std::uint16_t total, std::uint32_t lastMs = 16000) {
        std::vector<std::uint8_t> bytes;
        appendRecordDefinition(bytes, {{253, 4, 6}});
        appendPauseSessionDefinition(bytes);
        appendLapSummaryDefinition(bytes, 3);
        for (unsigned t = 0; t <= 32; ++t) appendTimestampOnlyRecord(bytes, 1000 + t);
        appendLapSummary(bytes, 3, 1008, 1000, 8000, 8000, 0, 4);
        appendLapSummary(bytes, 3, 1016, 1008, 8000 + extraMs, 8000 + extraMs, 0, middle);
        appendLapSummary(bytes, 3, 1032, 1016, lastMs, lastMs, 0, last);
        appendLapSummary(bytes, 2, 1032, 1000, 32000, 32000, 0, total);
        const auto fit = makeFIT(bytes);
        auto *session = rto_session_create_from_bytes_v1(fit.data(), fit.size(), nullptr);
        assert(session);
        return session;
    };
    const auto check = [](const RTOTelemetrySession *session, double t, double expected) {
        RTOTelemetrySnapshotV7 sample{};
        assert(rto_session_sample_mapped_v7(session, t, t, &sample, nullptr));
        assert(sample.valid_fields & RTO_VALID_TOTAL_CALORIES);
        assert(std::abs(sample.total_calories - expected) < 0.000001);
    };
    // A fractional timer end overlaps the next whole-second start. The
    // overlap contributes only once, even with two adjacent missing laps.
    for (auto ms : {0U, 1U, 29U, 999U}) {
        auto *twoMissing = makeSession(ms, missing, missing, 40);
        auto *oneMissing = makeSession(ms, missing, 7, 40);
        const double boundary = 16 + ms / 1000.0;
        for (int frame = 32 * 30; frame >= 0; --frame) {
            const double t = frame / 30.0;
            check(twoMissing, t, t <= 8 ? t / 2 : 4 + 36 * (t - 8) / 24);
            check(oneMissing, t, t <= 8 ? t / 2 : t <= boundary ? 4 + 29 * (t - 8) / (boundary - 8)
                                                               : 33 + 7 * (t - boundary) / (32 - boundary));
        }
        check(oneMissing, boundary, 33);
        rto_session_release_v1(twoMissing);
        rto_session_release_v1(oneMissing);
    }
    // A whole second of overlap, no usable remainder, or a measured zero
    // must not enable supplementation that previously failed validation.
    auto *large = makeSession(1000, missing, missing, 40);
    check(large, 32, 4);
    rto_session_release_v1(large);
    for (const std::uint16_t total : std::array<std::uint16_t, 3>{missing, 10, 11}) {
        auto *session = makeSession(29, missing, 7, total);
        check(session, 20, 7.5);
        check(session, 32, 11);
        rto_session_release_v1(session);
    }
    auto *complete = makeSession(29, 0, 7, 40, 15000);
    check(complete, 16.029, 4);
    check(complete, 32, 11);
    rto_session_release_v1(complete);
}

void checkCorosDuplicateStrengthCalories() {
    struct Summary {
        std::uint32_t start = 1000, end = 1032, elapsed = 32000, timer = 32000;
        std::uint16_t calories = 40;
        std::uint8_t sport = 10, subSport = 20;
        std::uint32_t distance = UINT32_MAX;
    };
    struct Activity {
        Summary session;
        std::vector<Summary> laps{{}, {}};
        std::uint16_t manufacturer = 294;
        std::uint8_t fileType = 4;
        bool extraSession = false, extraFileID = false, pause = false;
        bool timerBounds = false, setMessage = false, recordCalories = false;
        std::uint8_t stopType = 4;
        std::uint32_t last = 1032;
    };
    const auto load = [](const Activity &a) {
        std::vector<std::uint8_t> bytes{0x44, 0, 0, 0, 0, 2, 0, 1, 0, 1, 2, 0x84, 4, a.fileType};
        appendUInt16(bytes, a.manufacturer);
        if (a.extraFileID) bytes.insert(bytes.end(), {4, 4, 1, 0});
        appendRecordDefinition(bytes, {{253, 4, 6}});
        if (a.timerBounds || a.pause) {
            appendPauseEventDefinition(bytes);
            appendTimerEvent(bytes, 1000, 0);
        }
        if (a.pause) {
            appendTimerEvent(bytes, 1008, 1);
            appendTimerEvent(bytes, 1018, 0);
        }
        for (unsigned time = 1000; time <= a.last; ++time) {
            if (!a.pause || time <= 1008 || time >= 1018) appendTimestampOnlyRecord(bytes, time);
        }
        if (a.timerBounds) appendTimerEvent(bytes, a.last, a.stopType);
        if (a.setMessage) bytes.insert(bytes.end(), {0x45, 0, 0, 225, 0, 1, 5, 1, 0, 5, 1});
        if (a.recordCalories) {
            appendRecordDefinition(bytes, {{253, 4, 6}, {33, 2, 4}});
            appendTimestampOnlyRecord(bytes, a.last);
            appendUInt16(bytes, 40);
        }
        // Both session and lap explicitly identify training / strength training.
        bytes.insert(bytes.end(), {0x42, 0, 0, 18, 0, 8, 253, 4, 6, 2, 4, 6, 7, 4, 6,
                                   8, 4, 6, 9, 4, 6, 11, 2, 4, 5, 1, 0, 6, 1, 0,
                                   0x43, 0, 0, 19, 0, 8, 253, 4, 6, 2, 4, 6, 7, 4, 6,
                                   8, 4, 6, 9, 4, 6, 11, 2, 4, 25, 1, 0, 39, 1, 0});
        const auto add = [&](std::uint8_t type, const Summary &s) {
            appendLapSummary(bytes, type, s.end, s.start, s.elapsed, s.timer, s.distance, s.calories);
            bytes.insert(bytes.end(), {s.sport, s.subSport});
        };
        for (const auto &lap : a.laps) add(3, lap);
        add(2, a.session);
        if (a.extraSession) add(2, a.session);
        const auto fit = makeFIT(bytes);
        auto *session = rto_session_create_from_bytes_v1(fit.data(), fit.size(), nullptr);
        assert(session);
        return session;
    };
    const auto check = [&](const Activity &a, double expected, bool checkCurve = false) {
        auto *session = load(a);
        const auto expect = [&](double active, double wall, double calories) {
            RTOTelemetrySnapshotV7 sample{};
            assert(rto_session_sample_mapped_v7(session, active, wall, &sample, nullptr));
            assert(sample.valid_fields & RTO_VALID_TOTAL_CALORIES);
            assert(std::abs(sample.total_calories - calories) < 0.000001);
        };
        expect(rto_session_duration_v1(session), rto_session_wall_duration_v1(session), expected);
        if (checkCurve) {
            assert(rto_session_duration_v1(session) == 32);
            expect(0, 0, 0);
            expect(8, 8, 10);
            if (a.pause) expect(8, 17.5, 10);
            expect(16.5, a.pause ? 26.5 : 16.5, 20.625);
            for (std::size_t i = 0; i < rto_series_sample_count_v1(session); ++i) {
                RTOCoreSampleV1 stored{};
                assert(rto_series_copy_sample_v1(session, i, &stored));
                const auto &s = stored.telemetry;
                assert(s.valid_fields & RTO_VALID_TOTAL_CALORIES);
                assert(std::abs(s.total_calories - 40 * s.elapsed_seconds / 32) < 0.000001);
            }
        }
        rto_session_release_v1(session);
    };

    check({}, 40, true);
    Activity paused;
    paused.pause = true;
    paused.last = paused.session.end = 1042;
    paused.session.elapsed = 42000;
    paused.laps.assign(2, paused.session);
    check(paused, 40, true);

    Activity other;
    other.manufacturer = 1;
    check(other, 80);
    other = {};
    other.fileType = 5;
    check(other, 80);
    other = {};
    other.extraFileID = true;
    check(other, 80);
    other = {};
    other.extraSession = true;
    check(other, 80);
    other = {};
    other.last = 1033;
    check(other, 80);
    // Even identical, full-length laps must be left alone in other activities.
    for (const auto &classification : {std::pair{1, 0}, std::pair{2, 0}, std::pair{10, 26},
                                       std::pair{10, 255}, std::pair{1, 20}}) {
        Activity differentSport;
        differentSport.session.sport = static_cast<std::uint8_t>(classification.first);
        differentSport.session.subSport = static_cast<std::uint8_t>(classification.second);
        differentSport.laps.assign(2, differentSport.session);
        check(differentSport, 80);
    }
    for (auto field : {&Summary::timer, &Summary::elapsed}) {
        Activity missing;
        missing.session.*field = UINT32_MAX;
        missing.laps.assign(2, missing.session);
        check(missing, 80);
    }
    Activity zero;
    zero.session.calories = 0;
    zero.laps.assign(2, zero.session);
    check(zero, 0);

    for (auto index : {0, 1, 2}) {
        Activity changed;
        auto &summary = index == 2 ? changed.session : changed.laps[index];
        summary.subSport = 0xFF;
        check(changed, 80);
        summary = {};
        summary.sport = 1;
        check(changed, 80);
        summary = {};
        summary.start = index == 2 ? 1001 : 999;
        check(changed, 80);
        summary = {};
        summary.end = 1031;
        check(changed, 80);
        summary = {};
        summary.elapsed = 31999;
        check(changed, 80);
        summary = {};
        summary.timer = index == 2 ? 32001 : 31999;
        check(changed, 80);
        summary = {};
        summary.distance = 100;
        check(changed, 80);
        summary = {};
        summary.calories = 39;
        check(changed, index == 2 ? 80 : 79);
        summary.calories = 0;
        check(changed, index == 2 ? 80 : 40);
        summary.calories = 0xFFFF;
        check(changed, index == 2 ? 80 : 40);
    }
    Activity groups;
    groups.laps = {{1000, 1016, 16000, 16000, 12}, {1016, 1032, 16000, 16000, 28}};
    check(groups, 40);
    groups.laps.push_back(groups.session); // Work intervals followed by a rollup.
    check(groups, 80);
    groups.laps = {groups.laps[0], groups.laps[0], groups.laps[1], groups.laps[1]};
    check(groups, 80); // Paired sets are outside this correction.
    groups.laps = {{}, {}, {1000, UINT32_MAX, 32000, 32000, 0xFFFF}};
    check(groups, 80); // Do not ignore a third, incomplete lap.

    // Each work/rest pair is followed by a shifted copy of the work and
    // the very same rest. The timers sum to exactly 32 s before duplication.
    Activity paired;
    paired.timerBounds = true;
    paired.laps = {{1000, 1010, 10240, 10240, 12}, {1010, 1014, 3920, 3920, UINT16_MAX},
                   {1004, 1014, 10240, 10240, 12}, {1010, 1014, 3920, 3920, UINT16_MAX},
                   {1014, 1027, 12550, 12550, 28}, {1027, 1032, 5290, 5290, UINT16_MAX},
                   {1020, 1032, 12550, 12550, 28}, {1027, 1032, 5290, 5290, UINT16_MAX}};
    const auto read = [](auto *session, double t) {
        RTOTelemetrySnapshotV7 sample{};
        assert(rto_session_sample_mapped_v7(session, t, t, &sample, nullptr));
        assert(sample.valid_fields & RTO_VALID_TOTAL_CALORIES);
        return sample.total_calories;
    };
    const auto checkGroups = [&](const Activity &activity, auto expected) {
        auto *session = load(activity);
        const int duration = static_cast<int>(activity.last - activity.session.start);
        assert(rto_session_duration_v1(session) == duration && rto_session_wall_duration_v1(session) == duration);
        for (int frame = duration * 30; frame >= 0; --frame) {
            const double t = frame / 30.0;
            assert(std::abs(read(session, t) - expected(t)) < 1e-8);
        }
        for (std::size_t i = 0; i < rto_series_sample_count_v1(session); ++i) {
            RTOCoreSampleV1 stored{};
            assert(rto_series_copy_sample_v1(session, i, &stored));
            const auto &s = stored.telemetry;
            assert(s.valid_fields & RTO_VALID_TOTAL_CALORIES);
            assert(std::abs(s.total_calories - expected(s.elapsed_seconds)) < 1e-8);
        }
        rto_session_release_v1(session);
    };
    for (int first : {12, 20}) { // Two distinct sets can burn the same calories.
        auto activity = paired;
        for (int i : {0, 2, 4, 6}) {
            activity.laps[i].calories = static_cast<std::uint16_t>(i < 4 ? first : 40 - first);
        }
        checkGroups(activity, [first](double t) {
            return first * std::clamp(t / 10, 0.0, 1.0)
                + (40 - first) * std::clamp((t - 14) / 13, 0.0, 1.0);
        });
    }
    // Stopping immediately after the last set leaves two identical work
    // laps with no following rest. Count the last set through its final frame.
    auto twoSets = paired;
    twoSets.laps.resize(4);
    twoSets.laps.insert(twoSets.laps.end(), 2, Summary{1014, 1032, 17840, 17840, 28});
    checkGroups(twoSets, [](double t) {
        return 12 * std::clamp(t / 10, 0.0, 1.0) + 28 * std::clamp((t - 14) / 18, 0.0, 1.0);
    });
    auto threeSets = paired;
    threeSets.last = threeSets.session.end = 1040;
    threeSets.session.timer = threeSets.session.elapsed = 40350;
    threeSets.session.calories = 68;
    threeSets.laps.insert(threeSets.laps.end(), 2, Summary{1032, 1040, 8350, 8350, 28});
    checkGroups(threeSets, [](double t) {
        return 12 * std::clamp(t / 10, 0.0, 1.0) + 28 * std::clamp((t - 14) / 13, 0.0, 1.0)
            + 28 * std::clamp((t - 32) / 8, 0.0, 1.0);
    });

    // The last two laps summarize all work and all rest respectively.
    // They overlap the earlier details and both end at the session boundary.
    auto rollup = paired;
    rollup.laps = {paired.laps[0], paired.laps[1], paired.laps[4], paired.laps[5],
                   {1009, 1032, 22790, 22790, 40}, {1023, 1032, 9210, 9210, UINT16_MAX}};
    for (int first : {12, 20}) {
        auto activity = rollup;
        activity.laps[0].calories = static_cast<std::uint16_t>(first);
        activity.laps[2].calories = static_cast<std::uint16_t>(40 - first);
        checkGroups(activity, [first](double t) {
            return first * std::clamp(t / 10, 0.0, 1.0)
                + (40 - first) * std::clamp((t - 14) / 13, 0.0, 1.0);
        });
    }
    auto longerRollup = rollup;
    longerRollup.last = longerRollup.session.end = 1043;
    longerRollup.session.timer = longerRollup.session.elapsed = 43400;
    longerRollup.session.calories = 49;
    longerRollup.laps.resize(4);
    longerRollup.laps.insert(longerRollup.laps.end(), {
        {1032, 1040, 8350, 8350, 9}, {1040, 1043, 3050, 3050, UINT16_MAX},
        {1012, 1043, 31140, 31140, 49}, {1031, 1043, 12260, 12260, UINT16_MAX}});
    checkGroups(longerRollup, [](double t) {
        return 12 * std::clamp(t / 10, 0.0, 1.0) + 28 * std::clamp((t - 14) / 13, 0.0, 1.0)
            + 9 * std::clamp((t - 32) / 8, 0.0, 1.0);
    });

    // Ambiguous inputs must keep the ordinary lap curve, including its interior.
    const auto unchanged = [&](auto mutate, const Activity *source = nullptr) {
        auto activity = source ? *source : paired;
        mutate(activity);
        auto *actual = load(activity);
        activity.manufacturer = 1;
        auto *ordinary = load(activity);
        for (double t = 0; t <= rto_session_duration_v1(actual); t += 0.25) {
            assert(read(actual, t) == read(ordinary, t));
        }
        rto_session_release_v1(ordinary);
        rto_session_release_v1(actual);
    };
    auto garmin = paired;
    garmin.manufacturer = 1;
    // The ordinary curve still counts the shifted lap from 26.55 to 32.55.
    check(garmin, 52 + 28 * 5.45 / 6);
    unchanged([](auto &a) { a.fileType = 5; });
    unchanged([](auto &a) { a.extraFileID = true; });
    unchanged([](auto &a) { a.extraSession = true; });
    unchanged([](auto &a) { a.setMessage = true; });
    unchanged([](auto &a) { a.recordCalories = true; });
    unchanged([](auto &a) { a.pause = true; });
    unchanged([](auto &a) { a.timerBounds = false; });
    unchanged([](auto &a) { a.last = 1033; });
    unchanged([](auto &a) { a.session.distance = 0; });
    unchanged([](auto &a) { a.session.calories++; });
    unchanged([](auto &a) { a.session.timer = ++a.session.elapsed; });
    unchanged([](auto &a) { a.session.sport = 1; });
    unchanged([](auto &a) { a.session.subSport = 26; });
    unchanged([](auto &a) { a.laps[3].sport = 2; });
    unchanged([](auto &a) { a.laps[1].subSport = 255; });
    unchanged([](auto &a) { a.laps[6].distance = 1; });
    unchanged([](auto &a) { a.laps[7].calories = 0; });
    unchanged([](auto &a) { a.laps[2].calories--; });
    unchanged([](auto &a) { a.laps[6].timer++; });
    unchanged([](auto &a) { a.laps[1].elapsed++; });
    unchanged([](auto &a) { a.laps[5].start++; });
    unchanged([](auto &a) { a.laps[2].start = 1000; });
    unchanged([](auto &a) { a.laps[4].start = 1015; });
    unchanged([](auto &a) { a.laps[6].end = 1031; });
    unchanged([](auto &a) { a.laps[3].end--; });
    unchanged([](auto &a) { a.laps[1].calories = a.laps[3].calories = 0; });
    unchanged([](auto &a) { a.laps.resize(6); });
    unchanged([](auto &a) { a.laps.push_back(a.session); });
    unchanged([](auto &a) { a.laps.push_back({1000, UINT32_MAX, 0, 0, UINT16_MAX}); });
    for (const auto *direct : {&twoSets, &threeSets}) {
        unchanged([](auto &a) { a.session.calories--; }, direct);
        unchanged([](auto &a) { a.session.timer = ++a.session.elapsed; }, direct);
        unchanged([](auto &a) { a.laps.back().timer = ++a.laps.back().elapsed; }, direct);
        unchanged([](auto &a) { a.laps.back().calories--; }, direct);
        unchanged([](auto &a) { a.laps.back().start--; }, direct);
        unchanged([](auto &a) { a.laps.back().end--; }, direct);
        unchanged([](auto &a) { a.laps[2].calories++; }, direct);
        unchanged([](auto &a) { a.laps[1].calories = a.laps[3].calories = 0; }, direct);
        unchanged([](auto &a) { a.laps.back().subSport = 26; }, direct);
        unchanged([](auto &a) { a.session.sport = 1; }, direct);
        unchanged([](auto &a) { a.pause = true; }, direct);
        unchanged([](auto &a) { a.stopType = 1; }, direct);
        unchanged([](auto &a) { a.recordCalories = true; }, direct);
        unchanged([](auto &a) { a.setMessage = true; }, direct);
        unchanged([](auto &a) { a.laps.pop_back(); }, direct);
        unchanged([](auto &a) { a.laps.push_back({1000, UINT32_MAX, 0, 0, UINT16_MAX}); }, direct);
    }
    unchanged([](auto &a) { a.laps[4].start = a.laps[5].start = 1013; }, &twoSets);
    unchanged([](auto &a) { a.laps[4].end = a.laps[5].end = 1031; }, &twoSets);
    unchanged([](auto &a) { a.laps[8].calories = a.laps[9].calories = 0; a.session.calories = 40; }, &threeSets);
    for (const auto *source : {&rollup, &longerRollup}) {
        unchanged([](auto &a) { a.setMessage = true; }, source);
        unchanged([](auto &a) { a.recordCalories = true; }, source);
        unchanged([](auto &a) { a.pause = true; }, source);
        unchanged([](auto &a) { a.stopType = 1; }, source);
        unchanged([](auto &a) { a.session.subSport = 26; }, source);
        unchanged([](auto &a) { a.laps.back().sport = 1; }, source);
        unchanged([](auto &a) { a.laps[0].distance = 0; }, source);
        unchanged([](auto &a) { a.session.calories++; }, source);
        unchanged([](auto &a) { a.laps[0].calories--; }, source);
        unchanged([](auto &a) { a.laps[1].calories = 0; }, source);
        unchanged([](auto &a) { a.laps.back().calories = 0; }, source);
        unchanged([](auto &a) { a.laps[a.laps.size() - 2].calories--; }, source);
        unchanged([](auto &a) { a.laps[2].start++; }, source);
        unchanged([](auto &a) { a.laps.back().end++; }, source);
        unchanged([](auto &a) { a.session.timer = ++a.session.elapsed; }, source);
        unchanged([](auto &a) { a.laps.back().timer = ++a.laps.back().elapsed; }, source);
        // A millisecond assigned to the wrong category leaves the grand total intact.
        unchanged([](auto &a) {
            a.laps[0].timer = ++a.laps[0].elapsed;
            a.laps[1].timer = --a.laps[1].elapsed;
        }, source);
        unchanged([](auto &a) { a.laps.push_back({1000, UINT32_MAX, 0, 0, UINT16_MAX}); }, source);
    }
    unchanged([](auto &a) { a.laps[3].end++; }, &rollup);
    unchanged([](auto &a) { a.laps[4].end--; }, &rollup);
    unchanged([](auto &a) { a.laps[0].calories = 0; a.laps[2].calories = 40; }, &rollup);
    unchanged([](auto &a) {
        a.session.sport = 2;
        for (auto &lap : a.laps) lap.sport = 2;
    }, &rollup);
}

void checkSingleZeroLapCalories() {
    struct Summary {
        std::uint32_t start = 1000, elapsed = 32000, timer = 32000, distance = 9600;
        std::uint16_t calories = 0;
    };
    const auto check = [](Summary lap, Summary activity, double expected,
                          unsigned lastRecord = 32, bool repeatActivity = false) {
        std::vector<std::uint8_t> bytes;
        appendRecordDefinition(bytes, {{253, 4, 6}});
        appendPauseSessionDefinition(bytes);
        appendLapSummaryDefinition(bytes, 3);
        for (unsigned i = 0; i <= lastRecord; ++i) appendTimestampOnlyRecord(bytes, 1000 + i);
        const auto add = [&](std::uint8_t type, const Summary &s) {
            appendLapSummary(bytes, type, 1032, s.start, s.elapsed, s.timer, s.distance, s.calories);
        };
        add(3, lap);
        add(2, activity);
        if (repeatActivity) add(2, activity);
        const auto fit = makeFIT(bytes);
        auto *session = rto_session_create_from_bytes_v1(fit.data(), fit.size(), nullptr);
        assert(session && rto_session_duration_v1(session) == 32);
        for (const double t : {32.0, 0.0, 7.25, 16.0, 31.75}) {
            RTOTelemetrySnapshotV7 sample{};
            assert(rto_session_sample_mapped_v7(session, t, t, &sample, nullptr));
            assert(sample.valid_fields & RTO_VALID_TOTAL_CALORIES);
            assert(std::abs(sample.total_calories - expected * t / 32) < 0.000001);
        }
        // Stored samples and the interpolated display must use the same curve.
        for (std::size_t i = 0; i < rto_series_sample_count_v1(session); ++i) {
            RTOCoreSampleV1 stored{};
            assert(rto_series_copy_sample_v1(session, i, &stored));
            const auto &s = stored.telemetry;
            assert(s.valid_fields & RTO_VALID_TOTAL_CALORIES);
            assert(std::abs(s.total_calories - expected * s.elapsed_seconds / 32) < 0.000001);
        }
        rto_session_release_v1(session);
    };
    Summary total;
    total.calories = 40;
    check({}, {}, 0);
    Summary missing;
    missing.calories = 0xFFFF;
    check({}, missing, 0);
    Summary reported;
    reported.calories = 7;
    check(reported, total, 7);
    check({}, total, 0, 32, true);
    // Even when mapped endpoints coincide, require all four original fields.
    check({999}, total, 0);
    check({1000, 31999}, total, 0);
    check({1000, 32000, 32001}, total, 40); // Existing uncovered-session fallback.
    check({1000, 32000, 32000, 9599}, total, 0);
    for (const auto field : {&Summary::start, &Summary::elapsed, &Summary::timer, &Summary::distance}) {
        Summary lap, activity = total;
        lap.*field = activity.*field = UINT32_MAX;
        check(lap, activity, 0);
    }
    for (const auto field : {&Summary::elapsed, &Summary::distance}) {
        Summary lap, activity = total;
        lap.*field = activity.*field = 0;
        check(lap, activity, 0);
    }
    Summary shortLap, shortActivity = total;
    shortLap.timer = shortActivity.timer = 31999;
    check(shortLap, shortActivity, 0);
    check({}, total, 40);
    check({}, total, 40, 31); // The existing summary tail supplies the last second.
}

void checkPartialLapCaloriesUseSessionTotals() {
    for (const auto mode : {"first", "middle", "last", "duplicate", "contained"}) {
        std::vector<std::uint8_t> bytes;
        appendRecordDefinition(bytes, {{253, 4, 6}});
        appendPauseSessionDefinition(bytes);
        appendLapSummaryDefinition(bytes, 3);
        for (unsigned i = 0; i <= 30; ++i) appendTimestampOnlyRecord(bytes, 1000 + i);
        const std::string scenario(mode);
        if (scenario == "duplicate" || scenario == "contained") {
            const unsigned end = scenario == "duplicate" ? 30 : 10;
            appendLapSummary(bytes, 2, 1000 + end, 1000, end * 1000, end * 1000, 0, end == 30 ? 21 : 7);
        } else {
            if (scenario != "first") appendLapSummary(bytes, 3, 1010, 1000, 10000, 10000, 0, 7);
            if (scenario != "middle" && scenario != "last") appendLapSummary(bytes, 3, 1020, 1010, 10000, 10000, 0, 7);
            if (scenario != "last") appendLapSummary(bytes, 3, 1030, 1020, 10000, 10000, 0, 7);
        }
        appendLapSummary(bytes, 2, 1030, 1000, 30000, 30000, 0, 21);
        const auto fit = makeFIT(bytes);
        auto *session = rto_session_create_from_bytes_v1(fit.data(), fit.size(), nullptr);
        assert(session);
        for (const auto second : {30, 10, 20}) {
            RTOTelemetrySnapshotV6 sample{};
            assert(rto_session_sample_v6(session, second, &sample, nullptr));
            assert(std::abs(sample.total_calories - second * 0.7) < 0.000001);
        }
        rto_session_release_v1(session);
    }
    struct Fixture {
        std::vector<CalorieLapFixture> laps;
        std::uint16_t total;
        std::vector<std::pair<double, double>> expected;
    };
    constexpr std::uint16_t missing = UINT16_MAX;
    const std::vector<Fixture> fixtures{
        {{{5, 5}, {5, missing}}, 10, {{5, 5}, {7.5, 7.5}, {10, 10}}},
        {{{5, missing}, {5, 2}}, 10, {{2.5, 4}, {5, 8}, {7.5, 9}, {10, 10}}},
        {{{2, 2}, {2, missing}, {3, 3}, {4, missing}, {2, 2}}, 19,
            {{2, 2}, {4, 6}, {7, 9}, {11, 17}, {13, 19}}},
        {{{5, 4}, {0, missing}, {5, 2}}, 10, {{5, 4}, {7.5, 5}, {10, 6}}},
        {{{2, missing}, {0, missing}, {3, 4}}, 10, {{1, 3}, {2, 6}, {3.5, 8}, {5, 10}}},
        {{{5, missing}, {5, 8}}, 2, {{5, 0}, {7.5, 4}, {10, 8}}},
        {{{2, missing}, {3, missing}, {5, missing}}, 10, {{2, 2}, {5, 5}, {10, 10}}},
        {{{5, 0}, {5, missing}}, 10, {{5, 0}, {7.5, 5}, {10, 10}}},
        {{{5, 0}, {5, 0}}, 10, {{5, 0}, {7.5, 0}, {10, 0}}},
        {{{8, 4}, {8, 0}, {16, 7}}, 40, {{8, 4}, {12, 4}, {16, 4}, {24, 7.5}, {32, 11}}},
        {{{5, 4}, {5, 2}}, 10, {{5, 4}, {7.5, 5}, {10, 6}}},
    };
    for (const auto &fixture : fixtures) {
        for (const bool appendCompleteSession : {false, true}) {
            const auto bytes = makePartialLapCaloriesFIT(fixture.laps, fixture.total, appendCompleteSession);
            auto *session = rto_session_create_from_bytes_v1(bytes.data(), bytes.size(), nullptr);
            assert(session);
            const auto check = [&](double elapsed, double calories) {
                RTOTelemetrySnapshotV6 sample{};
                assert(rto_session_sample_v6(session, elapsed, &sample, nullptr));
                assert((sample.valid_fields & RTO_VALID_TOTAL_CALORIES) != 0);
                assert(std::abs(sample.total_calories - calories) < 0.000001);
            };
            check(0, 0);
            for (const auto &[elapsed, calories] : fixture.expected) check(elapsed, calories);
            if (appendCompleteSession) {
                const auto &[end, cumulative] = fixture.expected.back();
                check(end + 5, cumulative + 7);
                check(end + 10, cumulative + 14);
            }
            rto_session_release_v1(session);
        }
    }
}

void checkMultiSessionDistanceTotals() {
    for (const bool reverse : {false, true}) {
        for (const auto resetAt : {10U, 11U}) {
            const auto bytes = makeMultiSessionDistanceFIT(reverse, false, resetAt);
            auto *session = rto_session_create_from_bytes_v1(bytes.data(), bytes.size(), nullptr);
            assert(session);
            for (const auto second : {30, 29, 20, 15, 11, 10, 9}) {
                RTOTelemetrySnapshotV6 sample{};
                assert(rto_session_sample_v6(session, second, &sample, nullptr));
                assert(std::abs(sample.distance_m - second * 10.0) < 0.000001);
                assert(std::abs(sample.speed_mps - 10.0) < 0.000001);
            }
            rto_session_release_v1(session);
        }
        for (const bool overlapping : {false, true}) {
            const auto bytes = makeMultiSessionDistanceFIT(reverse, overlapping);
            auto *session = rto_session_create_from_bytes_v1(bytes.data(), bytes.size(), nullptr);
            assert(session && rto_session_duration_v1(session) == 30);
            for (const auto &[elapsed, meters] : std::array<std::pair<double, double>, 4>{{
                    {30, 300}, {29, 290}, {10, 100}, {0, 0}}}) {
                RTOTelemetrySnapshotV6 sample{};
                assert(rto_session_sample_v6(session, elapsed, &sample, nullptr));
                assert((sample.valid_fields & RTO_VALID_DISTANCE_M) != 0);
                assert(std::abs(sample.distance_m - meters) < 0.000001);
            }
            rto_session_release_v1(session);
        }
    }
}

void checkLongitudeInterpolationAcrossDateLine() {
    constexpr std::int32_t longitudeSemicircles = 2'147'482'455; // about 179.9999°
    for (const bool westbound : {false, true}) {
        const auto firstLongitude = westbound ? -longitudeSemicircles : longitudeSemicircles;
        std::vector<std::uint8_t> bytes;
        appendRecordDefinition(bytes, {{253, 4, 6}, {0, 4, 0x85}, {1, 4, 0x85}});
        for (const std::uint32_t elapsed : {0U, 2U}) {
            bytes.push_back(0);
            appendUInt32(bytes, 1'000 + elapsed);
            appendUInt32(bytes, 119'304'647); // 10° latitude
            appendUInt32(bytes, static_cast<std::uint32_t>(elapsed == 0 ? firstLongitude : -firstLongitude));
        }
        const auto fit = makeFIT(bytes);
        auto *session = rto_session_create_from_bytes_v1(fit.data(), fit.size(), nullptr);
        assert(session);
        std::array<RTORoutePointV1, 3> route{};
        std::size_t written = 0;
        assert(rto_session_copy_route_points_v1(session, route.data(), route.size(), &written, nullptr));
        assert(written == route.size());
        assert(std::abs(std::abs(route[1].longitude) - 180.0) < 0.001);
        for (const double time : {0.0, 0.5, 1.0, 1.5, 2.0}) {
            RTOTelemetrySnapshotV6 sample{};
            assert(rto_session_sample_v6(session, time, &sample, nullptr));
            assert((sample.valid_fields & RTO_VALID_LONGITUDE) != 0);
            assert(std::abs(std::abs(sample.longitude) - 180.0) < 0.001);
            if (time == 0 || time == 2) {
                assert((sample.longitude < 0) == (westbound == (time == 0)));
            }
        }
        rto_session_release_v1(session);
    }
}

void checkSwiftCaloriePointOrderingAndNegativeElapsedParity() {
    RTOCoreErrorV1 error{};
    TemporaryFIT timestampOrder(
        makeTimestampOrderedLapCaloriesFIT(),
        "rto-core-bridge-windows-lap-timestamp-order.fit");
    RTOTelemetrySession *session = rto_session_create_v1(timestampOrder.utf8Path().c_str(), &error);
    assert(session != nullptr);
    RTOTelemetrySnapshotV2 sample{};
    assert(rto_session_sample_v2(session, 2.0, &sample, &error));
    // Query the original lap curve rather than a projection onto record times.
    assert(std::abs(sample.total_calories - 14.0) < 0.000001);
    assert(rto_session_sample_v2(session, 7.0, &sample, &error));
    assert(std::abs(sample.total_calories - 120.0) < 0.000001);
    rto_session_release_v1(session);

    TemporaryFIT negativeElapsed(
        makeNegativeElapsedLapCaloriesFIT(),
        "rto-core-bridge-windows-lap-negative-elapsed.fit");
    session = rto_session_create_v1(negativeElapsed.utf8Path().c_str(), &error);
    assert(session != nullptr);
    assert(rto_session_sample_v2(session, 2.0, &sample, &error));
    assert(std::abs(sample.total_calories - 48.0) < 0.000001);
    assert(rto_session_sample_v2(session, 5.0, &sample, &error));
    assert(std::abs(sample.total_calories - 120.0) < 0.000001);
    assert((sample.valid_fields & RTO_VALID_TOTAL_CALORIES) != 0);
    rto_session_release_v1(session);
}

void checkStructuralAndSizeErrorMapping() {
    RTOCoreErrorV1 error{};
    std::vector<std::uint8_t> truncated = makeSyntheticFIT();
    truncated.pop_back();
    TemporaryFIT truncatedFile(truncated, "rto-core-bridge-windows-truncated.fit");
    RTOTelemetrySession *session = rto_session_create_v1(truncatedFile.utf8Path().c_str(), &error);
    assert(session == nullptr);
    assert(error.code == RTO_CORE_ERROR_INVALID_FIT);

    const std::filesystem::path oversizedPath = std::filesystem::temp_directory_path()
        / "rto-core-bridge-windows-oversized.fit";
    {
        std::ofstream stream(oversizedPath, std::ios::binary | std::ios::trunc);
        assert(stream);
        stream.seekp((128 * 1'024 * 1'024) + 1);
        stream.put('\0');
        assert(stream);
    }
    session = rto_session_create_v1(oversizedPath.u8string().c_str(), &error);
    assert(session == nullptr);
    assert(error.code == RTO_CORE_ERROR_INVALID_FIT);
    std::error_code ignored;
    std::filesystem::remove(oversizedPath, ignored);

    const std::filesystem::path directoryPath = std::filesystem::temp_directory_path()
        / "rto-core-bridge-windows-nonregular";
    std::filesystem::remove_all(directoryPath, ignored);
    assert(std::filesystem::create_directory(directoryPath, ignored));
    session = rto_session_create_v1(directoryPath.u8string().c_str(), &error);
    assert(session == nullptr);
    assert(error.code == RTO_CORE_ERROR_INVALID_FIT);
    std::filesystem::remove(directoryPath, ignored);
}

void checkCadenceSportUnits() {
    for (const auto sport : std::array<std::uint8_t, 5>{1, 2, 21, 0, 255}) {
        std::vector<std::uint8_t> data{0x41, 0, 0, 18, 0, 2, 2, 4, 0x86, 5, 1, 0, 1};
        appendUInt32(data, 1000);
        data.push_back(sport);
        appendRecordDefinition(data, {{253, 4, 6}, {4, 1, 2}, {53, 1, 2}});
        for (const auto timestamp : {1000U, 1002U}) {
            data.push_back(0);
            appendUInt32(data, timestamp);
            data.push_back(sport == 21 ? 80 : 90);
            data.push_back(sport == 21 ? 0 : 64);
        }
        TemporaryFIT file(makeFIT(data), "rto-core-cadence-sport.fit");
        RTOCoreErrorV1 error{};
        auto *session = rto_session_create_v1(file.utf8Path().c_str(), &error);
        assert(session);
        std::uint8_t code = 42;
        assert(rto_series_sport_v1(session, &code) == (sport != 255));
        assert(code == (sport == 255 ? 0 : sport));
        assert(!rto_series_sport_v1(session, nullptr));
        assert(rto_series_pause_count_v1(session) == 0);
        const bool rpm = sport == 2 || sport == 21;
        const auto expectedBit = rpm ? RTO_VALID_CADENCE_RPM : RTO_VALID_CADENCE_SPM;
        const auto otherBit = rpm ? RTO_VALID_CADENCE_SPM : RTO_VALID_CADENCE_RPM;
        assert((rto_session_available_fields_v1(session) & expectedBit) != 0);
        assert((rto_session_available_fields_v1(session) & otherBit) == 0);
        RTOTelemetrySnapshotV1 v1{};
        RTOTelemetrySnapshotV5 v5{};
        assert(rto_session_sample_v1(session, 1, &v1, &error));
        assert(rto_session_sample_v5(session, 1, &v5, &error));
        assert(v1.cadence_spm == (sport == 21 ? 80 : sport == 2 ? 91 : 181));
        assert(v5.cadence_spm == v1.cadence_spm);
        assert((v1.valid_fields & expectedBit) != 0 && (v1.valid_fields & otherBit) == 0);
        assert((v5.valid_fields & expectedBit) != 0 && (v5.valid_fields & otherBit) == 0);
        rto_session_release_v1(session);
    }
}

void checkOverlongTimelineIsRejected() {
    TemporaryFIT file(makeOverlongTimelineFIT(), "rto-core-bridge-windows-overlong.fit");
    RTOCoreErrorV1 error{};
    RTOTelemetrySession *session = rto_session_create_v1(file.utf8Path().c_str(), &error);
    assert(session == nullptr);
    assert(error.code == RTO_CORE_ERROR_INVALID_FIT);
}

// Same native/developer field contract as RTOCoreBridgeV4Tests.swift; generated
// only into the harness's temporary directory, never from an actual activity.
std::vector<std::uint8_t> makeRunningDynamicsFIT(bool zeroValues, bool varyingValues = false) {
    std::vector<std::uint8_t> data{
        0x43, 0, 0, 206, 0, 5,
        0, 1, 2, 1, 1, 2, 2, 1, 2, 3, 32, 7, 8, 16, 7,
    };
    for (const auto &[number, type, name, units] : {
            std::tuple<std::uint8_t, std::uint8_t, std::string, std::string>{std::uint8_t{8}, std::uint8_t{0x84}, "Form Power", "Watts"},
            {std::uint8_t{9}, std::uint8_t{0x88}, "Leg Spring Stiffness", "KN/m"},
            {std::uint8_t{11}, std::uint8_t{0x84}, "Air Power", "Watts"}}) {
        data.insert(data.end(), {3, 0, number, type});
        data.insert(data.end(), name.begin(), name.end());
        data.insert(data.end(), 32 - name.size(), 0);
        data.insert(data.end(), units.begin(), units.end());
        data.insert(data.end(), 16 - units.size(), 0);
    }
    const auto definitionOffset = data.size();
    appendRecordDefinition(data, {
        {253, 4, 0x86}, {6, 2, 0x84}, {13, 1, 1}, {2, 2, 0x84},
        {39, 2, 0x84}, {41, 2, 0x84}, {40, 2, 0x84}, {84, 2, 0x84},
        {83, 2, 0x84}, {108, 2, 0x84}, {147, 2, 0x84}, {85, 2, 0x84},
    });
    data[definitionOffset] |= 0x20; // developer field definitions follow
    data.insert(data.end(), {3, 8, 2, 0, 9, 4, 0, 11, 2, 0});
    for (std::uint32_t time : {1'000U, 1'002U}) {
        const int scale = varyingValues && time == 1'002 ? 2 : 1;
        data.push_back(0);
        appendUInt32(data, time);
        appendUInt16(data, zeroValues ? 0 : 3'000);
        data.push_back(zeroValues ? 0 : static_cast<std::uint8_t>(-5 * scale));
        appendUInt16(data, zeroValues ? 2'500 : 3'000);
        for (std::uint16_t value : std::array<std::uint16_t, 8>{580, 2'510, 3'125, 5'020, 812, 1'875, 264, 12'340}) {
            appendUInt16(data, static_cast<std::uint16_t>(zeroValues ? 0 : value * scale));
        }
        appendUInt16(data, static_cast<std::uint16_t>(zeroValues ? 0 : 47 * scale));
        const float stiffness = zeroValues ? 0.0f : 11.25f * scale;
        std::uint32_t bits;
        std::memcpy(&bits, &stiffness, sizeof(bits));
        appendUInt32(data, bits);
        appendUInt16(data, static_cast<std::uint16_t>(zeroValues ? 0 : 8 * scale));
    }
    return makeFIT(data);
}

void checkRunningDynamicsInterpolation() {
    const auto bytes = makeRunningDynamicsFIT(false, true);
    auto *session = rto_session_create_from_bytes_v1(bytes.data(), bytes.size(), nullptr);
    assert(session);
    const std::pair<double RTOTelemetrySnapshotV5::*, double> fields[] = {
        {&RTOTelemetrySnapshotV5::vertical_oscillation_cm, 5.8},
        {&RTOTelemetrySnapshotV5::ground_contact_time_ms, 251},
        {&RTOTelemetrySnapshotV5::ground_contact_time_percent, 31.25},
        {&RTOTelemetrySnapshotV5::ground_contact_time_balance_percent, 50.2},
        {&RTOTelemetrySnapshotV5::vertical_ratio_percent, 8.12},
        {&RTOTelemetrySnapshotV5::respiration_rate_breaths_per_minute, 18.75},
        {&RTOTelemetrySnapshotV5::step_speed_loss_percent, 2.64},
        {&RTOTelemetrySnapshotV5::leg_spring_stiffness_kn_per_m, 11.25},
        {&RTOTelemetrySnapshotV5::step_length_m, 1.234},
    };
    for (double elapsed : {0.0, 0.25, 0.5, 0.75, 1.0, 1.25, 1.5, 1.75, 2.0, 0.5}) {
        RTOTelemetrySnapshotV5 sample{};
        assert(rto_session_sample_v5(session, elapsed, &sample, nullptr));
        for (const auto &[field, base] : fields) {
            assert(std::abs(sample.*field - base * (1 + elapsed / 2)) < 0.000001);
        }
        const int nearestScale = elapsed < 0.5 ? 1 : 2;
        assert(sample.form_power_watts == 47 * nearestScale);
        assert(sample.air_power_watts == 8 * nearestScale);
        assert(sample.temperature_celsius == -5 * nearestScale);
    }
    rto_session_release_v1(session);
}

void checkRunningDynamicsFixtureValues() {
    const std::uint64_t dynamicsBits = RTO_VALID_VERTICAL_OSCILLATION_CM | RTO_VALID_GROUND_CONTACT_TIME_MS |
        RTO_VALID_GROUND_CONTACT_TIME_PERCENT | RTO_VALID_GROUND_CONTACT_TIME_BALANCE_PERCENT |
        RTO_VALID_VERTICAL_RATIO_PERCENT | RTO_VALID_RESPIRATION_RATE_BREATHS_PER_MINUTE |
        RTO_VALID_STEP_SPEED_LOSS_PERCENT | RTO_VALID_FORM_POWER_WATTS | RTO_VALID_AIR_POWER_WATTS |
        RTO_VALID_LEG_SPRING_STIFFNESS_KN_PER_M | RTO_VALID_STEP_LENGTH_M;
    for (bool zero : {false, true}) {
        TemporaryFIT file(makeRunningDynamicsFIT(zero), "rto-core-dynamics-values.fit");
        RTOCoreErrorV1 error{};
        auto *session = rto_session_create_v1(file.utf8Path().c_str(), &error);
        assert(session);
        RTOTelemetrySnapshotV5 sample{};
        assert(rto_session_sample_v5(session, 1.0, &sample, &error));
        assert((sample.valid_fields & dynamicsBits) == dynamicsBits);
        const double scale = zero ? 0.0 : 1.0;
        assert(std::abs(sample.vertical_oscillation_cm - scale * 5.8) < 0.000001);
        assert(std::abs(sample.ground_contact_time_ms - scale * 251.0) < 0.000001);
        assert(std::abs(sample.ground_contact_time_percent - scale * 31.25) < 0.000001);
        assert(std::abs(sample.ground_contact_time_balance_percent - scale * 50.2) < 0.000001);
        assert(std::abs(sample.vertical_ratio_percent - scale * 8.12) < 0.000001);
        assert(std::abs(sample.respiration_rate_breaths_per_minute - scale * 18.75) < 0.000001);
        assert(std::abs(sample.step_speed_loss_percent - scale * 2.64) < 0.000001);
        assert(std::abs(sample.leg_spring_stiffness_kn_per_m - scale * 11.25) < 0.000001);
        assert(std::abs(sample.step_length_m - scale * 1.234) < 0.000001);
        assert(sample.form_power_watts == (zero ? 0 : 47));
        assert(sample.air_power_watts == (zero ? 0 : 8));
        // A stationary zero is measured and valid; distance-based startup
        // enrichment in the sparse fixture must not redefine zero as missing.
        if (zero) {
            assert(sample.speed_mps == 0.0 && (sample.valid_fields & RTO_VALID_SPEED_MPS));
            assert((sample.valid_fields & RTO_VALID_DISTANCE_M) == 0);
        }
        rto_session_release_v1(session);
    }
    TemporaryFIT missing(makeTimestampOnlyFIT(), "rto-core-dynamics-missing-values.fit");
    RTOCoreErrorV1 error{};
    auto *session = rto_session_create_v1(missing.utf8Path().c_str(), &error);
    assert(session);
    RTOTelemetrySnapshotV5 sample{};
    assert(rto_session_sample_v5(session, 1.0, &sample, &error));
    assert((sample.valid_fields & (dynamicsBits | RTO_VALID_SPEED_MPS | RTO_VALID_DISTANCE_M)) == 0);
    assert(sample.vertical_oscillation_cm == 0.0 && sample.step_length_m == 0.0);
    rto_session_release_v1(session);
}

std::vector<std::uint8_t> makeStartupGroundContactTimeFIT(const std::string &variation = "") {
    std::vector<std::uint8_t> data;
    std::vector<FITFieldDefinition> fields{{253, 4, 0x86}, {4, 1, 2}, {6, 2, 0x84}, {41, 2, 0x84}};
    if (variation == "sparse-rebuild" || variation == "stationary") fields.push_back({5, 4, 0x86});
    appendRecordDefinition(data, fields);
    for (std::uint32_t second = 0; second <= 40; ++second) {
        if (variation == "gap" && second > 4 && second < 36) continue;
        if ((variation == "sparse" || variation == "sparse-rebuild") && second % 10 != 0) continue;
        data.push_back(0);
        appendUInt32(data, 1'000 + second);
        data.push_back(second == 0 ? 0 : variation == "cadence-change" && second == 13 ? 110
            : variation == "sprint" ? 115 : variation == "slow" ? 65 : 90);
        appendUInt16(data, second == 0 || (variation == "stationary" && second < 14) ? 0
            : variation == "speed-change" && second == 13 ? 6'000
            : variation == "sprint" ? 9'000 : variation == "slow" ? 1'500 : 3'000);
        std::uint16_t contactTime = second < 3 ? UINT16_MAX : second < 13 ? 0
            : second == 13 ? 810 : second == 14 ? 1'620 : second >= 30 ? 0 : 1'610;
        if (variation == "zero") contactTime = 0;
        if (variation == "late") contactTime = second <= 30 ? UINT16_MAX : 1'610;
        if (variation == "long-contact" && second == 13) contactTime = 3'000;
        if (variation == "complete" && second < 13) contactTime = 3'000;
        if (variation == "sparse-rebuild") contactTime = second < 20 ? UINT16_MAX : 1'600;
        if (variation == "unstable" && second >= 13 && second <= 17) {
            contactTime = std::array<std::uint16_t, 5>{800, 1'200, 1'600, 2'200, 3'000}[second - 13];
        }
        if (contactTime != UINT16_MAX && variation == "slow") contactTime *= 2;
        if (contactTime != UINT16_MAX && variation == "sprint") contactTime = contactTime * 7 / 10;
        appendUInt16(data, contactTime);
        if (variation == "sparse-rebuild") appendUInt32(data, second * 300);
        if (variation == "stationary") appendUInt32(data, second < 14 ? 0 : (second - 13) * 300);
    }
    if (variation == "cycling") {
        data.insert(data.end(), {0x41, 0, 0, 18, 0, 2, 2, 4, 0x86, 5, 1, 0, 1});
        appendUInt32(data, 1'000);
        data.push_back(2);
    }
    if (variation == "pause") {
        appendPauseEventDefinition(data);
        for (const auto &[timestamp, type] : {std::pair{1'000U, 0U}, std::pair{1'005U, 1U}, std::pair{1'010U, 0U}}) {
            data.push_back(1);
            appendUInt32(data, timestamp);
            data.push_back(0);
            data.push_back(static_cast<std::uint8_t>(type));
        }
    }
    if (variation == "sparse-rebuild") {
        appendSessionTailDefinition(data, true);
        appendTailSession(data, 1'045, 1'000, 45'000, 45'000, 13'500, true);
    }
    return makeFIT(data);
}

void checkStartupGroundContactTime() {
    for (const std::string variation : {"", "slow", "sprint", "zero", "late", "unstable", "stationary",
            "cycling", "pause", "gap", "long-contact", "speed-change", "cadence-change", "complete", "sparse", "sparse-rebuild"}) {
        const auto bytes = makeStartupGroundContactTimeFIT(variation);
        auto *session = rto_session_create_from_bytes_v1(bytes.data(), bytes.size(), nullptr);
        assert(session);
        if (variation == "sparse-rebuild") assert(rto_session_duration_v1(session) == 45);
        for (double elapsed : {13.0, 1.0, 14.0, 2.0, 30.0, 1.0, 0.0, 0.25, 0.5, 0.75, 0.999, 0.5}) {
            RTOTelemetrySnapshotV5 sample{};
            assert(rto_session_sample_v5(session, elapsed, &sample, nullptr));
            if (variation.empty() || variation == "slow" || variation == "sprint") {
                assert(sample.valid_fields & RTO_VALID_GROUND_CONTACT_TIME_MS);
                const double scale = variation == "slow" ? 2 : variation == "sprint" ? 0.7 : 1;
                const double expected = elapsed < 1 ? 161 * elapsed : elapsed == 14 ? 162 : elapsed == 30 ? 0 : 161;
                assert(std::abs(sample.ground_contact_time_ms - scale * expected) < 0.000001);
            } else if (variation == "complete") {
                if (elapsed <= 13) assert(sample.ground_contact_time_ms == (elapsed == 13 ? 81 : 300));
            } else if (elapsed == 1) {
                assert(sample.ground_contact_time_ms == 0);
                if (bool(sample.valid_fields & RTO_VALID_GROUND_CONTACT_TIME_MS) != (variation == "zero" || variation == "sparse")) {
                    std::fprintf(stderr, "Unexpected startup GCT validity: %s\n", variation.c_str());
                }
                assert(bool(sample.valid_fields & RTO_VALID_GROUND_CONTACT_TIME_MS) == (variation == "zero" || variation == "sparse"));
            } else if (elapsed == 13 && (variation == "long-contact" || variation == "speed-change" || variation == "cadence-change")) {
                assert(sample.ground_contact_time_ms == (variation == "long-contact" ? 300 : 81));
            }
        }
        rto_session_release_v1(session);
    }
}

std::vector<std::uint8_t> makeLateFirstRecordFIT() {
    std::vector<std::uint8_t> data;
    appendRecordDefinition(data, {{253, 4, 6}, {0, 4, 0x85}, {1, 4, 0x85},
        {3, 1, 2}, {4, 1, 2}, {5, 4, 6}, {6, 4, 6}});
    for (const std::uint32_t second : {2U, 4U}) {
        data.push_back(0); appendUInt32(data, 1'000 + second);
        appendUInt32(data, 417'566'265); appendUInt32(data, 1'658'847'204);
        data.push_back(150); data.push_back(90);
        appendUInt32(data, second * 300); appendUInt32(data, 3'000);
    }
    appendPauseSessionDefinition(data);
    data.push_back(2); appendUInt32(data, 1'004); appendUInt32(data, 1'000);
    appendUInt32(data, 4'000); appendUInt32(data, 4'000);
    appendUInt32(data, 1'200); appendUInt16(data, 20);
    return makeFIT(data);
}

std::vector<std::uint8_t> makeFirstFieldMissingFIT() {
    std::vector<std::uint8_t> data;
    appendRecordDefinition(data, {{253, 4, 6}, {3, 1, 2}, {5, 4, 6}, {6, 4, 6}});
    for (std::uint32_t second = 0; second <= 2; ++second) {
        data.push_back(0); appendUInt32(data, 1'000 + second);
        data.push_back(second == 0 ? 255 : 150);
        appendUInt32(data, second * 300); appendUInt32(data, 3'000);
    }
    return makeFIT(data);
}

std::vector<std::uint8_t> makeStartupSpeedJumpFIT(bool highSpeed = false) {
    std::vector<std::uint8_t> data;
    appendRecordDefinition(data, {{253, 4, 6}, {5, 4, 6}, {6, 4, 6}});
    for (std::uint32_t second = 0; second <= 2; ++second) {
        data.push_back(0); appendUInt32(data, 1'000 + second);
        appendUInt32(data, second * (highSpeed ? 2'000 : 300));
        appendUInt32(data, highSpeed ? 20'000 : second == 1 ? 9'000 : 3'000);
    }
    return makeFIT(data);
}

std::vector<std::uint8_t> makeLapAfterRecordTailFIT() {
    std::vector<std::uint8_t> data;
    appendRecordDefinition(data, {{253, 4, 6}, {5, 4, 6}, {6, 4, 6}});
    for (std::uint32_t second = 0; second <= 2; ++second) {
        data.push_back(0); appendUInt32(data, 1'000 + second);
        appendUInt32(data, second * 300); appendUInt32(data, 3'000);
    }
    appendLapSummaryDefinition(data, 1);
    appendLapSummary(data, 1, 1'004, 1'000, 4'000, 4'000, 800, 20);
    return makeFIT(data);
}

std::vector<std::uint8_t> makeMissingPositionTailFIT(bool moving) {
    std::vector<std::uint8_t> data;
    appendRecordDefinition(data, {{253, 4, 6}, {0, 4, 0x85}, {1, 4, 0x85}, {5, 4, 6}, {6, 4, 6}});
    for (std::uint32_t second = 0; second <= 3; ++second) {
        data.push_back(0); appendUInt32(data, 1'000 + second);
        appendUInt32(data, second == 3 ? 0x7FFF'FFFF : 417'566'265);
        appendUInt32(data, second == 3 ? 0x7FFF'FFFF : 1'658'847'204);
        appendUInt32(data, moving ? second * 300 : 0);
        appendUInt32(data, moving ? 3'000 : 0);
    }
    return makeFIT(data);
}

std::vector<std::uint8_t> makeQuantizedAltitudeFIT(bool coros, const std::string &variation = "") {
    std::vector<std::uint8_t> data{0x4F, 0, 0, 0, 0, 1, 1, 2, 4, 15};
    appendUInt16(data, coros ? 294 : 1);
    appendRecordDefinition(data, {{253, 4, 6}, {2, 2, 4}, {3, 1, 2}, {4, 1, 2}, {5, 4, 6}, {6, 4, 6}});
    if (variation == "pause") {
        appendPauseEventDefinition(data);
        appendTimerEvent(data, 1'000, 0);
        appendTimerEvent(data, 1'003, 1);
        appendTimerEvent(data, 1'013, 0);
    }
    for (std::uint32_t index = 0; index < 9; ++index) {
        const auto second = index + (variation == "pause" && index >= 4 ? 10U : 0U)
            + (variation == "gap" && index >= 4 ? 40U : 0U);
        const std::uint16_t altitude = 2'550 + static_cast<std::uint16_t>(index / 3) * 5
            + (variation == "pause" && index >= 4 ? 250 : 0)
            + (variation == "fractional" ? 1 : 0);
        data.push_back(0); appendUInt32(data, 1'000 + second); appendUInt16(data, altitude);
        data.push_back(150); data.push_back(80);
        appendUInt32(data, index * 300); appendUInt32(data, 3'000);
    }
    return makeFIT(data);
}

std::vector<std::uint8_t> makeLateTimerStartFIT(const std::string &variation = "") {
    const bool afterTail = variation == "after-tail";
    const bool gap = variation != "" && !afterTail;
    const bool mismatch = variation == "mismatch";
    const bool earlierStop = variation == "earlier-stop";
    const std::uint32_t span = gap ? 80 : 40;
    const std::uint32_t firstTimer = afterTail ? span + 1 : gap ? 70 : 20;
    const std::uint32_t active = mismatch ? 55 : gap ? 41 : 40;
    std::vector<std::uint8_t> data;
    appendRecordDefinition(data, {{253, 4, 6}, {5, 4, 6}, {6, 4, 6}});
    appendPauseEventDefinition(data);
    if (earlierStop) appendTimerEvent(data, 1'005, 1);
    appendTimerEvent(data, 1'000 + firstTimer, 0);
    for (std::uint32_t second = 0; second <= span; ++second) {
        if (gap && second > 10 && second < 50) continue;
        data.push_back(0); appendUInt32(data, 1'000 + second);
        const auto elapsed = second - (gap && second >= 50 ? 39U : 0U);
        appendUInt32(data, elapsed * 300); appendUInt32(data, 3'000);
    }
    appendSessionTailDefinition(data, !mismatch && !earlierStop && !afterTail);
    appendTailSession(data, 1'000 + span + 100, 1'000 + firstTimer,
        span * 1'000, active * 1'000, active * 300, !mismatch && !earlierStop && !afterTail);
    if (!mismatch && !earlierStop && !afterTail) {
        appendLapSummaryDefinition(data, 3);
        appendLapSummary(data, 3, 1'000 + span, 1'000 + firstTimer,
            span * 1'000, active * 1'000, active * 300, 20);
    }
    return makeFIT(data);
}

std::vector<std::uint8_t> makeWallOnlyPausedSummaryFIT() {
    std::vector<std::uint8_t> data;
    appendRecordDefinition(data, {{253, 4, 6}, {5, 4, 6}, {6, 4, 6}});
    appendPauseEventDefinition(data);
    appendTimerEvent(data, 1'000, 0);
    appendTimerEvent(data, 1'002, 1);
    appendTimerEvent(data, 1'012, 0);
    for (const std::uint32_t second : {0U, 1U, 2U, 12U, 13U, 14U}) {
        data.push_back(0); appendUInt32(data, 1'000 + second);
        appendUInt32(data, (second - (second >= 12 ? 10U : 0U)) * 300);
        appendUInt32(data, 3'000);
    }
    appendSessionTailDefinition(data, true);
    appendTailSession(data, 1'015, 1'000, 14'500, UINT32_MAX, 1'350, true);
    appendLapSummaryDefinition(data, 3);
    appendLapSummary(data, 3, 1'015, 1'000, 14'500, UINT32_MAX, 1'350, 20);
    return makeFIT(data);
}

std::vector<std::uint8_t> makeStartupStopFIT(bool timerPause = false) {
    std::vector<std::uint8_t> data;
    appendRecordDefinition(data, {{253, 4, 6}, {5, 4, 6}, {6, 4, 6}});
    if (timerPause) {
        appendPauseEventDefinition(data);
        appendTimerEvent(data, 1'000, 0);
        appendTimerEvent(data, 1'006, 1);
        appendTimerEvent(data, 1'066, 0);
        constexpr std::array<std::uint32_t, 13> distances{0, 0, 0, 0, 0, 900, 1'800, 2'500, 3'200, 3'900, 4'600, 5'350, 6'100};
        constexpr std::array<std::uint32_t, 13> speeds{UINT32_MAX, UINT32_MAX, UINT32_MAX, 0, 0, 2'172, 4'347, 4'733, 5'119, 5'608, 6'100, 6'119, 6'139};
        for (std::size_t index = 0; index < distances.size(); ++index) {
            data.push_back(0); appendUInt32(data, 1'000 + static_cast<std::uint32_t>(index) + (index >= 7 ? 60U : 0U));
            appendUInt32(data, distances[index]); appendUInt32(data, speeds[index]);
        }
    } else {
        constexpr std::array<std::uint32_t, 11> distances{0, 100, 100, 100, 100, 100, 100, 300, 2'000, 2'400, 2'800};
        constexpr std::array<std::uint32_t, 11> speeds{1'000, 1'000, 0, 0, 0, 0, 0, 2'000, 4'000, 4'000, 4'000};
        for (std::size_t index = 0; index < distances.size(); ++index) {
            data.push_back(0); appendUInt32(data, 1'000 + static_cast<std::uint32_t>(index));
            appendUInt32(data, distances[index]); appendUInt32(data, speeds[index]);
        }
    }
    return makeFIT(data);
}

std::vector<std::uint8_t> makeEarlyStopFIT() {
    std::vector<std::uint8_t> data;
    appendRecordDefinition(data, {{253, 4, 6}, {5, 4, 6}, {6, 4, 6}});
    for (std::uint32_t second = 0; second <= 20; ++second) {
        data.push_back(0); appendUInt32(data, 1'000 + second);
        const auto distance = second <= 3 ? second * 200 : second < 10 ? 600 : 600 + (second - 9) * 400;
        const auto speed = second <= 3 ? 2'000 : second < 10 ? 0 : 4'000;
        appendUInt32(data, distance); appendUInt32(data, speed);
    }
    return makeFIT(data);
}

std::vector<std::uint8_t> makeGapAfterPauseFIT() {
    std::vector<std::uint8_t> data;
    appendRecordDefinition(data, {{253, 4, 6}, {3, 1, 2}});
    appendPauseEventDefinition(data);
    appendTimerEvent(data, 1'000, 0);
    appendTimerEvent(data, 1'001, 1);
    appendTimerEvent(data, 1'173, 0);
    for (const std::uint32_t time : {1'000U, 1'001U, 1'213U, 1'214U}) {
        data.push_back(0); appendUInt32(data, time); data.push_back(150);
    }
    return makeFIT(data);
}

std::vector<std::uint8_t> makeAscentThresholdFIT() {
    std::vector<std::uint8_t> data;
    appendRecordDefinition(data, {{253, 4, 6}, {2, 8, 0x89}});
    std::uint32_t second = 0;
    for (const double altitude : {10.0, 11.0 - 1e-10, 12.1}) {
        data.push_back(0); appendUInt32(data, 1'000 + second++);
        const double encoded = (altitude + 500.0) * 5.0;
        std::uint64_t bits = 0;
        std::memcpy(&bits, &encoded, sizeof(bits));
        for (unsigned shift = 0; shift < 64; shift += 8) data.push_back(static_cast<std::uint8_t>(bits >> shift));
    }
    return makeFIT(data);
}

std::vector<std::uint8_t> makeHighSpeedBeforeCompleteStartFIT() {
    std::vector<std::uint8_t> data;
    appendRecordDefinition(data, {{253, 4, 6}, {0, 4, 0x85}, {1, 4, 0x85}, {3, 1, 2}, {5, 4, 6}, {6, 4, 6}});
    for (std::uint32_t second = 0; second <= 3; ++second) {
        data.push_back(0); appendUInt32(data, 1'000 + second);
        appendUInt32(data, second < 2 ? INT32_MAX : 100'000);
        appendUInt32(data, second < 2 ? INT32_MAX : 100'000);
        data.push_back(150); appendUInt32(data, second * 300);
        appendUInt32(data, second == 0 ? 60'000 : 3'000);
    }
    return makeFIT(data);
}

std::vector<std::uint8_t> makeHighSpeedResumptionFIT() {
    std::vector<std::uint8_t> data;
    appendRecordDefinition(data, {{253, 4, 6}, {5, 4, 6}, {6, 4, 6}});
    for (std::uint32_t second = 0; second <= 31; ++second) {
        data.push_back(0); appendUInt32(data, 1'000 + second);
        const auto distance = second <= 15 ? second * 300 : second <= 22 ? 4'500
            : second == 23 ? 6'500 : second == 24 ? 10'000 : 13'000 + (second - 25) * 1'600;
        const auto speed = second <= 15 ? 3'000 : second <= 22 ? 0
            : second == 23 ? 2'000 : second == 24 ? 8'000 : 16'000;
        appendUInt32(data, distance); appendUInt32(data, speed);
    }
    return makeFIT(data);
}

std::vector<std::uint8_t> makeHalfCadenceRampFIT(bool rising, std::uint32_t duration) {
    // Cycling preserves 105 RPM rather than doubling the FIT cadence to SPM.
    std::vector<std::uint8_t> data{0x41, 0, 0, 18, 0, 2, 2, 4, 0x86, 5, 1, 0, 1};
    appendUInt32(data, 1'000); data.push_back(2);
    appendRecordDefinition(data, {{253, 4, 6}, {4, 1, 2}});
    data.push_back(0); appendUInt32(data, 1'000); data.push_back(rising ? 0 : 105);
    data.push_back(0); appendUInt32(data, 1'000 + duration); data.push_back(rising ? 105 : 0);
    return makeFIT(data);
}

std::vector<std::uint8_t> makeDerivedSpeedThresholdFIT(double baseline, double speed = 0.3) {
    std::vector<std::uint8_t> data;
    // A float64 distance also tests a genuinely sub-threshold delta that the
    // standard centimetre integer field cannot express over six seconds.
    appendRecordDefinition(data, {{253, 4, 6}, {5, 8, 0x89}, {6, 2, 0x84}});
    for (const std::uint32_t second : {0U, 6U}) {
        data.push_back(0); appendUInt32(data, 1'000 + second);
        const double encoded = (baseline + static_cast<double>(second) * speed) * 100.0;
        std::uint64_t bits = 0;
        std::memcpy(&bits, &encoded, sizeof(bits));
        for (unsigned shift = 0; shift < 64; shift += 8) data.push_back(static_cast<std::uint8_t>(bits >> shift));
        appendUInt16(data, 0);
    }
    return makeFIT(data);
}

std::vector<std::uint8_t> makeSparseHeartRateAltitudeFIT() {
    std::vector<std::uint8_t> data;
    appendRecordDefinition(data, {{253, 4, 6}, {2, 2, 0x84}, {3, 1, 2}});
    for (std::uint32_t second = 0; second <= 100; ++second) {
        data.push_back(0); appendUInt32(data, 1'000 + second);
        appendUInt16(data, 2'550); // 10 m altitude, no position/distance/speed.
        data.push_back(second < 25 ? 150 : 255);
    }
    return makeFIT(data);
}

void checkCooldownReadings() {
    for (const bool summary : {false, true}) {
        for (const bool heartRate : {false, true}) {
            // With a summary, leave more than the interpolation gap between
            // the last moving point and a fractional activity end.
            const std::uint32_t stop = summary ? 60 : 80;
            const double end = summary ? 100.25 : 100;
            std::vector<std::uint8_t> data;
            appendRecordDefinition(data, {{253, 4, 6}, {3, 1, 2}, {4, 1, 2}, {5, 4, 6},
                                          {6, 2, 4}, {7, 2, 4}});
            for (std::uint32_t t = 0; t <= 100; ++t) {
                const bool resting = t > stop;
                data.push_back(0);
                appendUInt32(data, 1'000 + t);
                data.push_back(!resting ? 155 : heartRate ? 152 : 0xff);
                data.push_back(resting ? 0xff : 80);
                appendUInt32(data, std::min(stop, t) * 300);
                appendUInt16(data, resting ? 0 : 3'000);
                appendUInt16(data, !resting ? 350 : heartRate ? 0xffff : 0);
            }
            // An empty trailer must not extend the activity, even when a
            // resampled point between records carries the last sensor value.
            appendRecordDefinition(data, {{253, 4, 6}});
            data.push_back(0);
            appendUInt32(data, 1'103);
            if (summary) {
                appendSessionTailDefinition(data, true);
                appendTailSession(data, 1'100, 1'000, 100'250, 100'250, stop * 300, true);
            }
            const auto bytes = makeFIT(data);
            auto *session = rto_session_create_from_bytes_v1(bytes.data(), bytes.size(), nullptr);
            assert(session);
            assert(rto_session_duration_v1(session) == end);
            assert(rto_session_wall_duration_v1(session) == end);
            RTOTelemetrySnapshotV7 sample{};
            assert(rto_session_sample_mapped_v7(session, stop, stop, &sample, nullptr));
            assert(sample.heart_rate_bpm == 155 && sample.power_watts == 350);
            for (double t : {stop + 1.0, 95.0, 100.0, end}) {
                assert(rto_session_sample_mapped_v7(session, t, t, &sample, nullptr));
                assert(!(sample.valid_fields & RTO_VALID_CADENCE_SPM));
                assert(bool(sample.valid_fields & RTO_VALID_HEART_RATE_BPM) == heartRate);
                assert(bool(sample.valid_fields & RTO_VALID_POWER_WATTS) == !heartRate);
                if (heartRate) assert(sample.heart_rate_bpm == 152);
                else assert(sample.power_watts == 0);
            }
            rto_session_release_v1(session);
        }
    }
}

void checkNumericThresholdAndSparseTailRegressions() {
    const auto open = [](const auto &bytes) {
        auto *session = rto_session_create_from_bytes_v1(bytes.data(), bytes.size(), nullptr);
        assert(session);
        return session;
    };
    for (bool rising : {false, true}) {
        auto *session = open(makeHalfCadenceRampFIT(rising, 6));
        RTOTelemetrySnapshotV5 sample{};
        assert(rto_session_sample_v5(session, rising ? 1 : 5, &sample, nullptr));
        assert(sample.valid_fields & RTO_VALID_CADENCE_RPM);
        assert(!(sample.valid_fields & RTO_VALID_CADENCE_SPM));
        assert(sample.cadence_spm == 18);
        rto_session_release_v1(session);

        session = open(makeHalfCadenceRampFIT(rising, 1));
        // Test +/- 1e-7 in cadence units, not a tolerance-sized time shift.
        // The half-value bias must repair arithmetic noise without swallowing
        // a real value below the mathematical rounding boundary.
        constexpr double offset = 1e-7 / 105.0;
        for (const double time : {0.5 - offset, 0.5, 0.5 + offset}) {
            assert(rto_session_sample_v5(session, time, &sample, nullptr));
            const bool roundsUp = rising ? time >= 0.5 : time <= 0.5;
            assert(sample.cadence_spm == (roundsUp ? 53 : 52));
        }
        rto_session_release_v1(session);
    }
    for (const double baseline : {0.0, 100.0}) {
        for (const double speed : {0.3, 0.299999}) {
            auto *session = open(makeDerivedSpeedThresholdFIT(baseline, speed));
            for (double second = 0; second <= 6; ++second) {
                RTOTelemetrySnapshotV5 sample{};
                assert(rto_session_sample_v5(session, second, &sample, nullptr));
                assert(sample.valid_fields & RTO_VALID_SPEED_MPS);
                if (speed == 0.3) assert(std::abs(sample.speed_mps - 0.3) < 1e-9);
                else assert(sample.speed_mps == 0);
            }
            assert(rto_session_duration_v1(session) == 6);
            rto_session_release_v1(session);
        }
    }
    auto *session = open(makeSparseHeartRateAltitudeFIT());
    assert(rto_session_duration_v1(session) == 100);
    assert(rto_session_altitude_point_count_v1(session) == 101);
    for (double second = 0; second <= 100; ++second) {
        RTOTelemetrySnapshotV5 sample{};
        assert(rto_session_sample_v5(session, second, &sample, nullptr));
        assert(bool(sample.valid_fields & RTO_VALID_HEART_RATE_BPM) == (second < 25));
        if (second < 25) assert(sample.heart_rate_bpm == 150);
        assert(sample.valid_fields & RTO_VALID_ALTITUDE_M);
        assert(sample.altitude_m == 10);
    }
    rto_session_release_v1(session);
}

void checkSeriesParityRegressions() {
    const auto open = [](const auto &bytes) {
        auto *session = rto_session_create_from_bytes_v1(bytes.data(), bytes.size(), nullptr);
        assert(session);
        return session;
    };
    {
        auto *session = open(makeGapAfterPauseFIT());
        RTOTelemetrySnapshotV5 stop{}, gap{};
        assert(rto_session_sample_v5(session, 1, &stop, nullptr));
        assert(rto_session_sample_v5(session, 1.001, &gap, nullptr));
        assert(stop.timestamp_unix_seconds == 631'066'601);
        assert(stop.valid_fields & RTO_VALID_HEART_RATE_BPM);
        assert(!(gap.valid_fields & RTO_VALID_HEART_RATE_BPM));
        rto_session_release_v1(session);
    }
    {
        auto *session = open(makeAscentThresholdFIT());
        RTOTelemetrySnapshotV5 middle{};
        assert(rto_session_sample_v5(session, 1, &middle, nullptr));
        assert(std::abs(middle.total_ascent_m - 1.0) < 1e-8);
        rto_session_release_v1(session);
    }
    {
        auto *session = open(makeHighSpeedBeforeCompleteStartFIT());
        RTOTelemetrySnapshotV5 first{};
        assert(rto_session_sample_v5(session, 0, &first, nullptr));
        assert(first.speed_mps == 60);
        rto_session_release_v1(session);
    }
    {
        auto *session = open(makeHighSpeedResumptionFIT());
        RTOTelemetrySnapshotV5 first{}, stable{};
        assert(rto_session_sample_v5(session, 23, &first, nullptr));
        assert(rto_session_sample_v5(session, 25, &stable, nullptr));
        assert(first.speed_mps == 2 && first.distance_m == 65);
        assert(stable.speed_mps == 16 && stable.distance_m == 130);
        rto_session_release_v1(session);
    }
    {
        auto *session = open(makeLateFirstRecordFIT());
        assert(rto_session_duration_v1(session) == 4);
        assert(rto_session_wall_duration_v1(session) == 4);
        RTOTelemetrySnapshotV5 first{}, two{};
        assert(rto_session_sample_v5(session, 0, &first, nullptr));
        assert(rto_session_sample_v5(session, 2, &two, nullptr));
        assert(first.timestamp_unix_seconds == 631'066'600);
        assert(first.distance_m == 0 && first.cadence_spm == 0 && first.total_calories == 0);
        assert(two.distance_m == 6 && two.cadence_spm == 180 && two.total_calories == 10);
        rto_session_release_v1(session);
    }
    {
        auto *session = open(makeFirstFieldMissingFIT());
        RTOTelemetrySnapshotV5 first{}, next{};
        assert(rto_session_sample_v5(session, 0, &first, nullptr));
        assert(rto_session_sample_v5(session, 1, &next, nullptr));
        assert(!(first.valid_fields & RTO_VALID_HEART_RATE_BPM));
        assert(next.valid_fields & RTO_VALID_HEART_RATE_BPM);
        rto_session_release_v1(session);
    }
    for (bool highSpeed : {false, true}) {
        auto *session = open(makeStartupSpeedJumpFIT(highSpeed));
        RTOTelemetrySnapshotV5 middle{};
        assert(rto_session_sample_v5(session, 1, &middle, nullptr));
        assert(middle.speed_mps == (highSpeed ? 20 : 3));
        rto_session_release_v1(session);
    }
    {
        auto *session = open(makeLapAfterRecordTailFIT());
        RTOTelemetrySnapshotV5 tail{};
        assert(rto_session_duration_v1(session) == 4);
        assert(rto_session_wall_duration_v1(session) == 4);
        assert(rto_session_sample_v5(session, 4, &tail, nullptr));
        assert(tail.timestamp_unix_seconds == 631'066'604 && tail.distance_m == 8);
        rto_session_release_v1(session);
    }
    for (bool moving : {false, true}) {
        auto *session = open(makeMissingPositionTailFIT(moving));
        assert(rto_session_duration_v1(session) == (moving ? 3 : 2));
        rto_session_release_v1(session);
    }
    for (const std::string variation : {"", "gap", "mismatch", "earlier-stop"}) {
        auto *session = open(makeLateTimerStartFIT(variation));
        RTOTelemetrySnapshotV5 early{};
        assert(rto_session_sample_v5(session, 1, &early, nullptr));
        const bool recovered = variation == "" || variation == "gap";
        assert(early.timestamp_unix_seconds == 631'066'600 + (recovered ? 1 : 71));
        assert(rto_session_duration_v1(session) == (variation == "" ? 40 : variation == "gap" ? 41 : 10));
        assert(rto_session_wall_duration_v1(session) == (variation == "" ? 40 : 80));
        rto_session_release_v1(session);
    }
    {
        auto *session = open(makeLateTimerStartFIT("after-tail"));
        assert(rto_session_duration_v1(session) == 0);
        rto_session_release_v1(session);
    }
    {
        auto *session = open(makeWallOnlyPausedSummaryFIT());
        RTOTelemetrySnapshotV5 tail{};
        assert(rto_session_duration_v1(session) == 4.5);
        assert(rto_session_wall_duration_v1(session) == 14.5);
        assert(rto_session_sample_v5(session, 4.5, &tail, nullptr));
        assert(tail.timestamp_unix_seconds == 631'066'614.5 && tail.distance_m == 13.5);
        rto_session_release_v1(session);
    }
    {
        auto *session = open(makeStartupStopFIT());
        for (double second = 2; second <= 6; ++second) {
            RTOTelemetrySnapshotV5 stopped{};
            assert(rto_session_sample_v5(session, second, &stopped, nullptr));
            assert(stopped.speed_mps == 0 && stopped.distance_m == 1);
        }
        rto_session_release_v1(session);
    }
    {
        auto *session = open(makeEarlyStopFIT());
        for (double second = 4; second <= 9; ++second) {
            RTOTelemetrySnapshotV5 stopped{};
            assert(rto_session_sample_v5(session, second, &stopped, nullptr));
            assert(stopped.speed_mps == 0 && stopped.distance_m == 6);
        }
        RTOTelemetrySnapshotV5 resumed{};
        assert(rto_session_sample_v5(session, 15, &resumed, nullptr));
        assert(resumed.speed_mps == 4);
        rto_session_release_v1(session);
    }
    for (const std::string variation : {"", "pause", "gap", "fractional"}) {
        auto *coros = open(makeQuantizedAltitudeFIT(true, variation));
        auto *control = open(makeQuantizedAltitudeFIT(false, variation));
        const auto count = rto_session_altitude_point_count_v1(coros);
        assert(count == rto_session_altitude_point_count_v1(control));
        std::vector<RTOAltitudePointV2> corosProfile(count), controlProfile(count);
        std::size_t written = 0;
        assert(rto_session_copy_altitude_points_v2(coros, corosProfile.data(), count, &written, nullptr));
        assert(rto_session_copy_altitude_points_v2(control, controlProfile.data(), count, &written, nullptr));
        bool profileChanged = false;
        for (std::size_t index = 0; index < count; ++index) {
            const auto &display = corosProfile[index];
            const auto &source = controlProfile[index];
            assert(display.active_elapsed_seconds == source.active_elapsed_seconds);
            assert(display.wall_elapsed_seconds == source.wall_elapsed_seconds);
            assert(display.distance_m == source.distance_m && display.valid_fields == source.valid_fields);
            assert(std::abs(display.altitude_m - source.altitude_m) <= 0.5);
            profileChanged = profileChanged || std::abs(display.altitude_m - source.altitude_m) > 0.000001;
            RTOTelemetrySnapshotV5 snapshot{};
            assert(rto_session_sample_v5(coros, display.active_elapsed_seconds, &snapshot, nullptr));
            if (display.valid_fields & RTO_ALTITUDE_POINT_V2_VALID_ALTITUDE_M) {
                assert(std::abs(display.altitude_m - snapshot.altitude_m) < 0.000001);
            }
        }
        assert(profileChanged == (variation != "fractional"));
        bool changed = false;
        for (double second = 0; second <= rto_session_duration_v1(coros); ++second) {
            RTOTelemetrySnapshotV5 smoothed{}, raw{};
            assert(rto_session_sample_v5(coros, second, &smoothed, nullptr));
            assert(rto_session_sample_v5(control, second, &raw, nullptr));
            assert(smoothed.total_ascent_m == raw.total_ascent_m);
            assert(std::abs(smoothed.altitude_m - raw.altitude_m) <= 0.5);
            changed = changed || std::abs(smoothed.altitude_m - raw.altitude_m) > 0.000001;
            if (variation == "pause" && (second == 3 || second == 4)) assert(smoothed.altitude_m == raw.altitude_m);
        }
        assert(changed == (variation != "fractional"));
        rto_session_release_v1(coros);
        rto_session_release_v1(control);
    }
}

bool writeParityFixtures(const std::filesystem::path &directory) {
    std::filesystem::create_directories(directory);
    const std::pair<const char *, std::vector<std::uint8_t>> fixtures[] = {
        {"calories-sparse", makeLapCaloriesFIT(false)},
        {"calories-multi-session", makeMultiSessionCaloriesFIT(true)},
        {"calories-gap", makeLapCaloriesFIT(false, 40)},
        {"unit-calorie-order", makeTimestampOrderedLapCaloriesFIT()},
        {"unit-resume", makeResumeCatchUpFIT()},
        {"unit-basic", makeSyntheticFIT()}, {"unit-tail-offset", makeSessionTailFIT()},
        {"pause", makePausedFIT()}, {"long-pause", makePausedFIT(1, 300)},
        {"pause-no-stop-record", makeMappedPauseFIT(1, 0)},
        {"sparse-two-pauses", makeSparseTimerPauseFIT(SparseTimerPauses::two)},
        {"summary-after-resume", makeSummaryAfterResumeFIT()},
        {"sparse-terminal-pause", makeSparseTimerPauseFIT(SparseTimerPauses::terminalSecond)},
        {"sparse-terminal-duplicate-stop", makeSparseTerminalDuplicateStopFIT()},
        {"gap-30", makeRecordingGapFIT(30)}, {"gap-31", makeRecordingGapFIT(31)},
        {"gap-300", makeRecordingGapFIT(300)},
        {"lap-standstill", makeLapAnchorStandstillFIT()},
        {"lap-inserted", makeLapAnchorStandstillFIT(25'500)},
        {"lap-continuous", makeContinuousLapAnchorFIT()},
        {"lap-overrun", makeLapBeyondSessionFIT()},
        {"stryd-garmin", rto::tests::strydFIT()},
        {"stryd-coros", rto::tests::strydFIT([] {
            rto::tests::StrydFITOptions options; options.manufacturer = 294;
            options.knownApplication = false; options.developerPower = false;
            options.companions = true; return options; }())},
        {"dynamics", makeRunningDynamicsFIT(false)},
        {"dynamics-interpolated", makeRunningDynamicsFIT(false, true)},
        {"cadence-dropout", makeCadenceDropoutFIT()},
        {"cadence-dropout-rpm", makeCadenceDropoutFIT(true)},
        {"dynamics-zero", makeRunningDynamicsFIT(true)},
        {"dynamics-missing", makeTimestampOnlyFIT()},
        {"gct-startup", makeStartupGroundContactTimeFIT()},
        {"gct-startup-stationary", makeStartupGroundContactTimeFIT("stationary")},
        {"gct-startup-pause", makeStartupGroundContactTimeFIT("pause")},
        {"gct-startup-speed-change", makeStartupGroundContactTimeFIT("speed-change")},
        {"gct-startup-sparse", makeStartupGroundContactTimeFIT("sparse")},
        {"gct-startup-rebuild", makeStartupGroundContactTimeFIT("sparse-rebuild")},
        {"sparse", makeSparseFieldsFIT()},
        {"start-late-record", makeLateFirstRecordFIT()},
        {"start-missing-field", makeFirstFieldMissingFIT()},
        {"start-speed-jump", makeStartupSpeedJumpFIT()},
        {"start-high-speed", makeStartupSpeedJumpFIT(true)},
        {"lap-after-tail", makeLapAfterRecordTailFIT()},
        {"tail-missing-position", makeMissingPositionTailFIT(false)},
        {"tail-moving-missing-position", makeMissingPositionTailFIT(true)},
        {"altitude-coros", makeQuantizedAltitudeFIT(true)},
        {"altitude-coros-pause", makeQuantizedAltitudeFIT(true, "pause")},
        {"altitude-coros-gap", makeQuantizedAltitudeFIT(true, "gap")},
        {"altitude-coros-fractional", makeQuantizedAltitudeFIT(true, "fractional")},
        {"altitude-other", makeQuantizedAltitudeFIT(false)},
        {"timer-late-start", makeLateTimerStartFIT()},
        {"timer-late-start-gap", makeLateTimerStartFIT("gap")},
        {"timer-late-start-mismatch", makeLateTimerStartFIT("mismatch")},
        {"timer-earlier-stop", makeLateTimerStartFIT("earlier-stop")},
        {"timer-after-tail", makeLateTimerStartFIT("after-tail")},
        {"gap-after-pause", makeGapAfterPauseFIT()},
        {"ascent-threshold", makeAscentThresholdFIT()},
        {"high-speed-before-start", makeHighSpeedBeforeCompleteStartFIT()},
        {"high-speed-resumption", makeHighSpeedResumptionFIT()},
        {"summary-wall-only-pause", makeWallOnlyPausedSummaryFIT()},
        {"startup-stop", makeStartupStopFIT()},
        {"startup-pause", makeStartupStopFIT(true)},
        {"early-stop", makeEarlyStopFIT()},
        {"cadence-half-down-6", makeHalfCadenceRampFIT(false, 6)},
        {"cadence-half-up-6", makeHalfCadenceRampFIT(true, 6)},
        {"cadence-half-down-1", makeHalfCadenceRampFIT(false, 1)},
        {"cadence-half-up-1", makeHalfCadenceRampFIT(true, 1)},
        {"speed-threshold-zero", makeDerivedSpeedThresholdFIT(0)},
        {"speed-threshold-offset", makeDerivedSpeedThresholdFIT(100)},
        {"speed-below-threshold-zero", makeDerivedSpeedThresholdFIT(0, 0.299999)},
        {"speed-below-threshold-offset", makeDerivedSpeedThresholdFIT(100, 0.299999)},
        {"sparse-hr-altitude", makeSparseHeartRateAltitudeFIT()},
    };
    for (const auto &[name, bytes] : fixtures) {
        std::ofstream output(directory / (std::string(name) + ".fit"), std::ios::binary);
        output.write(reinterpret_cast<const char *>(bytes.data()), static_cast<std::streamsize>(bytes.size()));
        output.close();
        if (!output) return false;
    }
    return true;
}

void checkBytesLoadingContractsAndFileParity() {
    RTOCoreErrorV1 error{};
    const uint8_t sentinel = 0;
    assert(!rto_session_create_from_bytes_v1(nullptr, 1, &error));
    assert(error.code == RTO_CORE_ERROR_INVALID_ARGUMENT);
    assert(error.abi_version == RTO_CORE_ABI_VERSION);
    assert(error.struct_size == sizeof(error));
    assert(!rto_session_create_from_bytes_v1(&sentinel, 0, &error));
    assert(error.code == RTO_CORE_ERROR_INVALID_FIT);
    assert(!rto_session_create_from_bytes_v1(&sentinel, 128U * 1'024U * 1'024U + 1, &error));
    assert(error.code == RTO_CORE_ERROR_INVALID_FIT);
    assert(!rto_session_create_from_bytes_v1(&sentinel, std::numeric_limits<size_t>::max(), &error));
    assert(error.code == RTO_CORE_ERROR_INVALID_FIT);
    const std::array<uint8_t, 16> malformed{};
    assert(!rto_session_create_from_bytes_v1(malformed.data(), malformed.size(), &error));
    assert(error.code == RTO_CORE_ERROR_INVALID_FIT);
    auto invalid = makeSyntheticFIT();
    assert(!rto_session_create_from_bytes_v1(invalid.data(), invalid.size() - 3, &error));
    assert(error.code == RTO_CORE_ERROR_INVALID_FIT);
    invalid.back() ^= 1;
    assert(!rto_session_create_from_bytes_v1(invalid.data(), invalid.size(), &error));
    assert(error.code == RTO_CORE_ERROR_CRC_MISMATCH);
    const auto noRecords = makeFIT({});
    assert(!rto_session_create_from_bytes_v1(noRecords.data(), noRecords.size(), &error));
    assert(error.code == RTO_CORE_ERROR_NO_USABLE_RECORDS);

    // Exercise pauses and optional fields as well as ordinary telemetry.
    for (auto bytes : {makeSyntheticFIT(), makePausedFIT(), makeRunningDynamicsFIT(false)}) {
        TemporaryFIT file(bytes, "rto-core-bytes-parity.fit");
        auto *fileSession = rto_session_create_v1(file.utf8Path().c_str(), &error);
        auto *bytesSession = rto_session_create_from_bytes_v1(bytes.data(), bytes.size(), &error);
        assert(fileSession && bytesSession);
        assert(error.code == RTO_CORE_ERROR_NONE);
        std::fill(bytes.begin(), bytes.end(), std::uint8_t{0}); // no borrowed input retained
        assert(rto_session_duration_v1(fileSession) == rto_session_duration_v1(bytesSession));
        assert(rto_session_wall_duration_v1(fileSession) == rto_session_wall_duration_v1(bytesSession));
        assert(rto_session_available_fields_v1(fileSession) == rto_session_available_fields_v1(bytesSession));
        for (double elapsed : {-5.0, 0.0, 0.5, 5.0, 10.0, 999.0}) {
            RTOTelemetrySnapshotV5 a{}, b{};
            assert(rto_session_sample_v5(fileSession, elapsed, &a, &error));
            assert(rto_session_sample_v5(bytesSession, elapsed, &b, &error));
            assert(std::memcmp(&a, &b, sizeof(a)) == 0);
        }
        const auto routeCount = rto_session_route_point_count_v1(fileSession);
        assert(routeCount == rto_session_route_point_count_v1(bytesSession));
        std::vector<RTORoutePointV1> routeA(routeCount), routeB(routeCount);
        size_t copied = 0;
        assert(rto_session_copy_route_points_v1(fileSession, routeA.data(), routeCount, &copied, &error));
        assert(rto_session_copy_route_points_v1(bytesSession, routeB.data(), routeCount, &copied, &error));
        if (routeCount) assert(std::memcmp(routeA.data(), routeB.data(), routeCount * sizeof(RTORoutePointV1)) == 0);
        const auto altitudeCount = rto_session_altitude_point_count_v1(fileSession);
        assert(altitudeCount == rto_session_altitude_point_count_v1(bytesSession));
        std::vector<RTOAltitudePointV2> altitudeA(altitudeCount), altitudeB(altitudeCount);
        assert(rto_session_copy_altitude_points_v2(fileSession, altitudeA.data(), altitudeCount, &copied, &error));
        assert(rto_session_copy_altitude_points_v2(bytesSession, altitudeB.data(), altitudeCount, &copied, &error));
        if (altitudeCount) assert(std::memcmp(altitudeA.data(), altitudeB.data(), altitudeCount * sizeof(RTOAltitudePointV2)) == 0);
        rto_session_release_v1(fileSession);
        rto_session_release_v1(bytesSession);
    }
}

} // namespace

void checkFitWeatherReports() {
    rto::tests::StrydFITOptions options;
    options.watchWeather = true;
    auto bytes = rto::tests::strydFIT(options);
    auto *session = rto_session_create_from_bytes_v1(bytes.data(), bytes.size(), nullptr);
    assert(session);
    constexpr double start = 631066600;
    constexpr uint64_t mask = RTO_VALID_TEMPERATURE_CELSIUS | RTO_VALID_FIT_HUMIDITY_PERCENT;
    assert((rto_session_available_fields_v1(session) & mask) == mask);
    int32_t t = 42, h = 42;
    assert(rto_session_fit_weather_v1(session, start + 6, &t, &h) == mask && t == -2 && h == 82);
    assert(rto_session_fit_weather_v1(session, start + 4, &t, &h) == mask && t == -2 && h == 0);
    assert(rto_session_fit_weather_v1(session, start, &t, &h) == mask && t == 0 && h == 0);
    assert(rto_session_fit_weather_v1(session, start + 21608, &t, &h) == RTO_VALID_FIT_HUMIDITY_PERCENT);
    assert(t == 0 && h == 82);
    assert(!rto_session_fit_weather_v1(session, start + 21609, &t, &h) && !t && !h);
    assert(!rto_session_fit_weather_v1(session, std::numeric_limits<double>::quiet_NaN(), &t, &h));
    assert(!rto_session_fit_weather_v1(nullptr, start, nullptr, nullptr));
    rto_session_release_v1(session);
}

void checkSportAndWeatherAfterTrim() {
    // Identical records let us check each piece of session metadata in isolation.
    const auto trimmed = [](std::uint8_t sport, std::uint8_t temperature, std::uint8_t humidity) {
        std::vector<std::uint8_t> data{0x41, 0, 0, 18, 0, 1, 5, 1, 0, 1, sport};
        appendRecordDefinition(data, {{253, 4, 0x86}, {3, 1, 2}});
        for (const auto time : {1000U, 1004U}) {
            data.push_back(0);
            appendUInt32(data, time);
            data.push_back(150);
        }
        data.insert(data.end(), {0x42, 0, 0, 128, 0, 3, 253, 4, 0x86, 1, 1, 1, 7, 1, 2, 2});
        appendUInt32(data, 1002);
        data.insert(data.end(), {temperature, humidity});
        const auto bytes = makeFIT(data);
        auto *source = rto_session_create_from_bytes_v1(bytes.data(), bytes.size(), nullptr);
        assert(source);
        auto *result = rto_series_trim_v1(source, 1, 3, true, nullptr);
        rto_session_release_v1(source);
        assert(result && rto_series_duration_v1(result) == 2);
        return result;
    };
    auto *reference = trimmed(1, 0, 82);
    std::uint8_t sport = 0;
    assert(rto_series_sport_v1(reference, &sport) && sport == 1);
    int32_t temperature = 42, humidity = 42;
    assert(rto_session_fit_weather_v1(reference, 631066602, &temperature, &humidity)
        == (RTO_VALID_TEMPERATURE_CELSIUS | RTO_VALID_FIT_HUMIDITY_PERCENT));
    assert(temperature == 0 && humidity == 82);
    for (auto *other : {trimmed(2, 0, 82), trimmed(1, 1, 82), trimmed(1, 0, 81)}) {
        assert(!rto_series_equal_v1(reference, other));
        rto_session_release_v1(other);
    }
    auto *same = trimmed(1, 0, 82);
    assert(rto_series_equal_v1(reference, same));
    rto_session_release_v1(same);
    rto_session_release_v1(reference);
}

void checkStrydWeatherSnapshotV7() {
    constexpr uint64_t temp = RTO_VALID_STRYD_TEMPERATURE_CELSIUS;
    constexpr uint64_t humidity = RTO_VALID_STRYD_HUMIDITY_PERCENT;
    rto::tests::StrydFITOptions options;
    options.weather = true;
    options.values = {240, 0, 100, 120, 99};
    for (bool known : {true, false}) {
        options.knownApplication = known;
        const auto bytes = rto::tests::strydFIT(options);
        auto *session = rto_session_create_from_bytes_v1(bytes.data(), bytes.size(), nullptr);
        assert(session);
        const auto mask = temp | humidity;
        assert((rto_session_available_fields_v1(session) & mask) == (known ? mask : 0));
        for (double time : {4.0, 0.0, 1.5, 2.0, 6.0, 8.0, 0.0}) {
            RTOTelemetrySnapshotV6 prev{};
            RTOTelemetrySnapshotV7 next{};
            assert(rto_session_sample_v6(session, time, &prev, nullptr));
            assert(rto_session_sample_v7(session, time, &next, nullptr));
            assert(next.abi_version == 7 && next.struct_size == 208);
            assert((next.valid_fields & ~mask) == prev.valid_fields);
            assert(std::memcmp(reinterpret_cast<char *>(&prev) + 16,
                reinterpret_cast<char *>(&next) + 16, sizeof(prev) - 16) == 0);
            assert(next.temperature_celsius == 29);
            if (!known || time == 4) {
                assert(!(next.valid_fields & mask));
            } else if (time == 6) {
                assert((next.valid_fields & mask) == temp && next.stryd_temperature_celsius == -4);
            } else if (time == 8) {
                assert((next.valid_fields & mask) == humidity && next.stryd_humidity_percent == 75);
            } else {
                assert((next.valid_fields & mask) == mask);
                assert(next.stryd_temperature_celsius == (time == 0 ? 26 : 0));
                assert(next.stryd_humidity_percent == (time == 0 ? 100 : 0));
            }
        }
        rto_session_release_v1(session);
    }
}

void checkStrydPowerSnapshotV6() {
    const auto bytes = rto::tests::strydFIT();
    auto *session = rto_session_create_from_bytes_v1(bytes.data(), bytes.size(), nullptr);
    assert(session);
    assert(rto_session_available_fields_v1(session) & RTO_VALID_STRYD_POWER_WATTS);
    for (const double time : {2.0, 0.0, 1.5, 0.25, 2.0, 4.0}) {
        RTOTelemetrySnapshotV6 v6{};
        RTOTelemetrySnapshotV5 v5{};
        assert(rto_session_sample_v6(session, time, &v6, nullptr));
        assert(rto_session_sample_v5(session, time, &v5, nullptr));
        assert(v6.abi_version == 6 && v6.struct_size == 200);
        assert(v5.abi_version == 5 && v5.struct_size == 192);
        assert((v6.valid_fields & ~RTO_VALID_STRYD_POWER_WATTS) == v5.valid_fields);
        assert(std::memcmp(reinterpret_cast<char *>(&v5) + 16,
            reinterpret_cast<char *>(&v6) + 16, sizeof(v5) - 16) == 0);
        if (time < 1) assert(v6.stryd_power_watts == 240);
        if (time == 2) {
            assert((v6.valid_fields & RTO_VALID_STRYD_POWER_WATTS) != 0);
            assert(v6.stryd_power_watts == 0);
        }
        if (time == 4) assert((v6.valid_fields & RTO_VALID_STRYD_POWER_WATTS) == 0);
        assert(v6.reserved_i32_v6 == 0);
    }
    RTOTelemetrySnapshotV6 invalid{};
    assert(!rto_session_sample_v6(nullptr, 0, &invalid, nullptr));
    assert(!rto_session_sample_v6(session, 0, nullptr, nullptr));
    assert(!rto_session_sample_v6(session, std::numeric_limits<double>::quiet_NaN(), &invalid, nullptr));
    rto_session_release_v1(session);
}

int main(int argc, char *argv[]) {
    if (argc == 3 && std::string(argv[1]) == "--write-parity-fixtures") {
        return writeParityFixtures(std::filesystem::u8path(argv[2])) ? 0 : 2;
    }
    if (argc != 1) return 2;
    checkStrydPowerSnapshotV6();
    checkStrydWeatherSnapshotV7();
    checkFitWeatherReports();
    checkSportAndWeatherAfterTrim();
    checkBytesLoadingContractsAndFileParity();
    checkRunningDynamicsFixtureValues();
    checkRunningDynamicsInterpolation();
    checkStartupGroundContactTime();
    checkSeriesParityRegressions();
    checkSparseTimerPauseBoundaries();
    checkTerminalTimerPauseBoundaries();
    checkTrailingLapCalories();
    checkPartialLapCalorieOverlap();
    checkCorosDuplicateStrengthCalories();
    checkSingleZeroLapCalories();
    checkPartialLapCaloriesUseSessionTotals();
    checkMultiSessionDistanceTotals();
    checkLongitudeInterpolationAcrossDateLine();
    checkCooldownReadings();
    checkNumericThresholdAndSparseTailRegressions();
    TemporaryFIT file;
    RTOCoreErrorV1 error{};
    const std::string path = file.utf8Path();

    RTOTelemetrySession *missing = rto_session_create_v1(nullptr, &error);
    assert(missing == nullptr);
    assert(error.code == RTO_CORE_ERROR_INVALID_ARGUMENT);
    const std::filesystem::path missingPath =
        std::filesystem::temp_directory_path() / "rto-core-bridge-windows-missing.fit";
    std::error_code ignored;
    std::filesystem::remove(missingPath, ignored);
    missing = rto_session_create_v1(missingPath.u8string().c_str(), &error);
    assert(missing == nullptr);
    assert(error.code == RTO_CORE_ERROR_FILE_MISSING);

    const std::filesystem::path invalidCRCPath =
        std::filesystem::temp_directory_path() / "rto-core-bridge-windows-invalid-crc.fit";
    std::vector<std::uint8_t> invalidCRC = makeSyntheticFIT();
    invalidCRC.back() ^= 0x01;
    {
        std::ofstream stream(invalidCRCPath, std::ios::binary | std::ios::trunc);
        assert(stream);
        stream.write(reinterpret_cast<const char *>(invalidCRC.data()),
            static_cast<std::streamsize>(invalidCRC.size()));
        assert(stream);
    }
    missing = rto_session_create_v1(invalidCRCPath.u8string().c_str(), &error);
    assert(missing == nullptr);
    assert(error.code == RTO_CORE_ERROR_CRC_MISMATCH);
    std::filesystem::remove(invalidCRCPath, ignored);

    RTOTelemetrySession *session = rto_session_create_v1(path.c_str(), &error);
    assert(session != nullptr);
    assert(error.abi_version == RTO_CORE_ABI_VERSION);
    assert(error.struct_size == sizeof(error));
    assert(error.code == RTO_CORE_ERROR_NONE);

    rto_session_retain_v1(session);
    rto_session_release_v1(session);
    checkCreateAndSamples(session);
    checkFileTimeZoneMetadata();
    checkCadenceSportUnits();
    checkRouteAndAltitude(session);
    checkPauseResumeC1();
    checkPauseDisableEventTypes();
    checkSpeedCorrectionAndSessionTail();
    checkC3CatchUpAndTailParity();
    checkEdgeSpeedPlateauParity();
    checkStartupCadenceParity();
    checkLapDistanceAnchors();
    checkConservativeRunningDeceleration();
    checkSparseFieldValidityAndInterpolation();
    checkRecordingGapValidity();
    checkLongTimerPauseIsNotRecordingGap();
    checkMappedPauseReadings();
    checkMappedSensorGaps();
    checkFractionalCadenceParity();
    checkCadenceDropoutEndpoints();
    checkMissingFieldAvailabilityAndAltitudeValidity();
    checkTimestampFreeRecordsKeepIndexElapsedAndNoClockTime();
    checkLapCaloriesAndSessionFallback();
    checkSwiftCaloriePointOrderingAndNegativeElapsedParity();
    checkOverlongTimelineIsRejected();
    checkStructuralAndSizeErrorMapping();
    RTOTelemetrySnapshotV1 invalidSnapshot{};
    assert(!rto_session_sample_v1(
        session, std::numeric_limits<double>::quiet_NaN(), &invalidSnapshot, &error));
    assert(error.code == RTO_CORE_ERROR_INVALID_ARGUMENT);
    rto_session_release_v1(session);

    std::puts("Windows Core bridge raw-parser checks passed.");
    return 0;
}
