#ifndef RTO_FIT_PARSER_HPP
#define RTO_FIT_PARSER_HPP

#include "FITByteReader.hpp"

#include <cstddef>
#include <cstdint>
#include <optional>
#include <utility>
#include <vector>

namespace rto::fit {

struct FITFieldDefinition {
    std::uint8_t number = 0;
    std::uint8_t size = 0;
    std::uint8_t baseType = 0;
};

struct FITDeveloperFieldDefinition {
    std::uint8_t number = 0;
    std::uint8_t size = 0;
    std::uint8_t developerDataIndex = 0;
};

struct FITLocalMessageDefinition {
    FITEndian endian = FITEndian::little;
    std::uint16_t globalMessageNumber = 0;
    std::vector<FITFieldDefinition> fields;
    std::vector<FITDeveloperFieldDefinition> developerFields;
};

struct FITRawRecord {
    std::optional<std::uint32_t> timestamp;
    std::optional<double> latitude;
    std::optional<double> longitude;
    std::optional<double> altitudeMeters;
    std::optional<int> heartRate;
    std::optional<int> cadence;
    std::optional<double> fractionalCadence;
    std::optional<double> distanceMeters;
    std::optional<double> speedMetersPerSecond;
    std::optional<int> powerWatts;
    std::optional<int> strydPowerWatts;
    std::optional<double> verticalOscillationCentimeters;
    std::optional<double> groundContactTimeMilliseconds;
    std::optional<double> groundContactTimePercent;
    std::optional<double> groundContactTimeBalancePercent;
    std::optional<double> verticalRatioPercent;
    std::optional<double> respirationRateBreathsPerMinute;
    std::optional<double> stepSpeedLossPercent;
    std::optional<int> formPowerWatts;
    std::optional<int> airPowerWatts;
    std::optional<double> legSpringStiffnessKilonewtonsPerMeter;
    std::optional<double> stepLengthMeters;
    std::optional<int> temperatureCelsius;
    std::optional<int> strydTemperatureCelsius;
    std::optional<int> strydHumidityPercent;

    bool hasTelemetryPayload() const noexcept;
};

struct FITRawEvent {
    std::optional<std::uint32_t> timestamp;
    std::optional<int> event;
    std::optional<int> eventType;

    bool isTimerStart() const noexcept;
    bool isTimerStop() const noexcept;
};

struct FITRawSession {
    std::optional<std::uint8_t> sport;
    std::optional<std::uint8_t> subSport;
    std::optional<std::uint32_t> timestamp;
    std::optional<std::uint32_t> startTime;
    std::optional<double> totalElapsedTimeSeconds;
    std::optional<double> totalTimerTimeSeconds;
    std::optional<double> totalDistanceMeters;
    std::optional<int> totalCalories;
};

struct FITRawLap {
    std::optional<std::uint8_t> sport;
    std::optional<std::uint8_t> subSport;
    std::optional<std::uint32_t> timestamp;
    std::optional<std::uint32_t> startTime;
    std::optional<double> totalElapsedTimeSeconds;
    std::optional<double> totalTimerTimeSeconds;
    std::optional<double> totalDistanceMeters;
    std::optional<int> totalCalories;
};

// Sparse FIT weather_conditions observations, keyed by FIT time.
using FITWeatherReadings = std::vector<std::pair<std::uint32_t, int>>;

struct FITParseResult {
    std::optional<std::int32_t> fileUTCOffsetSeconds;
    std::vector<FITRawRecord> records;
    std::vector<FITRawEvent> events;
    std::vector<FITRawSession> sessions;
    std::vector<FITRawLap> laps;
    bool hasCorosFileID = false;
    std::optional<std::uint8_t> fileType;
    std::size_t fileIDCount = 0;
    std::size_t lapMessageCount = 0;
    bool hasSetMessages = false;
    bool hasRecordCalories = false;
    FITWeatherReadings weatherTemperatures;
    FITWeatherReadings weatherHumidities;
};

struct FITParserOptions {
    bool validateCRC = true;
    std::size_t maximumFileSizeBytes = 128 * 1'024 * 1'024;
    std::size_t maximumMessageCount = 250'000;
};

class FITParser final {
public:
    explicit FITParser(FITParserOptions options = {})
        : options_(options) {}

    FITParseResult parse(FITByteView bytes) const;

private:
    FITParserOptions options_;
};

} // namespace rto::fit

#endif
