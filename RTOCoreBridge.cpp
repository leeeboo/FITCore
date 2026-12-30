#include "RTOCoreBridge.h"
#include "include/RTOTelemetryCore.h"
#include "fit/FITCRC.hpp"
#include "fit/FITFieldDecoder.hpp"

#include "fit/FITError.hpp"
#include "fit/FITParser.hpp"

#include <algorithm>
#include <atomic>
#include <cmath>
#include <cerrno>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <iterator>
#include <limits>
#include <new>
#include <memory>
#include <string>
#include <tuple>
#include <optional>
#include <system_error>
#include <type_traits>
#include <utility>
#include <vector>

namespace {

using rto::fit::FITError;
using rto::fit::FITErrorKind;
using rto::fit::FITRawLap;
using rto::fit::FITParseResult;
using rto::fit::FITRawRecord;
using rto::fit::FITRawSession;

constexpr std::size_t kMaximumFITFileBytes = 128U * 1'024U * 1'024U;
constexpr double kMaximumTimelineDurationSeconds = 250'000.0;
constexpr std::size_t kMaximumResampledSampleCount = 250'001U;
// Matches TelemetrySeries: timer pauses have already been removed from active
// elapsed time; a longer record gap is missing telemetry, not a pause.
constexpr double kMaximumInterpolationGap = 30.0;
constexpr double kFITUnixEpochOffsetSeconds = 631'065'600.0;
constexpr std::uint8_t kFITFileActivity = 4;
constexpr std::uint8_t kFITSportCycling = 2;
constexpr std::uint8_t kFITSportTraining = 10;
constexpr std::uint8_t kFITSubSportStrengthTraining = 20;
constexpr std::uint8_t kFITSportEBiking = 21;
constexpr double kMinimumSpeedDerivationSegmentSeconds = 0.5;
constexpr double kMinimumMovingSpeedMetersPerSecond = 0.3;
constexpr double kSpeedComparisonEpsilon = 1e-9;
constexpr double kStartupRampMinimumSpeedMetersPerSecond = 0.35;
constexpr double kStartupRampSpeedRatio = 0.25;
constexpr double kMaximumStartupPaceSmoothingElapsed = 15.0;
constexpr double kMaximumPlausibleStartupSpeedMetersPerSecond = 12.0;
constexpr double kStartupSpeedJumpRatio = 1.6;
constexpr double kStartupPaceSmoothingExponent = 1.7;
constexpr double kStartupStaleSpeedToleranceMetersPerSecond = 0.05;
constexpr double kStartupCatchUpIntegralRatio = 1.2;
constexpr double kMinimumStartupCatchUpRampDuration = 2.0;
constexpr double kResumptionQuietSpeedMetersPerSecond = 2.0;
constexpr double kResumptionMinimumQuietDuration = 5.0;
constexpr double kResumptionRunningSpeedFloorMetersPerSecond = 2.5;
constexpr double kResumptionPlateauPersistenceDuration = 5.0;
constexpr int kResumptionRunningCadenceStepsPerMinute = 140;
constexpr double kResumptionQuietSegmentSpeedMetersPerSecond = 2.5;
constexpr double kDistanceEpsilon = 0.001;
constexpr double kLapAnchorDistanceToleranceMeters = 25.0;
constexpr double kLapAnchorMergeToleranceSeconds = 0.25;
constexpr double kMinimumAscentDeltaMeters = 1.0;
constexpr double kMinimumFinalSampleSpeedWindowSeconds = 1.0;

static_assert(sizeof(RTOCoreErrorV1) == 268, "RTOCoreErrorV1 ABI changed");
static_assert(sizeof(RTOTelemetrySnapshotV1) == 88, "Snapshot V1 ABI changed");
static_assert(sizeof(RTOTelemetrySnapshotV2) == 104, "Snapshot V2 ABI changed");
static_assert(sizeof(RTOTelemetrySnapshotV3) == 112, "Snapshot V3 ABI changed");
static_assert(sizeof(RTOTelemetrySnapshotV4) == 184, "Snapshot V4 ABI changed");
static_assert(sizeof(RTOTelemetrySnapshotV5) == 192, "Snapshot V5 ABI changed");
static_assert(sizeof(RTOTelemetrySnapshotV6) == 200, "Snapshot V6 ABI changed");
static_assert(sizeof(RTOTelemetrySnapshotV7) == 208, "Snapshot V7 ABI changed");

struct Sample {
    double elapsedSeconds = 0.0;
    bool isRecordingGap = false;
    bool hasSyntheticDistance = false;
    std::optional<double> startupGroundContactTimeRampTarget;
    std::optional<double> timestampUnixSeconds;
    std::optional<double> latitude;
    std::optional<double> longitude;
    std::optional<double> altitudeMeters;
    std::optional<double> sourceAltitudeMeters;
    std::optional<std::size_t> altitudeSmoothingSegmentIndex;
    std::optional<double> totalAscentMeters;
    std::optional<int> heartRate;
    std::optional<int> cadence;
    bool cadenceIsRPM = false;
    std::optional<double> distanceMeters;
    std::optional<double> speedMetersPerSecond;
    std::optional<int> powerWatts;
    std::optional<int> strydPowerWatts;
    std::optional<double> totalCalories;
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
    bool isLapDistanceAnchor = false;
    std::optional<int> weatherTemperatureCelsius;
    std::optional<int> weatherHumidityPercent;
    std::shared_ptr<const std::string> weatherSummary;
};

struct CaloriePoint {
    double elapsedSeconds = 0.0;
    double calories = 0.0;
};

struct TimerPause {
    double activeElapsedSeconds;
    double stopUnixSeconds;
    double endUnixSeconds;
    bool isTerminal = false;

    bool operator==(const TimerPause &other) const noexcept {
        return activeElapsedSeconds == other.activeElapsedSeconds
            && stopUnixSeconds == other.stopUnixSeconds
            && endUnixSeconds == other.endUnixSeconds && isTerminal == other.isTerminal;
    }
};

// Without a record at the stop, resampling can pull a later reading
// across the pause. Keep the preceding observation and the gap it covers.
struct PauseReading {
    double beginWall;
    double endWall;
    Sample reading;
};

struct SensorGap {
    double beginWall, endWall;
    int from, to;
    double beginSlope, endSlope;
};

struct SessionData {
    rto::fit::FITWeatherReadings weatherTemperatures;
    rto::fit::FITWeatherReadings weatherHumidities;
    std::optional<std::int32_t> fileUTCOffsetSeconds;
    std::optional<std::uint8_t> sport;
    std::vector<Sample> samples;
    std::vector<RTORoutePointV1> routePoints;
    std::vector<RTOAltitudePointV2> altitudePoints;
    std::vector<CaloriePoint> caloriePoints;
    std::vector<TimerPause> timerPauses;
    std::vector<PauseReading> pauseReadings;
    std::vector<SensorGap> heartRateGaps, powerGaps;
    double durationSeconds = 0.0;
    double wallDurationSeconds = 0.0;
    std::uint64_t availableFields = 0;
};

// Collect from real observations only. Resampling and lap anchors can already
// have replaced a missing field with its nearest neighbor.
struct SensorTrack {
    const Sample *last = nullptr;
    double previousSpan = 0.0;
    double previousSlope = 0.0;

    void observe(const Sample &sample, std::optional<int> Sample::*field, double startUnix,
                 double limit, std::vector<SensorGap> &gaps) {
        if (!(sample.*field)) return; // An explicit 0 W is an observation.
        const auto *left = last;
        last = &sample;
        if (!left) return;
        const double span = *sample.timestampUnixSeconds - *left->timestampUnixSeconds;
        if (span <= 0 || span > limit || sample.elapsedSeconds - left->elapsedSeconds != span) {
            previousSpan = 0;
            return;
        }
        const int from = *(left->*field), to = *(sample.*field);
        const double slope = (to - from) / span;
        // PCHIP weighted harmonic mean at a shared observation. At a turn,
        // plateau or missing neighbor use a horizontal tangent.
        double tangent = 0.0;
        if (previousSpan > 0 && previousSlope * slope > 0) {
            const double w1 = 2 * span + previousSpan, w2 = span + 2 * previousSpan;
            tangent = (w1 + w2) / (w1 / previousSlope + w2 / slope);
        }
        if (previousSpan > 1) gaps.back().endSlope = tangent;
        if (span > 1) {
            gaps.push_back({*left->timestampUnixSeconds - startUnix, *sample.timestampUnixSeconds - startUnix,
                            from, to, tangent, 0.0});
        }
        previousSpan = span;
        previousSlope = slope;
    }
};

void collectSensorGaps(SessionData &data, double startUnix,
                       const std::vector<rto::fit::FITRawEvent> &events,
                       const std::vector<const FITRawSession *> &sessions) {
    SensorTrack heartRate, power;
    auto event = events.begin();
    auto session = sessions.begin();
    bool stopped = false;
    for (auto it = data.samples.begin(); it != data.samples.end(); ++it) {
        const double timestamp = *it->timestampUnixSeconds - kFITUnixEpochOffsetSeconds;
        while (event != events.end() && event->timestamp.value_or(0) <= timestamp) {
            if (event->timestamp && (event->isTimerStart() || event->isTimerStop())) {
                stopped = event->isTimerStop();
                heartRate = power = {};
            }
            ++event;
        }
        while (session != sessions.end() && *(*session)->startTime <= timestamp) {
            heartRate = power = {};
            ++session;
        }
        if (stopped) continue;
        // Conflicting records at one timestamp have no unambiguous endpoint.
        if ((it != data.samples.begin() && (it - 1)->timestampUnixSeconds == it->timestampUnixSeconds)
            || (it + 1 != data.samples.end() && (it + 1)->timestampUnixSeconds == it->timestampUnixSeconds)) {
            heartRate = power = {};
            continue;
        }
        if (it->heartRate == 0) heartRate = {};
        else heartRate.observe(*it, &Sample::heartRate, startUnix, 10.0, data.heartRateGaps);
        power.observe(*it, &Sample::powerWatts, startUnix, 3.0, data.powerGaps);
    }
}

void collectPauseReadings(SessionData &data, double startUnixSeconds) {
    const auto &samples = data.samples;
    std::size_t next = 0;
    for (const auto &pause : data.timerPauses) {
        if (pause.isTerminal) continue; // No restart to leak a reading from.
        while (next < samples.size() && *samples[next].timestampUnixSeconds < pause.stopUnixSeconds) ++next;
        if (next == samples.size()) break;
        // A record at the stop or during the pause already takes precedence
        // in the normalized series. Only bridge a gap spanning the whole pause.
        if (!next || *samples[next].timestampUnixSeconds < pause.endUnixSeconds) continue;
        const auto &held = samples[next - 1];
        const double begin = *held.timestampUnixSeconds - startUnixSeconds;
        // Several pauses may fall between the same two measurements.
        if (!data.pauseReadings.empty() && data.pauseReadings.back().beginWall == begin) continue;
        data.pauseReadings.push_back({begin, *samples[next].timestampUnixSeconds - startUnixSeconds, held});
    }
}

// Keep genuine sensor readings separate from the motion series until lap
// and session corrections are complete. A later pass may trim the tail again.
struct Cooldown {
    explicit Cooldown(const std::vector<Sample> &source) {
        const auto last = std::find_if(source.rbegin(), source.rend(), [](const Sample &sample) {
            return !sample.isRecordingGap && (sample.heartRate || sample.powerWatts || sample.strydPowerWatts);
        });
        if (last != source.rend()) lastReading = last->elapsedSeconds;
    }

    std::optional<double> lastReading;
    std::vector<Sample> readings;
    void restore(SessionData &data);
};

void normalizeSessionData(SessionData &data, bool estimateStartupContactTime, Cooldown &cooldown);
double distanceBaseline(const std::vector<Sample> &samples);
Sample sampleAt(const SessionData &data, double elapsed);
void smoothQuantizedAltitudeDisplay(SessionData &data);
void rebuildSessionViews(SessionData &data);

struct TimerCheckpoint {
    std::uint32_t timestamp = 0;
    double activeElapsedSeconds = 0.0;
    std::optional<std::uint32_t> runningSince;
};

class TimerTimeline final {
public:
    TimerTimeline(std::uint32_t activityStartTimestamp,
                  const std::vector<rto::fit::FITRawEvent> &events)
        : activityStartTimestamp_(activityStartTimestamp) {
        std::vector<std::pair<std::size_t, const rto::fit::FITRawEvent *>> sorted;
        sorted.reserve(events.size());
        for (std::size_t index = 0; index < events.size(); ++index) {
            const auto &event = events[index];
            if ((event.isTimerStart() || event.isTimerStop()) && event.timestamp) {
                sorted.emplace_back(index, &event);
            }
        }
        std::stable_sort(sorted.begin(), sorted.end(), [](const auto &lhs, const auto &rhs) {
            if (*lhs.second->timestamp == *rhs.second->timestamp) {
                return lhs.first < rhs.first;
            }
            return *lhs.second->timestamp < *rhs.second->timestamp;
        });

        double activeElapsedSeconds = 0.0;
        std::optional<std::uint32_t> runningSince;
        std::optional<std::uint32_t> stoppedAt;
        for (const auto &[unused, event] : sorted) {
            static_cast<void>(unused);
            const std::uint32_t timestamp = std::max(*event->timestamp, activityStartTimestamp_);
            if (event->isTimerStart()) {
                if (stoppedAt && *stoppedAt < timestamp) {
                    pauses_.push_back({activeElapsedSeconds,
                        kFITUnixEpochOffsetSeconds + *stoppedAt,
                        kFITUnixEpochOffsetSeconds + timestamp});
                }
                runningSince = runningSince.value_or(timestamp);
                stoppedAt.reset();
            } else if (event->isTimerStop() && runningSince) {
                activeElapsedSeconds += static_cast<double>(timestamp - *runningSince);
                runningSince.reset();
                stoppedAt = timestamp;
            }
            checkpoints_.push_back({timestamp, activeElapsedSeconds, runningSince});
        }
        hasTimerStart_ = std::any_of(sorted.begin(), sorted.end(), [](const auto &entry) {
            return entry.second->isTimerStart();
        });
        finalStop_ = stoppedAt;
    }

    double elapsedAt(double timestamp) const noexcept {
        if (!hasTimerStart_) {
            return std::max(0.0, timestamp - static_cast<double>(activityStartTimestamp_));
        }
        const auto upper = std::upper_bound(checkpoints_.begin(), checkpoints_.end(), timestamp,
            [](double value, const TimerCheckpoint &checkpoint) {
                return value < static_cast<double>(checkpoint.timestamp);
            });
        if (upper == checkpoints_.begin()) {
            return 0.0;
        }
        const TimerCheckpoint &checkpoint = *(upper - 1);
        if (!checkpoint.runningSince) {
            return checkpoint.activeElapsedSeconds;
        }
        return checkpoint.activeElapsedSeconds
            + std::max(0.0, timestamp - static_cast<double>(*checkpoint.runningSince));
    }

    std::uint32_t activityStartTimestamp() const noexcept { return activityStartTimestamp_; }
    // A summary can extend past a pause even when no records followed the
    // restart. Only completed pauses crossed by the active interval count.
    double extendedTimestamp(const Sample &last, double elapsed) const noexcept {
        const double extrapolated = *last.timestampUnixSeconds + (elapsed - last.elapsedSeconds);
        const auto next = std::lower_bound(pauses_.begin(), pauses_.end(), elapsed,
            [](const TimerPause &pause, double target) { return pause.activeElapsedSeconds < target; });
        if (next == pauses_.begin() || elapsed <= last.elapsedSeconds) return extrapolated;
        const auto &pause = *(next - 1);
        if (pause.activeElapsedSeconds < last.elapsedSeconds) return extrapolated;
        return std::max(extrapolated, pause.endUnixSeconds + (elapsed - pause.activeElapsedSeconds));
    }

    bool hasOpenPauseAt(std::uint32_t timestamp) const noexcept {
        return finalStop_ && *finalStop_ < timestamp;
    }

    std::vector<TimerPause> pausesThrough(std::uint32_t lastTimestamp,
            std::optional<double> lastRecordedUnixSeconds) const {
        auto pauses = pauses_;
        if (hasOpenPauseAt(lastTimestamp)) {
            const double stop = kFITUnixEpochOffsetSeconds + *finalStop_;
            // An unmatched stop has no observed restart. A real record can
            // extend the frozen wall interval, but a later event cannot.
            pauses.push_back({checkpoints_.back().activeElapsedSeconds, stop,
                std::max(stop, lastRecordedUnixSeconds.value_or(stop)), true});
        }
        return pauses;
    }

private:
    std::uint32_t activityStartTimestamp_ = 0;
    bool hasTimerStart_ = false;
    std::optional<std::uint32_t> finalStop_;
    std::vector<TimerCheckpoint> checkpoints_;
    std::vector<TimerPause> pauses_;
};

bool finite(double value) noexcept {
    return std::isfinite(value);
}

std::optional<double> finiteValue(std::optional<double> value) noexcept {
    return value && finite(*value) ? value : std::nullopt;
}

std::optional<double> unixTimestamp(std::uint32_t fitTimestamp) noexcept {
    const double timestamp = kFITUnixEpochOffsetSeconds
        + static_cast<double>(fitTimestamp);
    return finite(timestamp) ? std::optional<double>(timestamp) : std::nullopt;
}

bool validPosition(const Sample &sample) noexcept {
    return sample.latitude && finite(*sample.latitude)
        && *sample.latitude >= -90.0 && *sample.latitude <= 90.0
        && sample.longitude && finite(*sample.longitude)
        && *sample.longitude >= -180.0 && *sample.longitude <= 180.0;
}

void initializeError(RTOCoreErrorV1 *error) noexcept {
    if (!error) {
        return;
    }
    std::memset(error, 0, sizeof(*error));
    error->abi_version = RTO_CORE_ABI_VERSION;
    error->struct_size = sizeof(*error);
}

void writeError(
    RTOCoreErrorV1 *error,
    RTOCoreErrorCodeV1 code,
    const char *message
) noexcept {
    if (!error) {
        return;
    }
    initializeError(error);
    error->code = code;
    std::snprintf(error->message, sizeof(error->message), "%s", message);
}

void mapFITError(const FITError &error, RTOCoreErrorV1 *outError) noexcept {
    switch (error.kind()) {
    case FITErrorKind::headerCRCMismatch:
    case FITErrorKind::fileCRCMismatch:
        writeError(outError, RTO_CORE_ERROR_CRC_MISMATCH,
            "FIT checksum validation failed.");
        break;
    case FITErrorKind::noRecordMessages:
        writeError(outError, RTO_CORE_ERROR_NO_USABLE_RECORDS,
            "FIT contains no usable telemetry records.");
        break;
    default:
        writeError(outError, RTO_CORE_ERROR_INVALID_FIT,
            "FIT validation failed.");
        break;
    }
}

bool isPermissionError(const std::error_code &error) noexcept {
    return error == std::errc::permission_denied
        || error == std::errc::operation_not_permitted;
}

bool readFITFile(
    const char *utf8Path,
    std::vector<std::uint8_t> &bytes,
    RTOCoreErrorV1 *outError
) {
    if (!utf8Path || utf8Path[0] == '\0') {
        writeError(outError, RTO_CORE_ERROR_INVALID_ARGUMENT, "FIT path is required.");
        return false;
    }

    std::error_code error;
    const std::filesystem::path path = std::filesystem::u8path(utf8Path);
    const std::filesystem::file_status status = std::filesystem::status(path, error);
    if (error) {
        writeError(outError,
            isPermissionError(error) ? RTO_CORE_ERROR_PERMISSION_DENIED
                                     : RTO_CORE_ERROR_FILE_MISSING,
            isPermissionError(error) ? "FIT file cannot be read."
                                     : "FIT file is unavailable.");
        return false;
    }
    if (!std::filesystem::exists(status)) {
        writeError(outError, RTO_CORE_ERROR_FILE_MISSING, "FIT file is unavailable.");
        return false;
    }
    // Match the Swift entry point's isRegularFile guard before querying the
    // size or opening the path.  In particular, this prevents a FIFO from
    // being opened for reading and blocking the host thread.
    if (!std::filesystem::is_regular_file(status)) {
        writeError(outError, RTO_CORE_ERROR_INVALID_FIT, "FIT input must be a regular file.");
        return false;
    }

    const std::uintmax_t size = std::filesystem::file_size(path, error);
    if (error) {
        writeError(outError,
            isPermissionError(error) ? RTO_CORE_ERROR_PERMISSION_DENIED
                                     : RTO_CORE_ERROR_INVALID_FIT,
            "FIT file cannot be read.");
        return false;
    }
    if (size > kMaximumFITFileBytes) {
        writeError(outError, RTO_CORE_ERROR_INVALID_FIT, "FIT file exceeds the size limit.");
        return false;
    }

    std::ifstream stream(path, std::ios::binary);
    if (!stream) {
        writeError(outError, RTO_CORE_ERROR_PERMISSION_DENIED, "FIT file cannot be read.");
        return false;
    }
    bytes.resize(static_cast<std::size_t>(size));
    if (!bytes.empty()) {
        stream.read(reinterpret_cast<char *>(bytes.data()),
            static_cast<std::streamsize>(bytes.size()));
    }
    if (!stream && !stream.eof()) {
        writeError(outError, RTO_CORE_ERROR_INTERNAL, "FIT file could not be loaded.");
        return false;
    }
    if (static_cast<std::size_t>(stream.gcount()) != bytes.size()) {
        writeError(outError, RTO_CORE_ERROR_INVALID_FIT, "FIT file could not be read.");
        return false;
    }
    return true;
}

Sample makeSample(const FITRawRecord &record, const TimerTimeline *timeline,
                  double fallbackElapsedSeconds, bool cadenceIsRPM) {
    Sample sample;
    if (record.timestamp && timeline) {
        sample.elapsedSeconds = timeline->elapsedAt(*record.timestamp);
        sample.timestampUnixSeconds = unixTimestamp(*record.timestamp);
    } else {
        // Swift keeps timestamp-free records in source order and uses their
        // record index as elapsed time. Do not synthesize a wall timestamp.
        sample.elapsedSeconds = fallbackElapsedSeconds;
    }
    sample.latitude = finiteValue(record.latitude);
    sample.longitude = finiteValue(record.longitude);
    sample.altitudeMeters = finiteValue(record.altitudeMeters);
    sample.heartRate = record.heartRate;
    // Cycling stays in RPM; unknown/legacy files retain the running SPM contract.
    sample.cadenceIsRPM = cadenceIsRPM;
    if (record.cadence) {
        sample.cadence = static_cast<int>(std::round(
            (static_cast<double>(*record.cadence) + record.fractionalCadence.value_or(0.0)) * (cadenceIsRPM ? 1.0 : 2.0)));
    }
    sample.distanceMeters = finiteValue(record.distanceMeters);
    sample.speedMetersPerSecond = finiteValue(record.speedMetersPerSecond);
    sample.powerWatts = record.powerWatts;
    sample.strydPowerWatts = record.strydPowerWatts;
    sample.verticalOscillationCentimeters = finiteValue(record.verticalOscillationCentimeters);
    sample.groundContactTimeMilliseconds = finiteValue(record.groundContactTimeMilliseconds);
    sample.groundContactTimePercent = finiteValue(record.groundContactTimePercent);
    sample.groundContactTimeBalancePercent = finiteValue(record.groundContactTimeBalancePercent);
    sample.verticalRatioPercent = finiteValue(record.verticalRatioPercent);
    sample.respirationRateBreathsPerMinute = finiteValue(record.respirationRateBreathsPerMinute);
    sample.stepSpeedLossPercent = finiteValue(record.stepSpeedLossPercent);
    sample.formPowerWatts = record.formPowerWatts;
    sample.airPowerWatts = record.airPowerWatts;
    sample.legSpringStiffnessKilonewtonsPerMeter = finiteValue(
        record.legSpringStiffnessKilonewtonsPerMeter);
    sample.stepLengthMeters = finiteValue(record.stepLengthMeters);
    sample.temperatureCelsius = record.temperatureCelsius;
    sample.strydTemperatureCelsius = record.strydTemperatureCelsius;
    sample.strydHumidityPercent = record.strydHumidityPercent;
    return sample;
}

void addAvailableFields(const Sample &sample, std::uint64_t &fields) noexcept {
    if (sample.speedMetersPerSecond) { fields |= RTO_VALID_SPEED_MPS; }
    if (sample.distanceMeters) { fields |= RTO_VALID_DISTANCE_M; }
    if (validPosition(sample)) {
        fields |= RTO_VALID_LATITUDE | RTO_VALID_LONGITUDE;
    }
    if (sample.heartRate) { fields |= RTO_VALID_HEART_RATE_BPM; }
    if (sample.cadence) { fields |= sample.cadenceIsRPM ? RTO_VALID_CADENCE_RPM : RTO_VALID_CADENCE_SPM; }
    if (sample.powerWatts) { fields |= RTO_VALID_POWER_WATTS; }
    if (sample.strydPowerWatts) { fields |= RTO_VALID_STRYD_POWER_WATTS; }
    if (sample.altitudeMeters) { fields |= RTO_VALID_ALTITUDE_M; }
    if (sample.totalAscentMeters) { fields |= RTO_VALID_TOTAL_ASCENT_M; }
    if (sample.timestampUnixSeconds) { fields |= RTO_VALID_TIMESTAMP_UNIX_SECONDS; }
    if (sample.totalCalories) { fields |= RTO_VALID_TOTAL_CALORIES; }
    if (sample.temperatureCelsius) { fields |= RTO_VALID_TEMPERATURE_CELSIUS; }
    if (sample.strydTemperatureCelsius) { fields |= RTO_VALID_STRYD_TEMPERATURE_CELSIUS; }
    if (sample.strydHumidityPercent) { fields |= RTO_VALID_STRYD_HUMIDITY_PERCENT; }
    if (sample.verticalOscillationCentimeters) { fields |= RTO_VALID_VERTICAL_OSCILLATION_CM; }
    if (sample.groundContactTimeMilliseconds) { fields |= RTO_VALID_GROUND_CONTACT_TIME_MS; }
    if (sample.groundContactTimePercent) { fields |= RTO_VALID_GROUND_CONTACT_TIME_PERCENT; }
    if (sample.groundContactTimeBalancePercent) { fields |= RTO_VALID_GROUND_CONTACT_TIME_BALANCE_PERCENT; }
    if (sample.verticalRatioPercent) { fields |= RTO_VALID_VERTICAL_RATIO_PERCENT; }
    if (sample.respirationRateBreathsPerMinute) { fields |= RTO_VALID_RESPIRATION_RATE_BREATHS_PER_MINUTE; }
    if (sample.stepSpeedLossPercent) { fields |= RTO_VALID_STEP_SPEED_LOSS_PERCENT; }
    if (sample.formPowerWatts) { fields |= RTO_VALID_FORM_POWER_WATTS; }
    if (sample.airPowerWatts) { fields |= RTO_VALID_AIR_POWER_WATTS; }
    if (sample.legSpringStiffnessKilonewtonsPerMeter) { fields |= RTO_VALID_LEG_SPRING_STIFFNESS_KN_PER_M; }
    if (sample.stepLengthMeters) { fields |= RTO_VALID_STEP_LENGTH_M; }
}

std::uint32_t activityStartTimestamp(const FITParseResult &result,
                                     std::uint32_t firstRecordTimestamp) {
    std::optional<std::uint32_t> activityStart;
    for (const auto &event : result.events) {
        if (event.isTimerStart() && event.timestamp && *event.timestamp <= firstRecordTimestamp) {
            activityStart = activityStart ? std::min(*activityStart, *event.timestamp) : event.timestamp;
        }
    }
    for (const auto &session : result.sessions) {
        if (session.startTime && *session.startTime <= firstRecordTimestamp) {
            activityStart = activityStart ? std::min(*activityStart, *session.startTime) : session.startTime;
        }
    }
    return activityStart.value_or(firstRecordTimestamp);
}

std::optional<double> sessionEndElapsed(const FITRawSession &session,
                                        const TimerTimeline &timeline) noexcept {
    if (session.startTime && session.totalTimerTimeSeconds
        && finite(*session.totalTimerTimeSeconds) && *session.totalTimerTimeSeconds >= 0.0) {
        return timeline.elapsedAt(*session.startTime) + *session.totalTimerTimeSeconds;
    }
    if (session.startTime && session.totalElapsedTimeSeconds
        && finite(*session.totalElapsedTimeSeconds) && *session.totalElapsedTimeSeconds >= 0.0) {
        return timeline.elapsedAt(static_cast<double>(*session.startTime) + *session.totalElapsedTimeSeconds);
    }
    if (session.timestamp && *session.timestamp > timeline.activityStartTimestamp()) {
        return timeline.elapsedAt(*session.timestamp);
    }
    return std::nullopt;
}

struct SessionWindow {
    const FITRawSession *summary;
    double startElapsed;
    double endElapsed;
};

std::vector<SessionWindow> nonOverlappingSessions(const std::vector<FITRawSession> &sessions,
                                                   const TimerTimeline &timeline) {
    std::vector<SessionWindow> windows;
    windows.reserve(sessions.size());
    for (const FITRawSession &session : sessions) {
        if (!session.startTime) return {};
        const double start = timeline.elapsedAt(*session.startTime);
        const auto end = sessionEndElapsed(session, timeline);
        if (!end || !finite(*end) || *end <= start) return {};
        windows.push_back({&session, start, *end});
    }
    std::stable_sort(windows.begin(), windows.end(), [](const auto &a, const auto &b) {
        return a.startElapsed < b.startElapsed;
    });
    // Duplicate or overlapping summaries may each describe the whole activity.
    const auto overlap = std::adjacent_find(windows.begin(), windows.end(), [](const auto &a, const auto &b) {
        return a.startElapsed == b.startElapsed || a.endElapsed > b.startElapsed + 0.001;
    });
    if (overlap != windows.end()) return {};
    return windows;
}

std::optional<double> multiSessionDistance(const std::vector<SessionWindow> &windows) {
    if (windows.size() < 2) return std::nullopt;
    double meters = 0.0;
    for (const auto &window : windows) {
        const auto distance = window.summary->totalDistanceMeters;
        if (!distance || !finite(*distance) || *distance < 0.0) return std::nullopt;
        meters += *distance;
    }
    return finite(meters) ? std::optional<double>(meters) : std::nullopt;
}

// Some multisport files restart the distance counter at each transition.
// Rebase only a confirmed drop at a disjoint session boundary, before the
// monotone distance filter can flatten the beginning of the next leg.
void rebaseSessionDistances(std::vector<Sample> &samples, const std::vector<SessionWindow> &windows) {
    double base = 0.0;
    double offset = 0.0;
    auto cursor = samples.begin();
    std::optional<double> previous;
    for (const auto &window : windows) {
        const double length = *window.summary->totalDistanceMeters;
        const auto end = &window == &windows.back() ? samples.end()
            : std::lower_bound(cursor, samples.end(), window.endElapsed,
                [](const Sample &sample, double elapsed) { return sample.elapsedSeconds < elapsed; });
        bool lookingForReset = base > 0.0;
        for (; cursor != end; ++cursor) {
            auto &meters = cursor->distanceMeters;
            if (!meters) continue;
            const double sinceStart = cursor->elapsedSeconds - window.startElapsed;
            // At a shared timestamp devices may write either leg's endpoint.
            if (lookingForReset && sinceStart >= 0.0
                && !(sinceStart == 0.0 && *meters + offset >= base - 0.01)) {
                lookingForReset = false;
                if (previous && sinceStart <= kMaximumInterpolationGap
                    && *meters <= (*previous - offset) * 0.5
                    && *meters <= length && *meters < base - offset) {
                    // An isolated low reading in an otherwise cumulative file
                    // must not add an entire leg to the remaining records.
                    const auto peak = std::find_if(cursor, end, [length](const Sample &sample) {
                        return sample.distanceMeters && *sample.distanceMeters > length + 0.01;
                    });
                    if (peak == end) offset = base;
                }
            }
            *meters += offset;
            previous = std::max(previous.value_or(0.0), *meters);
        }
        base += length;
    }
}

std::optional<double> lapEndElapsed(const FITRawLap &lap,
                                    const TimerTimeline &timeline) noexcept {
    if (lap.startTime) {
        if (lap.totalTimerTimeSeconds) {
            return timeline.elapsedAt(*lap.startTime) + *lap.totalTimerTimeSeconds;
        }
        if (lap.totalElapsedTimeSeconds) {
            // Preserve the existing invalid-negative calorie ordering contract.
            if (*lap.totalElapsedTimeSeconds < 0.0)
                return timeline.elapsedAt(*lap.startTime) + *lap.totalElapsedTimeSeconds;
            return timeline.elapsedAt(static_cast<double>(*lap.startTime) + *lap.totalElapsedTimeSeconds);
        }
    }
    if (lap.timestamp && *lap.timestamp >= timeline.activityStartTimestamp()) {
        return timeline.elapsedAt(*lap.timestamp);
    }
    return std::nullopt;
}

void recoverMissingTimerPrefix(FITParseResult &result, const std::vector<FITRawRecord> &records) {
    if (result.sessions.size() != 1 || records.size() < 2) return;
    const auto firstEvent = std::min_element(result.events.begin(), result.events.end(), [](const auto &lhs, const auto &rhs) {
        const bool leftValid = lhs.timestamp && (lhs.isTimerStart() || lhs.isTimerStop());
        const bool rightValid = rhs.timestamp && (rhs.isTimerStart() || rhs.isTimerStop());
        if (leftValid != rightValid) return leftValid;
        return lhs.timestamp.value_or(UINT32_MAX) < rhs.timestamp.value_or(UINT32_MAX);
    });
    if (firstEvent == result.events.end() || !firstEvent->timestamp || !firstEvent->isTimerStart()
        || *firstEvent->timestamp <= *records.front().timestamp
        || *firstEvent->timestamp > *records.back().timestamp) return;
    auto &session = result.sessions.front();
    const double recordSpan = static_cast<double>(*records.back().timestamp - *records.front().timestamp);
    if (!session.totalElapsedTimeSeconds || !finite(*session.totalElapsedTimeSeconds)
        || *session.totalElapsedTimeSeconds > kMaximumTimelineDurationSeconds
        || std::abs(*session.totalElapsedTimeSeconds - recordSpan) > 2.0
        || !session.totalTimerTimeSeconds || !finite(*session.totalTimerTimeSeconds)
        || *session.totalTimerTimeSeconds <= 0.0
        || *session.totalTimerTimeSeconds > *session.totalElapsedTimeSeconds) return;
    const auto start = activityStartTimestamp(result, *records.front().timestamp);
    const auto firstTimer = *firstEvent->timestamp;
    const TimerTimeline original(start, result.events);
    const double missingActive = *session.totalTimerTimeSeconds - original.elapsedAt(*records.back().timestamp);
    if (missingActive <= 1.0) return;
    const double prefixSpan = static_cast<double>(firstTimer - start);
    std::vector<std::pair<std::uint32_t, std::uint32_t>> pauses;
    if (std::abs(prefixSpan - missingActive) > 2.0) {
        std::vector<std::uint32_t> intervals;
        for (std::size_t index = 1; index < records.size(); ++index) {
            if (*records[index].timestamp > firstTimer) break;
            const auto interval = *records[index].timestamp - *records[index - 1].timestamp;
            if (interval > 0 && interval <= 30) intervals.push_back(interval);
        }
        if (intervals.empty()) return;
        std::sort(intervals.begin(), intervals.end());
        const auto typicalInterval = intervals[intervals.size() / 2];
        double excluded = 0.0;
        for (std::size_t index = 1; index < records.size(); ++index) {
            if (*records[index].timestamp > firstTimer) break;
            const auto interval = *records[index].timestamp - *records[index - 1].timestamp;
            if (interval <= 30) continue;
            const auto pauseStart = *records[index - 1].timestamp + typicalInterval;
            const auto pauseEnd = *records[index].timestamp;
            pauses.emplace_back(pauseStart, pauseEnd);
            excluded += static_cast<double>(pauseEnd - pauseStart);
        }
        if (pauses.empty() || std::abs(prefixSpan - excluded - missingActive) > 2.0) return;
    }
    result.events.push_back({start, 0, 0});
    for (const auto &[pauseStart, pauseEnd] : pauses) {
        result.events.push_back({pauseStart, 0, 1});
        result.events.push_back({pauseEnd, 0, 0});
    }
    const auto originalSessionStart = session.startTime;
    session.startTime = start;
    for (auto &lap : result.laps) {
        if (lap.startTime == originalSessionStart && lap.totalElapsedTimeSeconds
            && finite(*lap.totalElapsedTimeSeconds)
            && std::abs(*lap.totalElapsedTimeSeconds - recordSpan) <= 2.0) lap.startTime = start;
    }
}

struct TimedLapCalories {
    std::optional<double> startElapsed;
    double endElapsed;
    std::optional<int> calories;
};

void appendCaloriePoint(std::vector<CaloriePoint> &points, CaloriePoint point) {
    if (!points.empty() && std::abs(points.back().elapsedSeconds - point.elapsedSeconds) < 0.000001) {
        points.back() = point;
    } else {
        points.push_back(point);
    }
}

void supplementLapCalories(std::vector<CaloriePoint> &points,
                           const std::vector<TimedLapCalories> &laps,
                           const std::vector<SessionWindow> &windows) {
    if (windows.empty() || laps.empty() || !std::is_sorted(laps.begin(), laps.end(), [](const auto &a, const auto &b) {
        return a.endElapsed < b.endElapsed;
    }) || laps.front().endElapsed < 0.0) return;

    std::vector<CaloriePoint> merged{{0.0, 0.0}};
    merged.reserve(points.size());
    double cumulative = 0.0;
    bool reconciled = false;
    const auto appendReported = [&](const TimedLapCalories &value) {
        if (!value.calories) return;
        cumulative += *value.calories;
        appendCaloriePoint(merged, {value.endElapsed, cumulative});
    };
    auto lap = laps.begin();
    for (const auto &window : windows) {
        for (; lap != laps.end() && lap->endElapsed <= window.startElapsed; ++lap) appendReported(*lap);
        const auto begin = lap;
        while (lap != laps.end() && lap->endElapsed <= window.endElapsed) ++lap;

        bool missing = begin == lap;
        bool validIntervals = window.startElapsed >= merged.back().elapsedSeconds;
        bool hasReportedLap = false;
        bool hasMissingLapDuration = false;
        bool roundedOverlap = false;
        double previousStart = window.startElapsed;
        double previousEnd = window.startElapsed;
        double reported = 0.0;
        double missingDuration = 0.0;
        for (auto current = begin; current != lap; ++current) {
            const double start = current->startElapsed.value_or(previousEnd);
            // FIT lap starts have whole-second precision, but the previous
            // timer can end a fraction of a second later. Both passes already
            // clip the next interval to previousEnd, so they count it once.
            if (start < previousEnd - 0.001) {
                if (previousEnd - start >= 1.0 || start <= previousStart || current->endElapsed <= previousEnd) {
                    validIntervals = false;
                    break;
                }
                roundedOverlap = true;
            }
            if (current->endElapsed < std::max(start, previousEnd)) {
                validIntervals = false;
                break;
            }
            const double gap = start - previousEnd;
            if (gap > 0.001) {
                missing = true;
                missingDuration += gap;
            }
            const double duration = current->endElapsed - std::max(start, previousEnd);
            if (current->calories) {
                if (duration == 0.0 && *current->calories > 0) validIntervals = false;
                hasReportedLap = true;
                reported += *current->calories;
            } else {
                missing = true;
                if (duration > 0.0) hasMissingLapDuration = true;
                missingDuration += duration;
            }
            previousStart = start;
            previousEnd = current->endElapsed;
        }
        // A missing lap message leaves an uncovered interval, just as a lap
        // without its calorie field does. Preserve reported lap increments.
        const double tailGap = window.endElapsed - previousEnd;
        if (tailGap > 0.001) {
            missing = true;
            missingDuration += tailGap;
        }
        const auto sessionCalories = window.summary->totalCalories;
        const bool usableTotal = sessionCalories && *sessionCalories >= reported;
        // Relax validation only to fill an actual missing lap from a positive
        // remainder. Leave fully reported curves and conflicting totals alone.
        if (roundedOverlap && (!hasReportedLap || !hasMissingLapDuration ||
                               !sessionCalories || *sessionCalories <= reported)) {
            validIntervals = false;
        }
        if (!validIntervals || !missing || (!usableTotal && points.size() <= 1)) {
            for (auto current = begin; current != lap; ++current) appendReported(*current);
            continue;
        }

        reconciled = true;
        if (begin == lap || (!hasReportedLap && missingDuration == 0.0)) {
            appendCaloriePoint(merged, {window.startElapsed, cumulative});
            if (usableTotal) cumulative += *sessionCalories;
        } else {
            // Preserve each measured lap's increment. Assign the remainder
            // only to missing laps with a positive duration.
            const double remainder = usableTotal ? *sessionCalories - reported : 0.0;
            previousEnd = window.startElapsed;
            appendCaloriePoint(merged, {previousEnd, cumulative});
            for (auto current = begin; current != lap; ++current) {
                const double start = std::max(current->startElapsed.value_or(previousEnd), previousEnd);
                if (start - previousEnd > 0.001) {
                    cumulative += remainder * ((start - previousEnd) / missingDuration);
                }
                appendCaloriePoint(merged, {start, cumulative});
                if (current->calories) {
                    cumulative += *current->calories;
                } else if (missingDuration > 0.0) {
                    cumulative += remainder * (current->endElapsed - start) / missingDuration;
                }
                appendCaloriePoint(merged, {current->endElapsed, cumulative});
                previousEnd = current->endElapsed;
            }
            if (tailGap > 0.001) cumulative += remainder * (tailGap / missingDuration);
        }
        appendCaloriePoint(merged, {window.endElapsed, cumulative});
        // The last lap timer can end slightly after the session timer. If
        // the session already filled that tail, appending the same lap below
        // would count it twice. Keep every point through the session end.
        const bool filledTail = tailGap > 0.001 && sessionCalories && *sessionCalories > reported;
        if (filledTail && &window == &windows.back() && lap != laps.end() && std::next(lap) == laps.end()
            && lap->calories.value_or(0) > 0 && lap->startElapsed
            && *lap->startElapsed >= window.startElapsed && *lap->startElapsed < window.endElapsed) {
            ++lap;
        }
    }
    if (!reconciled) return;
    for (; lap != laps.end(); ++lap) appendReported(*lap);
    points = std::move(merged);
}

bool isCorosStrengthSession(const FITParseResult &result, const TimerTimeline &timeline,
                            std::size_t lapCount) noexcept {
    // Count even discarded lap messages. An incomplete lap may be a rest interval.
    if (!result.hasCorosFileID || result.fileIDCount != 1 || result.fileType != kFITFileActivity
        || result.sessions.size() != 1 || result.lapMessageCount != lapCount || result.laps.size() != lapCount) return false;
    const auto &session = result.sessions.front();
    if (session.sport != kFITSportTraining || session.subSport != kFITSubSportStrengthTraining
        || session.totalDistanceMeters || session.totalCalories.value_or(0) <= 0
        || session.totalTimerTimeSeconds.value_or(0) <= 0
        || session.totalElapsedTimeSeconds.value_or(0) < *session.totalTimerTimeSeconds
        || session.startTime != timeline.activityStartTimestamp() || !session.timestamp
        || *session.timestamp <= *session.startTime || result.records.empty()
        || result.records.front().timestamp != session.startTime
        || result.records.back().timestamp != session.timestamp) return false;

    return std::all_of(result.laps.begin(), result.laps.end(), [&](const FITRawLap &lap) {
        return lap.sport == session.sport && lap.subSport == session.subSport && !lap.totalDistanceMeters;
    });
}

bool hasDuplicateCorosStrengthLap(const FITParseResult &result,
                                 const TimerTimeline &timeline) noexcept {
    if (!isCorosStrengthSession(result, timeline, 2)) return false;
    const auto &session = result.sessions.front();
    return std::all_of(result.laps.begin(), result.laps.end(), [&](const FITRawLap &lap) {
        return lap.startTime == session.startTime && lap.timestamp == session.timestamp
            && lap.totalTimerTimeSeconds == session.totalTimerTimeSeconds
            && lap.totalElapsedTimeSeconds == session.totalElapsedTimeSeconds
            && lap.totalCalories == session.totalCalories;
    });
}

struct CorosStrengthGroups {
    std::size_t detailCount;
    std::size_t stride;
};

std::optional<CorosStrengthGroups> corosStrengthGroups(const FITParseResult &result,
                                                       const TimerTimeline &timeline) noexcept {
    const auto &laps = result.laps;
    if ((laps.size() != 6 && laps.size() != 8 && laps.size() != 10)
        || !isCorosStrengthSession(result, timeline, laps.size())
        || result.hasSetMessages || result.hasRecordCalories) return std::nullopt;
    const auto &session = result.sessions.front();
    if (result.events.size() != 2 || !result.events.front().isTimerStart() || !result.events.back().isTimerStop()
        || result.events.front().timestamp != session.startTime || result.events.back().timestamp != session.timestamp
        || laps[0].startTime != session.startTime
        || std::any_of(result.records.begin(), result.records.end(),
                       [](const FITRawRecord &record) { return record.distanceMeters.has_value(); })) return std::nullopt;

    // Absolute timestamps are whole seconds. Independently verify the FIT
    // millisecond timers below, without accepting a one-tick discrepancy.
    const auto continuous = [](const auto &interval) {
        return interval.startTime && interval.timestamp && *interval.startTime < *interval.timestamp
            && interval.totalTimerTimeSeconds.value_or(0) > 0
            && interval.totalTimerTimeSeconds == interval.totalElapsedTimeSeconds
            && std::abs(*interval.totalTimerTimeSeconds - (*interval.timestamp - *interval.startTime)) < 1.0;
    };
    if (!continuous(session) || !std::all_of(laps.begin(), laps.end(), continuous)) return std::nullopt;

    // Some files end with separate work and rest totals. Require the original
    // pairs to cover the whole session and reconcile each timer independently.
    const auto detailCount = laps.size() - 2;
    const auto &workTotal = laps[detailCount];
    const auto &restTotal = laps.back();
    if ((laps.size() == 6 || laps.size() == 8) && result.events.back().eventType == 4
        && workTotal.timestamp == session.timestamp && restTotal.timestamp == session.timestamp
        && workTotal.startTime > session.startTime && restTotal.startTime > session.startTime
        && workTotal.totalCalories == session.totalCalories && !restTotal.totalCalories) {
        double workSeconds = 0.0, restSeconds = 0.0;
        int calories = 0;
        for (std::size_t i = 0; i < detailCount; i += 2) {
            const auto &work = laps[i];
            const auto &rest = laps[i + 1];
            const auto nextStart = i + 2 < detailCount ? laps[i + 2].startTime : session.timestamp;
            if (work.timestamp != rest.startTime || rest.timestamp != nextStart
                || work.totalCalories.value_or(0) <= 0 || rest.totalCalories) return std::nullopt;
            workSeconds += *work.totalTimerTimeSeconds;
            restSeconds += *rest.totalTimerTimeSeconds;
            calories += *work.totalCalories;
        }
        if (calories != session.totalCalories
            || std::abs(workSeconds - *workTotal.totalTimerTimeSeconds) >= 0.000001
            || std::abs(restSeconds - *restTotal.totalTimerTimeSeconds) >= 0.000001
            || std::abs(workSeconds + restSeconds - *session.totalTimerTimeSeconds) >= 0.000001) return std::nullopt;
        return CorosStrengthGroups{detailCount, 2};
    }

    // In FIT file order each work/rest pair is followed by the same work
    // shifted to end with the rest, then an exact repeat of that rest.
    double seconds = 0.0;
    int calories = 0;
    const bool endsWithWork = laps.size() == 6 || laps.size() == 10;
    const auto pairedCount = endsWithWork ? laps.size() - 2 : laps.size();
    for (std::size_t i = 0; i < pairedCount; i += 4) {
        const auto &work = laps[i];
        const auto &rest = laps[i + 1];
        const auto &shifted = laps[i + 2];
        const auto &repeatedRest = laps[i + 3];
        const auto nextStart = i + 4 < laps.size() ? laps[i + 4].startTime : session.timestamp;
        if (work.timestamp != rest.startTime || rest.timestamp != nextStart || shifted.timestamp != rest.timestamp
            || !(work.startTime < shifted.startTime && shifted.startTime < work.timestamp)
            || work.totalTimerTimeSeconds != shifted.totalTimerTimeSeconds
            || work.totalCalories.value_or(0) <= 0 || work.totalCalories != shifted.totalCalories
            || rest.totalCalories || repeatedRest.totalCalories
            || rest.startTime != repeatedRest.startTime || rest.timestamp != repeatedRest.timestamp
            || rest.totalTimerTimeSeconds != repeatedRest.totalTimerTimeSeconds) return std::nullopt;
        seconds += *work.totalTimerTimeSeconds + *rest.totalTimerTimeSeconds;
        calories += *work.totalCalories;
    }
    if (endsWithWork) {
        // A stop_all immediately after the last set leaves two identical
        // work laps ending at the session boundary, with no trailing rest.
        const auto &last = laps[pairedCount];
        const auto &copy = laps.back();
        if (result.events.back().eventType != 4 || last.timestamp != session.timestamp
            || last.startTime != copy.startTime || last.timestamp != copy.timestamp
            || last.totalTimerTimeSeconds != copy.totalTimerTimeSeconds
            || last.totalCalories.value_or(0) <= 0 || last.totalCalories != copy.totalCalories) return std::nullopt;
        seconds += *last.totalTimerTimeSeconds;
        calories += *last.totalCalories;
    }
    if (calories != session.totalCalories || std::abs(seconds - *session.totalTimerTimeSeconds) >= 0.000001)
        return std::nullopt;
    return CorosStrengthGroups{laps.size(), 4};
}

std::vector<CaloriePoint> makeCaloriePoints(const FITParseResult &result,
                                           const TimerTimeline &timeline,
                                           const std::vector<SessionWindow> &windows,
                                           double recordEnd) {
    if (const auto groups = corosStrengthGroups(result, timeline)) {
        // Each verified block starts with the original work lap. Anchor
        // both sides of a rest only when the block actually contains one.
        const auto &laps = result.laps;
        std::vector<CaloriePoint> points{{0.0, 0.0}};
        double total = 0.0;
        for (std::size_t i = 0; i < groups->detailCount; i += groups->stride) {
            total += *laps[i].totalCalories;
            points.push_back({timeline.elapsedAt(*laps[i].timestamp), total});
            if (!laps[i + 1].totalCalories) points.push_back({timeline.elapsedAt(*laps[i + 1].timestamp), total});
        }
        return points;
    }
    std::vector<CaloriePoint> points{{0.0, 0.0}};
    std::vector<std::pair<std::size_t, const FITRawLap *>> sortedLaps;
    // Only the calorie curve sees a single lap. Keep the raw laps for all other anchors.
    const auto count = hasDuplicateCorosStrengthLap(result, timeline) ? 1 : result.laps.size();
    sortedLaps.reserve(count);
    for (std::size_t index = 0; index < count; ++index) {
        sortedLaps.emplace_back(index, &result.laps[index]);
    }
    std::stable_sort(sortedLaps.begin(), sortedLaps.end(), [](const auto &lhs, const auto &rhs) {
        return lhs.second->timestamp.value_or(0) < rhs.second->timestamp.value_or(0);
    });

    double cumulativeCalories = 0.0;
    std::vector<TimedLapCalories> timedLaps;
    timedLaps.reserve(sortedLaps.size());
    for (const auto &[sourceIndex, lap] : sortedLaps) {
        static_cast<void>(sourceIndex);
        const std::optional<double> elapsed = lapEndElapsed(*lap, timeline);
        if (!elapsed || !finite(*elapsed)) continue;
        const auto calories = lap->totalCalories && *lap->totalCalories >= 0 ? lap->totalCalories : std::nullopt;
        const auto start = lap->startTime ? std::optional<double>(timeline.elapsedAt(*lap->startTime)) : std::nullopt;
        timedLaps.push_back({start, *elapsed, calories});
        if (!calories) continue;
        // Keep the Swift order deliberately: an anomalous negative elapsed
        // still contributes to the cumulative lap total before its point is
        // discarded, so later valid lap points remain byte-for-byte aligned.
        cumulativeCalories += *calories;
        if (*elapsed < 0.0) {
            continue;
        }
        appendCaloriePoint(points, {*elapsed, cumulativeCalories});
    }
    if (windows.empty() && result.sessions.size() == 1) {
        const auto &session = result.sessions.front();
        const double end = sessionEndElapsed(session, timeline).value_or(recordEnd);
        if (finite(end) && end > 0.0) supplementLapCalories(points, timedLaps, {{&session, 0.0, end}});
    } else {
        supplementLapCalories(points, timedLaps, windows);
    }
    if (points.size() > 1) {
        return points;
    }

    points = {{0.0, 0.0}};
    cumulativeCalories = 0.0;
    std::vector<SessionWindow> sessionPoints;
    for (const FITRawSession &session : result.sessions) {
        if (!session.totalCalories || *session.totalCalories < 0) continue;
        const double endElapsed = sessionEndElapsed(session, timeline).value_or(recordEnd);
        if (!finite(endElapsed) || endElapsed <= 0.0) continue;
        const double start = session.startTime ? timeline.elapsedAt(*session.startTime) : endElapsed;
        sessionPoints.push_back({&session, start, endElapsed});
    }
    std::stable_sort(sessionPoints.begin(), sessionPoints.end(), [](const auto &a, const auto &b) {
        if (a.startElapsed != b.startElapsed) return a.startElapsed < b.startElapsed;
        return a.endElapsed > b.endElapsed;
    });
    for (const auto &point : sessionPoints) {
        // A repeated or contained session is already covered by its parent.
        if (point.endElapsed <= points.back().elapsedSeconds) continue;
        cumulativeCalories += *point.summary->totalCalories;
        appendCaloriePoint(points, {point.endElapsed, cumulativeCalories});
    }
    return points.size() > 1 ? points : std::vector<CaloriePoint>{};
}

std::optional<double> caloriesAt(const std::vector<CaloriePoint> &points,
                                 double elapsedSeconds) noexcept {
    if (points.size() <= 1 || !finite(elapsedSeconds)) {
        return std::nullopt;
    }
    if (elapsedSeconds <= points.front().elapsedSeconds) {
        return points.front().calories;
    }
    if (elapsedSeconds >= points.back().elapsedSeconds) {
        return points.back().calories;
    }
    std::size_t low = 0;
    std::size_t high = points.size() - 1;
    while (low + 1 < high) {
        const std::size_t middle = (low + high) / 2;
        if (points[middle].elapsedSeconds <= elapsedSeconds) {
            low = middle;
        } else {
            high = middle;
        }
    }
    const CaloriePoint &a = points[low];
    const CaloriePoint &b = points[high];
    const double span = std::max(b.elapsedSeconds - a.elapsedSeconds, 0.000001);
    const double fraction = std::clamp((elapsedSeconds - a.elapsedSeconds) / span, 0.0, 1.0);
    const double calories = a.calories + ((b.calories - a.calories) * fraction);
    return finite(calories) ? std::optional<double>(calories) : std::nullopt;
}

void reconcileSingleZeroLap(SessionData &data, const FITParseResult &result,
                            const TimerTimeline &timeline) {
    if (result.sessions.size() != 1 || result.laps.size() != 1) return;
    const auto &session = result.sessions.front();
    const auto &lap = result.laps.front();
    // A zero can be a placeholder only when the sole lap describes the
    // entire session. Compare the original FIT fields, including presence.
    if (lap.totalCalories != 0 || session.totalCalories.value_or(0) <= 0
        || session.startTime != timeline.activityStartTimestamp() || lap.startTime != session.startTime
        || session.totalTimerTimeSeconds.value_or(0) <= 0 || lap.totalTimerTimeSeconds != session.totalTimerTimeSeconds
        || session.totalElapsedTimeSeconds.value_or(0) <= 0 || lap.totalElapsedTimeSeconds != session.totalElapsedTimeSeconds
        || session.totalDistanceMeters.value_or(0) <= 0 || lap.totalDistanceMeters != session.totalDistanceMeters) return;

    // Check the final active clock after tail extension and cooldown recovery.
    // Leave a longer recording and any already supplemented curve untouched.
    if (std::abs(data.durationSeconds - *session.totalTimerTimeSeconds) >= 0.0005
        || data.caloriePoints.size() != 2 || data.caloriePoints.back().calories != 0) return;
    data.caloriePoints.back().calories = *session.totalCalories;
    for (auto &sample : data.samples) {
        if (sample.totalCalories) sample.totalCalories = caloriesAt(data.caloriePoints, sample.elapsedSeconds);
    }
}

std::optional<std::size_t> nearestSampleIndex(const std::vector<Sample> &samples,
                                              double elapsed) noexcept {
    if (samples.empty() || !finite(elapsed)) {
        return std::nullopt;
    }
    const auto upper = std::lower_bound(samples.begin(), samples.end(), elapsed,
        [](const Sample &sample, double value) { return sample.elapsedSeconds < value; });
    if (upper == samples.begin()) {
        return 0;
    }
    if (upper == samples.end()) {
        return samples.size() - 1;
    }
    const auto before = upper - 1;
    return elapsed - before->elapsedSeconds <= upper->elapsedSeconds - elapsed
        ? static_cast<std::size_t>(before - samples.begin())
        : static_cast<std::size_t>(upper - samples.begin());
}

bool applyAuthoritativeLapAnchors(SessionData &data,
                                  const std::vector<FITRawLap> &laps,
                                  const std::vector<FITRawSession> &sessions,
                                  const TimerTimeline &timeline,
                                  std::optional<double> aggregateDistance) {
    auto &samples = data.samples;
    if (samples.empty() || laps.empty()) return false;
    // Every lap is checked against the same pre-anchor series, as in Swift.
    // Earlier accepted summaries must not become evidence for later ones.
    const SessionData evidence = [&] {
        SessionData series;
        series.samples = data.samples;
        series.caloriePoints = data.caloriePoints;
        series.timerPauses = data.timerPauses;
        return series;
    }();
    bool changed = false;
    std::optional<double> sessionEnd;
    std::optional<double> sessionDistance = aggregateDistance;
    for (const FITRawSession &session : sessions) {
        if (const std::optional<double> elapsed = sessionEndElapsed(session, timeline);
            elapsed && finite(*elapsed)) {
            sessionEnd = sessionEnd ? std::max(*sessionEnd, *elapsed) : elapsed;
        }
        if (!aggregateDistance && session.totalDistanceMeters && finite(*session.totalDistanceMeters)) {
            sessionDistance = sessionDistance
                ? std::max(*sessionDistance, *session.totalDistanceMeters)
                : session.totalDistanceMeters;
        }
    }

    std::vector<const FITRawLap *> sortedLaps;
    sortedLaps.reserve(laps.size());
    for (const FITRawLap &lap : laps) {
        sortedLaps.push_back(&lap);
    }
    std::stable_sort(sortedLaps.begin(), sortedLaps.end(), [](const FITRawLap *lhs, const FITRawLap *rhs) {
        return lhs->startTime.value_or(lhs->timestamp.value_or(0))
            < rhs->startTime.value_or(rhs->timestamp.value_or(0));
    });

    double cumulativeDistance = 0.0;
    double previousAnchorDistance = 0.0;
    std::vector<Sample> inserted;
    for (const FITRawLap *lap : sortedLaps) {
        const std::optional<double> duration = lap->totalTimerTimeSeconds
            ? lap->totalTimerTimeSeconds : lap->totalElapsedTimeSeconds;
        if (!lap->totalDistanceMeters || !finite(*lap->totalDistanceMeters)
            || *lap->totalDistanceMeters <= 0.0 || !duration || !finite(*duration) || *duration <= 0.0) {
            continue;
        }
        cumulativeDistance += *lap->totalDistanceMeters;
        if (sessionDistance && cumulativeDistance > *sessionDistance + 0.01) {
            continue;
        }

        double anchorElapsed = 0.0;
        if (lap->startTime) {
            anchorElapsed = lap->totalTimerTimeSeconds
                ? timeline.elapsedAt(*lap->startTime) + *duration
                : timeline.elapsedAt(static_cast<double>(*lap->startTime) + *duration);
        } else if (lap->timestamp) {
            anchorElapsed = timeline.elapsedAt(*lap->timestamp);
        } else {
            continue;
        }
        if (lap->timestamp) {
            const double timestampElapsed = timeline.elapsedAt(*lap->timestamp);
            if (timestampElapsed > 0.0 && std::abs(timestampElapsed - anchorElapsed) > 0.0005) {
                const std::optional<double> candidateDistance = sampleAt(evidence, timestampElapsed).distanceMeters;
                if (candidateDistance && std::abs(*candidateDistance - cumulativeDistance) <= 0.01) {
                    anchorElapsed = timestampElapsed;
                }
            }
        }
        if (!finite(anchorElapsed) || anchorElapsed <= 0.0
            || cumulativeDistance <= previousAnchorDistance + kDistanceEpsilon
            || (sessionEnd && anchorElapsed > *sessionEnd + 0.001)) {
            continue;
        }
        const std::optional<double> currentDistance = sampleAt(evidence, anchorElapsed).distanceMeters;
        if (!currentDistance || std::abs(*currentDistance - cumulativeDistance)
            > kLapAnchorDistanceToleranceMeters) {
            continue;
        }
        const std::optional<std::size_t> nearest = nearestSampleIndex(samples, anchorElapsed);
        if (!nearest) {
            continue;
        }
        if (std::abs(samples[*nearest].elapsedSeconds - anchorElapsed) < kLapAnchorMergeToleranceSeconds) {
            samples[*nearest].distanceMeters = cumulativeDistance;
            samples[*nearest].hasSyntheticDistance = true;
        } else {
            Sample anchor = sampleAt(evidence, anchorElapsed);
            if (anchorElapsed > evidence.samples.back().elapsedSeconds && anchor.timestampUnixSeconds) {
                anchor.timestampUnixSeconds = timeline.extendedTimestamp(evidence.samples.back(), anchorElapsed);
            } else if (anchorElapsed < evidence.samples.front().elapsedSeconds && anchor.timestampUnixSeconds) {
                anchor.timestampUnixSeconds = *anchor.timestampUnixSeconds
                    + anchorElapsed - evidence.samples.front().elapsedSeconds;
            }
            anchor.elapsedSeconds = anchorElapsed;
            anchor.distanceMeters = cumulativeDistance;
            anchor.isLapDistanceAnchor = true;
            anchor.hasSyntheticDistance = true;
            inserted.push_back(std::move(anchor));
        }
        previousAnchorDistance = cumulativeDistance;
        changed = true;
    }
    if (!inserted.empty()) {
        samples.insert(samples.end(), std::make_move_iterator(inserted.begin()), std::make_move_iterator(inserted.end()));
        std::stable_sort(samples.begin(), samples.end(), [](const Sample &lhs, const Sample &rhs) {
            if (lhs.elapsedSeconds == rhs.elapsedSeconds) {
                return lhs.timestampUnixSeconds.value_or(0.0) < rhs.timestampUnixSeconds.value_or(0.0);
            }
            return lhs.elapsedSeconds < rhs.elapsedSeconds;
        });
    }
    return changed;
}

// Run once on original running records, before normalization or summary anchors.
void correctRunningDecelerations(std::vector<Sample> &samples) {
    std::vector<std::optional<double>> speeds;
    speeds.reserve(samples.size());
    for (const Sample &sample : samples) { speeds.push_back(sample.speedMetersPerSecond); }
    std::size_t index = 5;
    // ponytail: continuous 1 Hz records only; timestamp windows if sparse
    // recordings need this correction. Never bridge missing data or pauses.
    while (index + 12 < samples.size()) {
        const std::size_t start = index++;
        if (samples[start].elapsedSeconds - samples.front().elapsedSeconds <= kMaximumStartupPaceSmoothingElapsed
            || !speeds[start] || *speeds[start] < 3.0 || !speeds[start + 2]
            || *speeds[start + 2] > *speeds[start] - 0.3) { continue; }
        bool valid = true;
        for (std::size_t i = start - 5; i <= start + 12; ++i) {
            const Sample &sample = samples[i];
            if (sample.isRecordingGap || sample.hasSyntheticDistance || !finite(sample.elapsedSeconds)
                || !speeds[i] || !finite(*speeds[i]) || *speeds[i] < 0.0
                || !sample.distanceMeters || !finite(*sample.distanceMeters) || *sample.distanceMeters < 0.0
                || !sample.timestampUnixSeconds || !finite(*sample.timestampUnixSeconds)) {
                valid = false;
                break;
            }
            if (i > start - 5) {
                const Sample &previous = samples[i - 1];
                if (std::abs(sample.elapsedSeconds - previous.elapsedSeconds - 1.0) >= 0.001
                    || std::abs(*sample.timestampUnixSeconds - *previous.timestampUnixSeconds - 1.0) >= 0.001
                    || *sample.distanceMeters < *previous.distanceMeters
                    // Distance-based backfill replaces these stop readings later.
                    // Shifting them forward now would create a false speed rebound.
                    || (*speeds[i] < kMinimumMovingSpeedMetersPerSecond
                        && *sample.distanceMeters > *previous.distanceMeters + kDistanceEpsilon)
                    || (i > start && *speeds[i] > *speeds[i - 1] + 0.05)) {
                    valid = false;
                    break;
                }
            }
        }
        if (!valid) { continue; }
        const auto distanceSpeed = [&](std::size_t i) {
            return (*samples[i].distanceMeters - *samples[i - 2].distanceMeters) / 2.0;
        };
        const double previousReference = distanceSpeed(start - 3);
        const double reference = distanceSpeed(start);
        const double nextReference = distanceSpeed(start + 1);
        if (previousReference < 3.0 || std::max(reference, nextReference) > previousReference - 1.0
            || reference > *speeds[start] * 0.8 || nextReference > *speeds[start + 1] * 0.8
            || *speeds[start] - reference < 0.5 || *speeds[start + 1] - nextReference < 0.5) { continue; }
        std::size_t release = start + 10;
        for (std::size_t i = start + 4; i <= start + 10; ++i) {
            if (*speeds[i] <= 2.0
                || (std::abs(*speeds[i] - distanceSpeed(i)) <= 0.3
                    && std::abs(*speeds[i - 1] - distanceSpeed(i - 1)) <= 0.3)) {
                release = i;
                break;
            }
        }
        const std::size_t end = release + 2;
        for (std::size_t i = start; i <= end; ++i) {
            // 0→2→0 s lead; reducing it at ≤1 s/s keeps source time monotone.
            const std::size_t lead = std::min({std::size_t{2}, i - start, end - i});
            samples[i].speedMetersPerSecond = speeds[i + lead];
        }
        index = end + 1;
    }
}

SessionData makeSessionData(FITParseResult result) {
    const bool smoothCOROSAltitude = result.hasCorosFileID;
    SessionData data;
    data.fileUTCOffsetSeconds = result.fileUTCOffsetSeconds;
    std::vector<const FITRawSession *> sportSessions;
    for (const auto &session : result.sessions) {
        if (!data.sport && session.sport) data.sport = session.sport;
        if (session.startTime) sportSessions.push_back(&session);
    }
    std::stable_sort(sportSessions.begin(), sportSessions.end(), [](const auto *a, const auto *b) {
        return *a->startTime < *b->startTime;
    });
    const auto cadenceIsRPM = [&](const FITRawRecord &record) {
        const auto upper = record.timestamp
            ? std::upper_bound(sportSessions.begin(), sportSessions.end(), *record.timestamp,
                [](std::uint32_t timestamp, const auto *session) { return timestamp < *session->startTime; })
            : sportSessions.begin();
        const auto sport = upper != sportSessions.begin() ? (*(upper - 1))->sport
            : (result.sessions.size() == 1 ? result.sessions.front().sport : std::nullopt);
        return sport == kFITSportCycling || sport == kFITSportEBiking;
    };
    const bool hasTimestampedRecords = std::any_of(
        result.records.begin(), result.records.end(), [](const FITRawRecord &record) {
            return record.timestamp.has_value();
        });

    if (!hasTimestampedRecords) {
        if (result.records.empty()) {
            throw FITError(FITErrorKind::noRecordMessages,
                "FIT contains no usable telemetry records.");
        }
        // Mirror Swift's timestamp-free fallback exactly: retain every record
        // in parse order, assign elapsed=index, and leave date/timestamp nil.
        data.samples.reserve(result.records.size());
        for (std::size_t index = 0; index < result.records.size(); ++index) {
            data.samples.push_back(makeSample(
                result.records[index], nullptr, static_cast<double>(index), cadenceIsRPM(result.records[index])));
        }
        data.durationSeconds = data.samples.back().elapsedSeconds;
        data.wallDurationSeconds = data.durationSeconds;
        Cooldown cooldown(data.samples);
        normalizeSessionData(data, true, cooldown);
        cooldown.restore(data);
        if (smoothCOROSAltitude) smoothQuantizedAltitudeDisplay(data);
        return data;
    }

    auto &records = result.records;
    records.erase(std::remove_if(records.begin(), records.end(), [](const FITRawRecord &record) {
        return !record.timestamp;
    }), records.end());
    std::stable_sort(records.begin(), records.end(), [](const FITRawRecord &lhs,
                                                          const FITRawRecord &rhs) {
        return *lhs.timestamp < *rhs.timestamp;
    });

    recoverMissingTimerPrefix(result, records);
    const TimerTimeline timeline(activityStartTimestamp(result, *records.front().timestamp), result.events);
    auto sortedEvents = result.events;
    std::stable_sort(sortedEvents.begin(), sortedEvents.end(), [](const auto &lhs, const auto &rhs) {
        return lhs.timestamp.value_or(0) < rhs.timestamp.value_or(0);
    });
    std::vector<std::uint32_t> altitudeSegmentStarts;
    bool waitingForAltitudeResume = false;
    for (const auto &event : sortedEvents) {
        if (!event.timestamp) continue;
        if (event.isTimerStop()) {
            waitingForAltitudeResume = true;
        } else if (event.isTimerStart() && waitingForAltitudeResume) {
            altitudeSegmentStarts.push_back(*event.timestamp);
            waitingForAltitudeResume = false;
        }
    }
    data.weatherTemperatures = std::move(result.weatherTemperatures);
    data.weatherHumidities = std::move(result.weatherHumidities);
    for (auto *readings : {&data.weatherTemperatures, &data.weatherHumidities}) {
        std::stable_sort(readings->begin(), readings->end(),
            [](const auto &a, const auto &b) { return a.first < b.first; });
    }
    data.samples.reserve(records.size() + result.laps.size());
    for (const FITRawRecord &record : records) {
        data.samples.push_back(makeSample(record, &timeline, 0.0, cadenceIsRPM(record)));
        data.samples.back().altitudeSmoothingSegmentIndex = static_cast<std::size_t>(
            std::upper_bound(altitudeSegmentStarts.begin(), altitudeSegmentStarts.end(), *record.timestamp)
                - altitudeSegmentStarts.begin());
    }
    std::optional<double> lastRecordedUnixSeconds;
    const auto lastRecordTimestamp = *records.back().timestamp;
    if (timeline.hasOpenPauseAt(lastRecordTimestamp)) {
        const auto last = std::find_if(data.samples.rbegin(), data.samples.rend(), [](const Sample &sample) {
            std::uint64_t fields = 0;
            addAvailableFields(sample, fields);
            return (fields & ~static_cast<std::uint64_t>(RTO_VALID_TIMESTAMP_UNIX_SECONDS)) != 0;
        });
        if (last != data.samples.rend()) lastRecordedUnixSeconds = last->timestampUnixSeconds;
    }
    data.timerPauses = timeline.pausesThrough(lastRecordTimestamp, lastRecordedUnixSeconds);
    const double startUnix = kFITUnixEpochOffsetSeconds + timeline.activityStartTimestamp();
    collectPauseReadings(data, startUnix);
    collectSensorGaps(data, startUnix, sortedEvents, sportSessions);
    if (*records.front().timestamp > timeline.activityStartTimestamp()
        && data.samples.front().elapsedSeconds > 0.0) {
        Sample start = data.samples.front();
        start.elapsedSeconds = 0.0;
        start.timestampUnixSeconds = unixTimestamp(timeline.activityStartTimestamp());
        if (start.cadence) start.cadence = 0;
        if (start.distanceMeters
            && *start.distanceMeters / data.samples.front().elapsedSeconds
                <= kMaximumPlausibleStartupSpeedMetersPerSecond) {
            start.distanceMeters = 0.0;
        }
        start.altitudeSmoothingSegmentIndex = 0;
        data.samples.insert(data.samples.begin(), std::move(start));
    }
    std::stable_sort(data.samples.begin(), data.samples.end(), [](const Sample &lhs, const Sample &rhs) {
        if (lhs.elapsedSeconds == rhs.elapsedSeconds) {
            return lhs.timestampUnixSeconds.value_or(0.0) < rhs.timestampUnixSeconds.value_or(0.0);
        }
        return lhs.elapsedSeconds < rhs.elapsedSeconds;
    });
    if (!result.sessions.empty() && std::all_of(result.sessions.begin(), result.sessions.end(),
            [](const FITRawSession &session) { return session.sport == 1; })) {
        correctRunningDecelerations(data.samples);
    }
    const auto sessionWindows = nonOverlappingSessions(result.sessions, timeline);
    const auto aggregateDistance = multiSessionDistance(sessionWindows);
    if (aggregateDistance && distanceBaseline(data.samples) == 0.0) {
        rebaseSessionDistances(data.samples, sessionWindows);
    }
    data.caloriePoints = makeCaloriePoints(result, timeline, sessionWindows, data.samples.back().elapsedSeconds);
    for (Sample &sample : data.samples) {
        sample.totalCalories = caloriesAt(data.caloriePoints, sample.elapsedSeconds);
    }
    data.durationSeconds = data.samples.back().elapsedSeconds;
    const double distanceOffset = distanceBaseline(data.samples);
    Cooldown cooldown(data.samples);
    normalizeSessionData(data, true, cooldown);
    // Swift applies summary anchors to the already normalized series, then
    // reconstructs it. Keep that order so monotone distance survives a lap.
    if (applyAuthoritativeLapAnchors(data, result.laps, result.sessions, timeline, aggregateDistance)) {
        normalizeSessionData(data, false, cooldown);
    }
    // FIT session summaries are authoritative only when they extend the parsed
    // record tail.  Preserve the record tail otherwise: a session's total can
    // be stale, while a shorter or equal summary contributes no new evidence.
    const double recordDuration = data.samples.back().elapsedSeconds;
    const double recordDistance = data.samples.back().distanceMeters.value_or(0.0);
    std::optional<std::pair<double, const rto::fit::FITRawSession *>> authoritative;
    for (const auto &session : result.sessions) {
        const std::optional<double> elapsed = sessionEndElapsed(session, timeline);
        // A session summary is only an authoritative tail candidate if its
        // distance is present and valid.  A later partial summary must not
        // discard an earlier complete summary.
        const bool hasDistance = session.totalDistanceMeters
            && finite(*session.totalDistanceMeters) && *session.totalDistanceMeters >= 0.0;
        if (elapsed && hasDistance && finite(*elapsed) && *elapsed >= 0.0
            && (!authoritative || *elapsed > authoritative->first)) {
            authoritative = std::make_pair(*elapsed, &session);
        }
    }
    if (authoritative) {
        const auto &[sessionElapsed, session] = *authoritative;
        const double sessionDistance = std::max(0.0, aggregateDistance.value_or(*session->totalDistanceMeters) - distanceOffset);
        const bool extendsDuration = sessionElapsed > recordDuration + 0.0005;
        const bool extendsDistance = sessionDistance > recordDistance + 0.01;
        if (extendsDuration || extendsDistance) {
            Sample tail = data.samples.back();
            tail.hasSyntheticDistance = true;
            tail.elapsedSeconds = std::max(recordDuration, sessionElapsed);
            tail.totalCalories = caloriesAt(data.caloriePoints, tail.elapsedSeconds);
            tail.distanceMeters = std::max(recordDistance, sessionDistance);
            if (tail.timestampUnixSeconds) {
                tail.timestampUnixSeconds = timeline.extendedTimestamp(data.samples.back(), tail.elapsedSeconds);
            } else if (session->timestamp) {
                tail.timestampUnixSeconds = unixTimestamp(*session->timestamp);
            }
            if (tail.distanceMeters && data.samples.back().distanceMeters
                && tail.elapsedSeconds - recordDuration >= kMinimumFinalSampleSpeedWindowSeconds) {
                const double speed = (*tail.distanceMeters - *data.samples.back().distanceMeters)
                    / (tail.elapsedSeconds - recordDuration);
                if (finite(speed) && speed >= 0.0) {
                    tail.speedMetersPerSecond = speed;
                }
            }
            // Preserve a distance-only correction without duplicating elapsed.
            // Pause-side duplicates keep their separate resampling rule.
            if (tail.elapsedSeconds == recordDuration) {
                data.samples.back() = std::move(tail);
            } else {
                data.samples.push_back(std::move(tail));
            }
            data.durationSeconds = data.samples.back().elapsedSeconds;
            normalizeSessionData(data, false, cooldown);
        }
    }
    data.durationSeconds = data.samples.back().elapsedSeconds;
    if (smoothCOROSAltitude) smoothQuantizedAltitudeDisplay(data);
    cooldown.restore(data);
    reconcileSingleZeroLap(data, result, timeline);
    return data;
}

template <typename T>
std::optional<T> nearest(const std::optional<T> &a, const std::optional<T> &b,
                         double fraction) noexcept {
    return fraction < 0.5 ? (a ? a : b) : (b ? b : a);
}

std::optional<double> interpolated(const std::optional<double> &a,
                                   const std::optional<double> &b,
                                   double fraction) noexcept {
    if (a && b) {
        const double value = *a + ((*b - *a) * fraction);
        return finite(value) ? std::optional<double>(value) : std::nullopt;
    }
    return a ? a : b;
}

int roundedCadence(double value) noexcept {
    // Keep half-integer rounding stable with or without fused multiply-add.
    return std::max(0, static_cast<int>(std::floor(value + 0.5 + 1e-9)));
}

std::optional<int> interpolatedCadence(const std::optional<int> &a,
                                       const std::optional<int> &b,
                                       double fraction) noexcept {
    if (fraction <= 0.0) {
        return a;
    }
    if (fraction >= 1.0) {
        return b;
    }
    if (!a || !b) {
        return std::nullopt;
    }
    if (*a != 0 && *b != 0) {
        return nearest(a, b, fraction);
    }
    const double value = static_cast<double>(*a)
        + ((static_cast<double>(*b) - static_cast<double>(*a)) * fraction);
    if (!finite(value)) {
        return std::nullopt;
    }
    return roundedCadence(value);
}

std::optional<double> interpolatedTimestamp(const Sample &a, const Sample &b,
        double fraction, double elapsedSeconds, const std::vector<TimerPause> &pauses) noexcept {
    if (!a.timestampUnixSeconds || !b.timestampUnixSeconds) {
        return a.timestampUnixSeconds ? a.timestampUnixSeconds : b.timestampUnixSeconds;
    }
    const double activeSpan = b.elapsedSeconds - a.elapsedSeconds;
    const double wallSpan = *b.timestampUnixSeconds - *a.timestampUnixSeconds;
    if (activeSpan > 0.0 && wallSpan > activeSpan + 0.001) {
        const auto nextPause = std::upper_bound(pauses.begin(), pauses.end(), elapsedSeconds,
            [](double elapsed, const TimerPause &pause) { return elapsed < pause.activeElapsedSeconds; });
        if (nextPause != pauses.begin()) {
            const auto &previous = *(nextPause - 1);
            if (!previous.isTerminal && previous.endUnixSeconds >= *a.timestampUnixSeconds
                && previous.endUnixSeconds <= *b.timestampUnixSeconds) {
                return previous.endUnixSeconds + (elapsedSeconds - previous.activeElapsedSeconds);
            }
        }
        if (nextPause != pauses.end() && nextPause->stopUnixSeconds >= *a.timestampUnixSeconds
            && nextPause->stopUnixSeconds <= *b.timestampUnixSeconds) {
            return nextPause->stopUnixSeconds + (elapsedSeconds - nextPause->activeElapsedSeconds);
        }
        const double value = *b.timestampUnixSeconds + (elapsedSeconds - b.elapsedSeconds);
        return finite(value) ? std::optional<double>(value) : std::nullopt;
    }
    const double value = *a.timestampUnixSeconds + (wallSpan * fraction);
    return finite(value) ? std::optional<double>(value) : std::nullopt;
}

struct ResolvedSample {
    double elapsedSeconds = 0.0;
    bool isRecordingGap = false;
    bool hasSyntheticDistance = false;
    std::optional<double> timestampUnixSeconds;
    std::optional<double> latitude;
    std::optional<double> longitude;
    std::optional<double> altitudeMeters;
    std::optional<double> sourceAltitudeMeters;
    std::optional<std::size_t> altitudeSmoothingSegmentIndex;
    std::optional<double> totalAscentMeters;
    std::optional<int> heartRate;
    std::optional<int> cadence;
    bool cadenceIsRPM = false;
    std::optional<double> distanceMeters;
    std::optional<double> speedMetersPerSecond;
    std::optional<int> powerWatts;
    std::optional<int> strydPowerWatts;
    std::optional<double> totalCalories;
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
    std::optional<int> weatherTemperatureCelsius;
    std::optional<int> weatherHumidityPercent;
    std::shared_ptr<const std::string> weatherSummary;
};

ResolvedSample resolveAt(const SessionData &data, double elapsedSeconds) {
    const auto upper = std::upper_bound(data.samples.begin(), data.samples.end(), elapsedSeconds,
        [](double elapsed, const Sample &sample) { return elapsed < sample.elapsedSeconds; });
    const Sample *a = nullptr;
    const Sample *b = nullptr;
    if (elapsedSeconds <= data.samples.front().elapsedSeconds) {
        a = b = &data.samples.front();
    } else if (elapsedSeconds >= data.samples.back().elapsedSeconds) {
        a = b = &data.samples.back();
    } else {
        b = &*upper;
        a = &*(upper - 1);
    }
    // Swift returns a retained endpoint directly at a gap boundary. In
    // particular, its stop-side date must not jump to the later resume date.
    if (elapsedSeconds == a->elapsedSeconds
        && (a->isRecordingGap || b->isRecordingGap
            || b->elapsedSeconds - a->elapsedSeconds > kMaximumInterpolationGap)) {
        b = a;
    }
    const double span = b->elapsedSeconds - a->elapsedSeconds;
    const double fraction = span > 0.0
        ? std::clamp((elapsedSeconds - a->elapsedSeconds) / span, 0.0, 1.0)
        : 0.0;
    ResolvedSample resolved;
    resolved.elapsedSeconds = elapsedSeconds;
    resolved.timestampUnixSeconds = interpolatedTimestamp(*a, *b, fraction, elapsedSeconds, data.timerPauses);
    if ((fraction <= 0.0 && a->isRecordingGap)
        || (fraction >= 1.0 && b->isRecordingGap)
        || (fraction > 0.0 && fraction < 1.0
            && (span > kMaximumInterpolationGap || a->isRecordingGap || b->isRecordingGap))) {
        resolved.isRecordingGap = true;
        return resolved;
    }
    if (validPosition(*a) && validPosition(*b)) {
        resolved.latitude = *a->latitude + ((*b->latitude - *a->latitude) * fraction);
        const double longitudeDelta = *b->longitude - *a->longitude;
        resolved.longitude = fraction >= 1.0 ? *b->longitude : *a->longitude + longitudeDelta * fraction;
        if (fraction > 0.0 && fraction < 1.0 && std::abs(longitudeDelta) > 180.0) {
            const double shorterDelta = std::remainder(longitudeDelta, 360.0);
            resolved.longitude = std::remainder(*a->longitude + shorterDelta * fraction, 360.0);
        }
    } else if (validPosition(*a)) {
        resolved.latitude = a->latitude;
        resolved.longitude = a->longitude;
    } else if (validPosition(*b)) {
        resolved.latitude = b->latitude;
        resolved.longitude = b->longitude;
    }
    resolved.altitudeMeters = interpolated(a->altitudeMeters, b->altitudeMeters, fraction);
    if (a->sourceAltitudeMeters || b->sourceAltitudeMeters) {
        resolved.sourceAltitudeMeters = interpolated(
            a->sourceAltitudeMeters ? a->sourceAltitudeMeters : a->altitudeMeters,
            b->sourceAltitudeMeters ? b->sourceAltitudeMeters : b->altitudeMeters, fraction);
    }
    resolved.altitudeSmoothingSegmentIndex = fraction < 1.0
        ? a->altitudeSmoothingSegmentIndex : b->altitudeSmoothingSegmentIndex;
    resolved.totalAscentMeters = interpolated(a->totalAscentMeters, b->totalAscentMeters, fraction);
    resolved.distanceMeters = interpolated(a->distanceMeters, b->distanceMeters, fraction);
    resolved.hasSyntheticDistance = fraction <= 0.0 ? a->hasSyntheticDistance
        : fraction >= 1.0 ? b->hasSyntheticDistance
        : a->hasSyntheticDistance || b->hasSyntheticDistance;
    resolved.speedMetersPerSecond = interpolated(a->speedMetersPerSecond, b->speedMetersPerSecond, fraction);
    resolved.heartRate = nearest(a->heartRate, b->heartRate, fraction);
    resolved.cadenceIsRPM = fraction < 1.0 ? a->cadenceIsRPM : b->cadenceIsRPM;
    resolved.cadence = a->cadenceIsRPM == b->cadenceIsRPM
        ? interpolatedCadence(a->cadence, b->cadence, fraction)
        : (fraction < 1.0 ? a->cadence : b->cadence);
    resolved.powerWatts = nearest(a->powerWatts, b->powerWatts, fraction);
    resolved.strydPowerWatts = fraction <= 0.0 ? a->strydPowerWatts
        : fraction >= 1.0 ? b->strydPowerWatts
        : nearest(a->strydPowerWatts, b->strydPowerWatts, fraction);
    // Lap/session anchors remain authoritative even without a record at the boundary.
    // Recording-gap queries return above, so this never synthesizes gap telemetry.
    resolved.totalCalories = caloriesAt(data.caloriePoints, elapsedSeconds);
    if (!resolved.totalCalories) resolved.totalCalories = interpolated(a->totalCalories, b->totalCalories, fraction);
    resolved.verticalOscillationCentimeters = interpolated(
        a->verticalOscillationCentimeters, b->verticalOscillationCentimeters, fraction);
    resolved.groundContactTimeMilliseconds = elapsedSeconds <= data.samples.front().elapsedSeconds
        ? data.samples.front().groundContactTimeMilliseconds
        : interpolated(a->groundContactTimeMilliseconds, b->groundContactTimeMilliseconds, fraction);
    const auto &first = data.samples.front();
    if (first.startupGroundContactTimeRampTarget && elapsedSeconds <= first.elapsedSeconds + 1) {
        resolved.groundContactTimeMilliseconds = *first.startupGroundContactTimeRampTarget
            * std::clamp(elapsedSeconds - first.elapsedSeconds, 0.0, 1.0);
    }
    resolved.groundContactTimePercent = interpolated(
        a->groundContactTimePercent, b->groundContactTimePercent, fraction);
    resolved.groundContactTimeBalancePercent = interpolated(
        a->groundContactTimeBalancePercent, b->groundContactTimeBalancePercent, fraction);
    resolved.verticalRatioPercent = interpolated(a->verticalRatioPercent, b->verticalRatioPercent, fraction);
    resolved.respirationRateBreathsPerMinute = interpolated(
        a->respirationRateBreathsPerMinute, b->respirationRateBreathsPerMinute, fraction);
    resolved.stepSpeedLossPercent = interpolated(a->stepSpeedLossPercent, b->stepSpeedLossPercent, fraction);
    resolved.formPowerWatts = nearest(a->formPowerWatts, b->formPowerWatts, fraction);
    resolved.airPowerWatts = nearest(a->airPowerWatts, b->airPowerWatts, fraction);
    resolved.legSpringStiffnessKilonewtonsPerMeter = interpolated(
        a->legSpringStiffnessKilonewtonsPerMeter, b->legSpringStiffnessKilonewtonsPerMeter, fraction);
    resolved.stepLengthMeters = interpolated(a->stepLengthMeters, b->stepLengthMeters, fraction);
    resolved.temperatureCelsius = nearest(a->temperatureCelsius, b->temperatureCelsius, fraction);
    // Select both Stryd fields from one record. A missing value must remain
    // absent so that clients can fall back independently on that frame.
    const auto *weatherRecord = fraction < 0.5 ? a : b;
    resolved.strydTemperatureCelsius = weatherRecord->strydTemperatureCelsius;
    resolved.strydHumidityPercent = weatherRecord->strydHumidityPercent;
    resolved.weatherTemperatureCelsius = nearest(a->weatherTemperatureCelsius, b->weatherTemperatureCelsius, fraction);
    resolved.weatherHumidityPercent = nearest(a->weatherHumidityPercent, b->weatherHumidityPercent, fraction);
    resolved.weatherSummary = fraction < 0.5
        ? (a->weatherSummary ? a->weatherSummary : b->weatherSummary)
        : (b->weatherSummary ? b->weatherSummary : a->weatherSummary);
    return resolved;
}

Sample makeSample(const ResolvedSample &resolved) {
    Sample sample;
    sample.elapsedSeconds = resolved.elapsedSeconds;
    sample.isRecordingGap = resolved.isRecordingGap;
    sample.hasSyntheticDistance = resolved.hasSyntheticDistance;
    sample.timestampUnixSeconds = resolved.timestampUnixSeconds;
    sample.latitude = resolved.latitude;
    sample.longitude = resolved.longitude;
    sample.altitudeMeters = resolved.altitudeMeters;
    sample.sourceAltitudeMeters = resolved.sourceAltitudeMeters;
    sample.altitudeSmoothingSegmentIndex = resolved.altitudeSmoothingSegmentIndex;
    sample.totalAscentMeters = resolved.totalAscentMeters;
    sample.heartRate = resolved.heartRate;
    sample.cadence = resolved.cadence;
    sample.cadenceIsRPM = resolved.cadenceIsRPM;
    sample.distanceMeters = resolved.distanceMeters;
    sample.speedMetersPerSecond = resolved.speedMetersPerSecond;
    sample.powerWatts = resolved.powerWatts;
    sample.strydPowerWatts = resolved.strydPowerWatts;
    sample.totalCalories = resolved.totalCalories;
    sample.verticalOscillationCentimeters = resolved.verticalOscillationCentimeters;
    sample.groundContactTimeMilliseconds = resolved.groundContactTimeMilliseconds;
    sample.groundContactTimePercent = resolved.groundContactTimePercent;
    sample.groundContactTimeBalancePercent = resolved.groundContactTimeBalancePercent;
    sample.verticalRatioPercent = resolved.verticalRatioPercent;
    sample.respirationRateBreathsPerMinute = resolved.respirationRateBreathsPerMinute;
    sample.stepSpeedLossPercent = resolved.stepSpeedLossPercent;
    sample.formPowerWatts = resolved.formPowerWatts;
    sample.airPowerWatts = resolved.airPowerWatts;
    sample.legSpringStiffnessKilonewtonsPerMeter = resolved.legSpringStiffnessKilonewtonsPerMeter;
    sample.stepLengthMeters = resolved.stepLengthMeters;
    sample.temperatureCelsius = resolved.temperatureCelsius;
    sample.strydTemperatureCelsius = resolved.strydTemperatureCelsius;
    sample.strydHumidityPercent = resolved.strydHumidityPercent;
    sample.weatherTemperatureCelsius = resolved.weatherTemperatureCelsius;
    sample.weatherHumidityPercent = resolved.weatherHumidityPercent;
    sample.weatherSummary = resolved.weatherSummary;
    return sample;
}

Sample sampleAt(const SessionData &data, double elapsed) {
    return makeSample(resolveAt(data, elapsed));
}

double distanceBaseline(const std::vector<Sample> &samples) {
    if (samples.empty()) return 0.0;
    const auto baseline = std::find_if(samples.begin(), samples.end(), [](const Sample &sample) {
        return sample.distanceMeters && finite(*sample.distanceMeters) && *sample.distanceMeters >= 0.0;
    });
    if (baseline == samples.end()) return 0.0;
    if (!samples.front().distanceMeters && baseline->elapsedSeconds > samples.front().elapsedSeconds &&
        *baseline->distanceMeters / (baseline->elapsedSeconds - samples.front().elapsedSeconds) <= kMaximumPlausibleStartupSpeedMetersPerSecond) {
        return 0.0;
    }
    return *baseline->distanceMeters;
}

void normalizeDistance(std::vector<Sample> &samples) {
    if (samples.empty()) return;
    const auto validDistance = [](const Sample &sample) {
        return sample.distanceMeters && finite(*sample.distanceMeters) && *sample.distanceMeters >= 0.0;
    };
    const bool hasDistance = std::any_of(samples.begin(), samples.end(), validDistance) ||
        std::any_of(samples.begin(), samples.end(), validPosition);
    const double offset = distanceBaseline(samples);
    double accumulated = 0.0;
    bool seenMovingSpeed = false;
    const Sample *previous = nullptr;
    for (Sample &sample : samples) {
        if (sample.isRecordingGap) { previous = nullptr; continue; }
        if (!validPosition(sample)) { sample.latitude.reset(); sample.longitude.reset(); }
        if (sample.speedMetersPerSecond && finite(*sample.speedMetersPerSecond) && *sample.speedMetersPerSecond >= kMinimumMovingSpeedMetersPerSecond) {
            seenMovingSpeed = true;
        }
        if (validDistance(sample)) {
            accumulated = std::max(accumulated, std::max(0.0, *sample.distanceMeters - offset));
        } else if (previous && validPosition(sample) && validPosition(*previous) &&
                   sample.elapsedSeconds - previous->elapsedSeconds <= kMaximumInterpolationGap) {
            constexpr double radians = 3.14159265358979323846 / 180.0;
            const double latitudeDelta = (*sample.latitude - *previous->latitude) * radians;
            const double longitudeDelta = (*sample.longitude - *previous->longitude) * radians;
            const double chord = std::clamp(std::pow(std::sin(latitudeDelta / 2), 2) +
                std::cos(*previous->latitude * radians) * std::cos(*sample.latitude * radians) *
                std::pow(std::sin(longitudeDelta / 2), 2), 0.0, 1.0);
            accumulated += 6371000.0 * 2 * std::atan2(std::sqrt(chord), std::sqrt(1.0 - chord));
        }
        sample.distanceMeters = hasDistance ? std::optional<double>(accumulated) : std::nullopt;
        if (!sample.speedMetersPerSecond && hasDistance && !sample.hasSyntheticDistance &&
            (!previous || !previous->hasSyntheticDistance)) {
            if (!seenMovingSpeed && sample.elapsedSeconds - samples.front().elapsedSeconds <= kMaximumStartupPaceSmoothingElapsed) {
                sample.speedMetersPerSecond = 0.0;
            } else if (previous && sample.elapsedSeconds > previous->elapsedSeconds &&
                       sample.elapsedSeconds - previous->elapsedSeconds <= kMaximumInterpolationGap) {
                sample.speedMetersPerSecond = (accumulated - previous->distanceMeters.value_or(accumulated)) /
                    (sample.elapsedSeconds - previous->elapsedSeconds);
            }
        }
        previous = &sample;
    }
    const auto target = std::find_if(samples.begin(), samples.end(), [](const Sample &sample) {
        return sample.distanceMeters.value_or(0.0) > kDistanceEpsilon;
    });
    if (offset <= kDistanceEpsilon && target != samples.end() && target != samples.begin()) {
        const double elapsed = target->elapsedSeconds - samples.front().elapsedSeconds;
        if (elapsed > 0.0 && *target->distanceMeters / elapsed <= kMaximumPlausibleStartupSpeedMetersPerSecond) {
            for (auto sample = samples.begin(); sample != target; ++sample) {
                sample->distanceMeters = *target->distanceMeters *
                    std::clamp((sample->elapsedSeconds - samples.front().elapsedSeconds) / elapsed, 0.0, 1.0);
            }
        }
    }
}

bool shouldReplaceSpeed(const std::optional<double> &speed) noexcept {
    return !speed || !finite(*speed) || *speed < kMinimumMovingSpeedMetersPerSecond - kSpeedComparisonEpsilon;
}

bool isUnavailableSpeed(const std::optional<double> &speed) noexcept {
    return !speed || !finite(*speed);
}

void enrichDistanceDerivedSpeed(std::vector<Sample> &samples) {
    if (samples.size() < 2) {
        return;
    }
    const double firstElapsed = samples.front().elapsedSeconds;
    std::vector<std::optional<double>> sourceSpeeds;
    sourceSpeeds.reserve(samples.size());
    for (const Sample &sample : samples) sourceSpeeds.push_back(sample.speedMetersPerSecond);
    bool hasEarlierMovingSpeed = false;
    for (std::size_t index = 0; index + 1 < samples.size(); ++index) {
        if (index > 0 && sourceSpeeds[index - 1] && finite(*sourceSpeeds[index - 1])
            && *sourceSpeeds[index - 1] >= kMinimumMovingSpeedMetersPerSecond) hasEarlierMovingSpeed = true;
        Sample &current = samples[index];
        Sample &next = samples[index + 1];
        if (current.hasSyntheticDistance || next.hasSyntheticDistance
            || !current.distanceMeters || !next.distanceMeters) {
            continue;
        }
        const double deltaTime = next.elapsedSeconds - current.elapsedSeconds;
        const double deltaDistance = *next.distanceMeters - *current.distanceMeters;
        if (!finite(deltaTime) || !finite(deltaDistance) || deltaTime < kMinimumSpeedDerivationSegmentSeconds
            || deltaTime > kMaximumInterpolationGap || deltaDistance <= 0.0) {
            continue;
        }
        const double derivedSpeed = deltaDistance / deltaTime;
        if (!finite(derivedSpeed) || derivedSpeed < kMinimumMovingSpeedMetersPerSecond - kSpeedComparisonEpsilon) {
            continue;
        }
        const double segmentSpeed = std::max(kMinimumMovingSpeedMetersPerSecond, derivedSpeed);
        if (current.elapsedSeconds - firstElapsed <= kMaximumStartupPaceSmoothingElapsed
            && next.speedMetersPerSecond && finite(*next.speedMetersPerSecond)
            && *next.speedMetersPerSecond >= kMinimumMovingSpeedMetersPerSecond
            && std::max(segmentSpeed, *next.speedMetersPerSecond)
                / std::min(segmentSpeed, *next.speedMetersPerSecond) >= kStartupSpeedJumpRatio) {
            continue;
        }
        if (index + 2 < samples.size()
            && current.elapsedSeconds - firstElapsed <= kMaximumStartupPaceSmoothingElapsed
            && samples[index + 2].distanceMeters
            && *samples[index + 2].distanceMeters <= *next.distanceMeters + kDistanceEpsilon
            && shouldReplaceSpeed(next.speedMetersPerSecond)
            && shouldReplaceSpeed(samples[index + 2].speedMetersPerSecond)) {
            continue;
        }
        const bool hasPriorMotion = index > 0 && !samples[index - 1].hasSyntheticDistance
            && samples[index - 1].distanceMeters
            && *current.distanceMeters > *samples[index - 1].distanceMeters + kDistanceEpsilon;
        if (shouldReplaceSpeed(current.speedMetersPerSecond)
            && (current.speedMetersPerSecond != 0.0
                || (current.elapsedSeconds - firstElapsed <= kMaximumStartupPaceSmoothingElapsed && !hasEarlierMovingSpeed)
                || hasPriorMotion)) {
            current.speedMetersPerSecond = index == 0 && current.elapsedSeconds <= 0.000001
                ? std::min(segmentSpeed, std::max(kStartupRampMinimumSpeedMetersPerSecond,
                    segmentSpeed * kStartupRampSpeedRatio))
                : segmentSpeed;
        }
        if (shouldReplaceSpeed(next.speedMetersPerSecond)) {
            next.speedMetersPerSecond = segmentSpeed;
        }
    }
}

void stabilizeStartupSpeedJumps(std::vector<Sample> &samples,
                                std::optional<double> protectedElapsed) {
    if (samples.size() < 3) return;
    for (std::size_t index = 1; index + 1 < samples.size(); ++index) {
        const Sample &previous = samples[index - 1];
        Sample &current = samples[index];
        const Sample &next = samples[index + 1];
        if (protectedElapsed && current.elapsedSeconds >= *protectedElapsed) break;
        if (current.elapsedSeconds > kMaximumStartupPaceSmoothingElapsed
            || previous.hasSyntheticDistance || current.hasSyntheticDistance || next.hasSyntheticDistance
            || !current.speedMetersPerSecond || !finite(*current.speedMetersPerSecond)
            || !previous.distanceMeters || !current.distanceMeters || !next.distanceMeters) continue;
        const double previousSpan = current.elapsedSeconds - previous.elapsedSeconds;
        const double nextSpan = next.elapsedSeconds - current.elapsedSeconds;
        if (previousSpan <= 0.0 || nextSpan <= 0.0) continue;
        const double previousSpeed = (*current.distanceMeters - *previous.distanceMeters) / previousSpan;
        const double nextSpeed = (*next.distanceMeters - *current.distanceMeters) / nextSpan;
        if (previousSpeed < kMinimumMovingSpeedMetersPerSecond || nextSpeed < kMinimumMovingSpeedMetersPerSecond
            || std::max(previousSpeed, nextSpeed) / std::min(previousSpeed, nextSpeed) > kStartupSpeedJumpRatio) continue;
        const double distanceSpeed = (previousSpeed + nextSpeed) / 2.0;
        if (distanceSpeed > kMaximumPlausibleStartupSpeedMetersPerSecond) continue;
        const double speedRatio = std::max(*current.speedMetersPerSecond, distanceSpeed)
            / std::max(std::min(*current.speedMetersPerSecond, distanceSpeed), 0.000001);
        if (speedRatio >= kStartupSpeedJumpRatio) current.speedMetersPerSecond = distanceSpeed;
    }
}

struct StartupCatchUpCorrection {
    double stabilizationElapsed = 0.0;
    double targetSpeed = 0.0;
    double rampDuration = 0.0;
};

struct MotionResumptionCorrection {
    double anchorElapsed = 0.0;
    double stabilizationElapsed = 0.0;
    double baseSpeed = 0.0;
    double targetSpeed = 0.0;
    double rampDuration = 0.0;
};

double deviceSpeed(const Sample &sample) noexcept {
    return sample.speedMetersPerSecond && finite(*sample.speedMetersPerSecond)
        ? std::max(0.0, *sample.speedMetersPerSecond) : 0.0;
}

std::optional<double> plausibleStartupSpeed(const Sample &sample) noexcept {
    const double speed = deviceSpeed(sample);
    return speed >= kMinimumMovingSpeedMetersPerSecond ? std::optional<double>(speed) : std::nullopt;
}

std::optional<StartupCatchUpCorrection> startupCatchUpCorrection(const std::vector<Sample> &samples) {
    if (samples.size() < 4) {
        return std::nullopt;
    }
    const double firstElapsed = samples.front().elapsedSeconds;
    const auto moving = std::find_if(samples.begin(), samples.end(), [&](const Sample &sample) {
        return sample.elapsedSeconds - firstElapsed <= kMaximumStartupPaceSmoothingElapsed
            && plausibleStartupSpeed(sample).has_value();
    });
    if (moving == samples.end()) {
        return std::nullopt;
    }
    const std::size_t movingIndex = static_cast<std::size_t>(moving - samples.begin());
    std::optional<std::size_t> stabilizationIndex;
    for (std::size_t index = movingIndex + 1; index + 2 < samples.size()
         && samples[index].elapsedSeconds - firstElapsed <= kMaximumStartupPaceSmoothingElapsed; ++index) {
        const double current = deviceSpeed(samples[index]);
        const double next = deviceSpeed(samples[index + 1]);
        const double afterNext = deviceSpeed(samples[index + 2]);
        if (current >= kMinimumMovingSpeedMetersPerSecond
            && std::abs(next - current) <= kStartupStaleSpeedToleranceMetersPerSecond
            && std::abs(afterNext - next) <= kStartupStaleSpeedToleranceMetersPerSecond) {
            stabilizationIndex = index;
            break;
        }
    }
    if (!stabilizationIndex || std::any_of(samples.begin(), samples.begin() + *stabilizationIndex + 1,
            [](const Sample &sample) { return sample.hasSyntheticDistance; })) {
        return std::nullopt;
    }
    const double firstMovingSpeed = deviceSpeed(samples[movingIndex]);
    const double targetSpeed = deviceSpeed(samples[*stabilizationIndex]);
    const double stabilizationElapsed = samples[*stabilizationIndex].elapsedSeconds - firstElapsed;
    if (firstMovingSpeed < kMinimumMovingSpeedMetersPerSecond
        || targetSpeed < kMinimumMovingSpeedMetersPerSecond
        || targetSpeed > kMaximumPlausibleStartupSpeedMetersPerSecond || stabilizationElapsed <= 0.0
        || targetSpeed / firstMovingSpeed < kStartupSpeedJumpRatio) {
        return std::nullopt;
    }
    double previousSpeed = firstMovingSpeed;
    for (std::size_t index = 1; index <= *stabilizationIndex; ++index) {
        const Sample &before = samples[index - 1];
        const Sample &current = samples[index];
        const double activeSpan = current.elapsedSeconds - before.elapsedSeconds;
        if (before.isRecordingGap || current.isRecordingGap || activeSpan > kMaximumInterpolationGap)
            return std::nullopt;
        if (before.timestampUnixSeconds && current.timestampUnixSeconds
            && *current.timestampUnixSeconds - *before.timestampUnixSeconds > activeSpan + 0.001)
            return std::nullopt;
        if (index > movingIndex && activeSpan >= 1.0
            && before.speedMetersPerSecond == 0.0 && current.speedMetersPerSecond == 0.0
            && before.distanceMeters && current.distanceMeters
            && *current.distanceMeters - *before.distanceMeters <= kDistanceEpsilon) return std::nullopt;
        if (index <= movingIndex) continue;
        const double speed = deviceSpeed(samples[index]);
        if (speed < kMinimumMovingSpeedMetersPerSecond) {
            continue;
        }
        if (speed < previousSpeed - kStartupStaleSpeedToleranceMetersPerSecond) {
            return std::nullopt;
        }
        previousSpeed = speed;
    }
    bool distanceRunsAhead = false;
    for (std::size_t index = std::max<std::size_t>(movingIndex, 1); index <= *stabilizationIndex; ++index) {
        if (!plausibleStartupSpeed(samples[index])
            || !samples[index - 1].distanceMeters || !samples[index].distanceMeters) {
            continue;
        }
        const double deltaTime = samples[index].elapsedSeconds - samples[index - 1].elapsedSeconds;
        if (deltaTime > 0.0 && (*samples[index].distanceMeters - *samples[index - 1].distanceMeters) / deltaTime
                >= kStartupSpeedJumpRatio * deviceSpeed(samples[index])) {
            distanceRunsAhead = true;
            break;
        }
    }
    if (!distanceRunsAhead || !samples[*stabilizationIndex].distanceMeters) {
        return std::nullopt;
    }
    const double coveredDistance = *samples[*stabilizationIndex].distanceMeters
        - samples.front().distanceMeters.value_or(0.0);
    double speedIntegral = 0.0;
    for (std::size_t index = 1; index <= *stabilizationIndex; ++index) {
        const double deltaTime = samples[index].elapsedSeconds - samples[index - 1].elapsedSeconds;
        if (deltaTime > 0.0) {
            speedIntegral += (deviceSpeed(samples[index - 1]) + deviceSpeed(samples[index])) * deltaTime / 2.0;
        }
    }
    if (coveredDistance <= kDistanceEpsilon || coveredDistance <= kStartupCatchUpIntegralRatio * speedIntegral) {
        return std::nullopt;
    }
    const double exponent = 1.0 / kStartupPaceSmoothingExponent;
    const double coefficient = (targetSpeed - kStartupRampMinimumSpeedMetersPerSecond)
        * (1.0 - 1.0 / (exponent + 1.0));
    if (coefficient <= 0.0) {
        return std::nullopt;
    }
    const double rawDuration = (targetSpeed * stabilizationElapsed - coveredDistance) / coefficient;
    return StartupCatchUpCorrection{stabilizationElapsed, targetSpeed,
        std::min(std::max(rawDuration, kMinimumStartupCatchUpRampDuration), stabilizationElapsed)};
}

void applyDistanceRamp(std::vector<Sample> &samples, std::size_t anchorIndex,
                       std::size_t stabilizationIndex, double anchorElapsed,
                       double baseSpeed, double targetSpeed, double rampDuration) {
    if (anchorIndex >= stabilizationIndex || stabilizationIndex >= samples.size()) {
        return;
    }
    const double exponent = 1.0 / kStartupPaceSmoothingExponent;
    const auto ramp = [&](double elapsed) {
        const double time = elapsed - anchorElapsed;
        if (time <= 0.0) { return baseSpeed; }
        if (time >= rampDuration) { return targetSpeed; }
        return baseSpeed + (targetSpeed - baseSpeed) * std::pow(time / rampDuration, exponent);
    };
    samples[anchorIndex].speedMetersPerSecond = baseSpeed;
    for (std::size_t index = anchorIndex + 1; index < stabilizationIndex; ++index) {
        samples[index].speedMetersPerSecond = ramp(samples[index].elapsedSeconds);
    }
    if (!samples[anchorIndex].distanceMeters || !samples[stabilizationIndex].distanceMeters) {
        return;
    }
    const double anchorDistance = *samples[anchorIndex].distanceMeters;
    const double coveredDistance = *samples[stabilizationIndex].distanceMeters - anchorDistance;
    if (coveredDistance <= kDistanceEpsilon) {
        return;
    }
    std::vector<double> integrals(stabilizationIndex - anchorIndex + 1, 0.0);
    for (std::size_t offset = 1; offset < integrals.size(); ++offset) {
        const std::size_t index = anchorIndex + offset;
        const double deltaTime = samples[index].elapsedSeconds - samples[index - 1].elapsedSeconds;
        integrals[offset] = integrals[offset - 1];
        if (deltaTime > 0.0) {
            integrals[offset] += (deviceSpeed(samples[index - 1]) + deviceSpeed(samples[index])) * deltaTime / 2.0;
        }
    }
    if (integrals.back() <= kDistanceEpsilon) {
        return;
    }
    const double scale = coveredDistance / integrals.back();
    for (std::size_t offset = 1; offset + 1 < integrals.size(); ++offset) {
        samples[anchorIndex + offset].distanceMeters = anchorDistance + integrals[offset] * scale;
    }
}

void applyStartupCatchUp(std::vector<Sample> &samples, const StartupCatchUpCorrection &correction) {
    const auto stabilization = std::find_if(samples.begin(), samples.end(), [&](const Sample &sample) {
        return sample.elapsedSeconds >= correction.stabilizationElapsed - 0.000001;
    });
    if (stabilization == samples.end() || stabilization == samples.begin()) {
        return;
    }
    applyDistanceRamp(samples, 0, static_cast<std::size_t>(stabilization - samples.begin()),
        samples.front().elapsedSeconds, kStartupRampMinimumSpeedMetersPerSecond,
        correction.targetSpeed, correction.rampDuration);
}

// A FIT device can hold a speed value at either edge of an activity while the
// distance channel continues to advance.  Redraw only a stable plateau whose
// own >= 1 s distance segments prove a material contradiction, without mixed
// direction evidence.  In particular, never use inserted sub-second lap
// anchors as speed evidence.
bool hasEdgeDistanceEvidence(const std::vector<Sample> &samples, std::size_t start,
                             std::size_t end, double plateauSpeed) {
    if (start >= end || end >= samples.size() || !finite(plateauSpeed) || plateauSpeed <= 0.0) {
        return false;
    }
    if (std::any_of(samples.begin() + start, samples.begin() + end + 1,
            [](const Sample &sample) { return sample.hasSyntheticDistance; })) { return false; }
    bool hasFasterEvidence = false;
    bool hasSlowerEvidence = false;
    for (std::size_t index = start + 1; index <= end; ++index) {
        const Sample &previous = samples[index - 1];
        const Sample &current = samples[index];
        if (!previous.distanceMeters || !current.distanceMeters) {
            continue;
        }
        const double deltaTime = current.elapsedSeconds - previous.elapsedSeconds;
        if (!finite(deltaTime) || deltaTime < 0.999) {
            continue;
        }
        const double segmentSpeed = (*current.distanceMeters - *previous.distanceMeters) / deltaTime;
        if (!finite(segmentSpeed)) {
            continue;
        }
        if (segmentSpeed >= plateauSpeed * kStartupSpeedJumpRatio) {
            hasFasterEvidence = true;
        } else if (segmentSpeed <= plateauSpeed / kStartupSpeedJumpRatio) {
            hasSlowerEvidence = true;
        }
        if (hasFasterEvidence && hasSlowerEvidence) { return false; }
    }
    return hasFasterEvidence || hasSlowerEvidence;
}

// The final FIT record can contain distance and other channels while omitting
// speed.  Once distance proves that the activity is still moving, inherit the
// last trusted device speed instead of turning the derived tail into a sudden
// zero or a false end-of-activity slope.  Explicit zero remains a valid stop.
void compensateTrailingUnavailableSpeed(std::vector<Sample> &samples,
                                        const std::vector<Sample> &source) {
    if (samples.size() < 2 || source.size() < 2) {
        return;
    }

    const auto isTrustedSpeed = [](const Sample &sample) {
        return sample.speedMetersPerSecond
            && finite(*sample.speedMetersPerSecond)
            && *sample.speedMetersPerSecond >= kMinimumMovingSpeedMetersPerSecond;
    };
    auto trusted = source.end();
    while (trusted != source.begin()) {
        --trusted;
        if (isTrustedSpeed(*trusted)) {
            break;
        }
    }
    if (trusted == source.end() || !isTrustedSpeed(*trusted)
        || trusted + 1 == source.end()) {
        return;
    }

    const auto trailingBegin = trusted + 1;
    for (auto current = trailingBegin; current != source.end(); ++current) {
        if (current->isRecordingGap
            || current->elapsedSeconds - (current - 1)->elapsedSeconds > kMaximumInterpolationGap) {
            return;
        }
    }
    if (!std::all_of(trailingBegin, source.end(), [](const Sample &sample) {
            return isUnavailableSpeed(sample.speedMetersPerSecond);
        })) {
        return;
    }

    bool hasTrailingMotionEvidence = false;
    const Sample *previous = &*trusted;
    for (auto current = trailingBegin; current != source.end(); ++current) {
        const double deltaTime = current->elapsedSeconds - previous->elapsedSeconds;
        if (deltaTime >= 0.999
            && !previous->hasSyntheticDistance && !current->hasSyntheticDistance
            && previous->distanceMeters && current->distanceMeters
            && *current->distanceMeters - *previous->distanceMeters > kDistanceEpsilon) {
            hasTrailingMotionEvidence = true;
            break;
        }
        previous = &*current;
    }
    if (!hasTrailingMotionEvidence) {
        return;
    }

    const double trustedElapsed = trusted->elapsedSeconds;
    const double trustedSpeed = *trusted->speedMetersPerSecond;
    for (Sample &sample : samples) {
        if (sample.elapsedSeconds >= trustedElapsed - 0.0005) {
            sample.speedMetersPerSecond = trustedSpeed;
        }
    }
}

void interpolateEdgeSpeeds(std::vector<Sample> &samples, std::size_t start,
                           std::size_t target, double targetSpeed,
                           std::size_t replaceStart, std::size_t replaceEnd) {
    if (start >= target || target >= samples.size() || replaceStart > replaceEnd
        || replaceEnd >= samples.size() || !samples[start].speedMetersPerSecond
        || !finite(*samples[start].speedMetersPerSecond) || !finite(targetSpeed)) {
        return;
    }
    const double startElapsed = samples[start].elapsedSeconds;
    const double span = std::max(samples[target].elapsedSeconds - startElapsed, 0.000001);
    const double startSpeed = *samples[start].speedMetersPerSecond;
    for (std::size_t index = replaceStart; index <= replaceEnd; ++index) {
        const double progress = std::clamp((samples[index].elapsedSeconds - startElapsed) / span, 0.0, 1.0);
        samples[index].speedMetersPerSecond = startSpeed
            + (targetSpeed - startSpeed) * std::pow(progress, kStartupPaceSmoothingExponent);
    }
}

void smoothLeadingSpeedPlateaus(std::vector<Sample> &samples, std::size_t protectedStartIndex) {
    if (samples.size() < 3) {
        return;
    }
    const double firstElapsed = samples.front().elapsedSeconds;
    std::size_t index = 0;
    while (index < std::min(protectedStartIndex, samples.size() - 1)) {
        if (samples[index].elapsedSeconds - firstElapsed > kMaximumStartupPaceSmoothingElapsed) {
            break;
        }
        const double runSpeed = deviceSpeed(samples[index]);
        if (runSpeed <= 0.0) {
            ++index;
            continue;
        }
        const std::size_t runStart = index;
        std::size_t end = index;
        while (end + 1 < protectedStartIndex
               && samples[end + 1].elapsedSeconds - firstElapsed <= kMaximumStartupPaceSmoothingElapsed
               && std::abs(deviceSpeed(samples[end + 1]) - runSpeed)
                   <= kStartupStaleSpeedToleranceMetersPerSecond) {
            ++end;
        }
        index = std::max(end + 1, runStart + 1);
        if (end <= runStart || end + 1 >= samples.size()) {
            continue;
        }
        const double nextSpeed = deviceSpeed(samples[end + 1]);
        if (nextSpeed <= runSpeed + kStartupStaleSpeedToleranceMetersPerSecond) {
            continue;
        }
        const std::optional<double> distanceTarget = [&]() -> std::optional<double> {
            if (!samples[runStart].distanceMeters || !samples[end + 1].distanceMeters) {
                return std::nullopt;
            }
            const double duration = samples[end + 1].elapsedSeconds - samples[runStart].elapsedSeconds;
            const double distance = *samples[end + 1].distanceMeters - *samples[runStart].distanceMeters;
            if (!finite(duration) || !finite(distance) || duration <= 0.0 || distance <= kDistanceEpsilon) {
                return std::nullopt;
            }
            return distance / duration;
        }();
        const double targetSpeed = end + 1 >= protectedStartIndex
            ? nextSpeed : std::max(nextSpeed, distanceTarget.value_or(nextSpeed));
        if (!finite(targetSpeed) || targetSpeed < kMinimumMovingSpeedMetersPerSecond
            || targetSpeed > kMaximumPlausibleStartupSpeedMetersPerSecond) {
            continue;
        }
        const std::size_t replaceEnd = std::min(end, protectedStartIndex - 1);
        if (replaceEnd <= runStart) {
            continue;
        }
        interpolateEdgeSpeeds(samples, runStart, end + 1, targetSpeed, runStart + 1, replaceEnd);
    }
}

void smoothTrailingSpeedPlateau(std::vector<Sample> &samples) {
    if (samples.size() < 3
        || samples.back().elapsedSeconds - samples.front().elapsedSeconds <= kMaximumStartupPaceSmoothingElapsed) {
        return;
    }
    const double plateauSpeed = deviceSpeed(samples.back());
    if (plateauSpeed <= 0.0) {
        return;
    }
    std::size_t start = samples.size() - 1;
    while (start > 0
           && samples.back().elapsedSeconds - samples[start - 1].elapsedSeconds
               <= kMaximumStartupPaceSmoothingElapsed
           && std::abs(deviceSpeed(samples[start - 1]) - plateauSpeed)
               <= kStartupStaleSpeedToleranceMetersPerSecond) {
        --start;
    }
    if (start == 0 || start == samples.size() - 1
        || !samples[start - 1].distanceMeters || !samples.back().distanceMeters) {
        return;
    }
    const double duration = samples.back().elapsedSeconds - samples[start - 1].elapsedSeconds;
    const double distance = *samples.back().distanceMeters - *samples[start - 1].distanceMeters;
    if (!finite(duration) || !finite(distance) || duration <= 0.0 || distance <= kDistanceEpsilon) {
        return;
    }
    const double targetSpeed = distance / duration;
    if (!finite(targetSpeed) || targetSpeed < kMinimumMovingSpeedMetersPerSecond
        || targetSpeed > kMaximumPlausibleStartupSpeedMetersPerSecond
        || std::abs(targetSpeed - plateauSpeed) <= kStartupStaleSpeedToleranceMetersPerSecond
        || !hasEdgeDistanceEvidence(samples, start - 1, samples.size() - 1, plateauSpeed)) {
        return;
    }
    interpolateEdgeSpeeds(samples, start - 1, samples.size() - 1, targetSpeed,
        start, samples.size() - 1);
}

std::size_t protectedStartupIndex(const std::vector<Sample> &samples,
                                 std::optional<double> protectedElapsed) {
    const auto complete = std::find_if(samples.begin(), samples.end(), [&](const Sample &sample) {
        return protectedElapsed ? sample.elapsedSeconds >= *protectedElapsed :
            validPosition(sample) && deviceSpeed(sample) >= kMinimumMovingSpeedMetersPerSecond &&
            deviceSpeed(sample) <= kMaximumPlausibleStartupSpeedMetersPerSecond &&
            sample.heartRate.value_or(0) > 0;
    });
    return static_cast<std::size_t>(complete - samples.begin());
}

void smoothStartupPace(std::vector<Sample> &samples, std::optional<double> protectedElapsed) {
    if (samples.size() < 2 || samples.front().distanceMeters.value_or(0.0) > kDistanceEpsilon) return;
    // A series already moving without a complete GPS startup anchor may
    // contain an early standstill/resume. Do not redraw that quiet interval
    // as cumulative startup motion; preserve the pre-existing stop contract.
    if (!protectedElapsed && deviceSpeed(samples.front()) > kStartupRampMinimumSpeedMetersPerSecond * 2) return;
    const std::size_t protectedIndex = protectedStartupIndex(samples, protectedElapsed);
    if (protectedIndex == 0 || std::any_of(samples.begin(), samples.begin() + protectedIndex,
        [](const Sample &sample) { return sample.hasSyntheticDistance; })) return;
    bool apply = shouldReplaceSpeed(samples.front().speedMetersPerSecond);
    if (protectedIndex < samples.size()) {
        const double target = deviceSpeed(samples[protectedIndex]);
        for (std::size_t index = 0; index < std::min<std::size_t>(3, protectedIndex); ++index) {
            const double speed = deviceSpeed(samples[index]);
            if (speed >= kMinimumMovingSpeedMetersPerSecond && speed <= kMaximumPlausibleStartupSpeedMetersPerSecond
                && target >= kMinimumMovingSpeedMetersPerSecond && target <= kMaximumPlausibleStartupSpeedMetersPerSecond &&
                std::max(speed, target) / std::min(speed, target) >= kStartupSpeedJumpRatio) apply = true;
        }
    }
    std::optional<double> previousSpeed, previousCumulative;
    for (std::size_t index = 0; index < protectedIndex; ++index) {
        const Sample &sample = samples[index];
        const double elapsed = sample.elapsedSeconds - samples.front().elapsedSeconds;
        if (elapsed <= 0.0 || elapsed > kMaximumStartupPaceSmoothingElapsed ||
            sample.distanceMeters.value_or(0.0) <= kDistanceEpsilon || !sample.speedMetersPerSecond) continue;
        const double cumulative = *sample.distanceMeters / elapsed;
        if (!finite(cumulative) || cumulative < kMinimumMovingSpeedMetersPerSecond) continue;
        const double speed = *sample.speedMetersPerSecond;
        if (deviceSpeed(samples.front()) <= kStartupRampMinimumSpeedMetersPerSecond * 2 && speed / cumulative >= 2) apply = true;
        if (previousSpeed && previousCumulative &&
            std::abs(speed - *previousSpeed) <= kStartupStaleSpeedToleranceMetersPerSecond &&
            cumulative > *previousCumulative + kStartupStaleSpeedToleranceMetersPerSecond) apply = true;
        previousSpeed = speed;
        previousCumulative = cumulative;
    }
    if (!apply) return;
    std::optional<double> lastSpeed;
    std::optional<std::size_t> firstIndex;
    for (std::size_t index = 0; index < protectedIndex; ++index) {
        Sample &sample = samples[index];
        const double elapsed = sample.elapsedSeconds - samples.front().elapsedSeconds;
        if (elapsed <= 0.0 || elapsed > kMaximumStartupPaceSmoothingElapsed ||
            sample.distanceMeters.value_or(0.0) <= kDistanceEpsilon) continue;
        const double cumulative = *sample.distanceMeters / elapsed;
        if (!finite(cumulative) || cumulative < kMinimumMovingSpeedMetersPerSecond ||
            cumulative > kMaximumPlausibleStartupSpeedMetersPerSecond) continue;
        sample.speedMetersPerSecond = std::max(lastSpeed.value_or(kStartupRampMinimumSpeedMetersPerSecond), cumulative);
        lastSpeed = sample.speedMetersPerSecond;
        if (!firstIndex) firstIndex = index;
    }
    if (!firstIndex) return;
    const double target = *samples[*firstIndex].speedMetersPerSecond;
    const double start = std::min(target, std::max(kStartupRampMinimumSpeedMetersPerSecond, target * kStartupRampSpeedRatio));
    samples.front().speedMetersPerSecond = start;
    const double span = samples[*firstIndex].elapsedSeconds - samples.front().elapsedSeconds;
    for (std::size_t index = 1; index < *firstIndex; ++index) {
        const double progress = std::clamp((samples[index].elapsedSeconds - samples.front().elapsedSeconds) / span, 0.0, 1.0);
        samples[index].speedMetersPerSecond = start + (target - start) * std::pow(progress, kStartupPaceSmoothingExponent);
    }
}

void smoothEdgeSpeedPlateaus(std::vector<Sample> &samples, std::optional<double> protectedElapsed) {
    if (samples.size() < 3) return;
    smoothLeadingSpeedPlateaus(samples, protectedStartupIndex(samples, protectedElapsed));
    smoothTrailingSpeedPlateau(samples);
}

int startupCadence(double elapsedSeconds, double firstElapsed, double targetElapsed,
                   int targetCadence, const std::optional<StartupCatchUpCorrection> &catchUp) {
    double progress = 0.0;
    if (catchUp) {
        progress = (elapsedSeconds - firstElapsed) / catchUp->rampDuration;
        progress = std::pow(std::clamp(progress, 0.0, 1.0), 1.0 / kStartupPaceSmoothingExponent);
    } else {
        const double span = std::max(targetElapsed - firstElapsed, 0.000001);
        progress = std::clamp((elapsedSeconds - firstElapsed) / span, 0.0, 1.0);
    }
    return roundedCadence(static_cast<double>(targetCadence) * progress);
}

// The 1 s normalizer can preserve an initially missing cadence channel even
// after movement begins.  Once a real cadence arrives, fill only that wholly
// absent/zero startup prefix; a positive device reading is never redrawn.
void enrichStartupCadence(std::vector<Sample> &samples,
                          const std::vector<CaloriePoint> &caloriePoints,
                          const std::optional<StartupCatchUpCorrection> &catchUp) {
    if (samples.size() < 2) {
        return;
    }
    const auto target = std::find_if(samples.begin(), samples.end(), [](const Sample &sample) {
        return sample.cadence.value_or(0) > 0;
    });
    if (target == samples.begin() || target == samples.end()
        || target->elapsedSeconds <= samples.front().elapsedSeconds) {
        return;
    }
    if (!std::all_of(samples.begin(), target, [&](const Sample &sample) {
            return sample.cadence.value_or(0) <= 0 && sample.cadenceIsRPM == target->cadenceIsRPM;
        })) {
        return;
    }
    const int targetCadence = *target->cadence;
    const double firstElapsed = samples.front().elapsedSeconds;
    const double targetElapsed = target->elapsedSeconds;
    SessionData evidence;
    evidence.samples = samples;
    evidence.caloriePoints = caloriePoints;
    for (auto sample = samples.begin(); sample != target; ++sample) {
        sample->cadence = startupCadence(sample->elapsedSeconds, firstElapsed, targetElapsed,
            targetCadence, catchUp);
    }
    std::size_t sourceIndex = 0;
    bool inserted = false;
    for (double elapsed = firstElapsed + 1.0; elapsed < targetElapsed; elapsed += 1.0) {
        while (sourceIndex < evidence.samples.size()
               && evidence.samples[sourceIndex].elapsedSeconds < elapsed - 0.000001) ++sourceIndex;
        if (sourceIndex < evidence.samples.size()
            && std::abs(evidence.samples[sourceIndex].elapsedSeconds - elapsed) < 0.000001) continue;
        if (samples.size() >= kMaximumResampledSampleCount) {
            throw FITError(FITErrorKind::activityDurationLimitExceeded,
                "FIT activity exceeds the sample limit.");
        }
        Sample sample = sampleAt(evidence, elapsed);
        sample.cadence = startupCadence(elapsed, firstElapsed, targetElapsed, targetCadence, catchUp);
        samples.push_back(std::move(sample));
        inserted = true;
    }
    if (inserted) {
        std::stable_sort(samples.begin(), samples.end(), [](const Sample &lhs, const Sample &rhs) {
            if (lhs.elapsedSeconds == rhs.elapsedSeconds)
                return lhs.timestampUnixSeconds.value_or(0.0) < rhs.timestampUnixSeconds.value_or(0.0);
            return lhs.elapsedSeconds < rhs.elapsedSeconds;
        });
    }
}

void enrichStartupGroundContactTime(std::vector<Sample> &samples, const std::vector<Sample> &source) {
    const auto firstPositive = std::find_if(source.begin(), source.end(), [](const Sample &sample) {
        const auto value = sample.groundContactTimeMilliseconds;
        return value && std::isfinite(*value) && *value > 0;
    });
    if (firstPositive == source.end() || firstPositive == source.begin()
        || source.end() - firstPositive < 5
        || !std::all_of(source.begin(), firstPositive, [](const Sample &sample) {
            return !sample.groundContactTimeMilliseconds || *sample.groundContactTimeMilliseconds == 0;
        })) return;

    // shortcut: a local median estimates only sensor warm-up; a varying
    // estimate needs independently validated running-dynamics evidence.
    const auto referenceEnd = firstPositive + 5;
    if ((referenceEnd - 1)->elapsedSeconds - source.front().elapsedSeconds > 30
        || (referenceEnd - 1)->elapsedSeconds - firstPositive->elapsedSeconds > 10) return;
    std::vector<double> values;
    for (auto current = firstPositive; current != referenceEnd; ++current) {
        const auto value = current->groundContactTimeMilliseconds;
        if (!value || !std::isfinite(*value) || *value <= 0 || current->cadence.value_or(0) <= 0
            || !current->speedMetersPerSecond || !std::isfinite(*current->speedMetersPerSecond)
            || *current->speedMetersPerSecond < kMinimumMovingSpeedMetersPerSecond) return;
        values.push_back(*value);
    }
    for (auto current = source.begin(); current != referenceEnd; ++current) {
        if (current->isRecordingGap || current->cadenceIsRPM) return;
        if (current == source.begin()) continue;
        const double span = current->elapsedSeconds - (current - 1)->elapsedSeconds;
        if (span <= 0 || span > kMaximumInterpolationGap) return;
        if (current->timestampUnixSeconds && (current - 1)->timestampUnixSeconds
            && *current->timestampUnixSeconds - *(current - 1)->timestampUnixSeconds > span + 0.001) return;
    }
    std::sort(values.begin(), values.end());
    const double median = values[2];
    const auto stable = [&](const Sample &sample) {
        const double value = *sample.groundContactTimeMilliseconds;
        return value >= median * 0.8 && value <= median * 1.2;
    };
    if (std::count_if(firstPositive, referenceEnd, stable) < 4) return;
    double targetElapsed = firstPositive->elapsedSeconds;
    if (!stable(*firstPositive)) {
        const auto next = firstPositive + 1;
        const double ratio = *firstPositive->groundContactTimeMilliseconds / median;
        // Only a lone half-value with unchanged motion indicates sensor warm-up.
        if (ratio < 0.4 || ratio > 0.6 || next->elapsedSeconds - firstPositive->elapsedSeconds > 2
            || std::abs(*firstPositive->speedMetersPerSecond / *next->speedMetersPerSecond - 1) > 0.1
            || std::abs(double(*firstPositive->cadence) / double(*next->cadence) - 1) > 0.1
            || !std::all_of(next, referenceEnd, stable)) return;
        targetElapsed = next->elapsedSeconds;
    }
    bool estimatedFirstSecond = false;
    for (auto &sample : samples) {
        if (sample.elapsedSeconds >= targetElapsed) break;
        if (sample.isRecordingGap || sample.cadenceIsRPM || sample.cadence.value_or(0) <= 0
            || !sample.speedMetersPerSecond || !std::isfinite(*sample.speedMetersPerSecond)
            || *sample.speedMetersPerSecond < kMinimumMovingSpeedMetersPerSecond) continue;
        sample.groundContactTimeMilliseconds = median;
        if (sample.elapsedSeconds <= source.front().elapsedSeconds + 1) estimatedFirstSecond = true;
    }
    if (estimatedFirstSecond) {
        samples.front().groundContactTimeMilliseconds = 0;
        samples.front().startupGroundContactTimeRampTarget = median;
    }
}

std::vector<MotionResumptionCorrection> motionResumptionCorrections(const std::vector<Sample> &samples) {
    std::vector<MotionResumptionCorrection> corrections;
    if (samples.size() < 4) { return corrections; }
    const double firstElapsed = samples.front().elapsedSeconds;
    std::size_t index = 0;
    while (index < samples.size() && samples[index].elapsedSeconds - firstElapsed <= kMaximumStartupPaceSmoothingElapsed) {
        ++index;
    }
    while (index + 2 < samples.size()) {
        while (index < samples.size() && deviceSpeed(samples[index]) >= kResumptionQuietSpeedMetersPerSecond) { ++index; }
        if (index + 2 >= samples.size()) { break; }
        const std::size_t quietStart = index;
        while (index < samples.size() && deviceSpeed(samples[index]) < kResumptionQuietSpeedMetersPerSecond) { ++index; }
        if (index >= samples.size()) { break; }
        const std::size_t quietEnd = index - 1;
        if (samples[quietEnd].elapsedSeconds - samples[quietStart].elapsedSeconds < kResumptionMinimumQuietDuration) { continue; }
        std::optional<std::size_t> stabilization;
        for (std::size_t probe = index; probe + 2 < samples.size()
             && samples[probe].elapsedSeconds - samples[quietEnd].elapsedSeconds <= kMaximumStartupPaceSmoothingElapsed; ++probe) {
            const double a = deviceSpeed(samples[probe]);
            const double b = deviceSpeed(samples[probe + 1]);
            const double c = deviceSpeed(samples[probe + 2]);
            if (a >= kResumptionRunningSpeedFloorMetersPerSecond
                && std::abs(b - a) <= kStartupStaleSpeedToleranceMetersPerSecond
                && std::abs(c - b) <= kStartupStaleSpeedToleranceMetersPerSecond) { stabilization = probe; break; }
        }
        if (!stabilization) { continue; }
        const double targetSpeed = deviceSpeed(samples[*stabilization]);
        if (targetSpeed > kMaximumPlausibleStartupSpeedMetersPerSecond) { continue; }
        const double persistenceEnd = samples[*stabilization].elapsedSeconds + kResumptionPlateauPersistenceDuration;
        if (samples.back().elapsedSeconds < persistenceEnd) { continue; }
        bool persistent = true;
        for (std::size_t probe = *stabilization; probe < samples.size() && samples[probe].elapsedSeconds <= persistenceEnd; ++probe) {
            if (deviceSpeed(samples[probe]) < targetSpeed * 0.8) { persistent = false; break; }
        }
        if (!persistent) { continue; }
        std::size_t anchor = quietEnd;
        while (anchor > quietStart && samples[anchor - 1].distanceMeters && samples[anchor].distanceMeters) {
            const double dt = samples[anchor].elapsedSeconds - samples[anchor - 1].elapsedSeconds;
            if (dt <= 0.0 || (*samples[anchor].distanceMeters - *samples[anchor - 1].distanceMeters) / dt
                    < kResumptionQuietSegmentSpeedMetersPerSecond) { break; }
            --anchor;
        }
        const double window = samples[*stabilization].elapsedSeconds - samples[anchor].elapsedSeconds;
        if (std::any_of(samples.begin() + anchor, samples.begin() + *stabilization + 1,
                [](const Sample &sample) { return sample.hasSyntheticDistance; })) { continue; }
        const double baseSpeed = std::max(deviceSpeed(samples[anchor]), kStartupRampMinimumSpeedMetersPerSecond);
        if (window <= 1.0 || window > kMaximumStartupPaceSmoothingElapsed * 2.0
            || targetSpeed / std::max(baseSpeed, kMinimumMovingSpeedMetersPerSecond) < kStartupSpeedJumpRatio) { continue; }
        double previousSpeed = 0.0;
        bool monotone = true;
        for (std::size_t probe = anchor + 1; probe <= *stabilization; ++probe) {
            const double speed = deviceSpeed(samples[probe]);
            if (speed < kMinimumMovingSpeedMetersPerSecond) { continue; }
            if (speed < previousSpeed - kStartupStaleSpeedToleranceMetersPerSecond) {
                monotone = false;
                break;
            }
            previousSpeed = speed;
        }
        if (!monotone) { continue; }
        bool evidence = false;
        double integral = 0.0;
        for (std::size_t probe = anchor + 1; probe <= *stabilization; ++probe) {
            const double dt = samples[probe].elapsedSeconds - samples[probe - 1].elapsedSeconds;
            integral += std::max(0.0, dt) * (deviceSpeed(samples[probe - 1]) + deviceSpeed(samples[probe])) / 2.0;
            if (dt > 0.0 && samples[probe - 1].distanceMeters && samples[probe].distanceMeters
                && (*samples[probe].distanceMeters - *samples[probe - 1].distanceMeters) / dt
                    >= kStartupSpeedJumpRatio * std::max(deviceSpeed(samples[probe]), kMinimumMovingSpeedMetersPerSecond)
            ) {
                if (!samples[probe].cadenceIsRPM
                    && samples[probe].cadence.value_or(0) >= kResumptionRunningCadenceStepsPerMinute) {
                    evidence = true;
                } else {
                    const double horizon = samples[probe].elapsedSeconds + 3.0;
                    std::size_t follower = probe;
                    while (follower + 1 < samples.size() && samples[follower + 1].elapsedSeconds <= horizon) {
                        ++follower;
                    }
                    if (follower > probe && samples[follower].distanceMeters && samples[probe].distanceMeters
                        && samples[follower].elapsedSeconds > samples[probe].elapsedSeconds
                        && (*samples[follower].distanceMeters - *samples[probe].distanceMeters)
                            / (samples[follower].elapsedSeconds - samples[probe].elapsedSeconds)
                            >= kResumptionRunningSpeedFloorMetersPerSecond) {
                        evidence = true;
                    }
                }
            }
        }
        const double covered = samples[anchor].distanceMeters && samples[*stabilization].distanceMeters
            ? *samples[*stabilization].distanceMeters - *samples[anchor].distanceMeters : 0.0;
        if (!evidence || covered <= kDistanceEpsilon || covered <= kStartupCatchUpIntegralRatio * integral) { continue; }
        const double exponent = 1.0 / kStartupPaceSmoothingExponent;
        const double coefficient = (targetSpeed - baseSpeed) * (1.0 - 1.0 / (exponent + 1.0));
        if (coefficient <= 0.0) { continue; }
        const double rampDuration = std::min(std::max((targetSpeed * window - covered) / coefficient,
            kMinimumStartupCatchUpRampDuration), window);
        corrections.push_back({samples[anchor].elapsedSeconds, samples[*stabilization].elapsedSeconds,
            baseSpeed, targetSpeed, rampDuration});
        index = *stabilization + 1;
    }
    return corrections;
}

void trimIncompleteTailAndInherit(std::vector<Sample> &samples, Cooldown &cooldown) {
    if (samples.size() < 2) { return; }
    const auto recordedCount = static_cast<std::size_t>(std::count_if(
        samples.begin(), samples.end(), [](const Sample &sample) { return !sample.isRecordingGap; }));
    const std::size_t threshold = std::max<std::size_t>(1, (recordedCount + 1) / 2);
    const auto count = [&](const auto &predicate) { return static_cast<std::size_t>(std::count_if(samples.begin(), samples.end(), predicate)); };
    const bool needsPosition = count([](const Sample &sample) { return sample.latitude && sample.longitude; }) >= threshold;
    const bool needsHeartRate = count([](const Sample &sample) { return sample.heartRate.has_value(); }) >= threshold;
    const bool needsCadence = count([](const Sample &sample) { return sample.cadence.has_value(); }) >= threshold;
    const bool needsDistance = count([](const Sample &sample) { return sample.distanceMeters && finite(*sample.distanceMeters); }) >= threshold;
    const bool needsSpeed = count([](const Sample &sample) { return sample.speedMetersPerSecond && finite(*sample.speedMetersPerSecond); }) >= threshold;
    if (!needsPosition && !needsHeartRate && !needsCadence && !needsDistance && !needsSpeed) { return; }
    const auto complete = [&](const Sample &sample) {
        return (!needsPosition || (sample.latitude && sample.longitude))
            && (!needsHeartRate || sample.heartRate) && (!needsCadence || sample.cadence)
            && (!needsDistance || (sample.distanceMeters && finite(*sample.distanceMeters)))
            && (!needsSpeed || (sample.speedMetersPerSecond && finite(*sample.speedMetersPerSecond)));
    };
    while (samples.size() > 1 && !complete(samples.back())) {
        const Sample &tail = samples.back();
        bool moving = !tail.isRecordingGap && deviceSpeed(tail) >= kMinimumMovingSpeedMetersPerSecond;
        if (!moving && !tail.isRecordingGap && tail.distanceMeters) {
            const auto previous = std::find_if(samples.rbegin() + 1, samples.rend(), [](const Sample &sample) {
                return !sample.isRecordingGap && sample.distanceMeters.has_value();
            });
            moving = previous != samples.rend()
                && *tail.distanceMeters - *previous->distanceMeters > kDistanceEpsilon;
        }
        if (moving) { break; }
        // Never extend the tail using interpolated values from an empty trailer.
        if (cooldown.lastReading && tail.elapsedSeconds <= *cooldown.lastReading &&
            (cooldown.readings.empty() || tail.elapsedSeconds < cooldown.readings.back().elapsedSeconds)) {
            cooldown.readings.push_back(std::move(samples.back()));
        }
        samples.pop_back();
    }
    for (auto field : {&Sample::heartRate, &Sample::cadence}) {
        auto last = samples.end();
        while (last != samples.begin()) {
            --last;
            if ((*last).*field) { break; }
        }
        if (!((*last).*field)) { continue; }
        for (auto current = last + 1; current != samples.end(); ++current) {
            if (current->isRecordingGap
                || current->elapsedSeconds - last->elapsedSeconds > kMaximumInterpolationGap) { break; }
            if (field == &Sample::cadence && current->cadenceIsRPM != last->cadenceIsRPM) { break; }
            (*current).*field = (*last).*field;
        }
    }
}

void Cooldown::restore(SessionData &data) {
    if (readings.empty()) return;
    std::reverse(readings.begin(), readings.end());
    auto &samples = data.samples;
    const auto originalSize = samples.size();
    const auto earlier = [](const Sample &a, const Sample &b) { return a.elapsedSeconds < b.elapsedSeconds; };
    const auto first = std::lower_bound(samples.begin(), samples.end(), readings.front(), earlier);
    auto reading = readings.begin();
    for (auto point = first; point != samples.end(); ++point) {
        // Summary and fractional lap anchors retain their distances and times.
        // Their copied sensor fields must not jump back to pre-cooldown values.
        while (reading + 1 != readings.end() && !earlier(*point, *(reading + 1))) ++reading;
        if (point->isRecordingGap || reading->isRecordingGap) {
            if (point->elapsedSeconds == reading->elapsedSeconds) *point = *reading;
            continue;
        }
        point->heartRate = reading->heartRate;
        point->powerWatts = reading->powerWatts;
        point->strydPowerWatts = reading->strydPowerWatts;
        point->cadence = reading->cadence;
        point->cadenceIsRPM = reading->cadenceIsRPM;
    }
    // Restore points omitted entirely, without duplicating existing anchors.
    auto index = static_cast<std::size_t>(first - samples.begin());
    for (auto &sample : readings) {
        while (index < originalSize && earlier(samples[index], sample)) ++index;
        if (index < originalSize && samples[index].elapsedSeconds == sample.elapsedSeconds) continue;
        if (samples.size() >= kMaximumResampledSampleCount) {
            throw FITError(FITErrorKind::activityDurationLimitExceeded, "FIT activity exceeds the sample limit.");
        }
        if (sample.distanceMeters) {
            if (index > 0 && samples[index - 1].distanceMeters)
                sample.distanceMeters = std::max(*sample.distanceMeters, *samples[index - 1].distanceMeters);
            if (index < originalSize && samples[index].distanceMeters)
                sample.distanceMeters = std::min(*sample.distanceMeters, *samples[index].distanceMeters);
        }
        samples.push_back(std::move(sample));
    }
    std::inplace_merge(samples.begin(), samples.begin() + originalSize, samples.end(), earlier);
    data.durationSeconds = samples.back().elapsedSeconds;
    rebuildSessionViews(data);
}

void enrichTotalAscent(std::vector<Sample> &samples) {
    const bool hasAltitude = std::any_of(samples.begin(), samples.end(), [](const Sample &sample) {
        const auto altitude = sample.sourceAltitudeMeters ? sample.sourceAltitudeMeters : sample.altitudeMeters;
        return altitude && finite(*altitude);
    });
    if (!hasAltitude) {
        return;
    }
    std::optional<double> referenceAltitude;
    double totalAscent = 0.0;
    for (Sample &sample : samples) {
        if (sample.isRecordingGap) {
            referenceAltitude.reset();
            continue;
        }
        const auto altitude = sample.sourceAltitudeMeters ? sample.sourceAltitudeMeters : sample.altitudeMeters;
        if (altitude && finite(*altitude)) {
            if (referenceAltitude) {
                const double delta = *altitude - *referenceAltitude;
                if (delta >= kMinimumAscentDeltaMeters - 1e-9) {
                    totalAscent += delta;
                    referenceAltitude = altitude;
                } else if (delta < -1e-9) {
                    referenceAltitude = altitude;
                }
            } else {
                referenceAltitude = altitude;
            }
        }
        sample.totalAscentMeters = totalAscent;
    }
}

// COROS whole-metre readings need bounded display smoothing. Keep the source
// altitude and ascent intact; snapshots and profiles share the same display
// altitude, without bridging pauses or gaps.
void smoothQuantizedAltitudeDisplay(SessionData &data) {
    auto &samples = data.samples;
    if (samples.size() < 3) return;
    std::vector<std::optional<double>> source;
    source.reserve(samples.size());
    std::size_t finiteCount = 0;
    std::size_t wholeMeterCount = 0;
    for (const Sample &sample : samples) {
        const auto altitude = sample.sourceAltitudeMeters ? sample.sourceAltitudeMeters : sample.altitudeMeters;
        source.push_back(altitude);
        if (altitude && finite(*altitude)) {
            ++finiteCount;
            if (std::abs(*altitude - std::round(*altitude)) < 0.000001) ++wholeMeterCount;
        }
    }
    if (finiteCount < 3 || static_cast<double>(wholeMeterCount) / static_cast<double>(finiteCount) < 0.9) return;
    std::vector<std::pair<std::size_t, std::size_t>> segments;
    std::optional<std::size_t> segmentStart;
    for (std::size_t index = 0; index < samples.size(); ++index) {
        if (!source[index] || !finite(*source[index])) {
            if (segmentStart && *segmentStart < index) segments.emplace_back(*segmentStart, index);
            segmentStart.reset();
            continue;
        }
        if (!segmentStart || index == 0) {
            segmentStart = index;
            continue;
        }
        if (samples[index - 1].altitudeSmoothingSegmentIndex != samples[index].altitudeSmoothingSegmentIndex
            || samples[index].elapsedSeconds - samples[index - 1].elapsedSeconds > 2.0) {
            segments.emplace_back(*segmentStart, index);
            segmentStart = index;
        }
    }
    if (segmentStart && *segmentStart < samples.size()) segments.emplace_back(*segmentStart, samples.size());
    for (std::size_t index = 0; index < samples.size(); ++index) {
        if (source[index] && finite(*source[index])) samples[index].sourceAltitudeMeters = source[index];
    }
    constexpr double halfWindow = 4.0;
    constexpr std::size_t maximumNeighborsPerSide = 64;
    for (const auto &[start, end] : segments) {
        if (end - start < 3) continue;
        for (std::size_t index = start + 1; index + 1 < end; ++index) {
            const double rawAltitude = *source[index];
            const double centerElapsed = samples[index].elapsedSeconds;
            double weightedAltitude = rawAltitude * (halfWindow + 1.0);
            double totalWeight = halfWindow + 1.0;
            std::size_t neighborCount = 0;
            for (std::size_t cursor = index; cursor > start && neighborCount < maximumNeighborsPerSide;) {
                --cursor;
                const double distance = centerElapsed - samples[cursor].elapsedSeconds;
                if (distance > halfWindow) break;
                if (source[cursor]) {
                    const double weight = halfWindow + 1.0 - distance;
                    weightedAltitude += *source[cursor] * weight;
                    totalWeight += weight;
                }
                ++neighborCount;
            }
            neighborCount = 0;
            for (std::size_t cursor = index + 1; cursor < end && neighborCount < maximumNeighborsPerSide; ++cursor) {
                const double distance = samples[cursor].elapsedSeconds - centerElapsed;
                if (distance > halfWindow) break;
                if (source[cursor]) {
                    const double weight = halfWindow + 1.0 - distance;
                    weightedAltitude += *source[cursor] * weight;
                    totalWeight += weight;
                }
                ++neighborCount;
            }
            samples[index].altitudeMeters = std::clamp(weightedAltitude / totalWeight,
                rawAltitude - 0.5, rawAltitude + 0.5);
        }
    }
    rebuildSessionViews(data);
}

RTOAltitudePointV2 makeAltitudePoint(const Sample &sample, double wallStartUnixSeconds) {
    RTOAltitudePointV2 point{};
    point.wall_elapsed_seconds = std::max(0.0,
        sample.timestampUnixSeconds.value_or(wallStartUnixSeconds) - wallStartUnixSeconds);
    point.active_elapsed_seconds = std::max(0.0, sample.elapsedSeconds);
    const auto altitude = sample.altitudeMeters;
    if (altitude) {
        point.altitude_m = *altitude;
        point.valid_fields |= RTO_ALTITUDE_POINT_V2_VALID_ALTITUDE_M;
    }
    if (sample.distanceMeters) {
        point.distance_m = *sample.distanceMeters;
        point.valid_fields |= RTO_ALTITUDE_POINT_V2_VALID_DISTANCE_M;
    }
    return point;
}

void rebuildSessionViews(SessionData &data) {
    data.routePoints.clear();
    data.altitudePoints.clear();
    data.availableFields = RTO_VALID_ELAPSED_SECONDS;
    if (!data.weatherTemperatures.empty()) data.availableFields |= RTO_VALID_TEMPERATURE_CELSIUS;
    if (!data.weatherHumidities.empty()) data.availableFields |= RTO_VALID_FIT_HUMIDITY_PERCENT;
    if (data.samples.empty()) {
        data.durationSeconds = 0.0;
        data.wallDurationSeconds = 0.0;
        return;
    }
    const auto firstDated = std::find_if(data.samples.begin(), data.samples.end(), [](const Sample &sample) {
        return sample.timestampUnixSeconds.has_value();
    });
    const double wallStart = firstDated != data.samples.end()
        ? *firstDated->timestampUnixSeconds - firstDated->elapsedSeconds : 0.0;
    double previousWall = 0.0;
    auto pause = data.timerPauses.begin();
    bool nextBoundaryIsEnd = false;
    const TimerPause *terminalPause = !data.timerPauses.empty() && data.timerPauses.back().isTerminal
        ? &data.timerPauses.back() : nullptr;
    for (const Sample &sample : data.samples) {
        addAvailableFields(sample, data.availableFields);
        if (validPosition(sample)) {
            data.routePoints.push_back({sample.elapsedSeconds, *sample.latitude, *sample.longitude});
        }
        RTOAltitudePointV2 point = makeAltitudePoint(sample, wallStart);
        point.wall_elapsed_seconds = sample.timestampUnixSeconds
            ? std::max(previousWall, point.wall_elapsed_seconds) : sample.elapsedSeconds;
        if (terminalPause && sample.elapsedSeconds == terminalPause->activeElapsedSeconds) {
            point.wall_elapsed_seconds = std::max(previousWall,
                std::min(point.wall_elapsed_seconds, terminalPause->endUnixSeconds - wallStart));
        }
        bool hasTimerBoundary = false;
        while (pause != data.timerPauses.end()) {
            const double boundaryWall =
                (nextBoundaryIsEnd ? pause->endUnixSeconds : pause->stopUnixSeconds) - wallStart;
            if (boundaryWall > point.wall_elapsed_seconds) break;
            if (!data.altitudePoints.empty() && boundaryWall >= previousWall) {
                hasTimerBoundary = true;
                if (boundaryWall > data.altitudePoints.back().wall_elapsed_seconds
                    && boundaryWall < point.wall_elapsed_seconds) {
                    auto boundary = makeAltitudePoint(sampleAt(data, pause->activeElapsedSeconds), wallStart);
                    boundary.wall_elapsed_seconds = boundaryWall;
                    data.altitudePoints.push_back(boundary);
                }
            }
            if (nextBoundaryIsEnd) ++pause;
            nextBoundaryIsEnd = !nextBoundaryIsEnd;
        }
        // Preserve inferred pauses for value series without native timer events.
        if (!hasTimerBoundary && !nextBoundaryIsEnd && !data.altitudePoints.empty()) {
            const auto &previous = data.altitudePoints.back();
            const double activeDelta = std::max(0.0, point.active_elapsed_seconds - previous.active_elapsed_seconds);
            const double pauseEndWall = point.wall_elapsed_seconds - activeDelta;
            if (pauseEndWall > previous.wall_elapsed_seconds + 0.000001) {
                auto held = previous;
                held.wall_elapsed_seconds = pauseEndWall;
                data.altitudePoints.push_back(held);
            }
        }
        data.altitudePoints.push_back(point);
        previousWall = point.wall_elapsed_seconds;
    }
    if (terminalPause && data.samples.back().elapsedSeconds == terminalPause->activeElapsedSeconds) {
        const double endWall = terminalPause->endUnixSeconds - wallStart;
        if (endWall > previousWall) {
            // Samples at the same active time retain the stop-side telemetry.
            auto held = data.altitudePoints.back();
            held.wall_elapsed_seconds = endWall;
            data.altitudePoints.push_back(held);
            previousWall = endWall;
        }
    }
    data.wallDurationSeconds = std::max(data.durationSeconds, previousWall);
}

void normalizeSessionData(SessionData &data, bool estimateStartupContactTime, Cooldown &cooldown) {
    if (data.samples.empty()) { rebuildSessionViews(data); return; }
    if (!finite(data.durationSeconds)
        || data.durationSeconds > kMaximumTimelineDurationSeconds) {
        throw FITError(FITErrorKind::activityDurationLimitExceeded,
            "FIT activity duration exceeds the timeline limit.");
    }
    const std::vector<Sample> source = data.samples;
    normalizeDistance(data.samples);
    const auto startupComplete = protectedStartupIndex(data.samples, std::nullopt);
    const std::optional<double> protectedElapsed = startupComplete < data.samples.size()
        ? std::optional<double>(data.samples[startupComplete].elapsedSeconds) : std::nullopt;
    const std::optional<StartupCatchUpCorrection> startupCatchUp = startupCatchUpCorrection(data.samples);
    const std::vector<MotionResumptionCorrection> resumptions = motionResumptionCorrections(data.samples);
    enrichDistanceDerivedSpeed(data.samples);
    stabilizeStartupSpeedJumps(data.samples, protectedElapsed);
    std::vector<Sample> resampled;
    resampled.reserve(std::min<std::size_t>(kMaximumResampledSampleCount,
        data.samples.size() + static_cast<std::size_t>(std::floor(data.durationSeconds))));
    const auto append = [&](Sample sample) {
        if (resampled.size() >= kMaximumResampledSampleCount) {
            throw FITError(FITErrorKind::activityDurationLimitExceeded,
                "FIT activity exceeds the sample limit.");
        }
        resampled.push_back(std::move(sample));
    };
    // Retain original stop-side and fractional anchor samples. Resampling from
    // a global integer grid loses the left endpoint of a timer pause.
    for (std::size_t index = 0; index + 1 < data.samples.size(); ++index) {
        const Sample &current = data.samples[index];
        const Sample &next = data.samples[index + 1];
        if (resampled.empty() || resampled.back().elapsedSeconds != current.elapsedSeconds) append(current);
        for (double elapsed = current.elapsedSeconds + 1.0; elapsed < next.elapsedSeconds; elapsed += 1.0) {
            append(sampleAt(data, elapsed));
        }
    }
    if (resampled.empty() || resampled.back().elapsedSeconds != data.samples.back().elapsedSeconds) {
        append(data.samples.back());
    }
    if (startupCatchUp) {
        applyStartupCatchUp(resampled, *startupCatchUp);
    } else {
        smoothStartupPace(resampled, protectedElapsed);
    }
    for (const MotionResumptionCorrection &correction : resumptions) {
        const auto anchorAfter = std::upper_bound(resampled.begin(), resampled.end(), correction.anchorElapsed + 0.0005,
            [](double elapsed, const Sample &sample) {
                return elapsed < sample.elapsedSeconds;
            });
        const auto stabilization = std::lower_bound(resampled.begin(), resampled.end(),
            correction.stabilizationElapsed - 0.0005,
            [](const Sample &sample, double elapsed) { return sample.elapsedSeconds < elapsed; });
        if (anchorAfter != resampled.begin() && stabilization != resampled.end()) {
            const auto anchor = anchorAfter - 1;
            if (anchor >= stabilization) { continue; }
            applyDistanceRamp(resampled, static_cast<std::size_t>(anchor - resampled.begin()),
                static_cast<std::size_t>(stabilization - resampled.begin()), correction.anchorElapsed,
                correction.baseSpeed, correction.targetSpeed, correction.rampDuration);
        }
    }
    smoothEdgeSpeedPlateaus(resampled, protectedElapsed);
    compensateTrailingUnavailableSpeed(resampled, source);
    enrichStartupCadence(resampled, data.caloriePoints, startupCatchUp);
    if (estimateStartupContactTime) enrichStartupGroundContactTime(resampled, source);
    enrichTotalAscent(resampled);
    for (Sample &sample : resampled) {
        if (!sample.isRecordingGap) { continue; }
        Sample gap;
        gap.elapsedSeconds = sample.elapsedSeconds;
        gap.timestampUnixSeconds = sample.timestampUnixSeconds;
        gap.isRecordingGap = true;
        sample = std::move(gap);
    }
    trimIncompleteTailAndInherit(resampled, cooldown);
    if (resampled.empty()) {
        throw FITError(FITErrorKind::noRecordMessages,
            "FIT contains no usable telemetry records.");
    }
    // Tail trimming is part of the normalized series contract.  Keep the
    // public duration and the subsequent wall-time/altitude timeline aligned
    // with the retained last sample rather than the pre-trim raw record tail.
    data.durationSeconds = resampled.back().elapsedSeconds;

    data.samples = std::move(resampled);
    for (Sample &sample : data.samples) {
        if (!sample.isRecordingGap) {
            if (const auto calories = caloriesAt(data.caloriePoints, sample.elapsedSeconds))
                sample.totalCalories = calories;
        }
    }
    rebuildSessionViews(data);
}

template <typename Snapshot>
void initializeSnapshot(Snapshot *snapshot, std::uint32_t version) noexcept {
    std::memset(snapshot, 0, sizeof(*snapshot));
    snapshot->abi_version = version;
    snapshot->struct_size = sizeof(*snapshot);
}

template <typename Snapshot>
void writeCommonSnapshotFields(Snapshot *snapshot, const ResolvedSample &sample,
                               std::uint64_t &validFields) noexcept {
    snapshot->elapsed_seconds = sample.elapsedSeconds;
    validFields = RTO_VALID_ELAPSED_SECONDS;
    if (sample.speedMetersPerSecond) {
        snapshot->speed_mps = *sample.speedMetersPerSecond;
        validFields |= RTO_VALID_SPEED_MPS;
    }
    if (sample.distanceMeters) {
        snapshot->distance_m = *sample.distanceMeters;
        validFields |= RTO_VALID_DISTANCE_M;
    }
    Sample position;
    position.latitude = sample.latitude;
    position.longitude = sample.longitude;
    if (validPosition(position)) {
        snapshot->latitude = *sample.latitude;
        snapshot->longitude = *sample.longitude;
        validFields |= RTO_VALID_LATITUDE | RTO_VALID_LONGITUDE;
    }
    if (sample.altitudeMeters) {
        snapshot->altitude_m = *sample.altitudeMeters;
        validFields |= RTO_VALID_ALTITUDE_M;
    }
    if (sample.totalAscentMeters) {
        snapshot->total_ascent_m = *sample.totalAscentMeters;
        validFields |= RTO_VALID_TOTAL_ASCENT_M;
    }
    if (sample.heartRate) {
        snapshot->heart_rate_bpm = *sample.heartRate;
        validFields |= RTO_VALID_HEART_RATE_BPM;
    }
    if (sample.cadence) {
        snapshot->cadence_spm = *sample.cadence;
        validFields |= sample.cadenceIsRPM ? RTO_VALID_CADENCE_RPM : RTO_VALID_CADENCE_SPM;
    }
    if (sample.powerWatts) {
        snapshot->power_watts = *sample.powerWatts;
        validFields |= RTO_VALID_POWER_WATTS;
    }
}

void fillSensorGap(const std::vector<SensorGap> &gaps, double wall, double duration,
                   std::optional<int> &reading) noexcept {
    const auto it = std::lower_bound(gaps.begin(), gaps.end(), wall,
        [](const SensorGap &gap, double time) { return gap.endWall < time; });
    if (it == gaps.end() || wall <= it->beginWall || wall >= it->endWall || it->endWall > duration) return;
    const double span = it->endWall - it->beginWall;
    const double x = (wall - it->beginWall) / span;
    const double value = it->from + (it->to - it->from) * (x * x * (3 - 2 * x))
        + span * x * (1 - x) * ((1 - x) * it->beginSlope - x * it->endSlope);
    reading = static_cast<int>(std::lround(value));
}

void applyPauseReading(const SessionData &data, double wall, ResolvedSample &out) noexcept {
    const auto &readings = data.pauseReadings;
    if (readings.empty() || out.isRecordingGap) return;
    const auto it = std::upper_bound(readings.begin(), readings.end(), wall,
        [](double t, const PauseReading &p) { return t < p.beginWall; });
    if (it == readings.begin()) return;
    const auto &interval = *(it - 1);
    // A final start/stop pair can land beyond the normalized recording.
    // Leave that tail untouched when there is no playable restart.
    if (wall <= interval.beginWall || wall >= interval.endWall
        || interval.endWall > data.wallDurationSeconds) return;
    const auto &last = interval.reading;
    const Sample missing{};
    const auto &record = out.elapsedSeconds - last.elapsedSeconds <= kMaximumInterpolationGap
        ? last : missing;
    // Keep the original time, distance, calorie and elevation anchors.
    out.latitude = record.latitude;
    out.longitude = record.longitude;
    out.heartRate = record.heartRate;
    out.cadence = record.cadence;
    out.cadenceIsRPM = record.cadenceIsRPM;
    out.speedMetersPerSecond = record.speedMetersPerSecond;
    out.powerWatts = record.powerWatts;
    out.strydPowerWatts = record.strydPowerWatts;
    out.verticalOscillationCentimeters = record.verticalOscillationCentimeters;
    out.groundContactTimeMilliseconds = record.groundContactTimeMilliseconds;
    out.groundContactTimePercent = record.groundContactTimePercent;
    out.groundContactTimeBalancePercent = record.groundContactTimeBalancePercent;
    out.verticalRatioPercent = record.verticalRatioPercent;
    out.respirationRateBreathsPerMinute = record.respirationRateBreathsPerMinute;
    out.stepSpeedLossPercent = record.stepSpeedLossPercent;
    out.formPowerWatts = record.formPowerWatts;
    out.airPowerWatts = record.airPowerWatts;
    out.legSpringStiffnessKilonewtonsPerMeter = record.legSpringStiffnessKilonewtonsPerMeter;
    out.stepLengthMeters = record.stepLengthMeters;
    out.temperatureCelsius = record.temperatureCelsius;
    out.strydTemperatureCelsius = record.strydTemperatureCelsius;
    out.strydHumidityPercent = record.strydHumidityPercent;
}

template <typename Point>
bool validateCopyRequest(const RTOTelemetrySession *session, Point *outPoints,
                         std::size_t capacity, std::size_t *outCount,
                         std::size_t total, RTOCoreErrorV1 *outError,
                         const char *message) noexcept {
    initializeError(outError);
    if (!session || !outCount) {
        writeError(outError, RTO_CORE_ERROR_INVALID_ARGUMENT, "Invalid point request.");
        return false;
    }
    *outCount = total;
    if (total != 0 && (!outPoints || capacity < total)) {
        writeError(outError, RTO_CORE_ERROR_INVALID_ARGUMENT, message);
        return false;
    }
    return true;
}

} // namespace

struct RTOTelemetrySession {
    explicit RTOTelemetrySession(SessionData sessionData)
        : data(std::move(sessionData)) {}

    std::atomic<std::size_t> referenceCount{1};
    const SessionData data;
};

namespace {

template <typename Snapshot>
bool sampleSnapshot(const RTOTelemetrySession *session, double elapsedSeconds,
                    Snapshot *outSnapshot, RTOCoreErrorV1 *outError,
                    std::uint32_t version, std::optional<double> wallSeconds = std::nullopt) noexcept {
    initializeError(outError);
    if (!session || !outSnapshot || !finite(elapsedSeconds) || (wallSeconds && !finite(*wallSeconds))
        || session->data.samples.empty()) {
        writeError(outError, RTO_CORE_ERROR_INVALID_ARGUMENT, "Invalid sample request.");
        return false;
    }
    initializeSnapshot(outSnapshot, version);
    const double elapsed = std::clamp(elapsedSeconds, 0.0, session->data.durationSeconds);
    ResolvedSample sample = resolveAt(session->data, elapsed);
    if (wallSeconds && !sample.isRecordingGap) {
        const auto &data = session->data;
        fillSensorGap(data.heartRateGaps, *wallSeconds, data.wallDurationSeconds, sample.heartRate);
        fillSensorGap(data.powerGaps, *wallSeconds, data.wallDurationSeconds, sample.powerWatts);
        applyPauseReading(data, *wallSeconds, sample);
    }
    std::uint64_t validFields = 0;
    writeCommonSnapshotFields(outSnapshot, sample, validFields);

    if constexpr (!std::is_same_v<Snapshot, RTOTelemetrySnapshotV1>) {
        if (sample.totalCalories) {
            outSnapshot->total_calories = *sample.totalCalories;
            validFields |= RTO_VALID_TOTAL_CALORIES;
        }
        if (sample.timestampUnixSeconds) {
            outSnapshot->timestamp_unix_seconds = *sample.timestampUnixSeconds;
            validFields |= RTO_VALID_TIMESTAMP_UNIX_SECONDS;
        }
    }
    if constexpr (std::is_same_v<Snapshot, RTOTelemetrySnapshotV3>
        || std::is_same_v<Snapshot, RTOTelemetrySnapshotV4>
        || std::is_same_v<Snapshot, RTOTelemetrySnapshotV5>
        || std::is_same_v<Snapshot, RTOTelemetrySnapshotV6>
        || std::is_same_v<Snapshot, RTOTelemetrySnapshotV7>) {
        if (sample.temperatureCelsius) {
            outSnapshot->temperature_celsius = *sample.temperatureCelsius;
            validFields |= RTO_VALID_TEMPERATURE_CELSIUS;
        }
    }
    if constexpr (std::is_same_v<Snapshot, RTOTelemetrySnapshotV4>
        || std::is_same_v<Snapshot, RTOTelemetrySnapshotV5>
        || std::is_same_v<Snapshot, RTOTelemetrySnapshotV6>
        || std::is_same_v<Snapshot, RTOTelemetrySnapshotV7>) {
        if (sample.verticalOscillationCentimeters) { outSnapshot->vertical_oscillation_cm = *sample.verticalOscillationCentimeters; validFields |= RTO_VALID_VERTICAL_OSCILLATION_CM; }
        if (sample.groundContactTimeMilliseconds) { outSnapshot->ground_contact_time_ms = *sample.groundContactTimeMilliseconds; validFields |= RTO_VALID_GROUND_CONTACT_TIME_MS; }
        if (sample.groundContactTimePercent) { outSnapshot->ground_contact_time_percent = *sample.groundContactTimePercent; validFields |= RTO_VALID_GROUND_CONTACT_TIME_PERCENT; }
        if (sample.groundContactTimeBalancePercent) { outSnapshot->ground_contact_time_balance_percent = *sample.groundContactTimeBalancePercent; validFields |= RTO_VALID_GROUND_CONTACT_TIME_BALANCE_PERCENT; }
        if (sample.verticalRatioPercent) { outSnapshot->vertical_ratio_percent = *sample.verticalRatioPercent; validFields |= RTO_VALID_VERTICAL_RATIO_PERCENT; }
        if (sample.respirationRateBreathsPerMinute) { outSnapshot->respiration_rate_breaths_per_minute = *sample.respirationRateBreathsPerMinute; validFields |= RTO_VALID_RESPIRATION_RATE_BREATHS_PER_MINUTE; }
        if (sample.stepSpeedLossPercent) { outSnapshot->step_speed_loss_percent = *sample.stepSpeedLossPercent; validFields |= RTO_VALID_STEP_SPEED_LOSS_PERCENT; }
        if (sample.formPowerWatts) { outSnapshot->form_power_watts = *sample.formPowerWatts; validFields |= RTO_VALID_FORM_POWER_WATTS; }
        if (sample.airPowerWatts) { outSnapshot->air_power_watts = *sample.airPowerWatts; validFields |= RTO_VALID_AIR_POWER_WATTS; }
        if (sample.legSpringStiffnessKilonewtonsPerMeter) { outSnapshot->leg_spring_stiffness_kn_per_m = *sample.legSpringStiffnessKilonewtonsPerMeter; validFields |= RTO_VALID_LEG_SPRING_STIFFNESS_KN_PER_M; }
    }
    if constexpr (std::is_same_v<Snapshot, RTOTelemetrySnapshotV5>
        || std::is_same_v<Snapshot, RTOTelemetrySnapshotV6>
        || std::is_same_v<Snapshot, RTOTelemetrySnapshotV7>) {
        if (sample.stepLengthMeters) {
            outSnapshot->step_length_m = *sample.stepLengthMeters;
            validFields |= RTO_VALID_STEP_LENGTH_M;
        }
    }
    if constexpr (std::is_same_v<Snapshot, RTOTelemetrySnapshotV6>
        || std::is_same_v<Snapshot, RTOTelemetrySnapshotV7>) {
        if (sample.strydPowerWatts) {
            outSnapshot->stryd_power_watts = *sample.strydPowerWatts;
            validFields |= RTO_VALID_STRYD_POWER_WATTS;
        }
    }
    if constexpr (std::is_same_v<Snapshot, RTOTelemetrySnapshotV7>) {
        if (sample.strydTemperatureCelsius) {
            outSnapshot->stryd_temperature_celsius = *sample.strydTemperatureCelsius;
            validFields |= RTO_VALID_STRYD_TEMPERATURE_CELSIUS;
        }
        if (sample.strydHumidityPercent) {
            outSnapshot->stryd_humidity_percent = *sample.strydHumidityPercent;
            validFields |= RTO_VALID_STRYD_HUMIDITY_PERCENT;
        }
    }
    outSnapshot->valid_fields = validFields;
    return true;
}

} // namespace

extern "C" {

RTOTelemetrySession *rto_session_create_v1(const char *utf8Path,
                                           RTOCoreErrorV1 *outError) {
    initializeError(outError);
    try {
        std::vector<std::uint8_t> bytes;
        if (!readFITFile(utf8Path, bytes, outError)) {
            return nullptr;
        }
        FITParseResult result = rto::fit::FITParser().parse(
            {bytes.data(), bytes.size()});
        SessionData data = makeSessionData(std::move(result));
        return new RTOTelemetrySession(std::move(data));
    } catch (const FITError &error) {
        mapFITError(error, outError);
    } catch (const std::bad_alloc &) {
        writeError(outError, RTO_CORE_ERROR_INTERNAL, "FIT session allocation failed.");
    } catch (...) {
        writeError(outError, RTO_CORE_ERROR_INTERNAL, "FIT could not be loaded.");
    }
    return nullptr;
}

RTOTelemetrySession *rto_session_create_from_bytes_v1(
    const uint8_t *bytes, size_t byteCount, RTOCoreErrorV1 *outError) {
    initializeError(outError);
    if (!bytes) {
        writeError(outError, RTO_CORE_ERROR_INVALID_ARGUMENT, "FIT bytes are required.");
        return nullptr;
    }
    if (byteCount > kMaximumFITFileBytes) {
        writeError(outError, RTO_CORE_ERROR_INVALID_FIT, "FIT file exceeds the size limit.");
        return nullptr;
    }
    try {
        FITParseResult result = rto::fit::FITParser().parse({bytes, byteCount});
        return new RTOTelemetrySession(makeSessionData(std::move(result)));
    } catch (const FITError &error) {
        mapFITError(error, outError);
    } catch (const std::bad_alloc &) {
        writeError(outError, RTO_CORE_ERROR_INTERNAL, "FIT session allocation failed.");
    } catch (...) {
        writeError(outError, RTO_CORE_ERROR_INTERNAL, "FIT could not be loaded.");
    }
    return nullptr;
}

void rto_session_retain_v1(RTOTelemetrySession *session) {
    if (session) {
        session->referenceCount.fetch_add(1, std::memory_order_relaxed);
    }
}

void rto_session_release_v1(RTOTelemetrySession *session) {
    if (session && session->referenceCount.fetch_sub(1, std::memory_order_acq_rel) == 1) {
        delete session;
    }
}

double rto_session_duration_v1(const RTOTelemetrySession *session) {
    return session ? session->data.durationSeconds : 0.0;
}

uint64_t rto_session_available_fields_v1(const RTOTelemetrySession *session) {
    return session ? session->data.availableFields : 0;
}

bool rto_session_sample_v1(const RTOTelemetrySession *session, double elapsedSeconds,
                           RTOTelemetrySnapshotV1 *outSnapshot, RTOCoreErrorV1 *outError) {
    return sampleSnapshot(session, elapsedSeconds, outSnapshot, outError,
        RTO_CORE_ABI_VERSION);
}

bool rto_session_sample_v2(const RTOTelemetrySession *session, double elapsedSeconds,
                           RTOTelemetrySnapshotV2 *outSnapshot, RTOCoreErrorV1 *outError) {
    return sampleSnapshot(session, elapsedSeconds, outSnapshot, outError,
        RTO_CORE_SNAPSHOT_ABI_VERSION_V2);
}

bool rto_session_sample_v3(const RTOTelemetrySession *session, double elapsedSeconds,
                           RTOTelemetrySnapshotV3 *outSnapshot, RTOCoreErrorV1 *outError) {
    return sampleSnapshot(session, elapsedSeconds, outSnapshot, outError,
        RTO_CORE_SNAPSHOT_ABI_VERSION_V3);
}

bool rto_session_sample_v4(const RTOTelemetrySession *session, double elapsedSeconds,
                           RTOTelemetrySnapshotV4 *outSnapshot, RTOCoreErrorV1 *outError) {
    return sampleSnapshot(session, elapsedSeconds, outSnapshot, outError,
        RTO_CORE_SNAPSHOT_ABI_VERSION_V4);
}

bool rto_session_sample_v5(const RTOTelemetrySession *session, double elapsedSeconds,
                           RTOTelemetrySnapshotV5 *outSnapshot, RTOCoreErrorV1 *outError) {
    return sampleSnapshot(session, elapsedSeconds, outSnapshot, outError,
        RTO_CORE_SNAPSHOT_ABI_VERSION_V5);
}

bool rto_session_sample_v6(const RTOTelemetrySession *session, double elapsedSeconds,
                           RTOTelemetrySnapshotV6 *outSnapshot, RTOCoreErrorV1 *outError) {
    return sampleSnapshot(session, elapsedSeconds, outSnapshot, outError,
        RTO_CORE_SNAPSHOT_ABI_VERSION_V6);
}

bool rto_session_sample_v7(const RTOTelemetrySession *session, double elapsedSeconds,
                           RTOTelemetrySnapshotV7 *outSnapshot, RTOCoreErrorV1 *outError) {
    return sampleSnapshot(session, elapsedSeconds, outSnapshot, outError,
        RTO_CORE_SNAPSHOT_ABI_VERSION_V7);
}

bool rto_session_sample_mapped_v7(const RTOTelemetrySession *session, double activeSeconds,
                                  double wallSeconds, RTOTelemetrySnapshotV7 *outSnapshot,
                                  RTOCoreErrorV1 *outError) {
    return sampleSnapshot(session, activeSeconds, outSnapshot, outError,
                          RTO_CORE_SNAPSHOT_ABI_VERSION_V7, wallSeconds);
}

size_t rto_session_route_point_count_v1(const RTOTelemetrySession *session) {
    return session ? session->data.routePoints.size() : 0;
}

bool rto_session_copy_route_points_v1(const RTOTelemetrySession *session,
                                      RTORoutePointV1 *outPoints, size_t capacity,
                                      size_t *outCount, RTOCoreErrorV1 *outError) {
    const std::size_t count = session ? session->data.routePoints.size() : 0;
    if (!validateCopyRequest(session, outPoints, capacity, outCount, count, outError,
            "Route buffer is too small.")) {
        return false;
    }
    if (count != 0) {
        std::copy(session->data.routePoints.begin(), session->data.routePoints.end(), outPoints);
    }
    return true;
}

double rto_session_wall_duration_v1(const RTOTelemetrySession *session) {
    return session ? session->data.wallDurationSeconds : 0.0;
}

uint64_t rto_session_fit_weather_v1(const RTOTelemetrySession *session, double timestamp,
                                     int32_t *temperature, int32_t *humidity) {
    if (temperature) *temperature = 0;
    if (humidity) *humidity = 0;
    if (!session || !std::isfinite(timestamp)) return 0;
    const double time = timestamp - kFITUnixEpochOffsetSeconds;
    // Same six-hour limit as the host weather timeline. Resolve the two
    // fields independently: a temperature-only report must not erase humidity.
    const auto read = [time](const auto &readings, int32_t *out) {
        if (readings.empty()) return false;
        auto it = std::upper_bound(readings.begin(), readings.end(), time,
            [](double t, const auto &point) { return t < point.first; });
        if (it != readings.begin() && (it == readings.end()
            || time - (it - 1)->first <= it->first - time)) --it;
        if (std::abs(time - it->first) > 6 * 3600) return false;
        if (out) *out = it->second;
        return true;
    };
    std::uint64_t flags = 0;
    if (read(session->data.weatherTemperatures, temperature)) flags |= RTO_VALID_TEMPERATURE_CELSIUS;
    if (read(session->data.weatherHumidities, humidity)) flags |= RTO_VALID_FIT_HUMIDITY_PERCENT;
    return flags;
}

bool rto_session_file_utc_offset_v1(const RTOTelemetrySession *session,
                                    int32_t *outOffsetSeconds) {
    if (outOffsetSeconds) *outOffsetSeconds = 0;
    if (!session || !outOffsetSeconds || !session->data.fileUTCOffsetSeconds) return false;
    *outOffsetSeconds = *session->data.fileUTCOffsetSeconds;
    return true;
}

size_t rto_session_altitude_point_count_v1(const RTOTelemetrySession *session) {
    return session ? session->data.altitudePoints.size() : 0;
}

bool rto_session_copy_altitude_points_v1(const RTOTelemetrySession *session,
                                         RTOAltitudePointV1 *outPoints, size_t capacity,
                                         size_t *outCount, RTOCoreErrorV1 *outError) {
    const std::size_t count = session ? session->data.altitudePoints.size() : 0;
    if (!validateCopyRequest(session, outPoints, capacity, outCount, count, outError,
            "Altitude buffer is too small.")) {
        return false;
    }
    for (std::size_t index = 0; index < count; ++index) {
        const RTOAltitudePointV2 &source = session->data.altitudePoints[index];
        outPoints[index] = {source.wall_elapsed_seconds, source.active_elapsed_seconds,
            source.altitude_m, source.valid_fields & RTO_ALTITUDE_POINT_VALID_ALTITUDE_M,
            source.reserved_u32};
    }
    return true;
}

bool rto_session_copy_altitude_points_v2(const RTOTelemetrySession *session,
                                         RTOAltitudePointV2 *outPoints, size_t capacity,
                                         size_t *outCount, RTOCoreErrorV1 *outError) {
    const std::size_t count = session ? session->data.altitudePoints.size() : 0;
    if (!validateCopyRequest(session, outPoints, capacity, outCount, count, outError,
            "Altitude buffer is too small.")) {
        return false;
    }
    if (count != 0) {
        std::copy(session->data.altitudePoints.begin(), session->data.altitudePoints.end(), outPoints);
    }
    return true;
}

} // extern "C"

namespace {

// The value adapter carries the complete normalization state. In particular,
// reconstructing from visible V5 snapshots would erase gaps, distance-anchor
// provenance and the display-only altitude/GCT metadata.
Sample importCoreSample(const RTOCoreSampleV1 &input) {
    const auto &v = input.telemetry;
    const auto has = [&](std::uint64_t bit) { return (v.valid_fields & bit) != 0; };
    Sample sample;
    sample.elapsedSeconds = v.elapsed_seconds;
#define RTO_IMPORT_VALUE(member, field, bit) if (has(bit)) sample.member = v.field
    RTO_IMPORT_VALUE(speedMetersPerSecond, speed_mps, RTO_VALID_SPEED_MPS);
    RTO_IMPORT_VALUE(distanceMeters, distance_m, RTO_VALID_DISTANCE_M);
    RTO_IMPORT_VALUE(latitude, latitude, RTO_VALID_LATITUDE);
    RTO_IMPORT_VALUE(longitude, longitude, RTO_VALID_LONGITUDE);
    RTO_IMPORT_VALUE(altitudeMeters, altitude_m, RTO_VALID_ALTITUDE_M);
    RTO_IMPORT_VALUE(totalAscentMeters, total_ascent_m, RTO_VALID_TOTAL_ASCENT_M);
    RTO_IMPORT_VALUE(heartRate, heart_rate_bpm, RTO_VALID_HEART_RATE_BPM);
    if (has(RTO_VALID_CADENCE_SPM | RTO_VALID_CADENCE_RPM)) sample.cadence = v.cadence_spm;
    RTO_IMPORT_VALUE(powerWatts, power_watts, RTO_VALID_POWER_WATTS);
    RTO_IMPORT_VALUE(strydPowerWatts, stryd_power_watts, RTO_VALID_STRYD_POWER_WATTS);
    RTO_IMPORT_VALUE(totalCalories, total_calories, RTO_VALID_TOTAL_CALORIES);
    RTO_IMPORT_VALUE(timestampUnixSeconds, timestamp_unix_seconds, RTO_VALID_TIMESTAMP_UNIX_SECONDS);
    RTO_IMPORT_VALUE(temperatureCelsius, temperature_celsius, RTO_VALID_TEMPERATURE_CELSIUS);
    RTO_IMPORT_VALUE(verticalOscillationCentimeters, vertical_oscillation_cm, RTO_VALID_VERTICAL_OSCILLATION_CM);
    RTO_IMPORT_VALUE(groundContactTimeMilliseconds, ground_contact_time_ms, RTO_VALID_GROUND_CONTACT_TIME_MS);
    RTO_IMPORT_VALUE(groundContactTimePercent, ground_contact_time_percent, RTO_VALID_GROUND_CONTACT_TIME_PERCENT);
    RTO_IMPORT_VALUE(groundContactTimeBalancePercent, ground_contact_time_balance_percent, RTO_VALID_GROUND_CONTACT_TIME_BALANCE_PERCENT);
    RTO_IMPORT_VALUE(verticalRatioPercent, vertical_ratio_percent, RTO_VALID_VERTICAL_RATIO_PERCENT);
    RTO_IMPORT_VALUE(respirationRateBreathsPerMinute, respiration_rate_breaths_per_minute, RTO_VALID_RESPIRATION_RATE_BREATHS_PER_MINUTE);
    RTO_IMPORT_VALUE(stepSpeedLossPercent, step_speed_loss_percent, RTO_VALID_STEP_SPEED_LOSS_PERCENT);
    RTO_IMPORT_VALUE(formPowerWatts, form_power_watts, RTO_VALID_FORM_POWER_WATTS);
    RTO_IMPORT_VALUE(airPowerWatts, air_power_watts, RTO_VALID_AIR_POWER_WATTS);
    RTO_IMPORT_VALUE(legSpringStiffnessKilonewtonsPerMeter, leg_spring_stiffness_kn_per_m, RTO_VALID_LEG_SPRING_STIFFNESS_KN_PER_M);
    RTO_IMPORT_VALUE(stepLengthMeters, step_length_m, RTO_VALID_STEP_LENGTH_M);
#undef RTO_IMPORT_VALUE
    const auto flags = input.flags;
    sample.isRecordingGap = (flags & RTO_SAMPLE_RECORDING_GAP) != 0;
    sample.hasSyntheticDistance = (flags & RTO_SAMPLE_SYNTHETIC_DISTANCE) != 0;
    sample.cadenceIsRPM = (flags & RTO_SAMPLE_CADENCE_IS_RPM) != 0;
    if ((flags & RTO_SAMPLE_SOURCE_ALTITUDE) != 0) sample.sourceAltitudeMeters = input.source_altitude_m;
    if ((flags & RTO_SAMPLE_ALTITUDE_SEGMENT) != 0)
        sample.altitudeSmoothingSegmentIndex = static_cast<std::size_t>(input.altitude_segment);
    if ((flags & RTO_SAMPLE_STARTUP_GCT_TARGET) != 0) sample.startupGroundContactTimeRampTarget = input.startup_gct_target_ms;
    if ((flags & RTO_SAMPLE_WEATHER_TEMPERATURE) != 0) sample.weatherTemperatureCelsius = input.weather_temperature_celsius;
    if ((flags & RTO_SAMPLE_WEATHER_HUMIDITY) != 0) sample.weatherHumidityPercent = input.weather_humidity_percent;
    if ((flags & RTO_SAMPLE_WEATHER_SUMMARY) != 0) {
        if (!input.weather_summary && input.weather_summary_byte_count != 0)
            throw std::invalid_argument("Invalid weather value storage.");
        sample.weatherSummary = std::make_shared<const std::string>(
            input.weather_summary ? input.weather_summary : "", input.weather_summary_byte_count);
    }
    return sample;
}

void exportCoreSample(const Sample &sample, RTOCoreSampleV1 &output) noexcept {
    output = {};
    auto &v = output.telemetry;
    v.abi_version = RTO_CORE_SNAPSHOT_ABI_VERSION_V6;
    v.struct_size = sizeof(v);
    v.valid_fields = RTO_VALID_ELAPSED_SECONDS;
    v.elapsed_seconds = sample.elapsedSeconds;
#define RTO_EXPORT_VALUE(member, field, bit) if (sample.member) { v.field = *sample.member; v.valid_fields |= bit; }
    RTO_EXPORT_VALUE(speedMetersPerSecond, speed_mps, RTO_VALID_SPEED_MPS);
    RTO_EXPORT_VALUE(distanceMeters, distance_m, RTO_VALID_DISTANCE_M);
    RTO_EXPORT_VALUE(latitude, latitude, RTO_VALID_LATITUDE);
    RTO_EXPORT_VALUE(longitude, longitude, RTO_VALID_LONGITUDE);
    RTO_EXPORT_VALUE(altitudeMeters, altitude_m, RTO_VALID_ALTITUDE_M);
    RTO_EXPORT_VALUE(totalAscentMeters, total_ascent_m, RTO_VALID_TOTAL_ASCENT_M);
    RTO_EXPORT_VALUE(heartRate, heart_rate_bpm, RTO_VALID_HEART_RATE_BPM);
    if (sample.cadence) {
        v.cadence_spm = *sample.cadence;
        v.valid_fields |= sample.cadenceIsRPM ? RTO_VALID_CADENCE_RPM : RTO_VALID_CADENCE_SPM;
    }
    RTO_EXPORT_VALUE(powerWatts, power_watts, RTO_VALID_POWER_WATTS);
    RTO_EXPORT_VALUE(strydPowerWatts, stryd_power_watts, RTO_VALID_STRYD_POWER_WATTS);
    RTO_EXPORT_VALUE(totalCalories, total_calories, RTO_VALID_TOTAL_CALORIES);
    RTO_EXPORT_VALUE(timestampUnixSeconds, timestamp_unix_seconds, RTO_VALID_TIMESTAMP_UNIX_SECONDS);
    RTO_EXPORT_VALUE(temperatureCelsius, temperature_celsius, RTO_VALID_TEMPERATURE_CELSIUS);
    RTO_EXPORT_VALUE(verticalOscillationCentimeters, vertical_oscillation_cm, RTO_VALID_VERTICAL_OSCILLATION_CM);
    RTO_EXPORT_VALUE(groundContactTimeMilliseconds, ground_contact_time_ms, RTO_VALID_GROUND_CONTACT_TIME_MS);
    RTO_EXPORT_VALUE(groundContactTimePercent, ground_contact_time_percent, RTO_VALID_GROUND_CONTACT_TIME_PERCENT);
    RTO_EXPORT_VALUE(groundContactTimeBalancePercent, ground_contact_time_balance_percent, RTO_VALID_GROUND_CONTACT_TIME_BALANCE_PERCENT);
    RTO_EXPORT_VALUE(verticalRatioPercent, vertical_ratio_percent, RTO_VALID_VERTICAL_RATIO_PERCENT);
    RTO_EXPORT_VALUE(respirationRateBreathsPerMinute, respiration_rate_breaths_per_minute, RTO_VALID_RESPIRATION_RATE_BREATHS_PER_MINUTE);
    RTO_EXPORT_VALUE(stepSpeedLossPercent, step_speed_loss_percent, RTO_VALID_STEP_SPEED_LOSS_PERCENT);
    RTO_EXPORT_VALUE(formPowerWatts, form_power_watts, RTO_VALID_FORM_POWER_WATTS);
    RTO_EXPORT_VALUE(airPowerWatts, air_power_watts, RTO_VALID_AIR_POWER_WATTS);
    RTO_EXPORT_VALUE(legSpringStiffnessKilonewtonsPerMeter, leg_spring_stiffness_kn_per_m, RTO_VALID_LEG_SPRING_STIFFNESS_KN_PER_M);
    RTO_EXPORT_VALUE(stepLengthMeters, step_length_m, RTO_VALID_STEP_LENGTH_M);
#undef RTO_EXPORT_VALUE
    if (sample.isRecordingGap) output.flags |= RTO_SAMPLE_RECORDING_GAP;
    if (sample.hasSyntheticDistance) output.flags |= RTO_SAMPLE_SYNTHETIC_DISTANCE;
    if (sample.cadenceIsRPM) output.flags |= RTO_SAMPLE_CADENCE_IS_RPM;
    if (sample.sourceAltitudeMeters) { output.flags |= RTO_SAMPLE_SOURCE_ALTITUDE; output.source_altitude_m = *sample.sourceAltitudeMeters; }
    if (sample.altitudeSmoothingSegmentIndex) { output.flags |= RTO_SAMPLE_ALTITUDE_SEGMENT; output.altitude_segment = static_cast<int64_t>(*sample.altitudeSmoothingSegmentIndex); }
    if (sample.startupGroundContactTimeRampTarget) { output.flags |= RTO_SAMPLE_STARTUP_GCT_TARGET; output.startup_gct_target_ms = *sample.startupGroundContactTimeRampTarget; }
    if (sample.weatherTemperatureCelsius) { output.flags |= RTO_SAMPLE_WEATHER_TEMPERATURE; output.weather_temperature_celsius = *sample.weatherTemperatureCelsius; }
    if (sample.weatherHumidityPercent) { output.flags |= RTO_SAMPLE_WEATHER_HUMIDITY; output.weather_humidity_percent = *sample.weatherHumidityPercent; }
    if (sample.weatherSummary) {
        output.flags |= RTO_SAMPLE_WEATHER_SUMMARY;
        output.weather_summary = sample.weatherSummary->data();
        output.weather_summary_byte_count = sample.weatherSummary->size();
    }
}

std::vector<Sample> importCoreSamples(const RTOCoreSampleV1 *samples, std::size_t count) {
    if ((!samples && count != 0) || count > kMaximumResampledSampleCount)
        throw std::invalid_argument("Invalid telemetry sample storage.");
    std::vector<Sample> result;
    result.reserve(count);
    for (std::size_t index = 0; index < count; ++index) {
        if (!finite(samples[index].telemetry.elapsed_seconds))
            throw std::invalid_argument("Telemetry elapsed time must be finite.");
        result.push_back(importCoreSample(samples[index]));
    }
    return result;
}

void normalizeValueData(SessionData &data, bool estimateContactTime) {
    std::stable_sort(data.samples.begin(), data.samples.end(), [](const Sample &lhs, const Sample &rhs) {
        if (lhs.elapsedSeconds != rhs.elapsedSeconds) return lhs.elapsedSeconds < rhs.elapsedSeconds;
        if (!lhs.timestampUnixSeconds) return rhs.timestampUnixSeconds.has_value();
        if (!rhs.timestampUnixSeconds) return false;
        return *lhs.timestampUnixSeconds < *rhs.timestampUnixSeconds;
    });
    data.durationSeconds = data.samples.empty() ? 0.0
        : std::max(0.0, data.samples.back().elapsedSeconds - data.samples.front().elapsedSeconds);
    Cooldown cooldown(data.samples);
    normalizeSessionData(data, estimateContactTime, cooldown);
    cooldown.restore(data);
    // The old ABI's clamp uses an absolute timeline end; the value facade's
    // duration is explicitly last.elapsed-first.elapsed, as in Swift.
    if (!data.samples.empty()) data.durationSeconds = std::max(0.0, data.samples.back().elapsedSeconds);
}

Sample valueSampleAt(const SessionData &data, double elapsed) {
    if (data.samples.empty()) { Sample sample; sample.elapsedSeconds = elapsed; return sample; }
    Sample result;
    if (data.samples.size() == 1 || elapsed <= data.samples.front().elapsedSeconds) result = data.samples.front();
    else if (elapsed >= data.samples.back().elapsedSeconds) result = data.samples.back();
    else result = sampleAt(data, elapsed);
    const auto &first = data.samples.front();
    if (!result.isRecordingGap && first.startupGroundContactTimeRampTarget
        && result.elapsedSeconds <= first.elapsedSeconds + 1.0) {
        result.groundContactTimeMilliseconds = *first.startupGroundContactTimeRampTarget
            * std::clamp(result.elapsedSeconds - first.elapsedSeconds, 0.0, 1.0);
    }
    if (!result.isRecordingGap) {
        if (const auto calories = caloriesAt(data.caloriePoints, result.elapsedSeconds)) result.totalCalories = calories;
    }
    return result;
}

std::optional<double> activityStart(const SessionData &data) noexcept {
    for (const Sample &sample : data.samples) {
        if (sample.timestampUnixSeconds) return *sample.timestampUnixSeconds - sample.elapsedSeconds;
    }
    return std::nullopt;
}

double valueDuration(const SessionData &data) noexcept {
    return data.samples.empty() ? 0.0
        : std::max(0.0, data.samples.back().elapsedSeconds - data.samples.front().elapsedSeconds);
}

bool sameSample(const Sample &a, const Sample &b) noexcept {
    const bool sameWeather = (!a.weatherSummary && !b.weatherSummary)
        || (a.weatherSummary && b.weatherSummary && *a.weatherSummary == *b.weatherSummary);
    return sameWeather && std::tie(a.elapsedSeconds, a.isRecordingGap, a.hasSyntheticDistance,
        a.startupGroundContactTimeRampTarget, a.timestampUnixSeconds, a.latitude, a.longitude,
        a.altitudeMeters, a.sourceAltitudeMeters, a.altitudeSmoothingSegmentIndex, a.totalAscentMeters,
        a.heartRate, a.cadence, a.cadenceIsRPM, a.distanceMeters, a.speedMetersPerSecond, a.powerWatts, a.strydPowerWatts,
        a.totalCalories, a.verticalOscillationCentimeters, a.groundContactTimeMilliseconds,
        a.groundContactTimePercent, a.groundContactTimeBalancePercent, a.verticalRatioPercent,
        a.respirationRateBreathsPerMinute, a.stepSpeedLossPercent, a.formPowerWatts, a.airPowerWatts,
        a.legSpringStiffnessKilonewtonsPerMeter, a.stepLengthMeters, a.temperatureCelsius,
        a.strydTemperatureCelsius, a.strydHumidityPercent,
        a.weatherTemperatureCelsius, a.weatherHumidityPercent)
        == std::tie(b.elapsedSeconds, b.isRecordingGap, b.hasSyntheticDistance,
        b.startupGroundContactTimeRampTarget, b.timestampUnixSeconds, b.latitude, b.longitude,
        b.altitudeMeters, b.sourceAltitudeMeters, b.altitudeSmoothingSegmentIndex, b.totalAscentMeters,
        b.heartRate, b.cadence, b.cadenceIsRPM, b.distanceMeters, b.speedMetersPerSecond, b.powerWatts, b.strydPowerWatts,
        b.totalCalories, b.verticalOscillationCentimeters, b.groundContactTimeMilliseconds,
        b.groundContactTimePercent, b.groundContactTimeBalancePercent, b.verticalRatioPercent,
        b.respirationRateBreathsPerMinute, b.stepSpeedLossPercent, b.formPowerWatts, b.airPowerWatts,
        b.legSpringStiffnessKilonewtonsPerMeter, b.stepLengthMeters, b.temperatureCelsius,
        b.strydTemperatureCelsius, b.strydHumidityPercent,
        b.weatherTemperatureCelsius, b.weatherHumidityPercent);
}

template <typename Function>
RTOTelemetrySession *makeValueSession(RTOCoreErrorV1 *outError, Function function) noexcept {
    initializeError(outError);
    try { return new RTOTelemetrySession(function()); }
    catch (const FITError &error) { mapFITError(error, outError); }
    catch (const std::invalid_argument &) { writeError(outError, RTO_CORE_ERROR_INVALID_ARGUMENT, "Invalid telemetry value request."); }
    catch (...) { writeError(outError, RTO_CORE_ERROR_INTERNAL, "Telemetry value could not be created."); }
    return nullptr;
}

rto::fit::FITParserOptions parseOptions(const RTOCoreParseOptionsV1 *options) {
    rto::fit::FITParserOptions result;
    if (options) {
        if (options->maximum_file_size_bytes == 0 || options->maximum_message_count == 0)
            throw std::invalid_argument("Invalid FIT limits.");
        result.validateCRC = options->validate_crc;
        result.maximumFileSizeBytes = options->maximum_file_size_bytes;
        result.maximumMessageCount = options->maximum_message_count;
    }
    return result;
}

RTOCoreErrorCodeV1 fileErrorCode(const std::error_code &error) noexcept {
    if (isPermissionError(error)) return RTO_CORE_ERROR_PERMISSION_DENIED;
    if (error == std::errc::no_such_file_or_directory || error == std::errc::not_a_directory)
        return RTO_CORE_ERROR_FILE_MISSING;
    return RTO_CORE_ERROR_INTERNAL;
}

void initializeDetailedError(RTOCoreDetailedErrorV1 *error) noexcept {
    if (!error) return;
    *error = {};
    initializeError(&error->error);
}

void writeDetailedFITError(RTOCoreDetailedErrorV1 *output, const FITError &error) noexcept {
    if (!output) return;
    mapFITError(error, &output->error);
    output->fit_error_kind = static_cast<std::uint32_t>(error.kind()) + 1u;
    output->offset = error.offset();
    output->expected = error.expected();
    output->actual = error.actual();
    if (error.kind() == FITErrorKind::activityDurationLimitExceeded && output->expected == 0)
        output->expected = static_cast<std::size_t>(kMaximumTimelineDurationSeconds);
}

template <typename Function>
RTOTelemetrySession *parseValueSession(RTOCoreDetailedErrorV1 *outError, Function function) noexcept {
    initializeDetailedError(outError);
    try { return new RTOTelemetrySession(function()); }
    catch (const FITError &error) { writeDetailedFITError(outError, error); }
    catch (const std::invalid_argument &) {
        if (outError) writeError(&outError->error, RTO_CORE_ERROR_INVALID_ARGUMENT, "Invalid FIT input.");
    } catch (const std::system_error &error) {
        if (outError && outError->error.code == RTO_CORE_ERROR_NONE)
            writeError(&outError->error, fileErrorCode(error.code()), "FIT could not be loaded.");
    } catch (...) {
        if (outError) writeError(&outError->error, RTO_CORE_ERROR_INTERNAL, "FIT could not be loaded.");
    }
    return nullptr;
}

Sample rebaseValueSample(Sample result, double start, const std::optional<double> &distance,
                        const std::optional<double> &calories, const std::optional<double> &ascent) {
    if (start > 0.0) result.startupGroundContactTimeRampTarget.reset();
    result.elapsedSeconds = std::max(0.0, result.elapsedSeconds - start);
    if (result.distanceMeters && distance) result.distanceMeters = std::max(0.0, *result.distanceMeters - *distance);
    if (result.totalCalories && calories) result.totalCalories = std::max(0.0, *result.totalCalories - *calories);
    if (result.totalAscentMeters && ascent) result.totalAscentMeters = std::max(0.0, *result.totalAscentMeters - *ascent);
    return result;
}

} // namespace

extern "C" {

RTOTelemetrySession *rto_core_parse_bytes_v1(const uint8_t *bytes, size_t count,
    const RTOCoreParseOptionsV1 *options, RTOCoreDetailedErrorV1 *outError) {
    return parseValueSession(outError, [&] {
        return makeSessionData(rto::fit::FITParser(parseOptions(options)).parse({bytes, count}));
    });
}

RTOTelemetrySession *rto_core_parse_file_v1(const char *utf8Path,
    const RTOCoreParseOptionsV1 *options, RTOCoreDetailedErrorV1 *outError) {
    return parseValueSession(outError, [&] {
        const auto config = parseOptions(options);
        if (!utf8Path || *utf8Path == '\0') throw std::invalid_argument("Missing FIT path.");
        const auto path = std::filesystem::u8path(utf8Path);
        std::error_code error;
        const auto status = std::filesystem::status(path, error);
        if (error || !std::filesystem::exists(status)) {
            const auto fileError = error ? error : std::make_error_code(std::errc::no_such_file_or_directory);
            if (outError) writeError(&outError->error, fileErrorCode(fileError), "FIT file is unavailable.");
            throw std::system_error(fileError);
        }
        if (!std::filesystem::is_regular_file(status)) throw FITError(FITErrorKind::unsupportedFileType, "FIT input must be a regular file.");
        const auto size = std::filesystem::file_size(path, error);
        if (error) {
            if (outError) writeError(&outError->error, fileErrorCode(error), "FIT file cannot be read.");
            throw std::system_error(error);
        }
        if (size > config.maximumFileSizeBytes)
            throw FITError(FITErrorKind::fileTooLarge, "FIT file exceeds the configured size limit.",
                0, config.maximumFileSizeBytes, static_cast<std::size_t>(size));
        std::ifstream input(path, std::ios::binary);
        if (!input) {
            const std::error_code openError(errno != 0 ? errno : EIO, std::generic_category());
            if (outError) writeError(&outError->error, fileErrorCode(openError), "FIT file cannot be read.");
            throw std::system_error(openError);
        }
        // A bounded read also catches growth between the size check and open.
        const auto maximumRead = config.maximumFileSizeBytes == std::numeric_limits<std::size_t>::max()
            ? config.maximumFileSizeBytes : config.maximumFileSizeBytes + 1;
        std::vector<std::uint8_t> bytes;
        bytes.reserve(static_cast<std::size_t>(size));
        char buffer[16'384];
        while (bytes.size() < maximumRead && input) {
            const auto chunk = std::min<std::size_t>(sizeof(buffer), maximumRead - bytes.size());
            input.read(buffer, static_cast<std::streamsize>(chunk));
            const auto read = input.gcount();
            if (read > 0) bytes.insert(bytes.end(), buffer, buffer + read);
        }
        if (input.bad()) throw std::system_error(std::make_error_code(std::errc::io_error));
        return makeSessionData(rto::fit::FITParser(config).parse({bytes.data(), bytes.size()}));
    });
}

RTOTelemetrySession *rto_series_create_v1(const RTOCoreSampleV1 *samples, size_t count,
    const RTOCoreCaloriePointV1 *calories, size_t calorieCount, bool estimateContactTime,
    RTOCoreErrorV1 *outError) {
    return makeValueSession(outError, [&] {
        SessionData data;
        data.samples = importCoreSamples(samples, count);
        if ((!calories && calorieCount != 0) || calorieCount > kMaximumResampledSampleCount)
            throw std::invalid_argument("Invalid calorie point storage.");
        data.caloriePoints.reserve(calorieCount);
        for (std::size_t index = 0; index < calorieCount; ++index)
            data.caloriePoints.push_back({calories[index].elapsed_seconds, calories[index].calories});
        normalizeValueData(data, estimateContactTime);
        return data;
    });
}

bool rto_series_sport_v1(const RTOTelemetrySession *session, uint8_t *outSport) {
    if (outSport) *outSport = 0;
    if (!session || !outSport || !session->data.sport) return false;
    *outSport = *session->data.sport;
    return true;
}

size_t rto_series_pause_count_v1(const RTOTelemetrySession *session) {
    return session ? session->data.timerPauses.size() : 0;
}

bool rto_series_copy_pause_v1(const RTOTelemetrySession *session, size_t index,
                              double *outActiveStart, double *outDuration) {
    if (!session || !outActiveStart || !outDuration || index >= session->data.timerPauses.size()) return false;
    const auto &pause = session->data.timerPauses[index];
    *outActiveStart = pause.activeElapsedSeconds;
    *outDuration = pause.endUnixSeconds - pause.stopUnixSeconds;
    return true;
}

size_t rto_series_sample_count_v1(const RTOTelemetrySession *session) {
    return session ? session->data.samples.size() : 0;
}

bool rto_series_copy_sample_v1(const RTOTelemetrySession *session, size_t index, RTOCoreSampleV1 *output) {
    if (!session || !output || index >= session->data.samples.size()) return false;
    exportCoreSample(session->data.samples[index], *output);
    return true;
}

bool rto_series_sample_v1(const RTOTelemetrySession *session, double elapsed, RTOCoreSampleV1 *output) {
    if (!session || !output || !std::isfinite(elapsed)) return false;
    exportCoreSample(valueSampleAt(session->data, elapsed), *output);
    return true;
}

double rto_series_duration_v1(const RTOTelemetrySession *session) {
    return session ? valueDuration(session->data) : 0.0;
}

bool rto_series_activity_start_v1(const RTOTelemetrySession *session, double *output) {
    if (!session || !output) return false;
    const auto start = activityStart(session->data);
    if (!start) return false;
    *output = *start;
    return true;
}

bool rto_series_date_v1(const RTOTelemetrySession *session, double elapsed, double *output) {
    if (!session || !output || !std::isfinite(elapsed)) return false;
    const auto &data = session->data;
    if (!data.samples.empty()) {
        const auto &first = data.samples.front();
        const auto &last = data.samples.back();
        if (elapsed < first.elapsedSeconds && first.timestampUnixSeconds) {
            *output = *first.timestampUnixSeconds + elapsed - first.elapsedSeconds;
            return true;
        }
        if (elapsed > last.elapsedSeconds && last.timestampUnixSeconds) {
            *output = *last.timestampUnixSeconds + elapsed - last.elapsedSeconds;
            return true;
        }
        const auto sample = valueSampleAt(data, elapsed);
        if (sample.timestampUnixSeconds) { *output = *sample.timestampUnixSeconds; return true; }
    }
    if (const auto start = activityStart(data)) { *output = *start + elapsed; return true; }
    return false;
}

bool rto_series_bounds_v1(const RTOTelemetrySession *session, RTOCoreGeoBoundsV1 *output) {
    if (!session || !output) return false;
    bool found = false;
    RTOCoreGeoBoundsV1 bounds{};
    for (const auto &sample : session->data.samples) {
        if (!validPosition(sample)) continue;
        if (!found) bounds = {*sample.latitude, *sample.latitude, *sample.longitude, *sample.longitude};
        else {
            bounds.min_latitude = std::min(bounds.min_latitude, *sample.latitude);
            bounds.max_latitude = std::max(bounds.max_latitude, *sample.latitude);
            bounds.min_longitude = std::min(bounds.min_longitude, *sample.longitude);
            bounds.max_longitude = std::max(bounds.max_longitude, *sample.longitude);
        }
        found = true;
    }
    if (found) *output = bounds;
    return found;
}

bool rto_series_equal_v1(const RTOTelemetrySession *lhs, const RTOTelemetrySession *rhs) {
    if (!lhs || !rhs) return lhs == rhs;
    const auto &a = lhs->data;
    const auto &b = rhs->data;
    if (a.sport != b.sport || a.fileUTCOffsetSeconds != b.fileUTCOffsetSeconds
        || a.weatherTemperatures != b.weatherTemperatures || a.weatherHumidities != b.weatherHumidities
        || a.samples.size() != b.samples.size()
        || a.caloriePoints.size() != b.caloriePoints.size() || a.timerPauses != b.timerPauses) return false;
    for (std::size_t index = 0; index < a.samples.size(); ++index)
        if (!sameSample(a.samples[index], b.samples[index])) return false;
    for (std::size_t index = 0; index < a.caloriePoints.size(); ++index) {
        if (a.caloriePoints[index].elapsedSeconds != b.caloriePoints[index].elapsedSeconds
            || a.caloriePoints[index].calories != b.caloriePoints[index].calories) return false;
    }
    return true;
}

RTOTelemetrySession *rto_series_trim_v1(const RTOTelemetrySession *session,
    double rawStart, double rawEnd, bool hasEnd, RTOCoreErrorV1 *outError) {
    return makeValueSession(outError, [&] {
        if (!session) throw std::invalid_argument("Missing telemetry value.");
        const auto &source = session->data;
        const double duration = valueDuration(source);
        const double start = std::clamp(std::isfinite(rawStart) ? rawStart : 0.0, 0.0, duration);
        const double end = std::clamp(hasEnd && std::isfinite(rawEnd) ? rawEnd : duration, start, duration);
        if (source.samples.empty() || !(start > 0.0005 || end < duration - 0.0005)) return source;
        const Sample first = valueSampleAt(source, start);
        const Sample last = valueSampleAt(source, end);
        const auto distanceOffset = first.distanceMeters;
        const auto calorieAtStart = caloriesAt(source.caloriePoints, start);
        const auto calorieOffset = calorieAtStart ? calorieAtStart : first.totalCalories;
        const auto ascentOffset = first.totalAscentMeters;
        SessionData result;
        result.fileUTCOffsetSeconds = source.fileUTCOffsetSeconds;
        result.sport = source.sport;
        result.weatherTemperatures = source.weatherTemperatures;
        result.weatherHumidities = source.weatherHumidities;
        for (const TimerPause &pause : source.timerPauses) {
            if (pause.activeElapsedSeconds >= start && pause.activeElapsedSeconds <= end) {
                result.timerPauses.push_back({
                    pause.activeElapsedSeconds - start, pause.stopUnixSeconds, pause.endUnixSeconds, pause.isTerminal});
            }
        }
        result.samples.push_back(rebaseValueSample(first, start, distanceOffset, calorieOffset, ascentOffset));
        for (const Sample &sample : source.samples) {
            if (sample.elapsedSeconds > start && sample.elapsedSeconds < end)
                result.samples.push_back(rebaseValueSample(sample, start, distanceOffset, calorieOffset, ascentOffset));
        }
        if (end > start) {
            Sample tail = rebaseValueSample(last, start, distanceOffset, calorieOffset, ascentOffset);
            if (result.samples.back().elapsedSeconds != tail.elapsedSeconds) result.samples.push_back(std::move(tail));
        }
        const auto lastCalories = caloriesAt(source.caloriePoints, end);
        if (calorieAtStart && lastCalories) {
            result.caloriePoints.push_back({0.0, 0.0});
            for (const auto &point : source.caloriePoints) {
                if (point.elapsedSeconds > start && point.elapsedSeconds < end)
                    result.caloriePoints.push_back({point.elapsedSeconds - start, std::max(0.0, point.calories - *calorieAtStart)});
            }
            if (end > start) result.caloriePoints.push_back({end - start, std::max(0.0, *lastCalories - *calorieAtStart)});
        }
        normalizeValueData(result, false);
        return result;
    });
}

RTOTelemetrySession *rto_series_smooth_altitude_v1(const RTOTelemetrySession *session, RTOCoreErrorV1 *outError) {
    return makeValueSession(outError, [&] {
        if (!session) throw std::invalid_argument("Missing telemetry value.");
        auto result = session->data;
        smoothQuantizedAltitudeDisplay(result);
        return result;
    });
}

RTOTelemetrySession *rto_series_with_utc_offset_v1(const RTOTelemetrySession *session,
    int32_t offset, bool hasOffset, RTOCoreErrorV1 *outError) {
    return makeValueSession(outError, [&] {
        if (!session) throw std::invalid_argument("Missing telemetry value.");
        auto result = session->data;
        result.fileUTCOffsetSeconds = hasOffset ? std::optional<std::int32_t>(offset) : std::nullopt;
        return result;
    });
}

RTOTelemetrySession *rto_series_correct_running_decelerations_v1(
    const RTOCoreSampleV1 *samples, size_t count, RTOCoreErrorV1 *outError) {
    return makeValueSession(outError, [&] {
        SessionData data;
        data.samples = importCoreSamples(samples, count);
        correctRunningDecelerations(data.samples);
        data.durationSeconds = data.samples.empty() ? 0.0 : std::max(0.0, data.samples.back().elapsedSeconds);
        rebuildSessionViews(data);
        return data;
    });
}

bool rto_series_startup_correction_v1(const RTOCoreSampleV1 *samples, size_t count,
    RTOCoreStartupCorrectionV1 *output) {
    if (!output) return false;
    try {
        const auto correction = startupCatchUpCorrection(importCoreSamples(samples, count));
        if (!correction) return false;
        *output = {correction->stabilizationElapsed, correction->targetSpeed, correction->rampDuration};
        return true;
    } catch (...) { return false; }
}

size_t rto_series_motion_corrections_v1(const RTOCoreSampleV1 *samples, size_t count,
    RTOCoreMotionCorrectionV1 *output, size_t capacity) {
    try {
        const auto corrections = motionResumptionCorrections(importCoreSamples(samples, count));
        if (!output || capacity < corrections.size()) return corrections.size();
        for (std::size_t index = 0; index < corrections.size(); ++index) {
            const auto &c = corrections[index];
            output[index] = {c.anchorElapsed, c.stabilizationElapsed, c.baseSpeed, c.targetSpeed, c.rampDuration};
        }
        return corrections.size();
    } catch (...) { return 0; }
}

uint16_t rto_fit_crc_v1(const uint8_t *bytes, size_t count) {
    if (!bytes && count != 0) return 0;
    return rto::fit::computeFITCRC(bytes, count);
}

bool rto_fit_number_v1(const uint8_t *bytes, size_t count, uint8_t baseType, bool bigEndian, double *output) {
    if (!output || (!bytes && count != 0)) return false;
    try {
        const auto value = rto::fit::decodeFITNumber({bytes, count}, baseType,
            bigEndian ? rto::fit::FITEndian::big : rto::fit::FITEndian::little);
        if (!value) return false;
        *output = *value;
        return true;
    } catch (...) { return false; }
}

double rto_fit_scaled_value_v1(double value, double scale, double offset) {
    return value / std::max(scale, 0.000001) - offset;
}

} // extern "C"
