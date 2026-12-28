#include "FITParser.hpp"

#include "FITCRC.hpp"
#include "FITFieldDecoder.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <string>
#include <unordered_map>

namespace rto::fit {

namespace {

constexpr std::uint8_t kTimestampField = 253;
constexpr std::uint16_t kFileIDMessage = 0;
constexpr std::uint16_t kCorosManufacturerID = 294;
constexpr std::uint16_t kEventMessage = 21;
constexpr std::uint16_t kRecordMessage = 20;
constexpr std::uint16_t kSessionMessage = 18;
constexpr std::uint16_t kLapMessage = 19;
constexpr std::uint16_t kWeatherConditionsMessage = 128;
constexpr std::uint16_t kDeveloperFieldDescriptionMessage = 206;
constexpr std::uint16_t kDeveloperDataIDMessage = 207;

struct FITDeveloperDataID {
    std::optional<std::uint8_t> index;
    std::optional<std::uint16_t> manufacturer;
    std::array<std::uint8_t, 16> applicationID{};

    bool isStryd() const noexcept {
        // Stryd Zones' public Connect IQ application ID, in FIT byte order.
        constexpr std::array<std::uint8_t, 16> strydZones{
            0x18, 0xFB, 0x2C, 0xF0, 0x1A, 0x4B, 0x43, 0x0D,
            0xAD, 0x66, 0x98, 0x8C, 0x84, 0x74, 0x21, 0xF4};
        return manufacturer == 95 || applicationID == strydZones;
    }
};

struct FITDeveloperFieldDescription {
    std::optional<std::uint8_t> developerDataIndex;
    std::optional<std::uint8_t> fieldDefinitionNumber;
    std::optional<std::uint8_t> fitBaseTypeID;
    std::string normalizedFieldName;
    std::optional<double> scale;
    std::optional<double> offset;
    std::optional<std::uint16_t> nativeMessage;
    std::optional<std::uint8_t> nativeField;

    std::uint16_t key() const noexcept {
        if (!developerDataIndex || !fieldDefinitionNumber) {
            return 0;
        }
        return static_cast<std::uint16_t>(
            (static_cast<std::uint16_t>(*developerDataIndex) << 8)
            | *fieldDefinitionNumber
        );
    }

    double scaledValue(double value) const noexcept {
        const double divisor = std::max(scale.value_or(1.0), 0.000'001);
        return (value / divisor) - offset.value_or(0.0);
    }
};

struct ParsedMessage {
    std::optional<std::uint32_t> timestamp;
    std::optional<std::uint32_t> localTimestamp;
    std::optional<std::int32_t> deviceUTCOffsetSeconds;
    std::optional<std::uint16_t> fileManufacturer;
    FITRawRecord record;
    bool currentWeather = true;
    std::optional<std::uint32_t> observedAt;
    std::optional<int> humidityPercent;
    FITRawEvent event;
    FITRawSession session;
    FITRawLap lap;
    FITDeveloperFieldDescription developerFieldDescription;
    FITDeveloperDataID developerDataID;
};

class CompressedDistanceAccumulator final {
public:
    void setMeters(double meters, std::optional<std::uint16_t> packed) noexcept {
        // The full distance is uint32 in hundredths of a meter.
        constexpr double maxMeters = std::numeric_limits<std::uint32_t>::max() / 100.0;
        if (meters >= 0.0 && meters <= maxMeters) {
            fullDistanceTicks_ = meters * kTicksPerMeter;
            accumulatedRaw_ = static_cast<std::uint64_t>(*fullDistanceTicks_);
            if (packed) alignToFullDistance(*packed);
        }
    }

    double meters(std::uint16_t raw) noexcept {
        if (!alignToFullDistance(raw)) {
            constexpr std::uint64_t mask = kTurnTicks - 1;
            const auto previous = accumulatedRaw_ & mask;
            accumulatedRaw_ += (raw + kTurnTicks - previous) & mask;
        }
        fullDistanceTicks_.reset();
        return static_cast<double>(accumulatedRaw_) / kTicksPerMeter;
    }

private:
    static constexpr double kTicksPerMeter = 16.0;
    static constexpr std::uint64_t kTurnTicks = 4096;

    bool alignToFullDistance(std::uint16_t raw) noexcept {
        if (!fullDistanceTicks_) return false;
        constexpr double turn = static_cast<double>(kTurnTicks);
        const double turns = std::max(0.0, std::round((*fullDistanceTicks_ - raw) / turn));
        const double alignedTicks = turns * turn + raw;
        // Two encodings of the same distance can differ by a compressed tick
        // plus a centimeter. A larger difference cannot identify this turn.
        constexpr double toleranceTicks = 1.0 + 0.01 * kTicksPerMeter;
        if (std::abs(alignedTicks - *fullDistanceTicks_) > toleranceTicks) return false;
        accumulatedRaw_ = static_cast<std::uint64_t>(alignedTicks);
        fullDistanceTicks_.reset();
        return true;
    }

    std::uint64_t accumulatedRaw_ = 0;
    std::optional<double> fullDistanceTicks_;
};

std::size_t checkedAdd(
    std::size_t lhs,
    std::size_t rhs,
    std::size_t offset
) {
    if (rhs > std::numeric_limits<std::size_t>::max() - lhs) {
        throw FITError(
            FITErrorKind::truncatedFile,
            "FIT file length is invalid.",
            offset
        );
    }
    return lhs + rhs;
}

template <typename T>
T exactInteger(double value, std::size_t fieldOffset) {
    if (!std::isfinite(value)
        || std::trunc(value) != value
        || value < static_cast<double>(std::numeric_limits<T>::lowest())
        || value > static_cast<double>(std::numeric_limits<T>::max())) {
        throw malformedRecord(fieldOffset);
    }
    return static_cast<T>(value);
}

double semicirclesToDegrees(double value) noexcept {
    return value * 180.0 / 2'147'483'648.0;
}

std::optional<std::uint32_t> expandedTimestamp(
    std::optional<std::uint32_t> lastTimestamp,
    std::uint32_t offset,
    std::size_t recordOffset
) {
    if (!lastTimestamp) {
        return std::nullopt;
    }
    const std::uint64_t candidate =
        (static_cast<std::uint64_t>(*lastTimestamp) & ~0x1FULL)
        + offset;
    if (candidate > std::numeric_limits<std::uint32_t>::max()) {
        throw malformedRecord(recordOffset);
    }
    std::uint32_t timestamp = static_cast<std::uint32_t>(candidate);
    if (timestamp < *lastTimestamp) {
        if (timestamp > std::numeric_limits<std::uint32_t>::max() - 0x20U) {
            throw malformedRecord(recordOffset);
        }
        timestamp += 0x20U;
    }
    return timestamp;
}

void applyCompressedSpeedDistance(
    FITByteView bytes,
    CompressedDistanceAccumulator &accumulator,
    FITRawRecord &record
) {
    std::optional<std::uint16_t> packedDistance;
    if (bytes.size >= 3) {
        const std::uint32_t raw = static_cast<std::uint32_t>(bytes[0])
            | (static_cast<std::uint32_t>(bytes[1]) << 8)
            | (static_cast<std::uint32_t>(bytes[2]) << 16);
        // This is a FIT byte array. Its invalid marker fills the entire array.
        if (raw != 0xFF'FFFF) {
            packedDistance = static_cast<std::uint16_t>(raw >> 12);
            if (!record.speedMetersPerSecond) {
                record.speedMetersPerSecond = static_cast<double>(raw & 0x0FFF) / 100.0;
            }
        }
    }
    if (record.distanceMeters) {
        accumulator.setMeters(*record.distanceMeters, packedDistance);
    } else if (packedDistance) {
        record.distanceMeters = accumulator.meters(*packedDistance);
    }
}

std::string normalizeDeveloperFieldName(const std::string &name) {
    std::string normalized;
    for (const unsigned char character : name) {
        if (character >= 0x80U) {
            // Keep unknown UTF-8 names distinct from known ASCII fields.
            normalized.push_back(static_cast<char>(character));
        } else if ((character >= 'A' && character <= 'Z')
            || (character >= 'a' && character <= 'z')
            || (character >= '0' && character <= '9')) {
            normalized.push_back(static_cast<char>(character >= 'A' && character <= 'Z'
                ? character + ('a' - 'A') : character));
        }
    }
    return normalized;
}

void applyFieldDescriptionValue(
    double value,
    std::uint8_t fieldNumber,
    std::size_t fieldOffset,
    FITDeveloperFieldDescription &description
) {
    switch (fieldNumber) {
    case 0:
        description.developerDataIndex = exactInteger<std::uint8_t>(value, fieldOffset);
        break;
    case 1:
        description.fieldDefinitionNumber = exactInteger<std::uint8_t>(value, fieldOffset);
        break;
    case 2:
        description.fitBaseTypeID = exactInteger<std::uint8_t>(value, fieldOffset);
        break;
    case 6:
        if (!std::isfinite(value)) {
            throw malformedRecord(fieldOffset);
        }
        description.scale = value;
        break;
    case 7:
        if (!std::isfinite(value)) {
            throw malformedRecord(fieldOffset);
        }
        description.offset = value;
        break;
    case 14:
        description.nativeMessage = exactInteger<std::uint16_t>(value, fieldOffset);
        break;
    case 15:
        description.nativeField = exactInteger<std::uint8_t>(value, fieldOffset);
        break;
    default:
        break;
    }
}

void applyDeveloperRecordValue(
    double value,
    const std::string &name,
    FITRawRecord &record
) {
    if (!std::isfinite(value)) {
        return;
    }
    if (name == "airpower" || name == "formpower") {
        const double rounded = std::round(value);
        if (rounded < static_cast<double>(std::numeric_limits<int>::lowest())
            || rounded > static_cast<double>(std::numeric_limits<int>::max())) {
            return;
        }
        if (name == "airpower") {
            record.airPowerWatts = static_cast<int>(rounded);
        } else {
            record.formPowerWatts = static_cast<int>(rounded);
        }
    } else if (name == "legspringstiffness") {
        record.legSpringStiffnessKilonewtonsPerMeter = value;
    }
}

FITLocalMessageDefinition parseDefinition(FITByteReader &reader, bool hasDeveloperData) {
    static_cast<void>(reader.readUInt8());
    const std::uint8_t architecture = reader.readUInt8();
    const FITEndian endian = architecture == 0 ? FITEndian::little : FITEndian::big;
    const std::uint16_t globalMessageNumber = reader.readUInt16(endian);
    const std::size_t fieldCount = reader.readUInt8();

    FITLocalMessageDefinition definition;
    definition.endian = endian;
    definition.globalMessageNumber = globalMessageNumber;
    definition.fields.reserve(fieldCount);
    for (std::size_t index = 0; index < fieldCount; ++index) {
        definition.fields.push_back(FITFieldDefinition{
            reader.readUInt8(),
            reader.readUInt8(),
            reader.readUInt8()
        });
    }

    if (hasDeveloperData) {
        const std::size_t developerFieldCount = reader.readUInt8();
        definition.developerFields.reserve(developerFieldCount);
        for (std::size_t index = 0; index < developerFieldCount; ++index) {
            definition.developerFields.push_back(FITDeveloperFieldDefinition{
                reader.readUInt8(),
                reader.readUInt8(),
                reader.readUInt8()
            });
        }
    }
    return definition;
}

ParsedMessage parseDataMessage(
    const FITLocalMessageDefinition &definition,
    FITByteReader &reader,
    std::optional<std::uint32_t> compressedTimestamp,
    CompressedDistanceAccumulator &compressedDistanceAccumulator,
    const std::unordered_map<std::uint16_t, FITDeveloperFieldDescription> &developerFieldDescriptions,
    const std::array<bool, 256> &strydDevelopers
) {
    ParsedMessage parsed;
    parsed.timestamp = compressedTimestamp;
    parsed.record.timestamp = compressedTimestamp;
    parsed.event.timestamp = compressedTimestamp;
    parsed.session.timestamp = compressedTimestamp;
    parsed.lap.timestamp = compressedTimestamp;
    std::optional<std::uint8_t> activeTimeZone;
    FITByteView timeZoneOffsets{};
    FITByteView packedSpeedDistance{};

    for (const FITFieldDefinition &field : definition.fields) {
        const std::size_t fieldOffset = reader.offset();
        const FITByteView bytes = reader.readBytes(field.size);
        if (definition.globalMessageNumber == kDeveloperDataIDMessage) {
            if (field.number == 1 && bytes.size == 16) {
                std::copy(bytes.data, bytes.data + bytes.size, parsed.developerDataID.applicationID.begin());
            } else if (const auto value = decodeFITNumber(bytes, field.baseType, definition.endian)) {
                if (field.number == 2) parsed.developerDataID.manufacturer = exactInteger<std::uint16_t>(*value, fieldOffset);
                if (field.number == 3) parsed.developerDataID.index = exactInteger<std::uint8_t>(*value, fieldOffset);
            }
            continue;
        }
        if (definition.globalMessageNumber == 2 && field.number == 5) {
            if ((field.baseType & 0x1F) == 1) timeZoneOffsets = bytes;
            continue;
        }

        if (definition.globalMessageNumber == kRecordMessage && field.number == 8) {
            packedSpeedDistance = bytes;
            continue;
        }

        if (definition.globalMessageNumber == kDeveloperFieldDescriptionMessage) {
            if (field.number == 3) {
                const auto name = decodeFITString(bytes);
                parsed.developerFieldDescription.normalizedFieldName =
                    name ? normalizeDeveloperFieldName(*name) : std::string{};
            } else if (const auto value = decodeFITNumber(bytes, field.baseType, definition.endian)) {
                applyFieldDescriptionValue(*value, field.number, fieldOffset,
                    parsed.developerFieldDescription);
            }
            continue;
        }

        const auto value = decodeFITNumber(bytes, field.baseType, definition.endian);
        if (!value) {
            continue;
        }

        if (field.number == kTimestampField) {
            parsed.timestamp = exactInteger<std::uint32_t>(*value, fieldOffset);
        }

        switch (definition.globalMessageNumber) {
        case 2:
            if (field.number == 0) {
                activeTimeZone = exactInteger<std::uint8_t>(*value, fieldOffset);
            }
            break;
        case 34:
            if (field.number == 5) {
                parsed.localTimestamp = exactInteger<std::uint32_t>(*value, fieldOffset);
            }
            break;
        case kFileIDMessage:
            if (field.number == 1) {
                parsed.fileManufacturer = exactInteger<std::uint16_t>(*value, fieldOffset);
            }
            break;
        case kWeatherConditionsMessage:
            if (field.number == 0) parsed.currentWeather = *value == 0;
            if (field.number == 1 && field.baseType == 1 && bytes.size == 1)
                parsed.record.temperatureCelsius = static_cast<int>(*value);
            if (field.number == 7 && field.baseType == 2 && bytes.size == 1 && *value <= 100)
                parsed.humidityPercent = static_cast<int>(*value);
            if (field.number == 9 && field.baseType == 0x86 && bytes.size == 4)
                parsed.observedAt = static_cast<std::uint32_t>(*value);
            break;
        case kRecordMessage:
            switch (field.number) {
            case 0:
                parsed.record.latitude = semicirclesToDegrees(*value);
                break;
            case 1:
                parsed.record.longitude = semicirclesToDegrees(*value);
                break;
            case 2:
                if (!parsed.record.altitudeMeters) {
                    parsed.record.altitudeMeters = (*value / 5.0) - 500.0;
                }
                break;
            case 3:
                parsed.record.heartRate = exactInteger<std::uint8_t>(*value, fieldOffset);
                break;
            case 4:
                parsed.record.cadence = exactInteger<std::uint8_t>(*value, fieldOffset);
                break;
            case 5:
                parsed.record.distanceMeters = *value / 100.0;
                break;
            case 6:
                if (!parsed.record.speedMetersPerSecond) {
                    parsed.record.speedMetersPerSecond = *value / 1000.0;
                }
                break;
            case 7:
                parsed.record.powerWatts = exactInteger<std::uint16_t>(*value, fieldOffset);
                break;
            case 13:
                parsed.record.temperatureCelsius = exactInteger<std::int8_t>(*value, fieldOffset);
                break;
            case 39:
                parsed.record.verticalOscillationCentimeters = *value / 100.0;
                break;
            case 40:
                parsed.record.groundContactTimePercent = *value / 100.0;
                break;
            case 41:
                parsed.record.groundContactTimeMilliseconds = *value / 10.0;
                break;
            case 53:
                parsed.record.fractionalCadence = exactInteger<std::uint8_t>(*value, fieldOffset) / 128.0;
                break;
            case 73:
                parsed.record.speedMetersPerSecond = *value / 1000.0;
                break;
            case 78:
                parsed.record.altitudeMeters = (*value / 5.0) - 500.0;
                break;
            case 83:
                parsed.record.verticalRatioPercent = *value / 100.0;
                break;
            case 84:
                parsed.record.groundContactTimeBalancePercent = *value / 100.0;
                break;
            case 85:
                parsed.record.stepLengthMeters = *value / 10'000.0;
                break;
            case 108:
                parsed.record.respirationRateBreathsPerMinute = *value / 100.0;
                break;
            case 147:
                parsed.record.stepSpeedLossPercent = *value / 100.0;
                break;
            default:
                break;
            }
            break;
        case kEventMessage:
            if (field.number == 0) {
                parsed.event.event = exactInteger<std::uint8_t>(*value, fieldOffset);
            } else if (field.number == 1) {
                parsed.event.eventType = exactInteger<std::uint8_t>(*value, fieldOffset);
            }
            break;
        case kSessionMessage:
            switch (field.number) {
            case 5:
                parsed.session.sport = exactInteger<std::uint8_t>(*value, fieldOffset);
                break;
            case 2:
                parsed.session.startTime = exactInteger<std::uint32_t>(*value, fieldOffset);
                break;
            case 7:
                parsed.session.totalElapsedTimeSeconds = *value / 1000.0;
                break;
            case 8:
                parsed.session.totalTimerTimeSeconds = *value / 1000.0;
                break;
            case 9:
                parsed.session.totalDistanceMeters = *value / 100.0;
                break;
            case 11:
                parsed.session.totalCalories = exactInteger<std::uint16_t>(*value, fieldOffset);
                break;
            default:
                break;
            }
            break;
        case kLapMessage:
            switch (field.number) {
            case 2:
                parsed.lap.startTime = exactInteger<std::uint32_t>(*value, fieldOffset);
                break;
            case 7:
                parsed.lap.totalElapsedTimeSeconds = *value / 1000.0;
                break;
            case 8:
                parsed.lap.totalTimerTimeSeconds = *value / 1000.0;
                break;
            case 9:
                parsed.lap.totalDistanceMeters = *value / 100.0;
                break;
            case 11:
                parsed.lap.totalCalories = exactInteger<std::uint16_t>(*value, fieldOffset);
                break;
            default:
                break;
            }
            break;
        default:
            break;
        }
    }

    if (definition.globalMessageNumber == kRecordMessage) {
        applyCompressedSpeedDistance(packedSpeedDistance, compressedDistanceAccumulator, parsed.record);
    }

    for (const FITDeveloperFieldDefinition &field : definition.developerFields) {
        const FITByteView bytes = reader.readBytes(field.size);
        if (definition.globalMessageNumber != kRecordMessage) {
            continue;
        }
        const std::uint16_t key = static_cast<std::uint16_t>(
            (static_cast<std::uint16_t>(field.developerDataIndex) << 8)
            | field.number
        );
        const auto description = developerFieldDescriptions.find(key);
        if (description == developerFieldDescriptions.end()
            || !description->second.fitBaseTypeID) {
            continue;
        }
        const auto &desc = description->second;
        const auto &name = desc.normalizedFieldName;
        const bool isStrydRecord = strydDevelopers[field.developerDataIndex]
            && (!desc.nativeMessage || *desc.nativeMessage == kRecordMessage);
        const bool isStrydPower = isStrydRecord && (name == "power" || name == "strydpower")
            && (!desc.nativeField || *desc.nativeField == 7);
        const bool isTemperature = isStrydRecord && name == "strydtemperature"
            && (!desc.nativeField || *desc.nativeField == 13);
        const bool isHumidity = isStrydRecord && name == "strydhumidity" && !desc.nativeField;
        if (!isStrydPower && !isTemperature && !isHumidity
            && name != "airpower" && name != "formpower" && name != "legspringstiffness") {
            continue;
        }
        const auto value = decodeFITNumber(bytes, *desc.fitBaseTypeID, definition.endian);
        if (value) {
            if (isTemperature || isHumidity) {
                const double scaled = desc.scaledValue(*value);
                if (isTemperature && scaled >= -128 && scaled <= 126) {
                    parsed.record.strydTemperatureCelsius = static_cast<int>(std::round(scaled));
                } else if (isHumidity && scaled >= 0 && scaled <= 100) {
                    parsed.record.strydHumidityPercent = static_cast<int>(std::round(scaled));
                }
                continue;
            }
            if (isStrydPower) {
                const double watts = desc.scaledValue(*value);
                if (std::isfinite(watts) && watts >= 0.0
                    && std::round(watts) <= std::numeric_limits<int>::max()) {
                    parsed.record.strydPowerWatts = static_cast<int>(std::round(watts));
                }
                continue;
            }
            applyDeveloperRecordValue(
                desc.scaledValue(*value),
                name,
                parsed.record
            );
        }
    }

    parsed.record.timestamp = parsed.timestamp;
    parsed.event.timestamp = parsed.timestamp;
    parsed.session.timestamp = parsed.timestamp;
    parsed.lap.timestamp = parsed.timestamp;
    // Device offsets are signed quarter-hours; utc_offset is not a time zone.
    const auto zoneIndex = activeTimeZone ? std::optional<std::size_t>(*activeTimeZone)
        : (timeZoneOffsets.size == 1 ? std::optional<std::size_t>(0) : std::nullopt);
    if (zoneIndex && *zoneIndex < timeZoneOffsets.size) {
        const int raw = timeZoneOffsets.data[*zoneIndex];
        const int quarters = raw >= 128 ? raw - 256 : raw;
        if (quarters >= -48 && quarters <= 56) parsed.deviceUTCOffsetSeconds = quarters * 900;
    }
    return parsed;
}

void appendMessage(
    std::uint16_t globalMessageNumber,
    const ParsedMessage &parsed,
    FITParseResult &result,
    std::optional<std::int32_t> &deviceUTCOffsetSeconds
) {
    switch (globalMessageNumber) {
    case 2:
        if (parsed.deviceUTCOffsetSeconds) deviceUTCOffsetSeconds = parsed.deviceUTCOffsetSeconds;
        break;
    case 34:
        if (parsed.localTimestamp && parsed.timestamp) {
            const auto offset = static_cast<std::int64_t>(*parsed.localTimestamp) -
                static_cast<std::int64_t>(*parsed.timestamp);
            if (offset >= -43'200 && offset <= 50'400) {
                result.fileUTCOffsetSeconds = static_cast<std::int32_t>(offset);
            }
        }
        break;
    case kFileIDMessage:
        result.hasCorosFileID = result.hasCorosFileID || parsed.fileManufacturer == kCorosManufacturerID;
        break;
    case kWeatherConditionsMessage: {
        const auto time = parsed.timestamp ? parsed.timestamp : parsed.observedAt;
        if (!parsed.currentWeather || !time) break;
        if (parsed.record.temperatureCelsius)
            result.weatherTemperatures.emplace_back(*time, *parsed.record.temperatureCelsius);
        if (parsed.humidityPercent)
            result.weatherHumidities.emplace_back(*time, *parsed.humidityPercent);
        break;
    }
    case kRecordMessage:
        if (parsed.record.hasTelemetryPayload()) {
            result.records.push_back(parsed.record);
        }
        break;
    case kEventMessage:
        if (parsed.event.event || parsed.event.eventType || parsed.event.timestamp) {
            result.events.push_back(parsed.event);
        }
        break;
    case kSessionMessage:
        result.sessions.push_back(parsed.session);
        break;
    case kLapMessage:
        if (parsed.lap.timestamp || parsed.lap.totalCalories) {
            result.laps.push_back(parsed.lap);
        }
        break;
    default:
        break;
    }
}

struct FITSegment {
    std::size_t dataStart = 0;
    std::size_t dataEnd = 0;
    std::size_t end = 0;
};

FITSegment readSegment(FITByteView bytes, bool validateCRC) {
    const std::size_t headerSize = bytes[0];
    if (headerSize < 12) {
        throw FITError(
            FITErrorKind::unsupportedHeaderSize,
            "FIT header size is unsupported.",
            0,
            12,
            headerSize
        );
    }
    if (headerSize > bytes.size - 2) {
        throw FITError(
            FITErrorKind::truncatedFile,
            "FIT header is truncated.",
            0,
            headerSize + 2,
            bytes.size
        );
    }
    if (bytes[8] != '.' || bytes[9] != 'F' || bytes[10] != 'I' || bytes[11] != 'T') {
        throw FITError(FITErrorKind::invalidSignature, "FIT signature is invalid.");
    }

    const FITByteView dataSizeBytes{bytes.data + 4, 4};
    const std::size_t dataSize = readUInt32(dataSizeBytes, FITEndian::little);
    const std::size_t dataStart = headerSize;
    const std::size_t dataEnd = checkedAdd(dataStart, dataSize, dataStart);
    const std::size_t expectedSize = checkedAdd(dataEnd, 2, dataEnd);
    if (bytes.size < expectedSize) {
        throw FITError(
            FITErrorKind::truncatedFile,
            "FIT data is truncated.",
            dataStart,
            expectedSize,
            bytes.size
        );
    }

    if (validateCRC) {
        if (headerSize >= 14) {
            const FITByteView headerCRCBytes{bytes.data + headerSize - 2, 2};
            const std::uint16_t expectedHeaderCRC = readUInt16(
                headerCRCBytes,
                FITEndian::little
            );
            const std::uint16_t actualHeaderCRC = computeFITCRC(
                bytes.data,
                headerSize - 2
            );
            if (expectedHeaderCRC != 0 && expectedHeaderCRC != actualHeaderCRC) {
                throw FITError(
                    FITErrorKind::headerCRCMismatch,
                    "FIT header checksum is invalid.",
                    headerSize - 2,
                    expectedHeaderCRC,
                    actualHeaderCRC
                );
            }
        }
        const FITByteView fileCRCBytes{bytes.data + dataEnd, 2};
        const std::uint16_t expectedFileCRC = readUInt16(
            fileCRCBytes,
            FITEndian::little
        );
        const std::uint16_t actualFileCRC = computeFITCRC(bytes.data, dataEnd);
        if (expectedFileCRC != actualFileCRC) {
            throw FITError(
                FITErrorKind::fileCRCMismatch,
                "FIT file checksum is invalid.",
                dataEnd,
                expectedFileCRC,
                actualFileCRC
            );
        }
    }
    return {dataStart, dataEnd, expectedSize};
}

FITParseResult parseMessages(FITByteView bytes, const FITSegment &segment,
                             std::size_t maximumMessageCount, std::size_t &messageCount) {
    FITByteReader reader(bytes.data, bytes.size, segment.dataStart, segment.dataEnd);
    std::array<std::optional<FITLocalMessageDefinition>, 16> definitions;
    std::unordered_map<std::uint16_t, FITDeveloperFieldDescription>
        developerFieldDescriptions;
    std::array<bool, 256> strydDevelopers{};
    CompressedDistanceAccumulator compressedDistanceAccumulator;
    std::optional<std::uint32_t> lastTimestamp;
    FITParseResult result;
    std::optional<std::int32_t> deviceUTCOffsetSeconds;

    while (!reader.isAtEnd()) {
        const std::size_t recordOffset = reader.offset();
        const std::uint8_t header = reader.readUInt8();
        ++messageCount;
        if (messageCount > maximumMessageCount) {
            throw FITError(
                FITErrorKind::recordLimitExceeded,
                "FIT message count exceeds the configured limit.",
                recordOffset,
                maximumMessageCount,
                messageCount
            );
        }

        if ((header & 0x80U) != 0) {
            const std::uint8_t localMessageType = static_cast<std::uint8_t>((header >> 5) & 0x03U);
            const auto compressedTimestamp = expandedTimestamp(
                lastTimestamp,
                header & 0x1FU,
                recordOffset
            );
            if (!definitions[localMessageType]) {
                throw FITError(
                    FITErrorKind::missingDefinition,
                    "FIT data message has no definition.",
                    recordOffset, 0, localMessageType
                );
            }
            ParsedMessage parsed = parseDataMessage(
                *definitions[localMessageType],
                reader,
                compressedTimestamp,
                compressedDistanceAccumulator,
                developerFieldDescriptions,
                strydDevelopers
            );
            if (parsed.timestamp) {
                lastTimestamp = parsed.timestamp;
            }
            appendMessage(
                definitions[localMessageType]->globalMessageNumber,
                parsed,
                result,
                deviceUTCOffsetSeconds
            );
        } else {
            const std::uint8_t localMessageType = header & 0x0FU;
            const bool isDefinition = (header & 0x40U) != 0;
            const bool hasDeveloperData = (header & 0x20U) != 0;
            if (isDefinition) {
                definitions[localMessageType] = parseDefinition(reader, hasDeveloperData);
            } else {
                if (!definitions[localMessageType]) {
                    throw FITError(
                        FITErrorKind::missingDefinition,
                        "FIT data message has no definition.",
                        recordOffset, 0, localMessageType
                    );
                }
                ParsedMessage parsed = parseDataMessage(
                    *definitions[localMessageType],
                    reader,
                    std::nullopt,
                    compressedDistanceAccumulator,
                    developerFieldDescriptions,
                    strydDevelopers
                );
                if (parsed.timestamp) {
                    lastTimestamp = parsed.timestamp;
                }
                if (definitions[localMessageType]->globalMessageNumber == kDeveloperDataIDMessage
                    && parsed.developerDataID.index) {
                    strydDevelopers[*parsed.developerDataID.index] = parsed.developerDataID.isStryd();
                }
                if (definitions[localMessageType]->globalMessageNumber
                    == kDeveloperFieldDescriptionMessage) {
                    if (parsed.developerFieldDescription.developerDataIndex
                        && parsed.developerFieldDescription.fieldDefinitionNumber) {
                        developerFieldDescriptions[parsed.developerFieldDescription.key()]
                            = parsed.developerFieldDescription;
                    }
                }
                appendMessage(
                    definitions[localMessageType]->globalMessageNumber,
                    parsed,
                    result,
                    deviceUTCOffsetSeconds
                );
            }
        }
        if (reader.offset() <= recordOffset) {
            throw malformedRecord(recordOffset);
        }
    }
    if (!result.fileUTCOffsetSeconds) result.fileUTCOffsetSeconds = deviceUTCOffsetSeconds;
    return result;
}

// FIT permits chained activities. Loading only the first one is silent data
// loss, but watches also append heart-rate strap data or settings as segments
// of their own. Accept padding and intact segments without any activity, and
// never ignore a second or damaged stream.
void rejectFurtherActivities(FITByteView bytes, std::size_t offset, const FITParserOptions &options,
                             std::size_t &messageCount) {
    while (true) {
        while (offset != bytes.size && (bytes[offset] == 0 || bytes[offset] == 0xff)) ++offset;
        if (offset == bytes.size) return;
        const FITByteView tail{bytes.data + offset, bytes.size - offset};
        if (tail.size < 14 || tail[0] < 12 || tail[8] != '.' || tail[9] != 'F'
            || tail[10] != 'I' || tail[11] != 'T') {
            throw FITError(FITErrorKind::malformedRecord, "Unexpected data after FIT checksum.");
        }
        bool activity = true;
        try {
            const FITSegment segment = readSegment(tail, options.validateCRC);
            // Definitions already count. Charge one slot only for empty segments
            // so they cannot evade the work limit or penalize normal attachments.
            if (segment.dataStart == segment.dataEnd && ++messageCount > options.maximumMessageCount) {
                throw FITError(FITErrorKind::recordLimitExceeded,
                    "FIT message count exceeds the configured limit.", offset,
                    options.maximumMessageCount, messageCount);
            }
            const auto parsed = parseMessages(tail, segment, options.maximumMessageCount, messageCount);
            activity = !parsed.records.empty() || !parsed.sessions.empty() || !parsed.laps.empty();
            offset += segment.end;
        } catch (const FITError &error) {
            if (error.kind() == FITErrorKind::recordLimitExceeded) throw;
            // Unreadable, so it cannot be shown to be harmless.
        }
        if (activity) {
            throw FITError(FITErrorKind::chainedFile, "Chained FIT activities must be split before import.");
        }
    }
}

} // namespace

bool FITRawRecord::hasTelemetryPayload() const noexcept {
    return timestamp
        || latitude
        || longitude
        || altitudeMeters
        || heartRate
        || cadence
        || distanceMeters
        || speedMetersPerSecond
        || powerWatts
        || strydPowerWatts
        || verticalOscillationCentimeters
        || groundContactTimeMilliseconds
        || groundContactTimePercent
        || groundContactTimeBalancePercent
        || verticalRatioPercent
        || respirationRateBreathsPerMinute
        || stepSpeedLossPercent
        || formPowerWatts
        || airPowerWatts
        || legSpringStiffnessKilonewtonsPerMeter
        || stepLengthMeters
        || temperatureCelsius
        || strydTemperatureCelsius
        || strydHumidityPercent;
}

bool FITRawEvent::isTimerStart() const noexcept {
    return event && eventType && *event == 0 && *eventType == 0;
}

bool FITRawEvent::isTimerStop() const noexcept {
    return event && eventType && *event == 0
        && (*eventType == 1 || *eventType == 4
            || *eventType == 8 || *eventType == 9);
}

FITParseResult FITParser::parse(FITByteView bytes) const {
    if (bytes.data == nullptr && bytes.size != 0) {
        throw FITError(
            FITErrorKind::malformedRecord,
            "FIT byte storage is unavailable."
        );
    }
    if (bytes.size > options_.maximumFileSizeBytes) {
        throw FITError(
            FITErrorKind::fileTooLarge,
            "FIT file exceeds the configured size limit.",
            0,
            options_.maximumFileSizeBytes,
            bytes.size
        );
    }
    if (bytes.size < 14) {
        throw FITError(
            FITErrorKind::fileTooSmall,
            "FIT file is too small.",
            0,
            14,
            bytes.size
        );
    }

    const FITSegment activity = readSegment(bytes, options_.validateCRC);
    std::size_t messageCount = 0;
    rejectFurtherActivities(bytes, activity.end, options_, messageCount);
    FITParseResult result = parseMessages(bytes, activity, options_.maximumMessageCount, messageCount);

    if (result.records.empty()) {
        throw FITError(
            FITErrorKind::noRecordMessages,
            "FIT contains no record messages."
        );
    }
    // COROS stores Stryd running power in the standard field. Require the
    // Stryd-specific companion values on the same record; ordinary COROS or
    // Garmin native power must never become Stryd power just by being present.
    if (result.hasCorosFileID) {
        for (auto &record : result.records) {
            if (!record.strydPowerWatts && record.powerWatts
                && record.formPowerWatts && record.airPowerWatts
                && record.legSpringStiffnessKilonewtonsPerMeter
                && *record.formPowerWatts >= 0 && *record.airPowerWatts >= 0
                && std::isfinite(*record.legSpringStiffnessKilonewtonsPerMeter)
                && *record.legSpringStiffnessKilonewtonsPerMeter >= 0) {
                record.strydPowerWatts = record.powerWatts;
            }
        }
    }
    return result;
}

} // namespace rto::fit
