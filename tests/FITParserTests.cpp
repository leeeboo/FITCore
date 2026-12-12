#include "FITParser.hpp"

#include "FITCRC.hpp"
#include "StrydFITFixture.hpp"

#include <cassert>
#include <cstdio>
#include <cstdint>
#include <string>
#include <vector>

using namespace rto::fit;

namespace {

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

void appendPackedSpeedDistance(std::vector<std::uint8_t> &bytes,
    std::uint16_t speed, std::uint16_t distance) {
    const std::uint32_t packed = speed | (static_cast<std::uint32_t>(distance) << 12);
    bytes.push_back(static_cast<std::uint8_t>(packed & 0xFF));
    bytes.push_back(static_cast<std::uint8_t>((packed >> 8) & 0xFF));
    bytes.push_back(static_cast<std::uint8_t>((packed >> 16) & 0xFF));
}

void appendDefinition(
    std::vector<std::uint8_t> &data,
    const std::vector<FITFieldDefinition> &fields
) {
    data.push_back(0x40); // normal definition, local message 0
    data.push_back(0); // reserved
    data.push_back(0); // little endian
    appendUInt16(data, 20); // record message
    data.push_back(static_cast<std::uint8_t>(fields.size()));
    for (const FITFieldDefinition &field : fields) {
        data.push_back(field.number);
        data.push_back(field.size);
        data.push_back(field.baseType);
    }
}

void appendDefinitionForLocal(
    std::vector<std::uint8_t> &data,
    std::uint8_t localMessageType,
    const std::vector<FITFieldDefinition> &fields
) {
    data.push_back(static_cast<std::uint8_t>(0x40U | localMessageType));
    data.push_back(0);
    data.push_back(0);
    appendUInt16(data, 20);
    data.push_back(static_cast<std::uint8_t>(fields.size()));
    for (const FITFieldDefinition &field : fields) {
        data.push_back(field.number);
        data.push_back(field.size);
        data.push_back(field.baseType);
    }
}

std::vector<std::uint8_t> makeFIT(
    const std::vector<std::uint8_t> &data,
    bool validFileCRC = true
) {
    std::vector<std::uint8_t> file(14, 0);
    file[0] = 14;
    file[1] = 0x10;
    file[8] = '.';
    file[9] = 'F';
    file[10] = 'I';
    file[11] = 'T';
    file[4] = static_cast<std::uint8_t>(data.size() & 0xFF);
    file[5] = static_cast<std::uint8_t>((data.size() >> 8) & 0xFF);
    file[6] = static_cast<std::uint8_t>((data.size() >> 16) & 0xFF);
    file[7] = static_cast<std::uint8_t>((data.size() >> 24) & 0xFF);
    const std::uint16_t headerCRC = computeFITCRC(file.data(), 12);
    file[12] = static_cast<std::uint8_t>(headerCRC & 0xFF);
    file[13] = static_cast<std::uint8_t>((headerCRC >> 8) & 0xFF);
    file.insert(file.end(), data.begin(), data.end());
    const std::uint16_t fileCRC = computeFITCRC(file.data(), file.size());
    file.push_back(static_cast<std::uint8_t>((validFileCRC ? fileCRC : fileCRC ^ 0xFFFF) & 0xFF));
    file.push_back(static_cast<std::uint8_t>(((validFileCRC ? fileCRC : fileCRC ^ 0xFFFF) >> 8) & 0xFF));
    return file;
}

void testZeroHeaderCRC() {
    std::vector<std::uint8_t> data;
    appendDefinition(data, {{253, 4, 6}, {4, 1, 2}});
    data.push_back(0);
    appendUInt32(data, 1000);
    data.push_back(90);
    auto file = makeFIT(data);
    file[12] = file[13] = 0;
    file.resize(file.size() - 2);
    appendUInt16(file, computeFITCRC(file.data(), file.size()));
    assert(FITParser().parse({file.data(), file.size()}).records.size() == 1);
    file.back() ^= 1;
    try {
        FITParser().parse({file.data(), file.size()});
        assert(false);
    } catch (const FITError &error) {
        assert(error.kind() == FITErrorKind::fileCRCMismatch);
    }
    file[12] = 1;
    try {
        FITParser().parse({file.data(), file.size()});
        assert(false);
    } catch (const FITError &error) {
        assert(error.kind() == FITErrorKind::headerCRCMismatch);
    }
}

void testRecordFieldsAndCRC() {
    std::vector<std::uint8_t> data;
    appendDefinition(data, {
        {253, 4, 6}, // timestamp, uint32
        {5, 4, 6}, // distance, uint32 / 100
        {6, 4, 6}, // speed, uint32 / 1000
    });
    data.push_back(0);
    appendUInt32(data, 1'000);
    appendUInt32(data, 1'250);
    appendUInt32(data, 3'500);
    data.push_back(0);
    appendUInt32(data, 1'001);
    appendUInt32(data, 1'500);
    appendUInt32(data, 3'750);

    const std::vector<std::uint8_t> file = makeFIT(data);
    FITParser parser;
    const FITParseResult result = parser.parse(FITByteView{file.data(), file.size()});
    assert(result.records.size() == 2);
    assert(result.records[0].timestamp && *result.records[0].timestamp == 1'000);
    assert(result.records[0].distanceMeters && *result.records[0].distanceMeters == 12.5);
    assert(result.records[0].speedMetersPerSecond && *result.records[0].speedMetersPerSecond == 3.5);
    assert(result.records[1].timestamp && *result.records[1].timestamp == 1'001);

    bool threw = false;
    try {
        const std::vector<std::uint8_t> invalid = makeFIT(data, false);
        static_cast<void>(parser.parse(FITByteView{invalid.data(), invalid.size()}));
    } catch (const FITError &error) {
        threw = error.kind() == FITErrorKind::fileCRCMismatch;
    }
    assert(threw);
}

void testCompressedTimestampAndDistance() {
    std::vector<std::uint8_t> data;
    appendDefinition(data, {
        {253, 4, 6}, // timestamp
        {8, 3, 13}, // compressed speed/distance
    });
    appendDefinitionForLocal(data, 1, {
        {8, 3, 13}, // compressed speed/distance omits timestamp field
    });
    data.push_back(0);
    appendUInt32(data, 1'000);
    appendPackedSpeedDistance(data, 200, 16);
    data.push_back(static_cast<std::uint8_t>(0x80U | (1U << 5) | 13U)); // timestamp 1005
    appendPackedSpeedDistance(data, 250, 32);

    const std::vector<std::uint8_t> file = makeFIT(data);
    const FITParseResult result = FITParser().parse(
        FITByteView{file.data(), file.size()}
    );
    assert(result.records.size() == 2);
    assert(result.records[1].timestamp && *result.records[1].timestamp == 1'005);
    assert(result.records[0].speedMetersPerSecond
        && *result.records[0].speedMetersPerSecond == 2.0);
    assert(result.records[0].distanceMeters
        && *result.records[0].distanceMeters == 1.0);
    assert(result.records[1].speedMetersPerSecond
        && *result.records[1].speedMetersPerSecond == 2.5);
    assert(result.records[1].distanceMeters
        && *result.records[1].distanceMeters == 2.0);
}

void testCompressedTimestampBoundaries() {
    const auto parse = [](const std::vector<std::uint8_t> &data) {
        const auto file = makeFIT(data);
        return FITParser().parse({file.data(), file.size()});
    };
    const auto malformed = [&](const std::vector<std::uint8_t> &data) {
        try {
            parse(data);
            assert(false);
        } catch (const FITError &error) {
            assert(error.kind() == FITErrorKind::malformedRecord);
        }
    };
    std::vector<std::uint8_t> data;
    appendDefinition(data, {{253, 4, 0x86}, {3, 1, 2}});
    auto missing = data;
    missing.insert(missing.end(), {0x89, 151});
    malformed(missing);
    data.push_back(0);
    appendUInt32(data, 1000);
    data.push_back(150);
    auto reused = data;
    reused.insert(reused.end(), {0x89, 151, 0x81, 152});
    const auto records = parse(reused).records;
    assert(records.size() == 3 && records[1].timestamp == 1001 && records[1].heartRate == 151);
    assert(records[2].timestamp == 1025 && records[2].heartRate == 152);
    appendDefinitionForLocal(data, 1, {{253, 2, 0x84}, {3, 1, 2}});
    data.insert(data.end(), {0xA9, 150});
    malformed(data);

    data.clear();
    appendDefinition(data, {{253, 4, 0x86}, {3, 1, 2}});
    data.push_back(0);
    appendUInt32(data, UINT32_MAX - 2);
    data.insert(data.end(), {150, 0x9E, 151});
    assert(parse(data).records.back().timestamp == UINT32_MAX - 1);
    data.insert(data.end(), {0x9F, 152});
    malformed(data);
    data[data.size() - 2] = 0x81;
    malformed(data);
}

void testOutOfRangeRecordIntegers() {
    std::vector<std::uint8_t> data;
    appendDefinition(data, {{253, 4, 0x88}, {3, 4, 0x88}});
    data.push_back(0);
    appendUInt32(data, 0x7F7FFFFF); // Largest finite float.
    appendUInt32(data, 0x7F7FFFFF);
    const auto invalid = makeFIT(data);
    try {
        FITParser().parse({invalid.data(), invalid.size()});
        assert(false);
    } catch (const FITError &error) {
        assert(error.kind() == FITErrorKind::noRecordMessages);
    }
    data.push_back(0);
    appendUInt32(data, 0x447A0000); // 1000
    appendUInt32(data, 0x7F7FFFFF);
    const auto mixed = makeFIT(data);
    const auto records = FITParser().parse({mixed.data(), mixed.size()}).records;
    assert(records.size() == 1 && records.front().timestamp == 1000 && !records.front().heartRate);
}

void testCompressedSpeedAndDistanceFallbacks() {
    for (bool packedFirst : {false, true}) {
        std::vector<std::uint8_t> data;
        std::vector<FITFieldDefinition> fields{{253, 4, 6}, {5, 4, 6}, {6, 2, 4}};
        fields.insert(packedFirst ? fields.begin() + 1 : fields.end(), {8, 3, 13});
        appendDefinition(data, fields);
        appendDefinitionForLocal(data, 1, {{253, 4, 6}, {8, 3, 13}});

        data.push_back(0);
        appendUInt32(data, 1'000);
        if (packedFirst) appendPackedSpeedDistance(data, 350, 4064);
        appendUInt32(data, 51'000); // 510 m has low 12 bits 4064 at 16 units/m.
        appendUInt16(data, 3'501); // More precise than the compressed speed.
        if (!packedFirst) appendPackedSpeedDistance(data, 350, 4064);

        data.push_back(1);
        appendUInt32(data, 1'001);
        appendPackedSpeedDistance(data, 350, 4095); // Last tick before rollover.
        data.push_back(1);
        appendUInt32(data, 1'002);
        appendPackedSpeedDistance(data, 350, 16);
        data.push_back(1);
        appendUInt32(data, 1'003);
        appendPackedSpeedDistance(data, 4095, 4095); // All-ones byte array is missing.

        const auto file = makeFIT(data);
        const auto parsed = FITParser().parse({file.data(), file.size()});
        assert(parsed.records.size() == 4);
        assert(parsed.records[0].speedMetersPerSecond == 3.501);
        assert(parsed.records[0].distanceMeters == 510.0);
        assert(parsed.records[1].distanceMeters == 511.9375);
        assert(parsed.records[2].distanceMeters == 513.0);
        assert(!parsed.records[3].speedMetersPerSecond);
        assert(!parsed.records[3].distanceMeters);
    }
}

void testDistanceAnchorRespectsCompressedPrecision() {
    struct Case {
        std::uint32_t fullCentimeters;
        std::uint16_t packedSpeed;
        std::uint16_t packedDistance;
        std::uint16_t nextDistance;
        double expectedMeters;
    };
    const Case cases[] = {
        {10'019, 0, 1602, 1602, 100.125}, // Same packed tick at rest.
        {25'600, 350, 4095, 0, 256.0}, // Packed value is in the previous turn.
        {51'000, 350, 100, 4064, 510.0}, // Inconsistent packed component.
        {10'019, 4095, 4095, 1602, 100.125}, // Invalid packed value at the anchor.
        {1, 0, 4095, 0, 0.0}, // Below the first tick; cannot seed a negative turn.
    };
    for (const auto &fixture : cases) {
        for (bool packedFirst : {false, true}) {
            std::vector<std::uint8_t> data;
            std::vector<FITFieldDefinition> fields{{253, 4, 6}, {5, 4, 6}};
            fields.insert(packedFirst ? fields.begin() + 1 : fields.end(), {8, 3, 13});
            appendDefinition(data, fields);
            appendDefinitionForLocal(data, 1, {{253, 4, 6}, {8, 3, 13}});
            data.push_back(0);
            appendUInt32(data, 1'000);
            if (packedFirst) appendPackedSpeedDistance(data, fixture.packedSpeed, fixture.packedDistance);
            appendUInt32(data, fixture.fullCentimeters);
            if (!packedFirst) appendPackedSpeedDistance(data, fixture.packedSpeed, fixture.packedDistance);
            data.push_back(1);
            appendUInt32(data, 1'001);
            appendPackedSpeedDistance(data, 0, fixture.nextDistance);

            const auto file = makeFIT(data);
            const auto parsed = FITParser().parse({file.data(), file.size()});
            assert(parsed.records.size() == 2);
            assert(parsed.records[0].distanceMeters == fixture.fullCentimeters / 100.0);
            assert(parsed.records[1].distanceMeters == fixture.expectedMeters);
        }
    }
}

std::vector<std::uint8_t> developerRecords(const std::string &name,
    bool bigEndian, bool includeDescription = true) {
    std::vector<std::uint8_t> data;
    if (includeDescription) {
        data = {0x43, 0, 0, 206, 0, 4,
            0, 1, 2, 1, 1, 2, 2, 1, 2, 3, 32, 7,
            3, 1, 4, 0x88};
        data.insert(data.end(), name.begin(), name.end());
        data.insert(data.end(), 32 - name.size(), 0);
    }
    // Record is local 0; developer index 1 / field 4, as on the failing device.
    data.insert(data.end(), {0x60, 0, static_cast<std::uint8_t>(bigEndian),
        static_cast<std::uint8_t>(bigEndian ? 0 : 20),
        static_cast<std::uint8_t>(bigEndian ? 20 : 0), 1, 253, 4, 0x86,
        1, 4, 4, 1});
    for (const auto bits : {0x7FC00000U, 0x7F800000U, 0xFF800000U,
            0xFFFFFFFFU, 0x7F7FFFFFU, 0x41A00000U}) {
        data.push_back(0);
        if (bigEndian) {
            data.insert(data.end(), {0, 0, 3, 0xE8});
            for (int shift : {24, 16, 8, 0}) data.push_back(static_cast<std::uint8_t>(bits >> shift));
        } else {
            appendUInt32(data, 1000);
            appendUInt32(data, bits);
        }
    }
    return data;
}

void testInvalidDeveloperValuesAreMissing() {
    for (bool bigEndian : {false, true}) {
        for (const std::string name : {"skin_temperature", "Air Power", "Form Power",
                "Leg Spring Stiffness"}) {
            const auto file = makeFIT(developerRecords(name, bigEndian));
            const auto parsed = FITParser().parse({file.data(), file.size()});
            assert(parsed.records.size() == 6);
            for (std::size_t index = 0; index < 4; ++index) {
                assert(!parsed.records[index].airPowerWatts);
                assert(!parsed.records[index].formPowerWatts);
                assert(!parsed.records[index].legSpringStiffnessKilonewtonsPerMeter);
            }
            // A finite float too large for int is missing, without a cast overflow.
            assert(!parsed.records[4].airPowerWatts);
            assert(!parsed.records[4].formPowerWatts);
            if (name == "Air Power") assert(parsed.records[5].airPowerWatts == 20);
            if (name == "Form Power") assert(parsed.records[5].formPowerWatts == 20);
            if (name == "Leg Spring Stiffness") {
                assert(parsed.records[5].legSpringStiffnessKilonewtonsPerMeter == 20);
            }
        }
    }
}

void testStructuralErrors() {
    bool threw = false;
    try {
        FITParser().parse(FITByteView{nullptr, 0});
    } catch (const FITError &error) {
        threw = error.kind() == FITErrorKind::fileTooSmall;
    }
    assert(threw);

    std::vector<std::uint8_t> data{0};
    const std::vector<std::uint8_t> file = makeFIT(data);
    threw = false;
    try {
        static_cast<void>(FITParser().parse(FITByteView{file.data(), file.size()}));
    } catch (const FITError &error) {
        threw = error.kind() == FITErrorKind::missingDefinition;
    }
    assert(threw);
}

} // namespace

void testStrydPowerSourcesStaySeparate() {
    const auto parse = [](const rto::tests::StrydFITOptions &options) {
        const auto bytes = rto::tests::strydFIT(options);
        return FITParser().parse({bytes.data(), bytes.size()});
    };
    for (bool bigEndian : {false, true}) {
        rto::tests::StrydFITOptions options;
        options.bigEndian = bigEndian;
        auto parsed = parse(options);
        assert(parsed.records[0].powerWatts == 320);
        assert(parsed.records[0].strydPowerWatts == 240);
        assert(parsed.records[1].strydPowerWatts == 0);
        assert(!parsed.records[2].strydPowerWatts);
        options.nativePower = false;
        parsed = parse(options);
        assert(parsed.records.size() == 3); // Developer-only records survive.
        assert(!parsed.records[0].powerWatts);
        assert(parsed.records[0].strydPowerWatts == 240);
        options.scale = 2;
        options.offset = 1;
        assert(parse(options).records[0].strydPowerWatts == 119);
        options.offset = -1;
        assert(parse(options).records[0].strydPowerWatts == 121);
        options = {};
        options.bigEndian = bigEndian;
        options.knownApplication = false;
        assert(!parse(options).records[0].strydPowerWatts);
        options.developerManufacturer = true;
        assert(parse(options).records[0].strydPowerWatts == 240);
        options.powerDataIndex = 2; // A different developer's Power is unrelated.
        assert(!parse(options).records[0].strydPowerWatts);
        options = {};
        options.bigEndian = bigEndian;
        options.nativeMessage = 19; // Lap Power must not become record power.
        assert(!parse(options).records[0].strydPowerWatts);
        options.nativeMessage = 20;
        options.nativeField = 4;
        assert(!parse(options).records[0].strydPowerWatts);
        options.nativeField = 7;
        options.floatPower = true;
        options.values = {0x7FC00000, 0x7F800000, 0xFF800000, 0xBF800000,
            0x7F7FFFFF, 0x43708000}; // NaN, +/-inf, -1, overflow, 240.5
        parsed = parse(options);
        for (std::size_t i = 0; i < 5; ++i) assert(!parsed.records[i].strydPowerWatts);
        assert(parsed.records[5].strydPowerWatts == 241);
    }
    rto::tests::StrydFITOptions coros;
    coros.manufacturer = 294;
    coros.knownApplication = false;
    coros.developerPower = false;
    coros.companions = true;
    assert(parse(coros).records[0].strydPowerWatts == 320);
    assert(parse(coros).records[1].strydPowerWatts == 0);
    coros.companions = false;
    assert(!parse(coros).records[0].strydPowerWatts); // Native COROS alone.
    coros.companions = true;
    coros.manufacturer = 1;
    assert(!parse(coros).records[0].strydPowerWatts); // Native Garmin stays separate.
}

int main() {
    testStrydPowerSourcesStaySeparate();
    try {
        testRecordFieldsAndCRC();
        testZeroHeaderCRC();
        testCompressedTimestampAndDistance();
        testCompressedTimestampBoundaries();
        testOutOfRangeRecordIntegers();
        testCompressedSpeedAndDistanceFallbacks();
        testDistanceAnchorRespectsCompressedPrecision();
        testStructuralErrors();
        testInvalidDeveloperValuesAreMissing();
    } catch (const FITError &error) {
        std::fprintf(stderr, "unexpected FITError kind=%d offset=%zu: %s\n",
            static_cast<int>(error.kind()), error.offset(), error.what());
        return 1;
    }
    return 0;
}
