#pragma once

#include "../fit/FITCRC.hpp"

#include <array>
#include <cstdint>
#include <cstring>
#include <string>
#include <vector>

namespace rto::tests {

struct StrydFITOptions {
    std::uint16_t manufacturer = 1;
    bool knownApplication = true;
    bool developerManufacturer = false;
    bool developerPower = true;
    bool nativePower = true;
    bool companions = false;
    bool weather = false;
    bool watchWeather = false;
    bool bigEndian = false;
    bool floatPower = false;
    std::uint8_t powerDataIndex = 1;
    std::uint16_t nativeMessage = 20;
    std::uint8_t nativeField = 7;
    std::uint8_t scale = 1;
    std::int8_t offset = 0;
    std::string name = "Power";
    std::vector<std::uint32_t> values{240, 0, 65535};
};

// Synthetic metadata and values only. No real activity or device identifiers.
inline std::vector<std::uint8_t> strydFIT(const StrydFITOptions &options = {}) {
    using Bytes = std::vector<std::uint8_t>;
    Bytes data;
    const auto integer = [](Bytes &out, std::uint32_t value, int size, bool bigEndian = false) {
        for (int index = 0; index < size; ++index) {
            const int shift = (bigEndian ? size - index - 1 : index) * 8;
            out.push_back(static_cast<std::uint8_t>(value >> shift));
        }
    };
    data = {0x41, 0, 0, 0, 0, 1, 1, 2, 0x84, 1};
    integer(data, options.manufacturer, 2);
    data.insert(data.end(), {0x43, 0, 0, 207, 0, 3, 1, 16, 13, 2, 2, 0x84, 3, 1, 2, 3});
    std::array<std::uint8_t, 16> app{
        0x18, 0xFB, 0x2C, 0xF0, 0x1A, 0x4B, 0x43, 0x0D,
        0xAD, 0x66, 0x98, 0x8C, 0x84, 0x74, 0x21, 0xF4};
    if (!options.knownApplication) app.fill(0x42);
    data.insert(data.end(), app.begin(), app.end());
    integer(data, options.developerManufacturer ? 95 : 65535, 2);
    data.push_back(1);
    data.insert(data.end(), {0x42, 0, 0, 206, 0, 8,
        0, 1, 2, 1, 1, 2, 2, 1, 2, 3, 32, 7,
        6, 1, 2, 7, 1, 1, 14, 2, 0x84, 15, 1, 2});
    const auto description = [&](std::uint8_t field, std::uint8_t type, const std::string &name,
                                 std::uint16_t nativeMessage, std::uint8_t nativeField) {
        data.insert(data.end(), {2, 1, field, type});
        const auto length = name.size() < 31 ? name.size() : 31;
        data.insert(data.end(), name.begin(), name.begin() + length);
        data.insert(data.end(), 32 - length, 0);
        data.push_back(field == 0 ? options.scale : 1);
        data.push_back(field == 0 ? static_cast<std::uint8_t>(options.offset) : 0);
        integer(data, nativeMessage, 2);
        data.push_back(nativeField);
    };
    if (options.developerPower) description(0, options.floatPower ? 0x88 : 0x84,
        options.name, options.nativeMessage, options.nativeField);
    if (options.weather) {
        description(15, 2, "Stryd Humidity", 20, 255);
        description(16, 1, "Stryd Temperature", 20, 13);
        description(100, 2, "Baseline Humidity", 18, 255);
    }
    if (options.companions) {
        description(8, 0x84, "Form Power", 20, 255);
        description(9, 0x88, "Leg Spring Stiffness", 20, 255);
        description(11, 0x84, "Air Power", 20, 255);
    }
    data.insert(data.end(), {0x60, 0, static_cast<std::uint8_t>(options.bigEndian)});
    integer(data, 20, 2, options.bigEndian);
    data.insert(data.end(), {static_cast<std::uint8_t>(1 + options.nativePower + options.weather), 253, 4, 0x86});
    if (options.nativePower) data.insert(data.end(), {7, 2, 0x84});
    if (options.weather) data.insert(data.end(), {13, 1, 1});
    data.push_back(static_cast<std::uint8_t>(options.developerPower
        + (options.companions ? 3 : 0) + (options.weather ? 3 : 0)));
    if (options.developerPower) data.insert(data.end(), {0,
        static_cast<std::uint8_t>(options.floatPower ? 4 : 2), options.powerDataIndex});
    if (options.companions) data.insert(data.end(), {8, 2, 1, 9, 4, 1, 11, 2, 1});
    if (options.weather) data.insert(data.end(), {15, 1, 1, 16, 1, 1, 100, 1, 1});
    for (std::size_t index = 0; index < options.values.size(); ++index) {
        data.push_back(0);
        integer(data, 1000 + static_cast<std::uint32_t>(index) * 2, 4, options.bigEndian);
        if (options.nativePower) integer(data, index == 1 ? 0 : 320, 2, options.bigEndian);
        if (options.weather) data.push_back(29);
        if (options.developerPower) integer(data, options.values[index], options.floatPower ? 4 : 2, options.bigEndian);
        if (options.companions) {
            integer(data, 50, 2, options.bigEndian);
            integer(data, 0x41200000, 4, options.bigEndian); // 10.0f kN/m
            integer(data, 5, 2, options.bigEndian);
        }
        if (options.weather) {
            constexpr std::uint8_t humidity[] = {100, 0, 101, 255, 75};
            constexpr std::uint8_t temperature[] = {26, 0, 127, 252, 127};
            data.insert(data.end(), {humidity[index % 5], temperature[index % 5], 73});
        }
    }
    if (options.watchWeather) {
        data.insert(data.end(), {0x44, 0, 0, 128, 0, 4,
            253, 4, 0x86, 0, 1, 0, 1, 1, 1, 7, 1, 2});
        const auto weather = [&](int time, std::uint8_t report, std::uint8_t t, std::uint8_t rh) {
            data.push_back(4);
            integer(data, time, 4);
            data.insert(data.end(), {report, t, rh});
        };
        weather(1008, 0, 127, 82);
        weather(1004, 1, 45, 99); // Hourly forecast.
        weather(1004, 2, 43, 98); // Daily forecast.
        weather(1004, 0, 254, 101);
        weather(1002, 0, 127, 255);
        weather(1000, 0, 0, 0);
    }
    Bytes file{14, 0x20, 0, 0};
    integer(file, static_cast<std::uint32_t>(data.size()), 4);
    file.insert(file.end(), {'.', 'F', 'I', 'T'});
    integer(file, fit::computeFITCRC(file.data(), file.size()), 2);
    file.insert(file.end(), data.begin(), data.end());
    integer(file, fit::computeFITCRC(file.data(), file.size()), 2);
    return file;
}

} // namespace rto::tests
