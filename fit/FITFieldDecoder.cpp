#include "FITFieldDecoder.hpp"

#include <cmath>
#include <cstring>
#include <limits>

namespace rto::fit {

namespace {

std::size_t byteWidth(std::uint8_t baseNumber) noexcept {
    switch (baseNumber) {
    case 0:
    case 1:
    case 2:
    case 10:
    case 13:
        return 1;
    case 3:
    case 4:
    case 11:
        return 2;
    case 5:
    case 6:
    case 8:
    case 12:
        return 4;
    case 9:
    case 14:
    case 15:
    case 16:
        return 8;
    default:
        return 0;
    }
}

std::uint64_t unsignedInteger(
    FITByteView bytes,
    FITEndian endian
) noexcept {
    std::uint64_t value = 0;
    if (endian == FITEndian::little) {
        for (std::size_t index = 0; index < bytes.size; ++index) {
            value |= static_cast<std::uint64_t>(bytes[index]) << (index * 8);
        }
    } else {
        for (std::size_t index = 0; index < bytes.size; ++index) {
            value = (value << 8) | static_cast<std::uint64_t>(bytes[index]);
        }
    }
    return value;
}

bool isInvalid(
    std::uint64_t raw,
    std::uint8_t baseNumber,
    std::size_t width
) noexcept {
    switch (baseNumber) {
    case 0:
    case 2:
        return raw == 0xFF;
    case 1:
        return raw == 0x7F;
    case 3:
        return raw == 0x7FFF;
    case 4:
        return raw == 0xFFFF;
    case 5:
        return raw == 0x7FFF'FFFF;
    case 6:
        return raw == 0xFFFF'FFFF;
    case 10:
    case 11:
    case 12:
    case 16:
        return raw == 0;
    case 14:
        return raw == 0x7FFF'FFFF'FFFF'FFFF;
    case 8:
        return raw == 0xFFFF'FFFF;
    case 9:
    case 15:
        return raw == std::numeric_limits<std::uint64_t>::max();
    case 13:
        return false;
    default:
        return raw == (width >= 8
            ? std::numeric_limits<std::uint64_t>::max()
            : ((std::uint64_t{1} << (width * 8)) - 1));
    }
}

template <typename T>
T bitCast(std::uint64_t raw) noexcept {
    T value{};
    static_assert(sizeof(T) <= sizeof(raw), "FIT scalar must fit in 64 bits");
    std::memcpy(&value, &raw, sizeof(T));
    return value;
}

} // namespace

std::optional<std::string> decodeFITString(FITByteView bytes) {
    std::size_t length = 0;
    while (length < bytes.size && bytes[length] != 0) {
        ++length;
    }
    if (length == 0) {
        return std::nullopt;
    }
    return std::string(
        reinterpret_cast<const char *>(bytes.data),
        length
    );
}

std::optional<double> decodeFITNumber(
    FITByteView bytes,
    std::uint8_t baseType,
    FITEndian endian
) {
    const std::uint8_t baseNumber = baseType & 0x1F;
    const std::size_t width = byteWidth(baseNumber);
    if (width == 0 || bytes.size < width) {
        return std::nullopt;
    }

    const FITByteView scalar{bytes.data, width};
    const std::uint64_t raw = unsignedInteger(scalar, endian);
    if (isInvalid(raw, baseNumber, width)) {
        return std::nullopt;
    }

    switch (baseNumber) {
    case 1:
        return static_cast<double>(static_cast<std::int8_t>(raw & 0xFF));
    case 3:
        return static_cast<double>(static_cast<std::int16_t>(raw & 0xFFFF));
    case 5:
        return static_cast<double>(static_cast<std::int32_t>(raw & 0xFFFF'FFFF));
    case 8: {
        const double value = static_cast<double>(bitCast<float>(raw));
        return std::isfinite(value) ? std::optional<double>(value) : std::nullopt;
    }
    case 9: {
        const double value = bitCast<double>(raw);
        return std::isfinite(value) ? std::optional<double>(value) : std::nullopt;
    }
    case 14:
        return static_cast<double>(static_cast<std::int64_t>(raw));
    default:
        return static_cast<double>(raw);
    }
}

} // namespace rto::fit
