#include "FITCRC.hpp"

namespace rto::fit {

std::uint16_t computeFITCRC(
    const std::uint8_t *bytes,
    std::size_t count
) noexcept {
    static constexpr std::uint16_t table[] = {
        0x0000, 0xCC01, 0xD801, 0x1400,
        0xF001, 0x3C00, 0x2800, 0xE401,
        0xA001, 0x6C00, 0x7800, 0xB401,
        0x5000, 0x9C01, 0x8801, 0x4400,
    };

    std::uint16_t crc = 0;
    if (bytes == nullptr && count != 0) {
        return crc;
    }
    for (std::size_t index = 0; index < count; ++index) {
        const std::uint8_t byte = bytes[index];
        std::uint16_t value = table[crc & 0x0F];
        crc = static_cast<std::uint16_t>((crc >> 4) & 0x0FFF);
        crc = static_cast<std::uint16_t>(crc ^ value ^ table[byte & 0x0F]);

        value = table[crc & 0x0F];
        crc = static_cast<std::uint16_t>((crc >> 4) & 0x0FFF);
        crc = static_cast<std::uint16_t>(crc ^ value ^ table[(byte >> 4) & 0x0F]);
    }
    return crc;
}

} // namespace rto::fit
