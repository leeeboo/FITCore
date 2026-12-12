#ifndef RTO_FIT_CRC_HPP
#define RTO_FIT_CRC_HPP

#include <cstddef>
#include <cstdint>

namespace rto::fit {

std::uint16_t computeFITCRC(
    const std::uint8_t *bytes,
    std::size_t count
) noexcept;

} // namespace rto::fit

#endif
