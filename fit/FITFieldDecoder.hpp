#ifndef RTO_FIT_FIELD_DECODER_HPP
#define RTO_FIT_FIELD_DECODER_HPP

#include "FITByteReader.hpp"

#include <cstdint>
#include <optional>
#include <string>

namespace rto::fit {

std::optional<std::string> decodeFITString(FITByteView bytes);

std::optional<double> decodeFITNumber(
    FITByteView bytes,
    std::uint8_t baseType,
    FITEndian endian
);

} // namespace rto::fit

#endif
