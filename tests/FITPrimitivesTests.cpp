#include "FITByteReader.hpp"
#include "FITCRC.hpp"
#include "FITFieldDecoder.hpp"

#include <cassert>
#include <cmath>
#include <cstdint>
#include <limits>
#include <stdexcept>
#include <string>

using namespace rto::fit;

namespace {

void testByteReader() {
    const std::uint8_t bytes[] = {
        0x01, 0x02, 0x03, 0x04, 0x05, 0x06, 0x07, 0x08, 0x09
    };
    FITByteReader reader(bytes, sizeof(bytes));
    assert(reader.readUInt8() == 0x01);
    assert(reader.readUInt16(FITEndian::little) == 0x0302);
    assert(reader.readUInt16(FITEndian::big) == 0x0405);
    assert(reader.readUInt32(FITEndian::little) == 0x09080706);
    assert(reader.isAtEnd());

    FITByteReader bounded(bytes, sizeof(bytes), 1, 5);
    const FITByteView view = bounded.readBytes(2);
    assert(view.size == 2 && view[0] == 0x02 && view[1] == 0x03);
    bounded.skip(2);
    assert(bounded.isAtEnd());

    bool threw = false;
    try {
        bounded.readUInt8();
    } catch (const FITError &error) {
        threw = true;
        assert(error.kind() == FITErrorKind::malformedRecord);
        assert(error.offset() == 5);
    }
    assert(threw);

    threw = false;
    try {
        FITByteReader overflow(bytes, sizeof(bytes), 7, 8);
        overflow.readBytes(std::numeric_limits<std::size_t>::max());
    } catch (const FITError &error) {
        threw = true;
        assert(error.offset() == 7);
    }
    assert(threw);
}

void testCRC() {
    assert(computeFITCRC(nullptr, 0) == 0);
    const std::uint8_t bytes[] = {1, 2, 3};
    assert(computeFITCRC(bytes, sizeof(bytes)) == 0xA110);
    assert(computeFITCRC(bytes, 2) != computeFITCRC(bytes, sizeof(bytes)));
}

void testFieldDecoder() {
    const std::uint8_t signed8[] = {0xFE};
    const auto signedValue = decodeFITNumber(
        FITByteView{signed8, sizeof(signed8)}, 1, FITEndian::little);
    assert(signedValue && *signedValue == -2.0);

    const std::uint8_t zero[] = {0};
    assert(decodeFITNumber(FITByteView{zero, sizeof(zero)}, 0, FITEndian::little));
    const std::uint8_t invalidUnsigned8[] = {0xFF};
    assert(!decodeFITNumber(
        FITByteView{invalidUnsigned8, sizeof(invalidUnsigned8)},
        0,
        FITEndian::little));

    const std::uint8_t zero64[8]{};
    const std::uint8_t max64[] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};
    for (const auto endian : {FITEndian::little, FITEndian::big}) {
        assert(decodeFITNumber({zero64, sizeof(zero64)}, 0x8F, endian) == 0.0);
        assert(!decodeFITNumber({max64, sizeof(max64)}, 0x8F, endian));
        assert(!decodeFITNumber({zero64, sizeof(zero64)}, 0x90, endian));
        assert(decodeFITNumber({max64, sizeof(max64)}, 0x90, endian).has_value());
    }

    const std::uint8_t signed16[] = {0x34, 0x12};
    const auto little16 = decodeFITNumber(
        FITByteView{signed16, sizeof(signed16)}, 3, FITEndian::little);
    assert(little16 && *little16 == 0x1234);
    const auto big16 = decodeFITNumber(
        FITByteView{signed16, sizeof(signed16)}, 3, FITEndian::big);
    assert(big16 && *big16 == 0x3412);

    const std::uint8_t floatBytes[] = {0x00, 0x00, 0xC0, 0x3F};
    const auto floatValue = decodeFITNumber(
        FITByteView{floatBytes, sizeof(floatBytes)}, 8, FITEndian::little);
    assert(floatValue && std::abs(*floatValue - 1.5) < 1e-6);

    const std::uint8_t nanBytes[] = {0x00, 0x00, 0xC0, 0x7F};
    const auto nanValue = decodeFITNumber(
        FITByteView{nanBytes, sizeof(nanBytes)}, 8, FITEndian::little);
    assert(!nanValue);
    const std::uint8_t bigNan[] = {0x7F, 0xC0, 0x00, 0x00};
    const std::uint8_t infinity[] = {0x00, 0x00, 0x80, 0x7F};
    const std::uint8_t doubleNan[] = {0, 0, 0, 0, 0, 0, 0xF8, 0x7F};
    const std::uint8_t doubleInfinity[] = {0, 0, 0, 0, 0, 0, 0xF0, 0xFF};
    assert(!decodeFITNumber({bigNan, sizeof(bigNan)}, 8, FITEndian::big));
    assert(!decodeFITNumber({infinity, sizeof(infinity)}, 8, FITEndian::little));
    assert(!decodeFITNumber({doubleNan, sizeof(doubleNan)}, 9, FITEndian::little));
    assert(!decodeFITNumber({doubleInfinity, sizeof(doubleInfinity)}, 9, FITEndian::little));

    const std::uint8_t invalidFloat[] = {0xFF, 0xFF, 0xFF, 0xFF};
    assert(!decodeFITNumber(
        FITByteView{invalidFloat, sizeof(invalidFloat)},
        8,
        FITEndian::little));

    const std::uint8_t text[] = {'F', 'I', 'T', 0, 'x'};
    const auto stringValue = decodeFITString(FITByteView{text, sizeof(text)});
    assert(stringValue && *stringValue == "FIT");
    const std::uint8_t empty[] = {0, 0};
    assert(!decodeFITString(FITByteView{empty, sizeof(empty)}));
}

} // namespace

int main() {
    testByteReader();
    testCRC();
    testFieldDecoder();
    return 0;
}
