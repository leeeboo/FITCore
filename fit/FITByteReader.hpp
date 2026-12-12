#ifndef RTO_FIT_BYTE_READER_HPP
#define RTO_FIT_BYTE_READER_HPP

#include "FITError.hpp"

#include <cstddef>
#include <cstdint>

namespace rto::fit {

enum class FITEndian {
    little,
    big,
};

struct FITByteView {
    const std::uint8_t *data = nullptr;
    std::size_t size = 0;

    const std::uint8_t &operator[](std::size_t index) const noexcept {
        return data[index];
    }

    const std::uint8_t *begin() const noexcept { return data; }
    const std::uint8_t *end() const noexcept {
        return data == nullptr ? nullptr : data + size;
    }
};

class FITByteReader final {
public:
    FITByteReader(
        const std::uint8_t *data,
        std::size_t size,
        std::size_t offset = 0,
        std::size_t endOffset = static_cast<std::size_t>(-1)
    );

    bool isAtEnd() const noexcept { return offset_ >= endOffset_; }
    std::size_t offset() const noexcept { return offset_; }
    std::size_t endOffset() const noexcept { return endOffset_; }

    std::uint8_t readUInt8();
    std::uint16_t readUInt16(FITEndian endian);
    std::uint32_t readUInt32(FITEndian endian);
    std::uint64_t readUInt64(FITEndian endian);
    FITByteView readBytes(std::size_t count);
    void skip(std::size_t count);

private:
    void require(std::size_t count) const;

    const std::uint8_t *data_;
    std::size_t size_;
    std::size_t offset_;
    std::size_t endOffset_;
};

std::uint16_t readUInt16(const FITByteView &bytes, FITEndian endian) noexcept;
std::uint32_t readUInt32(const FITByteView &bytes, FITEndian endian) noexcept;

} // namespace rto::fit

#endif
