#include "FITByteReader.hpp"

namespace rto::fit {

namespace {

std::size_t normalizedEndOffset(std::size_t size, std::size_t endOffset) {
    return endOffset == static_cast<std::size_t>(-1) ? size : endOffset;
}

} // namespace

FITByteReader::FITByteReader(
    const std::uint8_t *data,
    std::size_t size,
    std::size_t offset,
    std::size_t endOffset
)
    : data_(data),
      size_(size),
      offset_(offset),
      endOffset_(normalizedEndOffset(size, endOffset)) {
    if ((data_ == nullptr && size_ != 0)
        || offset_ > endOffset_
        || endOffset_ > size_) {
        throw malformedRecord(offset_);
    }
}

void FITByteReader::require(std::size_t count) const {
    // Comparing against the remaining span avoids offset + count overflow.
    if (count > endOffset_ - offset_) {
        throw malformedRecord(offset_);
    }
}

std::uint8_t FITByteReader::readUInt8() {
    require(1);
    return data_[offset_++];
}

std::uint16_t readUInt16(const FITByteView &bytes, FITEndian endian) noexcept {
    if (endian == FITEndian::little) {
        return static_cast<std::uint16_t>(
            static_cast<std::uint32_t>(bytes[0])
            | (static_cast<std::uint32_t>(bytes[1]) << 8)
        );
    }
    return static_cast<std::uint16_t>(
        (static_cast<std::uint32_t>(bytes[0]) << 8)
        | static_cast<std::uint32_t>(bytes[1])
    );
}

std::uint32_t readUInt32(const FITByteView &bytes, FITEndian endian) noexcept {
    if (endian == FITEndian::little) {
        return static_cast<std::uint32_t>(bytes[0])
            | (static_cast<std::uint32_t>(bytes[1]) << 8)
            | (static_cast<std::uint32_t>(bytes[2]) << 16)
            | (static_cast<std::uint32_t>(bytes[3]) << 24);
    }
    return (static_cast<std::uint32_t>(bytes[0]) << 24)
        | (static_cast<std::uint32_t>(bytes[1]) << 16)
        | (static_cast<std::uint32_t>(bytes[2]) << 8)
        | static_cast<std::uint32_t>(bytes[3]);
}

std::uint32_t FITByteReader::readUInt32(FITEndian endian) {
    return ::rto::fit::readUInt32(readBytes(4), endian);
}

std::uint16_t FITByteReader::readUInt16(FITEndian endian) {
    return ::rto::fit::readUInt16(readBytes(2), endian);
}

std::uint64_t FITByteReader::readUInt64(FITEndian endian) {
    const FITByteView bytes = readBytes(8);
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

FITByteView FITByteReader::readBytes(std::size_t count) {
    require(count);
    const FITByteView result{
        data_ == nullptr ? nullptr : data_ + offset_,
        count
    };
    offset_ += count;
    return result;
}

void FITByteReader::skip(std::size_t count) {
    require(count);
    offset_ += count;
}

} // namespace rto::fit
