#ifndef RTO_FIT_ERROR_HPP
#define RTO_FIT_ERROR_HPP

#include <cstddef>
#include <stdexcept>
#include <string>
#include <utility>

namespace rto::fit {

enum class FITErrorKind {
    fileTooSmall,
    fileTooLarge,
    unsupportedFileType,
    unsupportedHeaderSize,
    invalidSignature,
    truncatedFile,
    headerCRCMismatch,
    fileCRCMismatch,
    malformedRecord,
    missingDefinition,
    recordLimitExceeded,
    activityDurationLimitExceeded,
    noRecordMessages,
    chainedFile,
};

/// FIT parsing failures carry only structural information.  In particular,
/// this type intentionally does not retain the user-supplied file path or
/// record contents so it is safe to map to the public C ABI error buffer.
class FITError final : public std::runtime_error {
public:
    FITError(
        FITErrorKind kind,
        std::string message,
        std::size_t offset = 0,
        std::size_t expected = 0,
        std::size_t actual = 0
    )
        : std::runtime_error(std::move(message)),
          kind_(kind),
          offset_(offset),
          expected_(expected),
          actual_(actual) {}

    FITErrorKind kind() const noexcept { return kind_; }
    std::size_t offset() const noexcept { return offset_; }
    std::size_t expected() const noexcept { return expected_; }
    std::size_t actual() const noexcept { return actual_; }

private:
    FITErrorKind kind_;
    std::size_t offset_;
    std::size_t expected_;
    std::size_t actual_;
};

inline FITError malformedRecord(std::size_t offset) {
    return FITError(
        FITErrorKind::malformedRecord,
        "Malformed FIT record.",
        offset
    );
}

} // namespace rto::fit

#endif
