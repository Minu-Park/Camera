#ifndef CAMERA_DEVICE_IDENTITY_H
#define CAMERA_DEVICE_IDENTITY_H

/**
 * @file CameraDeviceIdentity.h
 * @brief Stable device ids and safe property reads for copied pylon identities.
 */

#include <pylon/DeviceInfo.h>

#include <cstddef>
#include <optional>
#include <string>

namespace CameraDeviceIdentity {

/** @brief Copied pylon device properties with unavailable values treated as missing. */
struct Fields {
    std::string serialNumber;
    std::string modelName;
    std::string friendlyName;
    std::string normalizedMac;
    std::string fullName;
};

/** @brief Reads one property, mapping pylon's unavailable marker and SDK failures to empty. */
template<typename Getter>
[[nodiscard]] inline std::string safeProperty(Getter&& getter)
{
    try {
        const auto value = getter();
        const std::string text(value.c_str());
        if (text == Pylon::CInfoBase::PropertyNotAvailable) return {};
        return text;
    } catch (const Pylon::GenericException&) {
        return {};
    }
}

/**
 * @brief Normalizes a valid MAC address to lowercase colon-separated octets.
 * @details Accepts colon, hyphen, dotted or plain 12-digit hex forms. Zero and broadcast
 *          addresses are placeholders rather than device identities and are rejected.
 */
[[nodiscard]] inline std::optional<std::string> normalizedMac(const std::string& text)
{
    const auto hexValue = [](const char character) -> int {
        if (character >= '0' && character <= '9') return character - '0';
        if (character >= 'a' && character <= 'f') return character - 'a' + 10;
        if (character >= 'A' && character <= 'F') return character - 'A' + 10;
        return -1;
    };
    constexpr char kHexDigits[] = "0123456789abcdef";

    std::string digits;
    digits.reserve(12U);
    const std::size_t size = text.size();
    if (size == 12U) {
        for (const char character : text) {
            const int value = hexValue(character);
            if (value < 0) return std::nullopt;
            digits.push_back(kHexDigits[value]);
        }
    } else if (size == 17U) {
        const char separator = text[2];
        if (separator != ':' && separator != '-') return std::nullopt;
        for (std::size_t index = 0; index < size; ++index) {
            if (index % 3U == 2U) {
                if (text[index] != separator) return std::nullopt;
                continue;
            }
            const int value = hexValue(text[index]);
            if (value < 0) return std::nullopt;
            digits.push_back(kHexDigits[value]);
        }
    } else if (size == 14U) {
        if (text[4] != '.' || text[9] != '.') return std::nullopt;
        for (std::size_t index = 0; index < size; ++index) {
            if (index == 4U || index == 9U) continue;
            const int value = hexValue(text[index]);
            if (value < 0) return std::nullopt;
            digits.push_back(kHexDigits[value]);
        }
    } else {
        return std::nullopt;
    }

    if (digits == "000000000000" || digits == "ffffffffffff") return std::nullopt;

    std::string normalized;
    normalized.reserve(17U);
    for (std::size_t octet = 0; octet < 6U; ++octet) {
        if (octet != 0U) normalized.push_back(':');
        normalized.push_back(digits[octet * 2U]);
        normalized.push_back(digits[octet * 2U + 1U]);
    }
    return normalized;
}

/** @brief Copies the identity fields used by discovery and device lookup. */
[[nodiscard]] inline Fields fieldsOf(const Pylon::CDeviceInfo& info)
{
    Fields fields;
    fields.serialNumber = safeProperty([&info] { return info.GetSerialNumber(); });
    fields.modelName = safeProperty([&info] { return info.GetModelName(); });
    fields.friendlyName = safeProperty([&info] { return info.GetFriendlyName(); });
    fields.fullName = safeProperty([&info] { return info.GetFullName(); });
    const std::string mac = safeProperty([&info] { return info.GetMacAddress(); });
    if (const auto normalized = normalizedMac(mac)) fields.normalizedMac = *normalized;
    return fields;
}

/**
 * @brief Builds the stable pylon device id from copied fields.
 * @details A serial keeps the existing model/serial output. Without a serial, a normalized
 *          valid MAC gets the distinct `mac:` prefix, and the full name stays the final fallback.
 */
[[nodiscard]] inline std::string deviceIdFor(const Fields& fields)
{
    if (!fields.serialNumber.empty()) {
        return fields.modelName.empty()
            ? fields.serialNumber
            : fields.modelName + " #" + fields.serialNumber;
    }
    if (!fields.normalizedMac.empty()) return "mac:" + fields.normalizedMac;
    return fields.fullName;
}

/** @brief Builds the stable pylon device id directly from a device identity. */
[[nodiscard]] inline std::string deviceIdFor(const Pylon::CDeviceInfo& info)
{
    return deviceIdFor(fieldsOf(info));
}

} // namespace CameraDeviceIdentity

#endif // CAMERA_DEVICE_IDENTITY_H
