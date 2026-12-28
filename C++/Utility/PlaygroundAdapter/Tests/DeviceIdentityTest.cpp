#ifdef NDEBUG
#undef NDEBUG
#endif
#include "CameraDeviceIdentity.h"

#include <pylon/PylonIncludes.h>

#include <cassert>
#include <string>
#include <vector>

namespace {

Pylon::CDeviceInfo deviceWithMac(const std::string& mac)
{
    Pylon::CDeviceInfo info;
    info.SetModelName("acA1300-60gm");
    info.SetMacAddress(mac.c_str());
    return info;
}

} // namespace

int main()
{
    Pylon::PylonAutoInitTerm autoInit;

    // Existing model and serial output is unchanged, and serial takes precedence over the MAC.
    {
        Pylon::CDeviceInfo info;
        info.SetModelName("acA1300-60gm");
        info.SetSerialNumber("24012345");
        assert(CameraDeviceIdentity::deviceIdFor(info) == "acA1300-60gm #24012345");

        Pylon::CDeviceInfo serialOnly;
        serialOnly.SetSerialNumber("SN-7");
        assert(CameraDeviceIdentity::deviceIdFor(serialOnly) == "SN-7");

        Pylon::CDeviceInfo withMac;
        withMac.SetModelName("acA1300-60gm");
        withMac.SetSerialNumber("24012345");
        withMac.SetMacAddress("00:30:53:12:34:56");
        withMac.SetFullName("acA1300-60gm (192.168.1.10)");
        assert(CameraDeviceIdentity::deviceIdFor(withMac) == "acA1300-60gm #24012345");
    }

    // A changed address keeps the same MAC-based id instead of the address-bearing full name.
    {
        Pylon::CDeviceInfo first = deviceWithMac("00:30:53:12:34:56");
        first.SetIpAddress("192.168.1.10");
        first.SetFullName("acA1300-60gm (192.168.1.10)");

        Pylon::CDeviceInfo second = deviceWithMac("00:30:53:12:34:56");
        second.SetIpAddress("10.0.0.7");
        second.SetFullName("acA1300-60gm (10.0.0.7)");

        const std::string firstId = CameraDeviceIdentity::deviceIdFor(first);
        const std::string secondId = CameraDeviceIdentity::deviceIdFor(second);
        assert(firstId == "mac:00:30:53:12:34:56");
        assert(firstId == secondId);
        assert(firstId.find("192.168.1.10") == std::string::npos);
        assert(secondId.find("10.0.0.7") == std::string::npos);
    }

    // MAC forms normalize to one stable id, while distinct MACs stay distinct.
    {
        const Pylon::CDeviceInfo canonical = deviceWithMac("00:30:53:12:34:56");
        assert(CameraDeviceIdentity::deviceIdFor(deviceWithMac("00-30-53-12-34-56"))
            == CameraDeviceIdentity::deviceIdFor(canonical));
        assert(CameraDeviceIdentity::deviceIdFor(deviceWithMac("003053123456"))
            == CameraDeviceIdentity::deviceIdFor(canonical));
        assert(CameraDeviceIdentity::deviceIdFor(deviceWithMac("0030.5312.3456"))
            == CameraDeviceIdentity::deviceIdFor(canonical));
        assert(CameraDeviceIdentity::deviceIdFor(deviceWithMac("00:30:53:AB:CD:EF"))
            == "mac:00:30:53:ab:cd:ef");

        const Pylon::CDeviceInfo other = deviceWithMac("00:30:53:12:34:57");
        assert(CameraDeviceIdentity::deviceIdFor(canonical) != CameraDeviceIdentity::deviceIdFor(other));
    }

    // Absent or empty serial uses a valid MAC; missing, zero, broadcast and malformed MACs fall
    // back to the full name. Missing pylon properties never leak the unavailable marker.
    {
        Pylon::CDeviceInfo absentSerial;
        absentSerial.SetMacAddress("00:30:53:12:34:56");
        assert(CameraDeviceIdentity::deviceIdFor(absentSerial) == "mac:00:30:53:12:34:56");

        Pylon::CDeviceInfo emptySerial;
        emptySerial.SetSerialNumber("");
        emptySerial.SetMacAddress("00:30:53:12:34:56");
        assert(CameraDeviceIdentity::deviceIdFor(emptySerial) == "mac:00:30:53:12:34:56");

        Pylon::CDeviceInfo markedSerial;
        markedSerial.SetSerialNumber("N/A");
        markedSerial.SetMacAddress("00:30:53:12:34:56");
        assert(CameraDeviceIdentity::deviceIdFor(markedSerial) == "mac:00:30:53:12:34:56");

        const std::vector<std::string> invalidMacs{
            "", "N/A", "not-a-mac", "00:30:53:12:34", "00:30:53:12:34:56:78",
            "GG:30:53:12:34:56", "00:30-53:12:34:56", "00::30:53:12:34:56",
            "00:00:00:00:00:00", "ff:ff:ff:ff:ff:ff"};
        for (const auto& mac : invalidMacs) {
            Pylon::CDeviceInfo info;
            info.SetMacAddress(mac.c_str());
            info.SetFullName("acA1300-60gm (192.168.1.10)");
            assert(CameraDeviceIdentity::deviceIdFor(info) == "acA1300-60gm (192.168.1.10)");
        }

        Pylon::CDeviceInfo missing;
        const std::string missingId = CameraDeviceIdentity::deviceIdFor(missing);
        assert(missingId.empty());
        assert(missingId.find("N/A") == std::string::npos);
        const auto fields = CameraDeviceIdentity::fieldsOf(missing);
        assert(fields.serialNumber.empty() && fields.modelName.empty()
            && fields.friendlyName.empty() && fields.normalizedMac.empty()
            && fields.fullName.empty());

        Pylon::CDeviceInfo markedModel;
        markedModel.SetModelName("N/A");
        markedModel.SetSerialNumber("SN-9");
        assert(CameraDeviceIdentity::deviceIdFor(markedModel) == "SN-9");
    }

    return 0;
}
