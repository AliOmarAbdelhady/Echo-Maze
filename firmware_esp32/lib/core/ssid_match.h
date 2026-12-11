#ifndef ECHOMAZE_SSID_MATCH_H
#define ECHOMAZE_SSID_MATCH_H

// Matches a configured Wi-Fi name against a name seen in a scan, ignoring letter case and the apostrophe style.
// iPhone Personal Hotspot names come from the device name and usually contain the typographic apostrophe
// U+2019 ("Youssef’s iPhone", UTF-8 E2 80 99), while a name typed on a keyboard has the ASCII one ('). The SSID
// is raw bytes, so the two never compare equal (IEEE 802.11 SSID: 0-32 octets). The car connects with the
// SCANNED bytes, so the access point sees its exact name.

#include <cstddef>
#include <cstdint>

namespace echomaze {
namespace core {

// Next normalised character of a UTF-8 SSID: U+2018 / U+2019 / U+02BC become '\'', ASCII letters lower case.
// Advances i past the consumed bytes. Returns 0 at the end.
inline char ssidNextNormalised(const char *s, size_t &i) {
    const auto b = static_cast<uint8_t>(s[i]);
    if (b == 0) return 0;
    if (b == 0xE2 && static_cast<uint8_t>(s[i + 1]) == 0x80 &&
        (static_cast<uint8_t>(s[i + 2]) == 0x98 || static_cast<uint8_t>(s[i + 2]) == 0x99)) {
        i += 3;
        return '\'';
    }
    if (b == 0xCA && static_cast<uint8_t>(s[i + 1]) == 0xBC) {   // U+02BC modifier letter apostrophe
        i += 2;
        return '\'';
    }
    i += 1;
    return (b >= 'A' && b <= 'Z') ? static_cast<char>(b - 'A' + 'a') : static_cast<char>(b);
}

inline bool ssidMatches(const char *configured, const char *seen) {
    if (configured == nullptr || seen == nullptr || configured[0] == 0) return false;
    size_t i = 0, j = 0;
    for (;;) {
        const char a = ssidNextNormalised(configured, i);
        const char b = ssidNextNormalised(seen, j);
        if (a != b) return false;
        if (a == 0) return true;
    }
}

}  // namespace core
}  // namespace echomaze

#endif  // ECHOMAZE_SSID_MATCH_H
