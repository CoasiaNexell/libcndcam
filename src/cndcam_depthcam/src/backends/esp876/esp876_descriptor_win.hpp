// SPDX-License-Identifier: Apache-2.0
// Copyright (c) 2026 CoAsia Nexell Co., Ltd.
#pragma once
// USB descriptor decoding for the Windows diagnostic reader. The Linux reader
// keeps its existing implementation. No vendor layout data is involved.
#include "esp876_xu.hpp"

#include <cstdio>
#include <cstring>

namespace cndcam::esp876::detail {

inline bool decodeXuDescriptor(const std::uint8_t* data, std::size_t size,
                               const std::uint8_t* expected_guid, int interface_number,
                               XuInfo& out) {
    if (!data || !expected_guid) return false;
    bool video_control = false;
    for (std::size_t at = 0; at < size;) {
        if (size - at < 2) return false;
        const auto* d = data + at;
        const std::size_t length = d[0];
        if (length < 2 || length > size - at) return false;
        if (d[1] == 0x04) { // USB INTERFACE descriptor
            if (length < 9) return false;
            const auto interface_id = d[2];
            const auto interface_class = d[5];
            const auto interface_subclass = d[6];
            video_control = interface_class == 0x0e && interface_subclass == 0x01 &&
                            (interface_number < 0 || interface_id == interface_number);
        } else if (video_control && d[1] == 0x24 && length >= 3 && d[2] == 0x06) {
            // UVC VC_EXTENSION_UNIT: 24 + bNrInPins + bControlSize bytes.
            if (length < 24) return false;
            const std::size_t input_pin_count = d[21]; // bNrInPins
            const std::size_t control_size_at = 22u + input_pin_count;
            if (control_size_at >= length) return false;
            const std::size_t control_bytes = d[control_size_at]; // bControlSize
            if (length != 24u + input_pin_count + control_bytes) return false;
            if (std::memcmp(d + 4, expected_guid, 16) == 0) {
                // XuInfo's fixed bitmap must remain safe for its consumers.
                if (control_bytes > sizeof(out.bm_controls)) return false;
                const auto* g = d + 4;
                char guid[37];
                std::snprintf(guid, sizeof(guid),
                    "%02x%02x%02x%02x-%02x%02x-%02x%02x-%02x%02x-%02x%02x%02x%02x%02x%02x",
                    g[3], g[2], g[1], g[0], g[5], g[4], g[7], g[6],
                    g[8], g[9], g[10], g[11], g[12], g[13], g[14], g[15]);
                out.guid = guid;
                out.unit_id = d[3]; // bUnitID
                out.num_controls = d[20]; // bNumControls
                out.control_size = static_cast<std::uint8_t>(control_bytes);
                std::memset(out.bm_controls, 0, sizeof(out.bm_controls));
                std::memcpy(out.bm_controls, d + control_size_at + 1, control_bytes);
                out.descriptor_read = true;
                return true;
            }
        }
        at += length;
    }
    return false;
}

} // namespace cndcam::esp876::detail
