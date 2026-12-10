// SPDX-License-Identifier: Apache-2.0
// Copyright (c) 2026 CoAsia Nexell Co., Ltd.
#pragma once
// Standard UVC controls on the same Media Foundation device used for capture
// and XU requests. No vendor SDK and no second capture filter are needed.
#if defined(_WIN32)
#include <memory>
#include <string>

namespace cndcam::win {

struct UvcRange {
    long min = 0, max = 0, step = 0, def = 0;
    bool can_auto = false;
};

class UvcControls {
public:
    enum class Control { kExposure, kWhiteBalance, kPowerLine };
    UvcControls();
    ~UvcControls();
    UvcControls(const UvcControls&) = delete;
    UvcControls& operator=(const UvcControls&) = delete;

    bool open(const std::string& node_path);
    void close();
    bool range(Control control, UvcRange& out) const;
    bool get(Control control, long& value, bool& automatic) const;
    bool set(Control control, long value, bool automatic);

private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};

}  // namespace cndcam::win
#endif
