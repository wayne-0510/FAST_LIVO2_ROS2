// SPDX-License-Identifier: GPL-2.0-only
// Internal (PRIVATE) camera factory.
#pragma once

#include "camera_model.h"
#include "fast_livo/core/config.h"

#include <memory>

namespace fast_livo
{

std::unique_ptr<CameraModel> makeCamera(const CameraConfig &cfg);

} // namespace fast_livo
