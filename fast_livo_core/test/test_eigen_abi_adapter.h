// SPDX-License-Identifier: GPL-2.0-only
#pragma once

#include "fast_livo/core/types.h"

#include <cstddef>

namespace fast_livo::test_abi
{

// Compiled WITHOUT -march=native to simulate a default-distro external adapter/driver TU.
PointCloudPtr adapterMakeCloud(std::size_t n);
PointCloudRgbPtr adapterMakeRgbCloud(std::size_t n);
void adapterAppendCloud(PointCloudPtr &cloud, std::size_t extra);
void adapterAppendRgbCloud(PointCloudRgbPtr &cloud, std::size_t extra);

} // namespace fast_livo::test_abi
