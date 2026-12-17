// SPDX-License-Identifier: BSD-3-Clause
#pragma once

#include <urdf/model.h>

#include "hsky_self_filtering_core/model/model_source.h"

namespace robot_self_filter_model
{
urdf::Model parseUrdfModel(const std::string & robot_description);
LinkExpansions resolveUrdfLinkExpansions(const urdf::Model & model, const UrdfModelSource & source);
}  // namespace robot_self_filter_model
