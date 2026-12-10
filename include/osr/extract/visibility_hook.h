#pragma once

#include <cstddef>

#include "osr/extract/walkable_areas.h"

// Makes more sense to put into osr namespace and not vis or xxx (future algorithm)
namespace osr {

walkable_areas_hook visibility_graph_hook();

}  // namespace osr