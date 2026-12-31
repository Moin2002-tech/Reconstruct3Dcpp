//
// Reconstruct3D — default writer registrations (internal, not public API).
//
#pragma once

#include "io/registry.h"

namespace reconstruct3d::io {

/// \brief Return a registry with all built-in writers registered.
WriterRegistry build_default_registry();

}  // namespace reconstruct3d::io