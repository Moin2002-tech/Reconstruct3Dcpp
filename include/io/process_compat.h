#pragma once

#ifdef _WIN32
#include <process.h>
#else
#include <unistd.h>
#endif

#include <cstdint>

inline std::int32_t current_process_id() {
#ifdef _WIN32
    return static_cast<std::int32_t>(_getpid());
#else
    return static_cast<std::int32_t>(getpid());
#endif
}