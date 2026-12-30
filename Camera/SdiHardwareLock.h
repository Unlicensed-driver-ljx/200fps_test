#pragma once
#include <mutex>
inline std::recursive_mutex& sdiHardwareMutex(){static std::recursive_mutex m;return m;}
