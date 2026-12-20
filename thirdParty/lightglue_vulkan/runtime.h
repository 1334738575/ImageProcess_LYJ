#pragma once

#include <filesystem>
#include <string>

namespace lgvk {

extern thread_local std::string error;
std::filesystem::path modelDirectory(const char* directory);

} // namespace lgvk
