#include "runtime.h"

#include <stdexcept>
#ifdef LGVK_PACKAGE_NAME
#ifdef _WIN32
#include <windows.h>
#else
#include <dlfcn.h>
#endif
#endif

namespace lgvk {

thread_local std::string error;

std::filesystem::path modelDirectory(const char* directory) {
    if (directory) return std::filesystem::u8path(directory);
#ifdef LGVK_PACKAGE_NAME
    // Resolve relative to this library even when the host changes its working directory.
    static const char anchor = 0;
#ifdef _WIN32
    HMODULE module = nullptr;
    if (!GetModuleHandleExW(GET_MODULE_HANDLE_EX_FLAG_FROM_ADDRESS |
                            GET_MODULE_HANDLE_EX_FLAG_UNCHANGED_REFCOUNT,
                            reinterpret_cast<LPCWSTR>(&anchor), &module))
        throw std::runtime_error("Cannot locate " LGVK_PACKAGE_NAME);
    std::wstring filename(32768, L'\0');
    const auto length = GetModuleFileNameW(module, filename.data(), DWORD(filename.size()));
    if (!length || length == filename.size())
        throw std::runtime_error("Cannot resolve the path of " LGVK_PACKAGE_NAME);
    filename.resize(length);
#else
    Dl_info info{};
    if (!dladdr(&anchor, &info) || !info.dli_fname)
        throw std::runtime_error("Cannot resolve the path of " LGVK_PACKAGE_NAME);
    const char* filename = info.dli_fname;
#endif
    return std::filesystem::path(filename).parent_path() / LGVK_RESOURCE_FOLDER;
#else
    throw std::invalid_argument("Missing model directory");
#endif
}

} // namespace lgvk
