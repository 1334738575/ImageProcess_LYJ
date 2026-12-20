cmake_minimum_required(VERSION 3.20)

# A previous installation may also contain a consumer's own example build.
file(STRINGS "${manifest}" installed ENCODING UTF-8)
foreach(path IN LISTS installed)
    file(RELATIVE_PATH relative "${CMAKE_CURRENT_BINARY_DIR}" "${path}")
    list(APPEND files "${relative}")
endforeach()
file(ARCHIVE_CREATE OUTPUT "${archive}.tmp" PATHS ${files} FORMAT zip)
file(RENAME "${archive}.tmp" "${archive}")
