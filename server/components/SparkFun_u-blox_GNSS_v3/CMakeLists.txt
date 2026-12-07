file(GLOB_RECURSE SRCS "lib/src/*.cpp")
idf_component_register(
    SRCS ${SRCS}
    INCLUDE_DIRS "lib/src"
    REQUIRES arduino-esp32
)

# At -O2 GCC flags a possibly uninitialised variable in the library's own
# "unsafe" isGNSSenabled() overload, which the firmware doesn't call. Keep
# the upstream sources untouched: report it as a warning, not an error.
target_compile_options(${COMPONENT_LIB} PRIVATE -Wno-error=maybe-uninitialized)
