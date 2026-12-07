file(GLOB_RECURSE SRCS "lib/src/*.cpp")
idf_component_register(
    SRCS ${SRCS}
    INCLUDE_DIRS "lib/src"
    REQUIRES arduino-esp32
)
