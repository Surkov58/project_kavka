set(ODID_DIR "opendroneid-core-c/libopendroneid")

idf_component_register(SRCS "${ODID_DIR}/opendroneid.c" "${ODID_DIR}/wifi.c"
                       INCLUDE_DIRS "${ODID_DIR}")

# The library prints uint32_t with %u. On Xtensa uint32_t is
# "long unsigned int", but it has the same size, so the output is correct.
# We turn off the warning only for this component and do not change the library.
target_compile_options(${COMPONENT_LIB} PRIVATE -Wno-format)