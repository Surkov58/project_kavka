set(ODID_DIR "opendroneid-core-c/libopendroneid")

idf_component_register(SRCS "${ODID_DIR}/opendroneid.c" "${ODID_DIR}/wifi.c"
                       INCLUDE_DIRS "${ODID_DIR}")

# Knihovna pouziva %u pro uint32_t. Na Xtensa je uint32_t typu
# "long unsigned int", ale ma stejnou velikost, takze vypis je spravny.
# Varovani potlacime jen pro tuto komponentu, knihovnu nemenime.
target_compile_options(${COMPONENT_LIB} PRIVATE -Wno-format)