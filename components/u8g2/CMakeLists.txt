# u8g2 (https://github.com/olikraus/u8g2): solo la librería C. Se excluye MUI (menús), que no
# se usa; el linker descarta las fuentes y los controladores que no se referencian.
file(GLOB U8G2_SRCS csrc/*.c)
list(FILTER U8G2_SRCS EXCLUDE REGEX "/mui[^/]*\\.c$")
idf_component_register(SRCS ${U8G2_SRCS} INCLUDE_DIRS csrc)
