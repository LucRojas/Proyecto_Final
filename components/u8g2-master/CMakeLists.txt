# u8g2 (https://github.com/olikraus/u8g2): solo la librería C. El linker descarta las fuentes y
# los controladores que no se usan.
file(GLOB U8G2_SRCS csrc/*.c)
idf_component_register(SRCS ${U8G2_SRCS} INCLUDE_DIRS csrc)
