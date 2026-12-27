idf_component_register(SRCS "main.cpp" "https.cpp")
target_link_options(${COMPONENT_LIB} INTERFACE "LINKER:--wrap=uart_write_bytes")
