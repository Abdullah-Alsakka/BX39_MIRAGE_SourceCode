idf_component_register(
    SRCS
        "Ethernet/socket.c"
        "Ethernet/wizchip_conf.c"
        "Ethernet/W5500/w5500.c"
        "Internet/DHCP/dhcp.c"
    INCLUDE_DIRS
        "."
        "Ethernet"
        "Ethernet/W5500"
        "Internet/DHCP"
)

target_compile_definitions(${COMPONENT_LIB} PUBLIC _WIZCHIP_=5500)
