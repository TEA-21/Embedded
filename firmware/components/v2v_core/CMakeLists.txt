idf_component_register(
    SRCS
        "../../../core/src/packet.cpp"
        "../../../core/src/sal.cpp"
        "../../../core/src/ekf.cpp"
        "../../../core/src/neighbor_table.cpp"
        "../../../core/src/collision.cpp"
        "../../../core/src/security.cpp"
        "../../../core/src/congestion.cpp"
        "../../../core/src/v2v_engine.cpp"
    INCLUDE_DIRS
        "../../../core/include"
        "../../../hal"
)

target_compile_options(${COMPONENT_LIB} PRIVATE
    -Wall -Wextra -Werror -O2 -std=gnu++17 -fno-exceptions -fno-rtti
)
