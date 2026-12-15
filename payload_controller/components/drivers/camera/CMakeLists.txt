idf_component_register(
    SRCS camera.cpp
    INCLUDE_DIRS "."
    REQUIRES util
    PRIV_REQUIRES DDS
)
