idf_component_register(
    SRCS "main.cpp"
    INCLUDE_DIRS "."
    REQUIRES
        esp32-camera
        hand_detect
        esp-dl
        heap
)
