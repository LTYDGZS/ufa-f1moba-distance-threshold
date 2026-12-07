# UFA distance-threshold mouse acceleration module
zephyr_library()
zephyr_library_sources_ifdef(CONFIG_ZMK_INPUT_PROCESSOR_DISTANCE_THRESHOLD
    src/td_input.c
)
