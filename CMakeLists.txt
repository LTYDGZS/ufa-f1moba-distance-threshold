# UFA Windows legacy mouse acceleration module
zephyr_library()
zephyr_library_sources_ifdef(CONFIG_ZMK_INPUT_PROCESSOR_WIN_ACCEL
    src/win_accel.c
)
zephyr_library_sources_ifdef(CONFIG_ZMK_INPUT_PROCESSOR_BALLISTIC_Z
    src/ballistic_z.c
)
