idf_component_register(SRCS "main.c"
                       INCLUDE_DIRS "."
                       REQUIRES remote_id device_activation nvs_flash
                       LDFRAGMENTS linker_fragment.lf)
