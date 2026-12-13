idf_component_register(SRCS "probe.c" "period.c" "../../main/can.c"
    INCLUDE_DIRS "../../main" "../../../common" PRIV_REQUIRES esp_driver_twai esp_timer)
