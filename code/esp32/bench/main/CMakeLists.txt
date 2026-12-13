if(STAND_BENCH)
    set(sources "stand.c" "../../main/balance.c" "../../main/attitude.c"
        "../../main/preview.c" "../../main/fixed_lqr.c")
else()
    set(sources "probe.c" "period.c")
endif()
idf_component_register(SRCS ${sources} "../../main/can.c"
    INCLUDE_DIRS "../../main" "../../../common" PRIV_REQUIRES esp_driver_twai esp_timer esp_driver_i2c)
