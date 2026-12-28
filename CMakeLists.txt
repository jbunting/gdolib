# gdo.h includes driver/uart.h and driver/gpio.h. ESP-IDF 5.3 moved them into
# their own components, and ESP-IDF 6 stopped re-exporting them from "driver".
if("${IDF_VERSION_MAJOR}.${IDF_VERSION_MINOR}" VERSION_GREATER_EQUAL "5.3")
    set(gdo_driver_requires esp_driver_uart esp_driver_gpio)
else()
    set(gdo_driver_requires driver)
endif()

idf_component_register(SRCS
                            "gdo.c"
                            "gdo_utils.c"
                            "secplus.c"
                       INCLUDE_DIRS
                            "include"
                       REQUIRES
                            ${gdo_driver_requires}
                            esp_timer
)
