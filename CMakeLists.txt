set(powerfeather_sdk_requires driver esp_timer)
set(powerfeather_sdk_private_requires spi_flash nvs_flash)

# ESPHome builds Arduino projects with ESP-IDF's component manager.  The SDK's
# public Mainboard header has Arduino-dependent member layouts, so the SDK
# component itself must be compiled with the same definition as its consumer.
# The SDK's CMakeLists is evaluated during ESP-IDF's early dependency pass,
# before BUILD_COMPONENTS is resolved. ESPHome publishes its managed components
# through this property for that pass, including Arduino when it is in use.
idf_build_get_property(powerfeather_sdk_managed_components ESPHOME_PROJECT_MANAGED_COMPONENTS)
if(espressif__arduino-esp32 IN_LIST powerfeather_sdk_managed_components)
    list(APPEND powerfeather_sdk_requires espressif__arduino-esp32)
endif()

idf_component_register(SRCS "${CMAKE_CURRENT_LIST_DIR}/src/Mainboard/Mainboard.cpp"
                            "${CMAKE_CURRENT_LIST_DIR}/src/Mainboard/BQ2562x.cpp"
                            "${CMAKE_CURRENT_LIST_DIR}/src/Mainboard/LC709204F.cpp"
                            "${CMAKE_CURRENT_LIST_DIR}/src/Mainboard/MAX17260.cpp"
                            "${CMAKE_CURRENT_LIST_DIR}/src/Utils/MasterI2C.cpp"
                            "${CMAKE_CURRENT_LIST_DIR}/src/Utils/ArduinoMasterI2C.cpp"
                            "${CMAKE_CURRENT_LIST_DIR}/src/Utils/Mutex.cpp"
                       INCLUDE_DIRS "${CMAKE_CURRENT_LIST_DIR}/src" 
                       PRIV_REQUIRES ${powerfeather_sdk_private_requires}
                       REQUIRES ${powerfeather_sdk_requires})

if(CONFIG_POWERFEATHER_SIM7080G)
    # The application opts in to esp_modem. Keep Mainboard-only builds free
    # of a modem download, PPP and the Wing's UART implementation.
    idf_build_get_property(components BUILD_COMPONENTS)
    if(espressif__esp_modem IN_LIST components)
        set(modem_component espressif__esp_modem)
    elseif(esp_modem IN_LIST components)
        set(modem_component esp_modem)
    else()
        message(FATAL_ERROR "The SIM7080G Wing needs espressif/esp_modem ~2.1.0 in the application manifest")
    endif()
    # This UART adapter depends on callback synchronization added in 2.1.
    idf_component_get_property(modem_dir ${modem_component} COMPONENT_DIR)
    if(EXISTS "${modem_dir}/idf_component.yml")
        file(STRINGS "${modem_dir}/idf_component.yml" modem_version REGEX "^version:")
        string(REGEX MATCH "[0-9]+[.][0-9]+[.][0-9]+" modem_version "${modem_version}")
        if(modem_version AND modem_version VERSION_LESS "2.1.0")
            message(FATAL_ERROR "The SIM7080G Wing requires esp_modem 2.1.0 or newer")
        endif()
    endif()
    target_sources(${COMPONENT_LIB} PRIVATE
        src/Wings/SIM7080G/SIM7080G.cpp
        src/Wings/SIM7080G/Sms.cpp
        src/Wings/SIM7080G/EspPort.cpp)
    idf_component_optional_requires(PRIVATE ${modem_component} esp_event esp_netif)
endif()
