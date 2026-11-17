idf_component_register(
    SRCS
        "main.c" "rf.c" "phy.c" "arc_phy.c" "transport.c" "gain.c" "agc.c" "receiver.c"
        "control.c" "calibration.c" "calibration_sphase.c" "calibration_filter.c" "calibration_dc.c"
        "calibration_bench.c" "menu.c" "menu_ui.c" "menu_raster.c" "analog_video_detect.c"
        "experimental.c" "experimental_phy.c" "settings.c" "console.c" "profile.c" "diag.c" "flightlog.c" "sense_lab.c" "oled.c" "sightings.c"
    INCLUDE_DIRS "."
    REQUIRES esp_wifi esp_phy nvs_flash esp_event esp_netif esp_driver_parlio
             esp_driver_gpio esp_driver_i2c esp_driver_bitscrambler esp_driver_usb_serial_jtag
             esp_driver_tsens esp_timer esp_mm hal heap esp_hw_support esp_app_format esp_partition esp_http_client)

# Sightings upload secrets (main/sightings.h): KEY=VALUE lines of the operator's
# secrets file, overridden by environment variables of the same name; never in
# this repository. Without them the sightings log is kept but never uploaded.
if(NOT CMAKE_BUILD_EARLY_EXPANSION)
    if(DEFINED ENV{C5VRX_SECRETS_FILE})
        set(C5_SECRETS_FILE "$ENV{C5VRX_SECRETS_FILE}")
    else()
        set(C5_SECRETS_FILE "$ENV{HOME}/Projects/Embedded/espressif-workspace/secrets/c5vrx/firmware.env")
    endif()
    set(c5_secret_vars ENV_C5_WIFI_SSID ENV_C5_WIFI_PASS ENV_C5_WIFI_SSID1 ENV_C5_WIFI_PASS1
                       ENV_C5_REPORT_URL ENV_C5_REPORT_TOKEN)
    if(EXISTS "${C5_SECRETS_FILE}")
        file(STRINGS "${C5_SECRETS_FILE}" c5_secret_lines REGEX "^[A-Z0-9_]+=.+")
        foreach(line ${c5_secret_lines})
            string(REGEX MATCH "^([A-Z0-9_]+)=(.*)$" _ "${line}")
            set(name "${CMAKE_MATCH_1}")
            set(value "${CMAKE_MATCH_2}")
            if(value MATCHES "^\"(.*)\"$")
                set(value "${CMAKE_MATCH_1}")
            endif()
            set(c5_secret_${name} "${value}")
        endforeach()
        set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS "${C5_SECRETS_FILE}")
    endif()
    foreach(var ${c5_secret_vars})
        if(DEFINED ENV{${var}} AND NOT "$ENV{${var}}" STREQUAL "")
            set(c5_secret_${var} "$ENV{${var}}")
        endif()
        if(DEFINED c5_secret_${var})
            set_property(SOURCE sightings.c APPEND PROPERTY COMPILE_DEFINITIONS "${var}=\"${c5_secret_${var}}\"")
        endif()
    endforeach()
endif()

target_bitscrambler_add_src("p64.bsasm")
target_bitscrambler_add_src("u85q.bsasm")
target_bitscrambler_add_src("u50p64.bsasm")

# The AFC decoder must not inherit the application's debug-oriented -Og.
set_source_files_properties(control.c PROPERTIES COMPILE_OPTIONS "-O2")

# Firmware identity in every log (FIRMWARE line, fw= fields): CI passes the
# exact head commit; local builds ask git at configure time and mark a dirty
# tree. The ELF SHA-256 printed beside it identifies the binary itself.
if(NOT C5VRX5_COMMIT)
    execute_process(COMMAND git rev-parse HEAD WORKING_DIRECTORY "${CMAKE_CURRENT_LIST_DIR}"
                    OUTPUT_VARIABLE C5VRX5_COMMIT OUTPUT_STRIP_TRAILING_WHITESPACE ERROR_QUIET RESULT_VARIABLE git_rc)
    if(git_rc EQUAL 0 AND C5VRX5_COMMIT)
        execute_process(COMMAND git status --porcelain --untracked-files=no WORKING_DIRECTORY "${CMAKE_CURRENT_LIST_DIR}"
                        OUTPUT_VARIABLE git_dirty OUTPUT_STRIP_TRAILING_WHITESPACE ERROR_QUIET)
        if(git_dirty)
            set(C5VRX5_COMMIT "${C5VRX5_COMMIT}-dirty")
        endif()
    else()
        set(C5VRX5_COMMIT "unknown")
    endif()
endif()
target_compile_definitions(${COMPONENT_LIB} PRIVATE C5VRX5_COMMIT="${C5VRX5_COMMIT}")

# Filter capacitor, digital RX mode and DC DAC access use PHY internals recovered from this
# exact ESP-IDF 6.0.2 libphy; any other PHY binary builds with them refused.
set(C5_PHY_ARCHIVE "$ENV{IDF_PATH}/components/esp_phy/lib/esp32c5/libphy.a")
if(EXISTS "${C5_PHY_ARCHIVE}")
    file(SHA256 "${C5_PHY_ARCHIVE}" C5_PHY_SHA256)
    if(C5_PHY_SHA256 STREQUAL "dbf33c418c8d408d4005c849d12a1432deea82e2e5e57de3c8ddf914d104fffb")
        target_compile_definitions(${COMPONENT_LIB} PRIVATE C5VRX_PHY_PINNED=1)
    else()
        message(WARNING "Unverified C5 PHY: analog/digital filter and DC correction disabled (${C5_PHY_SHA256})")
    endif()
endif()
