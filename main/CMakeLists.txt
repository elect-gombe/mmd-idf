# core/      portable renderer + animation (also built on the host: tools/host_build.sh)
# platform/  ESP32 drivers; app/esp32/ the device front end
idf_component_register(
    SRCS "core/anim/scene.cpp"
         "core/render/raster.cpp" "core/render/mesh.cpp" "core/render/renderer.cpp" "core/render/floor.cpp"
         "platform/esp32/lcd_ili9341.c" "platform/esp32/board_led.c" "platform/esp32/ftrace.c"
         "app/esp32/player.cpp" "app/esp32/band_presenter.cpp" "app/esp32/hud.cpp"
    INCLUDE_DIRS "." "core/model" "model"
    REQUIRES driver esp_driver_rmt esp_timer esp_driver_uart esp_driver_spi esp_driver_gpio spi_flash esp_psram bootloader_support
)
target_compile_options(${COMPONENT_LIB} PRIVATE -O3 -fno-stack-protector -DMMD_BLOB
    $<$<COMPILE_LANGUAGE:CXX>:-std=gnu++17 -fno-exceptions -fno-rtti -fno-threadsafe-statics>)
