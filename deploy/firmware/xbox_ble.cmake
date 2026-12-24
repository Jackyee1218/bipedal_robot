function(add_xbox_ble target)
    if(NOT TARGET pico_btstack_ble OR NOT TARGET pico_btstack_hci_transport_cyw43)
        message(FATAL_ERROR "Xbox BLE requires the Pico SDK btstack and cyw43-driver submodules")
    endif()
    target_sources(${target} PRIVATE "${CMAKE_CURRENT_FUNCTION_LIST_DIR}/src/xbox_ble_rp2350.c")
    target_include_directories(${target} PRIVATE "${CMAKE_CURRENT_FUNCTION_LIST_DIR}/src")
    # MANGO X4 pinout.xlsx: GPIO37 is shared by bidirectional data and IRQ.
    target_compile_definitions(${target} PRIVATE CYW43_LWIP=0
        CYW43_DEFAULT_PIN_WL_REG_ON=36u CYW43_DEFAULT_PIN_WL_DATA_IN=37u
        CYW43_DEFAULT_PIN_WL_DATA_OUT=37u CYW43_DEFAULT_PIN_WL_HOST_WAKE=37u
        CYW43_DEFAULT_PIN_WL_CS=38u CYW43_DEFAULT_PIN_WL_CLOCK=39u)
    target_link_libraries(${target} PRIVATE pico_rand pico_async_context_poll
        cyw43_driver_picow pico_cyw43_driver pico_btstack_run_loop_async_context
        pico_btstack_hci_transport_cyw43 pico_btstack_ble)
endfunction()
