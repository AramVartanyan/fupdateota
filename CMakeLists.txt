# No esp-homekit-sdk requirement: the "paired only" guard of otaUpdate() reaches
# hap_get_paired_controller_count() through a weak reference (see fupdateota.c).
# The "not during HomeKit pairing" guard follows esp-homekit-sdk's HAP_EVENT the same way (a weak
# reference to the event base), and the Apple HomeKit ADK through the application's
# ADKIsPairingInProgress().
set(requires esp_https_ota esp_http_client app_update nvs_flash bootloader_support mbedtls)
if(CONFIG_FUPDATEOTA_HAP_NOT_DURING_PAIRING)
    list(APPEND requires esp_event)
endif()
idf_component_register(SRCS "fupdateota.c"
                    INCLUDE_DIRS "."
                    EMBED_TXTFILES ./server_certs/ca_cert.pem
                    REQUIRES ${requires})
