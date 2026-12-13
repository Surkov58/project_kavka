idf_component_register(SRCS "wifi_rx.c"
                       INCLUDE_DIRS "include"
                       PRIV_REQUIRES esp_wifi esp_timer rid_parser)