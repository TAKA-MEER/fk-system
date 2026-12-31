#pragma once
// 先端のカメラ（試し撮り）のピンと値。DetailedDesign-tipcam.md §1・§2。
// 基板は Freenove ESP32-WROVER CAM（OV2640）。
#define PWDN_GPIO_NUM  -1
#define RESET_GPIO_NUM -1
#define XCLK_GPIO_NUM  21
#define SIOD_GPIO_NUM  26
#define SIOC_GPIO_NUM  27
#define Y9_GPIO_NUM    35
#define Y8_GPIO_NUM    34
#define Y7_GPIO_NUM    39
#define Y6_GPIO_NUM    36
#define Y5_GPIO_NUM    19
#define Y4_GPIO_NUM    18
#define Y3_GPIO_NUM     5
#define Y2_GPIO_NUM     4
#define VSYNC_GPIO_NUM 25
#define HREF_GPIO_NUM  23
#define PCLK_GPIO_NUM  22

#define TIPCAM_HOSTNAME        "fk-tipcam"  // http://fk-tipcam.local/
#define TIPCAM_XCLK_HZ         20000000
#define TIPCAM_JPEG_QUALITY    10  // 4〜63。小さいほど高画質
#define TIPCAM_FB_COUNT        2
#define TIPCAM_FRESH_TRY_MAX   8   // 依頼より後のフレームを待つ上限 [枚]
