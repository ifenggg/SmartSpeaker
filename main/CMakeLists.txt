# 蓝牙（BLE）相关模块划分：
#   ble_gap.c    —— BLE GAP 事件统一分发（协议栈只允许注册一个 GAP 回调，避免被顶掉）
#   ble_client.c —— **BLE 主机（客户端）**：扫描并连接手表 OV_WATCH（服务 0xFFF0 / 特征 0xFFF1）
#
# 已停用（源码保留备查，需要时把下面 SRCS 里对应的注释去掉即可；不要同时启用会冲突的模块）：
#   ble_debug.c  —— 调试阶段代码：连上后定期发 $PING + 打印收到的帧（详见文件顶部说明）
#   ble.c        —— 早期 BLE 服务端+客户端示例实现（已废弃）
#   ble_server.c —— 早前"音箱作 BLE 从机"的反向方案（当前设计是音箱只作主机）
#
# 新版 PCB 硬件测试固件（CONFIG_WROOM_HW_TEST=y）：
#   hw_test_app.c  —— 测试应用入口 + 音源仲裁状态机
#   s3_link.c      —— UART1 与 S3 的文本协议（非阻塞）
#   mux.c          —— SN74LVC157A（GPIO18/19）控制
#   wroom_voice.c  —— WROOM I2S 测试语音（内嵌 assets/wroom_test.pcm）
#   这些源文件只在测试模式下参与链接；原版固件的 app_main 不引用它们，
#   链接器会整段裁掉，所以原版固件大小和行为不受影响。
set(HW_TEST_SRCS "")
set(HW_TEST_EMBED "")
if(CONFIG_WROOM_HW_TEST)
    # 测试语音 PCM 必须先生成，否则给出明确提示（而不是难懂的 EMBED_FILES 报错）
    if(NOT EXISTS "${CMAKE_CURRENT_LIST_DIR}/assets/wroom_test.pcm")
        message(FATAL_ERROR
            "缺少 main/assets/wroom_test.pcm。请先在工程根目录运行：\n"
            "    python tools/wav_to_pcm.py\n"
            "它会从 docs/wroom_test.wav 生成 44.1kHz/16-bit/双声道的 PCM。")
    endif()

    list(APPEND HW_TEST_SRCS
         "hw_test_app.c"
         "s3_link.c"
         "mux.c"
         "wroom_voice.c")
    # 测试语音 PCM：由 tools/wav_to_pcm.py 从 docs/wroom_test.wav 生成
    list(APPEND HW_TEST_EMBED "assets/wroom_test.pcm")
endif()

idf_component_register(SRCS "power.c" "amp.c"
                            "audio_vol.c"
                            "ble_gap.c"
                            "ble_client.c"
                            # "ble_debug.c"      # 调试阶段代码，已停用
                            "adc.c"
                            "sd.c"
                            "uart.c"
                            "ui.c"
                            "health.c"      # 手表健康数据（解析/NVS/health 页刷新/睡眠联动）
                            "led_strip.c"
                            "bt_app_av.c"
                            "bt_app_core.c"
                            "bt_a2dp.c"
                            "main.c"
                            ${HW_TEST_SRCS}
                    PRIV_REQUIRES esp_driver_i2s bt nvs_flash esp_ringbuf esp_driver_dac driver esp_adc fatfs sdmmc esp_timer
                    EMBED_FILES ${HW_TEST_EMBED}
                    INCLUDE_DIRS ".")
