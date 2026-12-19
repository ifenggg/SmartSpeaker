#include "../voice_control.h"
#include <cassert>
#include <cstdio>
#include <initializer_list>

int main() {
    struct Case {
        std::string_view text;
        std::string_view command;
        int percent = -1;
    };
    const Case cases[] = {{"请帮我放歌", "PLAY"},
                          {"放一首周杰伦的歌", "PLAY"},
                          {"我想听晴天", "PLAY"},
                          {"播放轻音乐", "PLAY"},
                          {"暂停播放", "PAUSE"},
                          {"先别放了", "PAUSE"},
                          {"播放下一首", "NEXT"},
                          {"换一首", "NEXT"},
                          {"切歌", "NEXT"},
                          {"上一曲", "PREV"},
                          {"打开氛围灯", "LIGHT_ON"},
                          {"把灯关了", "LIGHT_OFF"},
                          {"关灯", "LIGHT_OFF"},
                          {"大声点", "VOL_UP"},
                          {"声音大一点", "VOL_UP"},
                          {"调高音量", "VOL_UP"},
                          {"小声点", "VOL_DOWN"},
                          {"声音小一点", "VOL_DOWN"},
                          {"音量降低", "VOL_DOWN"},
                          {"调亮亮度", "BRIGHT_UP"},
                          {"亮一点", "BRIGHT_UP"},
                          {"灯光调暗", "BRIGHT_DOWN"},
                          {"把音量调到最大", "VOL_SET", 100},
                          {"音量最小", "VOL_SET", 0},
                          {"音量调到百分之三十", "VOL_SET", 30},
                          {"音量调至95", "VOL_SET", 95},
                          {"灯光亮度设置为百分之一百", "BRIGHT_SET", 100},
                          {"亮度十", "BRIGHT_SET", 10},
                          {"把氛围灯亮度调到百分之二十五", "BRIGHT_SET", 25},
                          {"音量调到0", "VOL_SET", 0},
                          {"不要关灯", ""},
                          {"为什么不能播放音乐", ""},
                          {"灯效切换到呼吸", ""},
                          {"音量调到101", ""},
                          {"亮度一百二十", ""},
                          {"听不清", ""},
                          {"我想听故事", ""},
                          {"播放列表", ""},
                          {"打开灯然后关灯", ""},
                          {"退出小智", ""},
                          {"音量是多少", ""}};
    for (const auto& test : cases) {
        auto result = ParseVoiceControl(test.text);
        if (test.command != (result.name ? result.name : "") || test.percent != result.percent) {
            std::fprintf(stderr, "failed: %s\n", test.text.data());
            return 1;
        }
    }
    assert(MatchesControlReply("CTRL_ACK:NEXT,1", "NEXT", 1));
    assert(MatchesControlReply("CTRL_ERR:NEXT,1,NO_BT", "NEXT", 1));
    for (auto line : {"CTRL_ACK:NEXT,10", "CTRL_ACK:PREV,1", "CTRL_ACK:NEXT,1,2",
                      "CTRL_ERR:NEXT,1,", "CTRL_ERR:NEXT,10,BUSY", "OWNER:S3,1"})
        assert(!MatchesControlReply(line, "NEXT", 1));
    std::printf("%zu commands and 8 reply checks passed\n", sizeof(cases) / sizeof(cases[0]));
}
