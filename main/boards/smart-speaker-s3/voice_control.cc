#include "voice_control.h"

#include <cstdio>
#include <initializer_list>

namespace {
using Text = std::string_view;

bool Strip(Text& text, std::initializer_list<Text> prefixes) {
    for (auto prefix : prefixes) {
        if (text.starts_with(prefix)) {
            text.remove_prefix(prefix.size());
            return true;
        }
    }
    return false;
}

int Digit(Text s) {
    constexpr Text digits[] = {"零", "一", "二", "三", "四", "五", "六", "七", "八", "九"};
    for (int i = 0; i < 10; ++i) {
        if (s == digits[i])
            return i;
    }
    return -1;
}

int Percent(Text s) {
    if (s == "最大" || s == "最高" || s == "最亮" || s == "满格")
        return 100;
    if (s == "最小" || s == "最低" || s == "最暗")
        return 0;
    if (s == "一半")
        return 50;
    Strip(s, {"百分之"});
    if (s.empty())
        return -1;
    if (s == "一百")
        return 100;
    if (s.size() <= 3 && s.find_first_not_of("0123456789") == Text::npos) {
        int value = 0;
        for (auto c : s)
            value = value * 10 + c - '0';
        return value <= 100 ? value : -1;
    }
    auto pos = s.find("十");
    if (pos == Text::npos)
        return Digit(s);
    int tens = pos == 0 ? 1 : Digit(s.substr(0, pos));
    s.remove_prefix(pos + Text("十").size());
    int units = s.empty() ? 0 : Digit(s);
    return tens > 0 && units >= 0 ? tens * 10 + units : -1;
}
}  // namespace

bool MatchesControlReply(Text line, const char* name, uint32_t seq, int* applied_volume) {
    if (applied_volume)
        *applied_volume = -1;
    if (!name || !seq)
        return false;
    char expected[48];
    int n =
        std::snprintf(expected, sizeof(expected), "%s,%lu", name, static_cast<unsigned long>(seq));
    if (n <= 0 || static_cast<size_t>(n) >= sizeof(expected))
        return false;
    if (Strip(line, {"CTRL_ACK:"})) {
        if (line == expected)
            return true;  // Original two-field ACK.
        const Text command(name);
        if (command != "VOL_UP" && command != "VOL_DOWN" && command != "VOL_SET")
            return false;
        if (!Strip(line, {expected}) || !Strip(line, {","}) || line.empty() || line.size() > 3 ||
            line.find_first_not_of("0123456789") != Text::npos)
            return false;
        int value = 0;
        for (char digit : line)
            value = value * 10 + digit - '0';
        if (value > 100)
            return false;
        if (applied_volume)
            *applied_volume = value;
        return true;
    }
    if (!Strip(line, {"CTRL_ERR:"}) || !Strip(line, {expected}) || !Strip(line, {","}))
        return false;
    return !line.empty() && line.find(',') == Text::npos;
}

VoiceControl ParseVoiceControl(Text s, bool question_mark) {
    // Caller has removed punctuation and whitespace. Match whole phrases except song titles.
    if (s.empty() || s.size() > 192)
        return {};
    Strip(s, {"你好小智", "小智"});
    Strip(s, {"你能不能", "能不能", "能否", "可不可以"});
    Strip(s, {"麻烦你", "麻烦", "请你", "请"});
    Strip(s, {"帮我", "给我", "替我"});
    Strip(s, {"再"});
    Strip(s, {"把", "将"});
    for (Text end : {"可以吗", "好吗", "一下吧", "一下", "吧", "啊", "呀", "啦"}) {
        if (s.ends_with(end)) {
            s.remove_suffix(end.size());
            break;
        }
    }
    if (s == "先别放了" || s == "别放了")
        return {"PAUSE"};
    for (Text prefix : {"不要", "不用", "不想", "别", "不能", "为什么", "怎么", "如果"}) {
        if (s.starts_with(prefix))
            return {};
    }
    for (Text word :
         {"然后", "并且", "还是", "或者", "什么意思", "怎么办", "可以吗", "为什么", "的时候"}) {
        if (s.find(word) != Text::npos)
            return {};
    }
    struct Phrase {
        Text phrase;
        const char* command;
    };
    static constexpr Phrase phrases[] = {
        {"切换到下一首歌", "NEXT"}, {"切换到上一首歌", "PREV"},
        {"切换到下一首", "NEXT"},   {"切换到上一首", "PREV"},
        {"播放下一首歌", "NEXT"},   {"播放上一首歌", "PREV"},
        {"切到下一首歌", "NEXT"},   {"切到上一首歌", "PREV"},
        {"继续放音乐", "PLAY"},     {"音乐暂停播放", "PAUSE"},
        {"播放", "PLAY"},           {"放歌", "PLAY"},
        {"放音乐", "PLAY"},         {"听歌", "PLAY"},
        {"放首歌", "PLAY"},         {"继续播放", "PLAY"},
        {"继续放歌", "PLAY"},       {"恢复播放", "PLAY"},
        {"继续播放音乐", "PLAY"},   {"音乐播放", "PLAY"},
        {"打开音乐", "PLAY"},       {"音乐打开", "PLAY"},
        {"来首歌", "PLAY"},         {"暂停", "PAUSE"},
        {"暂停播放", "PAUSE"},      {"暂停音乐", "PAUSE"},
        {"停止播放", "PAUSE"},      {"音乐暂停", "PAUSE"},
        {"音乐关掉", "PAUSE"},      {"关掉音乐", "PAUSE"},
        {"停止音乐", "PAUSE"},      {"暂停播放音乐", "PAUSE"},
        {"停止播放音乐", "PAUSE"},  {"停", "PAUSE"},
        {"播放下一首", "NEXT"},     {"播放上一首", "PREV"},
        {"换歌", "NEXT"},           {"切一首", "NEXT"},
        {"播放下一曲", "NEXT"},     {"播放上一曲", "PREV"},
        {"切换下一首", "NEXT"},     {"切换上一首", "PREV"},
        {"切歌", "NEXT"},           {"下一曲", "NEXT"},
        {"下一首", "NEXT"},         {"下一首歌", "NEXT"},
        {"切到下一曲", "NEXT"},     {"切到上一曲", "PREV"},
        {"下一首音乐", "NEXT"},     {"上一首音乐", "PREV"},
        {"换一首", "NEXT"},         {"换一首歌", "NEXT"},
        {"换首歌", "NEXT"},         {"切到下一首", "NEXT"},
        {"上一曲", "PREV"},         {"上一首", "PREV"},
        {"上一首歌", "PREV"},       {"切回上一首", "PREV"},
        {"切到上一首", "PREV"},     {"静音", "VOL_SET"},
        {"太吵了", "VOL_DOWN"},     {"太小声了", "VOL_UP"},
        {"太暗了", "BRIGHT_UP"},    {"太亮了", "BRIGHT_DOWN"},
    };
    for (auto p : phrases) {
        if (s == p.phrase)
            return {p.command, s == "静音" ? 0 : -1};
    }
    Text action = s;
    bool on = Strip(action, {"打开", "开启", "开"});
    if (on || Strip(action, {"关闭", "关掉", "关"})) {
        if (action == "灯" || action == "氛围灯" || action == "灯光")
            return {on ? "LIGHT_ON" : "LIGHT_OFF"};
    }
    Text rest = s;
    bool light = Strip(rest, {"氛围灯", "灯光", "灯"});
    if (light) {
        if (rest == "打开" || rest == "开启" || rest == "开" || rest == "开了")
            return {"LIGHT_ON"};
        if (rest == "关闭" || rest == "关掉" || rest == "关" || rest == "关了")
            return {"LIGHT_OFF"};
        Strip(rest, {"的"});
    }
    light = Strip(rest, {"亮度"}) || light;
    bool volume = !light && Strip(rest, {"音乐音量", "音乐声音", "音乐的声音", "音乐的音量",
                                         "蓝牙音量", "音箱音量", "音量", "声音"});
    if (light || volume) {
        Strip(rest, {"再"});
        Strip(rest, {"稍微", "稍稍"});
        if (volume && (rest == "太小了" || rest == "太低了"))
            return {"VOL_UP"};
        if (volume && (rest == "太大了" || rest == "太高了"))
            return {"VOL_DOWN"};
        Strip(rest, {"调整到", "设置为", "设置成", "设置到", "调节到", "调到", "调成", "调为",
                     "设到", "设为", "开到", "降到", "升到", "调至", "为"});
        int value = Percent(rest);
        if (value >= 0)
            return {light ? "BRIGHT_SET" : "VOL_SET", value};
    }
    if (!light && !volume) {
        if (rest.ends_with("亮度") || rest.ends_with("音量") || rest.ends_with("声音")) {
            light = rest.ends_with("亮度");
            volume = !light;
            rest.remove_suffix(Text("音量").size());
        } else if (rest.find("亮") != Text::npos || rest.find("暗") != Text::npos) {
            light = true;
        } else if (rest.find("声") != Text::npos) {
            volume = true;
        }
    }
    if (light || volume) {
        Strip(rest, {"调", "开"});
        for (Text suffix : {"一点儿", "一点", "一些", "点儿", "点"}) {
            if (rest.ends_with(suffix)) {
                rest.remove_suffix(suffix.size());
                break;
            }
        }
        if (rest == "大" || rest == "高" || rest == "增加" || rest == "提高" || rest == "往上调" ||
            (light ? rest == "亮" : rest == "大声"))
            return {light ? "BRIGHT_UP" : "VOL_UP"};
        if (rest == "小" || rest == "低" || rest == "降低" || rest == "减小" || rest == "往下调" ||
            (light ? rest == "暗" : rest == "小声"))
            return {light ? "BRIGHT_DOWN" : "VOL_DOWN"};
    }
    // Permit ASR punctuation on exact commands, not on open-ended song titles.
    if (question_mark || s.ends_with("吗") || s.ends_with("呢") || s.find("灯效") != Text::npos)
        return {};
    bool requested = Strip(s, {"我想", "我要", "想"});
    if (s.starts_with("播放不了") || s.starts_with("播放失败") || s.starts_with("播放列表") ||
        s.starts_with("播放设备") || s.starts_with("播放功能"))
        return {};
    if (s.starts_with("播放") && (s.ends_with("下一首") || s.ends_with("下一曲")))
        return {"NEXT"};
    if (s.starts_with("播放") && (s.ends_with("上一首") || s.ends_with("上一曲")))
        return {"PREV"};
    if (Strip(s, {"播放", "放一首", "放首", "来一首", "来首", "听一首", "点一首", "点播", "放点",
                  "放个"}))
        return {"PLAY"};
    if (requested && s.starts_with("听") && s.size() > Text("听").size() &&
        s.find("故事") == Text::npos && s.find("笑话") == Text::npos &&
        s.find("新闻") == Text::npos && !s.starts_with("听你") && !s.starts_with("听听你"))
        return {"PLAY"};
    if ((s.starts_with("放") || s.starts_with("听")) &&
        (s.ends_with("歌") || s.ends_with("音乐") || s.ends_with("歌曲")))
        return {"PLAY"};
    return {};
}
