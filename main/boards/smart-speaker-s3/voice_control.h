#pragma once

#include <cstdint>
#include <string_view>

struct VoiceControl {
    const char* name = nullptr;
    int percent = -1;
};

VoiceControl ParseVoiceControl(std::string_view text, bool question_mark = false);
bool MatchesControlReply(std::string_view line, const char* name, uint32_t seq,
                         int* applied_volume = nullptr);
