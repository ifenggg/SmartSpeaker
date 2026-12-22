#pragma once

#include <cstddef>
#include <cstdint>

// Protected by AudioService's queue mutex. One observation per 60 ms Opus input.
class WakeCapture {
public:
    enum class Result { Waiting, Prompt, Speech, Overflow };

    void Begin() {
        Cancel();
        holding_ = true;
    }
    void Cancel() {
        ++generation_;
        frames_ = 0;
        holding_ = listening_ = speech_ = overflow_ = false;
    }
    uint32_t Generation() const { return generation_; }
    bool Holding() const { return holding_; }
    void Listen() { listening_ = holding_; }
    void Overflow() { overflow_ = holding_; }
    void Observe(bool voice) {
        // Ignore initial WakeNet tail for classification only. Retain all frames for speech.
        if (holding_ && ++frames_ > 4 && voice)
            speech_ = true;
    }
    Result Decide(std::size_t queued) {
        if (!holding_ || !listening_ || (!overflow_ && queued < 6))
            return Result::Waiting;
        holding_ = false;
        return overflow_ ? Result::Overflow : (speech_ ? Result::Speech : Result::Prompt);
    }

private:
    uint32_t generation_ = 0;
    unsigned frames_ = 0;
    bool holding_ = false;
    bool listening_ = false;
    bool speech_ = false;
    bool overflow_ = false;
};
