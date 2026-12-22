#include "../../../audio/wake_capture.h"

#include <cassert>
#include <cstdio>

int main() {
    WakeCapture capture;
    using Result = WakeCapture::Result;
    assert(!capture.Holding());
    capture.Begin();
    const auto first = capture.Generation();
    for (int i = 0; i < 6; ++i) {
        capture.Observe(i < 4);  // Cached prefix and wake word tail only.
        assert(capture.Decide(6) == Result::Waiting);
    }
    capture.Listen();
    assert(capture.Decide(6) == Result::Prompt);
    assert(!capture.Holding());
    capture.Begin();
    assert(first != capture.Generation());
    capture.Listen();
    for (int i = 0; i < 5; ++i) {
        capture.Observe(true);
        assert(capture.Decide(i + 1) == Result::Waiting);
    }
    capture.Observe(false);
    assert(capture.Decide(6) == Result::Speech);
    capture.Begin();
    for (int i = 0; i < 35; ++i)
        capture.Observe(i >= 6 && i < 12);
    capture.Listen();
    assert(capture.Decide(35) == Result::Speech);
    capture.Begin();
    capture.Cancel();
    capture.Listen();
    assert(!capture.Holding());
    capture.Begin();
    capture.Overflow();
    capture.Listen();
    assert(capture.Decide(80) == Result::Overflow);
    std::puts("Wake capture checks passed");
}
