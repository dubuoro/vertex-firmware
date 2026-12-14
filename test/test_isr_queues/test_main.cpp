#include <unity.h>

#include "vertex/core/SpscRing.hpp"
#include "vertex/core/TxWindow.hpp"

using vertex::core::SpscRing;
using vertex::core::TxWindow;

namespace
{

void a_ring_gives_back_in_order_across_the_wrap()
{
    SpscRing<int, 4> ring;
    int out = 0;
    TEST_ASSERT_FALSE(ring.pop(out));
    for (int i = 0; i < 10; ++i) {
        TEST_ASSERT_TRUE(ring.push(i));
        TEST_ASSERT_TRUE(ring.push(i + 100));
        TEST_ASSERT_TRUE(ring.pop(out));
        TEST_ASSERT_EQUAL(i, out);
        TEST_ASSERT_TRUE(ring.pop(out));
        TEST_ASSERT_EQUAL(i + 100, out);
    }
}

void a_full_ring_refuses_and_keeps_what_it_holds()
{
    SpscRing<int, 4> ring;
    for (int i = 0; i < 4; ++i) {
        TEST_ASSERT_TRUE(ring.push(i));
    }
    TEST_ASSERT_EQUAL(0U, ring.dropped());
    TEST_ASSERT_FALSE(ring.push(4));
    TEST_ASSERT_FALSE(ring.push(5));
    TEST_ASSERT_EQUAL(2U, ring.dropped());
    int out = -1;
    TEST_ASSERT_TRUE(ring.pop(out));
    TEST_ASSERT_EQUAL(0, out);
}

// Submits into the next slot and returns it.
uint32_t submit(TxWindow<4>& window)
{
    const uint32_t slot = window.next();
    window.submit();
    return slot;
}

void a_window_is_full_until_a_frame_completes()
{
    TxWindow<4> window;
    const uint32_t first = submit(window);
    for (int i = 0; i < 3; ++i) {
        submit(window);
    }
    TEST_ASSERT_TRUE(window.full());
    window.complete(first);
    TEST_ASSERT_EQUAL(3, window.pending());
    TEST_ASSERT_EQUAL(first, window.next());
}

void a_completion_frees_the_older_frames_that_got_none()
{
    TxWindow<4> window;
    submit(window); // lost: the controller never reports it
    const uint32_t second = submit(window);
    submit(window);
    window.complete(second);
    TEST_ASSERT_EQUAL(1, window.pending());
}

void keeping_what_is_still_queued_frees_the_lost_frames()
{
    TxWindow<4> window;
    const uint32_t lost = submit(window);
    const uint32_t queued = submit(window);
    window.keep(1);
    TEST_ASSERT_EQUAL(1, window.pending());
    // A report for the lost frame that comes late changes nothing.
    window.complete(lost);
    TEST_ASSERT_EQUAL(1, window.pending());
    window.complete(queued);
    TEST_ASSERT_EQUAL(0, window.pending());
}

void keeping_more_than_is_pending_changes_nothing()
{
    TxWindow<4> window;
    submit(window);
    window.keep(3);
    TEST_ASSERT_EQUAL(1, window.pending());
}

// Issue #51: a frame lost in every bus-off must not fill the window for ever.
void repeated_losses_never_fill_the_window()
{
    TxWindow<4> window;
    for (int i = 0; i < 20; ++i) {
        TEST_ASSERT_FALSE(window.full());
        submit(window);
        window.keep(0);
    }
    TEST_ASSERT_EQUAL(0, window.pending());
}

} // namespace

void setUp() {}
void tearDown() {}

void the_consumer_peeks_past_the_oldest_and_drops_it()
{
    SpscRing<int, 4> ring;
    TEST_ASSERT_NULL(ring.peek(0));
    for (int i = 0; i < 6; ++i) {
        TEST_ASSERT_TRUE(ring.push(i));
        TEST_ASSERT_TRUE(ring.push(i + 10));
        TEST_ASSERT_EQUAL_UINT32(2, ring.size());
        TEST_ASSERT_EQUAL(i, *ring.peek(0));
        TEST_ASSERT_EQUAL(i + 10, *ring.peek(1));
        TEST_ASSERT_NULL(ring.peek(2));
        ring.drop();
        TEST_ASSERT_EQUAL(i + 10, *ring.peek(0));
        ring.drop();
    }
}

int main()
{
    UNITY_BEGIN();
    RUN_TEST(the_consumer_peeks_past_the_oldest_and_drops_it);
    RUN_TEST(a_ring_gives_back_in_order_across_the_wrap);
    RUN_TEST(a_full_ring_refuses_and_keeps_what_it_holds);
    RUN_TEST(a_window_is_full_until_a_frame_completes);
    RUN_TEST(a_completion_frees_the_older_frames_that_got_none);
    RUN_TEST(keeping_what_is_still_queued_frees_the_lost_frames);
    RUN_TEST(keeping_more_than_is_pending_changes_nothing);
    RUN_TEST(repeated_losses_never_fill_the_window);
    return UNITY_END();
}
