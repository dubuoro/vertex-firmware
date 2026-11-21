// Runs every test of the spike. The environment variable SPIKE_TESTS (for example "AB" or "D")
// selects the questions to run while developing; unset, everything runs.
#include <cstdlib>
#include <cstring>

#include "harness.h"

void setUp() {}
void tearDown() {}

namespace vertex::spike
{
void testAExactness();
void testBPauseResume();
void testCAbortPosition();
void testCHoming();
void testCHomingSweep();
void testDLongMoves();
void testDTenHours();
void testEShaper();
void testEShaperReversal();
void testEShaperTypes();
void testEPressureAdvance();
void testFCost();
void testFPlannerCost();
void testFPlannerIncremental();
void testFPlannerBatched();
void testGPauseWithFullPlanner();
void testGAbortContinue();
void testGTwoSinks();
void testGAbortAtRingBoundaries();
void testHWindowParts();
}  // namespace vertex::spike

namespace
{
bool selected(char question)
{
    const char* env = std::getenv("SPIKE_TESTS");
    return env == nullptr || std::strchr(env, question) != nullptr;
}
}  // namespace

#define RUN_IF(q, fn)      \
    do {                   \
        if (selected(q)) { \
            RUN_TEST(fn);  \
        }                  \
    } while (0)

int main()
{
    UNITY_BEGIN();
    RUN_IF('A', vertex::spike::testAExactness);
    RUN_IF('B', vertex::spike::testBPauseResume);
    RUN_IF('C', vertex::spike::testCAbortPosition);
    RUN_IF('C', vertex::spike::testCHoming);
    RUN_IF('C', vertex::spike::testCHomingSweep);
    RUN_IF('D', vertex::spike::testDLongMoves);
    RUN_IF('D', vertex::spike::testDTenHours);
    RUN_IF('E', vertex::spike::testEShaper);
    RUN_IF('E', vertex::spike::testEShaperReversal);
    RUN_IF('E', vertex::spike::testEShaperTypes);
    RUN_IF('E', vertex::spike::testEPressureAdvance);
    RUN_IF('F', vertex::spike::testFCost);
    RUN_IF('F', vertex::spike::testFPlannerCost);
    RUN_IF('F', vertex::spike::testFPlannerIncremental);
    RUN_IF('F', vertex::spike::testFPlannerBatched);
    RUN_IF('G', vertex::spike::testGPauseWithFullPlanner);
    RUN_IF('G', vertex::spike::testGAbortContinue);
    RUN_IF('G', vertex::spike::testGTwoSinks);
    RUN_IF('G', vertex::spike::testGAbortAtRingBoundaries);
    RUN_IF('H', vertex::spike::testHWindowParts);
    return UNITY_END();
}
