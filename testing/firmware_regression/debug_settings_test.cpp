// Debug settings: debugEnabled is a C++ constant whose disabled calls the optimizer removes, and stack measurement
// is selected independently. Built per variant, optimized like the firmware, without generated fakes: linking the
// disabled case proves the debug-only call was eliminated, because debug_only_path() then has no definition.
#include "custom/determine_stack_sizes.h"

#ifdef debugEnabled
#error "debugEnabled must be a C++ constant, not a macro"
#endif
static_assert(debugEnabled == (EXPECTED_DEBUG != 0));
static_assert(calculateStackSizesEnabled == (EXPECTED_STACKS != 0));

#if EXPECTED_DEBUG
int debug_only_path() { return 7; }
#else
int debug_only_path();
#endif

int main()
{
    if (debugEnabled)
        return debug_only_path() == 7 ? 0 : 1;
    else
        return 0;
}
