/* Cyclone Console - C++ runtime parts for a build without exceptions.
 *
 * Without exceptions an error inside the C++ library ends in an endless loop. These replacements note what happened
 * and who called first, so that a debugger can tell; then the watchdog resets the board. */
#include <cstdint>
#include <cstdlib>

extern "C" {
volatile uint32_t g_throw_id   = 0;   /* 1 bad_alloc, 2 logic_error, 3 length_error, 4 bad_function_call */
volatile uint32_t g_throw_from = 0;
volatile uint32_t g_term_from  = 0;
volatile uint32_t g_new_last   = 0;   /* operator new: last and largest size asked for */
volatile uint32_t g_new_max    = 0;
volatile uint32_t g_new_fail   = 0;
volatile uint32_t g_new_from   = 0;
}

namespace std
{
void terminate() noexcept
{
    g_term_from = (uint32_t)(uintptr_t)__builtin_return_address(0);
    for (;;) { }
}
void __throw_bad_alloc()
{
    g_throw_id = 1; g_throw_from = (uint32_t)(uintptr_t)__builtin_return_address(0);
    for (;;) { }
}
void __throw_logic_error(const char*)
{
    g_throw_id = 2; g_throw_from = (uint32_t)(uintptr_t)__builtin_return_address(0);
    for (;;) { }
}
void __throw_length_error(const char*)
{
    g_throw_id = 3; g_throw_from = (uint32_t)(uintptr_t)__builtin_return_address(0);
    for (;;) { }
}
void __throw_bad_function_call()
{
    g_throw_id = 4; g_throw_from = (uint32_t)(uintptr_t)__builtin_return_address(0);
    for (;;) { }
}
} // namespace std

extern "C" void __cxa_pure_virtual(void) { for (;;) { } }
extern "C" int  __cxa_guard_acquire(long long*) { return 1; }
extern "C" void __cxa_guard_release(long long*) { }
extern "C" void __cxa_guard_abort(long long*) { }

void operator delete(void* p) noexcept { free(p); }
void operator delete[](void* p) noexcept { free(p); }
void operator delete(void* p, unsigned int) noexcept { free(p); }
void operator delete[](void* p, unsigned int) noexcept { free(p); }

void* operator new(unsigned int n)
{
    g_new_last = n;
    if (n > g_new_max) g_new_max = n;
    void* p = malloc(n);
    if (p == nullptr)
    {
        g_new_fail++;
        g_new_from = (uint32_t)(uintptr_t)__builtin_return_address(0);
        for (;;) { }
    }
    return p;
}
void* operator new[](unsigned int n) { return operator new(n); }
