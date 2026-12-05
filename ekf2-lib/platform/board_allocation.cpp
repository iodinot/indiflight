// All EKF buffer allocations are made on the cooperative estimator task.
#include <cstddef>
#include <cstdlib>
#include <cerrno>
#include <cstdint>
#include <new>
namespace {
alignas(std::max_align_t) unsigned char heap[32768];
std::ptrdiff_t used;
}
extern "C" void *_sbrk(std::ptrdiff_t increment)
{
    if (increment < -used || increment > std::ptrdiff_t(sizeof(heap)) - used) {
        errno = ENOMEM;
        return reinterpret_cast<void *>(-1);
    }
    auto *previous = heap + used;
    used += increment;
    return previous;
}
void *operator new(std::size_t size) { return std::malloc(size ? size : 1); }
void *operator new[](std::size_t size) { return ::operator new(size); }
void operator delete(void *p) noexcept { std::free(p); }
void operator delete[](void *p) noexcept { std::free(p); }
void operator delete(void *p, std::size_t) noexcept { std::free(p); }
void operator delete[](void *p, std::size_t) noexcept { std::free(p); }
extern "C" [[noreturn]] void __cxa_pure_virtual() { __builtin_trap(); }

