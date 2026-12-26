#include "malloc_trap.hpp"

#include <atomic>
#include <cstdlib>
#include <cstring>
#include <new>

#ifdef _WIN32
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#include <windows.h>
#endif

#if defined(__linux__) && defined(__GLIBC__)
extern "C" {
void* __libc_malloc(std::size_t) noexcept;
void* __libc_calloc(std::size_t, std::size_t) noexcept;
void* __libc_realloc(void*, std::size_t) noexcept;
void __libc_free(void*) noexcept;
}
#endif

namespace v2v_test {

namespace {

std::atomic<int> g_armed_depth{0};
std::atomic<uint64_t> g_alloc_count{0};
std::atomic<bool> g_hooks_installed{false};

using MallocFn = void* (*)(size_t);
using FreeFn = void (*)(void*);

#if defined(__linux__) && defined(__GLIBC__)
MallocFn g_orig_malloc = &::__libc_malloc;
FreeFn g_orig_free = &::__libc_free;
#else
MallocFn g_orig_malloc = &std::malloc;
FreeFn g_orig_free = &std::free;
#endif

#ifdef _WIN32
using CallocFn = void* (*)(size_t, size_t);
using ReallocFn = void* (*)(void*, size_t);

CallocFn g_orig_calloc = &std::calloc;
ReallocFn g_orig_realloc = &std::realloc;

void* hooked_malloc(size_t sz) {
    if (g_armed_depth.load(std::memory_order_relaxed) > 0) {
        g_alloc_count.fetch_add(1, std::memory_order_relaxed);
    }
    return g_orig_malloc(sz);
}

void* hooked_calloc(size_t n, size_t sz) {
    if (g_armed_depth.load(std::memory_order_relaxed) > 0) {
        g_alloc_count.fetch_add(1, std::memory_order_relaxed);
    }
    return g_orig_calloc(n, sz);
}

void* hooked_realloc(void* p, size_t sz) {
    if (g_armed_depth.load(std::memory_order_relaxed) > 0) {
        g_alloc_count.fetch_add(1, std::memory_order_relaxed);
    }
    return g_orig_realloc(p, sz);
}
#endif

#ifdef _WIN32
bool is_crt_heap_dll(const char* name) {
    if (!name) {
        return false;
    }
    if (_stricmp(name, "ucrtbase.dll") == 0 || _stricmp(name, "msvcrt.dll") == 0) {
        return true;
    }
    const char* prefix = "api-ms-win-crt-heap";
    return _strnicmp(name, prefix, std::strlen(prefix)) == 0;
}

void patch_module_iat(HMODULE hmod) {
    if (!hmod) {
        return;
    }
    auto* base = reinterpret_cast<uint8_t*>(hmod);
    auto* dos = reinterpret_cast<IMAGE_DOS_HEADER*>(base);
    if (dos->e_magic != IMAGE_DOS_SIGNATURE) {
        return;
    }
    auto* nt = reinterpret_cast<IMAGE_NT_HEADERS*>(base + dos->e_lfanew);
    if (nt->Signature != IMAGE_NT_SIGNATURE) {
        return;
    }
    auto& dir = nt->OptionalHeader.DataDirectory[IMAGE_DIRECTORY_ENTRY_IMPORT];
    if (dir.VirtualAddress == 0 || dir.Size == 0) {
        return;
    }
    auto* imp = reinterpret_cast<IMAGE_IMPORT_DESCRIPTOR*>(base + dir.VirtualAddress);
    for (; imp->Name != 0; ++imp) {
        const char* dll_name = reinterpret_cast<const char*>(base + imp->Name);
        if (!is_crt_heap_dll(dll_name)) {
            continue;
        }
        auto* orig_thunk = reinterpret_cast<IMAGE_THUNK_DATA*>(
            base + (imp->OriginalFirstThunk ? imp->OriginalFirstThunk : imp->FirstThunk));
        auto* iat_thunk = reinterpret_cast<IMAGE_THUNK_DATA*>(base + imp->FirstThunk);
        for (; orig_thunk->u1.AddressOfData != 0; ++orig_thunk, ++iat_thunk) {
            if (IMAGE_SNAP_BY_ORDINAL(orig_thunk->u1.Ordinal)) {
                continue;
            }
            auto* by_name = reinterpret_cast<IMAGE_IMPORT_BY_NAME*>(base + orig_thunk->u1.AddressOfData);
            const char* fn = reinterpret_cast<const char*>(by_name->Name);
            void* replacement = nullptr;
            if (std::strcmp(fn, "malloc") == 0) {
                if (g_orig_malloc == &std::malloc) {
                    g_orig_malloc = reinterpret_cast<MallocFn>(iat_thunk->u1.Function);
                }
                replacement = reinterpret_cast<void*>(&hooked_malloc);
            } else if (std::strcmp(fn, "calloc") == 0) {
                if (g_orig_calloc == &std::calloc) {
                    g_orig_calloc = reinterpret_cast<CallocFn>(iat_thunk->u1.Function);
                }
                replacement = reinterpret_cast<void*>(&hooked_calloc);
            } else if (std::strcmp(fn, "realloc") == 0) {
                if (g_orig_realloc == &std::realloc) {
                    g_orig_realloc = reinterpret_cast<ReallocFn>(iat_thunk->u1.Function);
                }
                replacement = reinterpret_cast<void*>(&hooked_realloc);
            }
            if (replacement) {
                DWORD old_prot = 0;
                if (VirtualProtect(&iat_thunk->u1.Function, sizeof(ULONG_PTR), PAGE_READWRITE, &old_prot)) {
                    iat_thunk->u1.Function = reinterpret_cast<ULONG_PTR>(replacement);
                    VirtualProtect(&iat_thunk->u1.Function, sizeof(ULONG_PTR), old_prot, &old_prot);
                }
            }
        }
    }
}
#endif

} // namespace

void install_malloc_trap() {
    bool expected = false;
    if (!g_hooks_installed.compare_exchange_strong(expected, true)) {
        return;
    }
#ifdef _WIN32
    HMODULE self_mod = nullptr;
    if (GetModuleHandleExW(
            GET_MODULE_HANDLE_EX_FLAG_FROM_ADDRESS | GET_MODULE_HANDLE_EX_FLAG_UNCHANGED_REFCOUNT,
            reinterpret_cast<LPCWSTR>(&install_malloc_trap), &self_mod)) {
        patch_module_iat(self_mod);
    }
    HMODULE exe_mod = GetModuleHandleW(nullptr);
    if (exe_mod && exe_mod != self_mod) {
        patch_module_iat(exe_mod);
    }
#endif
}

uint64_t hot_path_alloc_count() {
    return g_alloc_count.load(std::memory_order_relaxed);
}

void reset_hot_path_alloc_count() {
    g_alloc_count.store(0, std::memory_order_relaxed);
}

HotPathAllocGuard::HotPathAllocGuard() {
    install_malloc_trap();
    g_armed_depth.fetch_add(1, std::memory_order_relaxed);
}

HotPathAllocGuard::~HotPathAllocGuard() {
    g_armed_depth.fetch_sub(1, std::memory_order_relaxed);
}

} // namespace v2v_test

void* operator new(std::size_t sz) {
    if (v2v_test::g_armed_depth.load(std::memory_order_relaxed) > 0) {
        v2v_test::g_alloc_count.fetch_add(1, std::memory_order_relaxed);
    }
    void* p = v2v_test::g_orig_malloc(sz == 0 ? 1 : sz);
    if (!p) {
        throw std::bad_alloc();
    }
    return p;
}

void* operator new[](std::size_t sz) {
    return ::operator new(sz);
}

void* operator new(std::size_t sz, const std::nothrow_t&) noexcept {
    if (v2v_test::g_armed_depth.load(std::memory_order_relaxed) > 0) {
        v2v_test::g_alloc_count.fetch_add(1, std::memory_order_relaxed);
    }
    return v2v_test::g_orig_malloc(sz == 0 ? 1 : sz);
}

void* operator new[](std::size_t sz, const std::nothrow_t&) noexcept {
    return ::operator new(sz, std::nothrow);
}

void operator delete(void* p) noexcept {
    v2v_test::g_orig_free(p);
}

void operator delete[](void* p) noexcept {
    v2v_test::g_orig_free(p);
}

void operator delete(void* p, std::size_t) noexcept {
    v2v_test::g_orig_free(p);
}

void operator delete[](void* p, std::size_t) noexcept {
    v2v_test::g_orig_free(p);
}

#if defined(__linux__) && defined(__GLIBC__)
extern "C" void* malloc(std::size_t sz) noexcept {
    if (v2v_test::g_armed_depth.load(std::memory_order_relaxed) > 0) {
        v2v_test::g_alloc_count.fetch_add(1, std::memory_order_relaxed);
    }
    return __libc_malloc(sz);
}

extern "C" void* calloc(std::size_t n, std::size_t sz) noexcept {
    if (v2v_test::g_armed_depth.load(std::memory_order_relaxed) > 0) {
        v2v_test::g_alloc_count.fetch_add(1, std::memory_order_relaxed);
    }
    return __libc_calloc(n, sz);
}

extern "C" void* realloc(void* p, std::size_t sz) noexcept {
    if (v2v_test::g_armed_depth.load(std::memory_order_relaxed) > 0) {
        v2v_test::g_alloc_count.fetch_add(1, std::memory_order_relaxed);
    }
    return __libc_realloc(p, sz);
}

extern "C" void free(void* p) noexcept {
    __libc_free(p);
}
#endif
