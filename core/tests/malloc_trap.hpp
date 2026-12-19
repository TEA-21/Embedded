#pragma once

#include <cstdint>

namespace v2v_test {

void install_malloc_trap();
uint64_t hot_path_alloc_count();
void reset_hot_path_alloc_count();

class HotPathAllocGuard {
public:
    HotPathAllocGuard();
    ~HotPathAllocGuard();
    HotPathAllocGuard(const HotPathAllocGuard&) = delete;
    HotPathAllocGuard& operator=(const HotPathAllocGuard&) = delete;
};

} // namespace v2v_test
