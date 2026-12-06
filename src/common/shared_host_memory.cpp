// Copyright 2026 Citra Emulator Project / Azahar Emulator Project
// Licensed under GPLv3 or any later version
// Refer to the LICENSE.txt file included.

#include "common/shared_host_memory.h"

#include <algorithm>
#include <string>

#if defined(__APPLE__)
#include <mach/mach.h>
#include <mach/mach_error.h>
#include <unistd.h>
#elif defined(__linux__) || defined(__ANDROID__)
#include <fcntl.h>
#include <sys/mman.h>
#include <sys/syscall.h>
#include <unistd.h>
#endif

namespace Common {

std::size_t HostMappingGranularity() {
#if defined(__APPLE__)
    return std::max<std::size_t>(vm_page_size, 4096);
#elif defined(__linux__) || defined(__ANDROID__)
    return std::max<std::size_t>(static_cast<std::size_t>(sysconf(_SC_PAGESIZE)), 4096);
#else
    return 4096;
#endif
}

#if defined(__APPLE__)

// Like Dolphin's MemArenaDarwin: a named memory entry made from an allocation, every view of it
// (the first one included) mapped from that entry with vm_map, so that all of them share its
// pages instead of copying them. The vm_* calls, not mach_vm_*: the iOS SDK leaves out
// mach_vm.h, and on 64-bit systems the two take the same 64-bit addresses and sizes.

namespace {
/// The memory is made of entries of this size (the last one smaller), see `entries`.
constexpr std::size_t CHUNK = 32 * 1024 * 1024;

std::string MachError(const char* call, kern_return_t result) {
    return std::string(call) + " failed: " + mach_error_string(result) + " (" +
           std::to_string(result) + ")";
}
} // Anonymous namespace

SharedHostMemory::~SharedHostMemory() {
    if (base != nullptr) {
        vm_deallocate(mach_task_self(), reinterpret_cast<vm_address_t>(base), size);
    }
    for (const unsigned int entry : entries) {
        mach_port_deallocate(mach_task_self(), entry);
    }
}

bool SharedHostMemory::Create(std::size_t size_) {
    // One range of addresses for the first view, the chunks mapped into it in order.
    vm_address_t view = 0;
    kern_return_t result = vm_map(mach_task_self(), &view, size_, 0, VM_FLAGS_ANYWHERE,
                                  MACH_PORT_NULL, 0, FALSE, VM_PROT_NONE, VM_PROT_NONE,
                                  VM_INHERIT_NONE);
    if (result != KERN_SUCCESS) {
        error = MachError("vm_map (reserving the view)", result);
        return false;
    }
    const auto fail = [&](std::string message) {
        error = std::move(message);
        vm_deallocate(mach_task_self(), view, size_);
        for (const unsigned int entry : entries) {
            mach_port_deallocate(mach_task_self(), entry);
        }
        entries.clear();
        return false;
    };
    for (std::size_t offset = 0; offset < size_; offset += CHUNK) {
        const std::size_t length = std::min(CHUNK, size_ - offset);
        vm_address_t allocation = 0;
        result = vm_allocate(mach_task_self(), &allocation, length, VM_FLAGS_ANYWHERE);
        if (result != KERN_SUCCESS) {
            return fail(MachError("vm_allocate", result));
        }
        memory_object_size_t entry_size = length;
        mach_port_t entry = MACH_PORT_NULL;
        result = mach_make_memory_entry_64(mach_task_self(), &entry_size, allocation,
                                           VM_PROT_READ | VM_PROT_WRITE, &entry, MACH_PORT_NULL);
        // The entry keeps the memory; the allocation it was made from is not used as a view.
        vm_deallocate(mach_task_self(), allocation, length);
        if (result != KERN_SUCCESS) {
            return fail(MachError("mach_make_memory_entry_64", result));
        }
        entries.push_back(entry);
        if (entry_size < length) {
            return fail("mach_make_memory_entry_64 covered " + std::to_string(entry_size) +
                        " of " + std::to_string(length) + " bytes");
        }
        vm_address_t target = view + offset;
        result = vm_map(mach_task_self(), &target, length, 0, VM_FLAGS_FIXED | VM_FLAGS_OVERWRITE,
                        entry, 0, FALSE, VM_PROT_READ | VM_PROT_WRITE,
                        VM_PROT_READ | VM_PROT_WRITE, VM_INHERIT_NONE);
        if (result != KERN_SUCCESS || target != view + offset) {
            return fail(MachError("vm_map (the first view)", result));
        }
    }
    base = reinterpret_cast<u8*>(view);
    size = size_;
    return true;
}

bool SharedHostMemory::MapView(void* address, std::size_t offset, std::size_t length) const {
    if (entries.empty() || offset + length > size) {
        return false;
    }
    // Chunk by chunk (a run of the arena can span several).
    u8* to = static_cast<u8*>(address);
    while (length > 0) {
        const std::size_t index = offset / CHUNK;
        const std::size_t within = offset % CHUNK;
        const std::size_t part = std::min(length, CHUNK - within);
        vm_address_t target = reinterpret_cast<vm_address_t>(to);
        if (vm_map(mach_task_self(), &target, part, 0, VM_FLAGS_FIXED | VM_FLAGS_OVERWRITE,
                   entries[index], within, FALSE, VM_PROT_READ | VM_PROT_WRITE,
                   VM_PROT_READ | VM_PROT_WRITE, VM_INHERIT_NONE) != KERN_SUCCESS ||
            target != reinterpret_cast<vm_address_t>(to)) {
            return false;
        }
        to += part;
        offset += part;
        length -= part;
    }
    return true;
}

AddressReservation::~AddressReservation() {
    if (base != nullptr) {
        vm_deallocate(mach_task_self(), reinterpret_cast<vm_address_t>(base), size);
    }
}

bool AddressReservation::Reserve(std::size_t size_) {
    vm_address_t address = 0;
    if (vm_map(mach_task_self(), &address, size_, 0, VM_FLAGS_ANYWHERE, MACH_PORT_NULL, 0, FALSE,
               VM_PROT_NONE, VM_PROT_NONE, VM_INHERIT_NONE) != KERN_SUCCESS) {
        return false;
    }
    base = reinterpret_cast<u8*>(address);
    size = size_;
    return true;
}

bool AddressReservation::Unmap(void* address, std::size_t length) {
    vm_address_t target = reinterpret_cast<vm_address_t>(address);
    return vm_map(mach_task_self(), &target, length, 0, VM_FLAGS_FIXED | VM_FLAGS_OVERWRITE,
                  MACH_PORT_NULL, 0, FALSE, VM_PROT_NONE, VM_PROT_NONE,
                  VM_INHERIT_NONE) == KERN_SUCCESS;
}

#elif defined(__linux__) || defined(__ANDROID__)

SharedHostMemory::~SharedHostMemory() {
    if (base != nullptr) {
        munmap(base, size);
    }
    if (fd >= 0) {
        close(fd);
    }
}

bool SharedHostMemory::Create(std::size_t size_) {
    const int new_fd = static_cast<int>(syscall(SYS_memfd_create, "3ds-ram", 0));
    if (new_fd < 0) {
        error = "memfd_create failed";
        return false;
    }
    if (ftruncate(new_fd, static_cast<off_t>(size_)) != 0) {
        close(new_fd);
        return false;
    }
    void* view = mmap(nullptr, size_, PROT_READ | PROT_WRITE, MAP_SHARED, new_fd, 0);
    if (view == MAP_FAILED) {
        close(new_fd);
        return false;
    }
    fd = new_fd;
    base = static_cast<u8*>(view);
    size = size_;
    return true;
}

bool SharedHostMemory::MapView(void* address, std::size_t offset, std::size_t length) const {
    if (fd < 0 || offset + length > size) {
        return false;
    }
    return mmap(address, length, PROT_READ | PROT_WRITE, MAP_SHARED | MAP_FIXED, fd,
                static_cast<off_t>(offset)) == address;
}

AddressReservation::~AddressReservation() {
    if (base != nullptr) {
        munmap(base, size);
    }
}

bool AddressReservation::Reserve(std::size_t size_) {
    void* address =
        mmap(nullptr, size_, PROT_NONE, MAP_PRIVATE | MAP_ANONYMOUS | MAP_NORESERVE, -1, 0);
    if (address == MAP_FAILED) {
        return false;
    }
    base = static_cast<u8*>(address);
    size = size_;
    return true;
}

bool AddressReservation::Unmap(void* address, std::size_t length) {
    return mmap(address, length, PROT_NONE, MAP_PRIVATE | MAP_ANONYMOUS | MAP_FIXED | MAP_NORESERVE,
                -1, 0) == address;
}

#else

SharedHostMemory::~SharedHostMemory() = default;
bool SharedHostMemory::Create(std::size_t) {
    return false;
}
bool SharedHostMemory::MapView(void*, std::size_t, std::size_t) const {
    return false;
}
AddressReservation::~AddressReservation() = default;
bool AddressReservation::Reserve(std::size_t) {
    return false;
}
bool AddressReservation::Unmap(void*, std::size_t) {
    return false;
}

#endif

} // namespace Common
