// Copyright 2026 Citra Emulator Project / Azahar Emulator Project
// Licensed under GPLv3 or any later version
// Refer to the LICENSE.txt file included.

#include "common/shared_host_memory.h"

#include <algorithm>

#if defined(__APPLE__)
#include <mach/mach.h>
#include <mach/mach_vm.h>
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
// pages instead of copying them.

SharedHostMemory::~SharedHostMemory() {
    if (base != nullptr) {
        mach_vm_deallocate(mach_task_self(), reinterpret_cast<mach_vm_address_t>(base), size);
    }
    if (entry != 0) {
        mach_port_deallocate(mach_task_self(), entry);
    }
}

bool SharedHostMemory::Create(std::size_t size_) {
    mach_vm_address_t allocation = 0;
    if (mach_vm_allocate(mach_task_self(), &allocation, size_, VM_FLAGS_ANYWHERE) !=
        KERN_SUCCESS) {
        return false;
    }
    memory_object_size_t entry_size = size_;
    mach_port_t new_entry = MACH_PORT_NULL;
    const kern_return_t made =
        mach_make_memory_entry_64(mach_task_self(), &entry_size, allocation,
                                  VM_PROT_READ | VM_PROT_WRITE, &new_entry, MACH_PORT_NULL);
    // The entry keeps the memory; the allocation it was made from is not used as a view.
    mach_vm_deallocate(mach_task_self(), allocation, size_);
    if (made != KERN_SUCCESS || entry_size < size_) {
        if (new_entry != MACH_PORT_NULL) {
            mach_port_deallocate(mach_task_self(), new_entry);
        }
        return false;
    }
    mach_vm_address_t view = 0;
    if (mach_vm_map(mach_task_self(), &view, size_, 0, VM_FLAGS_ANYWHERE, new_entry, 0, FALSE,
                    VM_PROT_READ | VM_PROT_WRITE, VM_PROT_READ | VM_PROT_WRITE,
                    VM_INHERIT_NONE) != KERN_SUCCESS) {
        mach_port_deallocate(mach_task_self(), new_entry);
        return false;
    }
    entry = new_entry;
    base = reinterpret_cast<u8*>(view);
    size = size_;
    return true;
}

bool SharedHostMemory::MapView(void* address, std::size_t offset, std::size_t length) const {
    if (entry == 0 || offset + length > size) {
        return false;
    }
    mach_vm_address_t target = reinterpret_cast<mach_vm_address_t>(address);
    return mach_vm_map(mach_task_self(), &target, length, 0, VM_FLAGS_FIXED | VM_FLAGS_OVERWRITE,
                       entry, offset, FALSE, VM_PROT_READ | VM_PROT_WRITE,
                       VM_PROT_READ | VM_PROT_WRITE, VM_INHERIT_NONE) == KERN_SUCCESS &&
           target == reinterpret_cast<mach_vm_address_t>(address);
}

AddressReservation::~AddressReservation() {
    if (base != nullptr) {
        mach_vm_deallocate(mach_task_self(), reinterpret_cast<mach_vm_address_t>(base), size);
    }
}

bool AddressReservation::Reserve(std::size_t size_) {
    mach_vm_address_t address = 0;
    if (mach_vm_map(mach_task_self(), &address, size_, 0, VM_FLAGS_ANYWHERE, MACH_PORT_NULL, 0,
                    FALSE, VM_PROT_NONE, VM_PROT_NONE, VM_INHERIT_NONE) != KERN_SUCCESS) {
        return false;
    }
    base = reinterpret_cast<u8*>(address);
    size = size_;
    return true;
}

bool AddressReservation::Unmap(void* address, std::size_t length) {
    mach_vm_address_t target = reinterpret_cast<mach_vm_address_t>(address);
    return mach_vm_map(mach_task_self(), &target, length, 0, VM_FLAGS_FIXED | VM_FLAGS_OVERWRITE,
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
