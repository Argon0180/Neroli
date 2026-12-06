// Copyright 2026 Citra Emulator Project / Azahar Emulator Project
// Licensed under GPLv3 or any later version
// Refer to the LICENSE.txt file included.

#pragma once

#include <cstddef>
#include <string>
#include <vector>
#include "common/common_types.h"

namespace Common {

/**
 * The size of the pieces the host maps memory in (16 KiB on iOS and Apple silicon, 4 KiB on most
 * other systems). A mapping can only start and end on these.
 */
std::size_t HostMappingGranularity();

/**
 * Memory that can be seen at more than one address of the process at the same time: a write
 * through one view shows in all of them. The emulated console's RAM lives in it when fastmem is
 * on, so that the CPU JIT can reach it at the guest's own addresses inside an arena (see
 * Memory::FastmemArena).
 */
class SharedHostMemory {
public:
    SharedHostMemory() = default;
    ~SharedHostMemory();
    SharedHostMemory(const SharedHostMemory&) = delete;
    SharedHostMemory& operator=(const SharedHostMemory&) = delete;

    /// Allocates `size` bytes (zeroed) and maps the first view. False when the host can not
    /// (Error() says why).
    bool Create(std::size_t size);
    const std::string& Error() const {
        return error;
    }
    bool Valid() const {
        return base != nullptr;
    }
    /// The first view, which the emulator uses as the memory itself.
    u8* Base() const {
        return base;
    }
    std::size_t Size() const {
        return size;
    }

    /**
     * Maps [offset, offset + length) of the memory at `address`, readable and writable, over
     * whatever is there (a part of an AddressReservation). All three must be multiples of
     * HostMappingGranularity().
     */
    bool MapView(void* address, std::size_t offset, std::size_t length) const;

private:
    u8* base = nullptr;
    std::size_t size = 0;
    std::string error;
#ifdef __APPLE__
    /// mach_port_t of the memory entries the views are mapped from, one per CHUNK bytes: a
    /// memory entry covers only one VM object, and iOS splits large allocations into objects
    /// of 128 MiB at most (one entry over all of the RAM came back short).
    std::vector<unsigned int> entries;
#else
    int fd = -1;
#endif
};

/// A range of addresses kept for later mappings, without access until a part is mapped.
class AddressReservation {
public:
    AddressReservation() = default;
    ~AddressReservation();
    AddressReservation(const AddressReservation&) = delete;
    AddressReservation& operator=(const AddressReservation&) = delete;

    bool Reserve(std::size_t size);
    u8* Base() const {
        return base;
    }
    std::size_t Size() const {
        return size;
    }
    /// Makes [address, address + length) of the reservation inaccessible again.
    bool Unmap(void* address, std::size_t length);

private:
    u8* base = nullptr;
    std::size_t size = 0;
};

} // namespace Common
