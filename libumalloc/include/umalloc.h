/*
 * Copyright (C) 2025 Kernkonzept GmbH.
 * Author(s): Martin Decky <martin.decky@kernkonzept.com>
 *
 * License: see LICENSE.spdx (in this directory or the directories above)
 */

/**
 * \file
 * Public API for the basic next-fit memory allocator.
 *
 * The user of this allocator is required to provide the implementation of the
 * #umalloc_area_create() function and provide the #umalloc_area_granularity
 * symbol with a value.
 *
 * \note The current implementation is NOT thread-safe by itself. Users may
 *       register custom mutual exclusion callbacks with
 *       #umalloc_set_lock_ops() before using the allocator concurrently.
 */

#pragma once

#include <stddef.h>
#include <l4/sys/compiler.h>

L4_BEGIN_DECLS

/**
 * Heap area granularity.
 *
 * The allocator only requests the creation of heap areas with this granularity.
 */
extern size_t umalloc_area_granularity;

/**
 * Mutual exclusion callbacks for serializing heap operations.
 *
 * Both callbacks must be provided and must not use any operation that may
 * allocate or release heap memory. The allocator may invoke
 * #umalloc_area_create() while the lock is held.
 */
typedef struct umalloc_lock_ops
{
  void (*lock)(void);
  void (*unlock)(void);
} umalloc_lock_ops;

/**
 * Configure mutual exclusion callbacks for the allocator.
 *
 * \param ops  Lock operations to use, or `NULL` to disable locking.
 *
 * This function must only be called while no allocator operation can be in
 * progress. The supplied object must remain valid until locking is disabled or
 * a different object is registered.
 */
void umalloc_set_lock_ops(umalloc_lock_ops const *ops) L4_NOTHROW;

/**
 * Create a new heap area.
 *
 * \param area_size  Requested heap area size. Always a multiple of the heap
 *                   area granularity as reported by
 *                   #umalloc_area_granularity().
 *
 * \return Pointer to the successfully created heap area of (at least) the
 *         requested size. It is assumed that the pointer satisfies at least
 *         the umalloc::Base_alignment alignment. If the value is nullptr, then
 *         it is assumed that the creation of the heap area failed.
 */
void *umalloc_area_create(size_t area_size) L4_NOTHROW;

L4_END_DECLS
