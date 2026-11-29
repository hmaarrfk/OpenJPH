//***************************************************************************/
// This software is released under the 2-Clause BSD license, included
// below.
//
// Copyright (c) 2019, Aous Naman
// Copyright (c) 2019, Kakadu Software Pty Ltd, Australia
// Copyright (c) 2019, The University of New South Wales, Australia
//
// Redistribution and use in source and binary forms, with or without
// modification, are permitted provided that the following conditions are
// met:
//
// 1. Redistributions of source code must retain the above copyright
// notice, this list of conditions and the following disclaimer.
//
// 2. Redistributions in binary form must reproduce the above copyright
// notice, this list of conditions and the following disclaimer in the
// documentation and/or other materials provided with the distribution.
//
// THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS
// IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED
// TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A
// PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT
// HOLDER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL,
// SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED
// TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR
// PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF
// LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING
// NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE OF THIS
// SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
//***************************************************************************/
// This file is part of the OpenJPH software implementation.
// File: ojph_mem.cpp
// Author: Aous Naman
// Date: 28 August 2019
//***************************************************************************/


#include <new>
#include "ojph_mem.h"

namespace ojph {

  ////////////////////////////////////////////////////////////////////////////
  namespace {

    // in front of every block, keeping the block 16-byte aligned
    struct block_header {
      size_t size;
      size_t unused;
    };

    // smaller blocks are left to malloc, which reuses them well
    const size_t cached_min_bytes = 65536;
    const size_t cached_max_total = 32u << 20;
    const int cached_max_blocks = 64;

    struct block_cache {
      block_header* blocks[cached_max_blocks];
      int count = 0;
      size_t total = 0;
      ~block_cache()
      {
        for (int i = 0; i < count; ++i)
          free(blocks[i]);
      }
    };

    thread_local block_cache cache;
  }

  ////////////////////////////////////////////////////////////////////////////
  void* cached_malloc(size_t bytes)
  {
    int best = -1;
    for (int i = 0; i < cache.count; ++i)
      if (cache.blocks[i]->size >= bytes
          && (best < 0 || cache.blocks[i]->size < cache.blocks[best]->size))
        best = i;
    if (best >= 0)
    {
      block_header* h = cache.blocks[best];
      cache.blocks[best] = cache.blocks[--cache.count];
      cache.total -= h->size;
      return h + 1;
    }
    block_header* h = (block_header*)malloc(sizeof(block_header) + bytes);
    if (h == NULL)
      return NULL;
    h->size = bytes;
    return h + 1;
  }

  ////////////////////////////////////////////////////////////////////////////
  void cached_free(void* p)
  {
    if (p == NULL)
      return;
    block_header* h = (block_header*)p - 1;
    if (h->size >= cached_min_bytes && cache.count < cached_max_blocks
        && cache.total + h->size <= cached_max_total)
    {
      cache.blocks[cache.count++] = h;
      cache.total += h->size;
    }
    else
      free(h);
  }

  ////////////////////////////////////////////////////////////////////////////
  //
  //
  //
  //
  //
  ////////////////////////////////////////////////////////////////////////////

  ////////////////////////////////////////////////////////////////////////////
  template<>
  void line_buf::wrap(si16 *buffer, size_t num_ele, ui32 pre_size)
  {
    this->i16 = buffer;
    this->size = num_ele;
    this->pre_size = pre_size;
    this->flags = LFT_16BIT | LFT_INTEGER;
  }

  ////////////////////////////////////////////////////////////////////////////
  template<>
  void line_buf::wrap(si32 *buffer, size_t num_ele, ui32 pre_size)
  {
    this->i32 = buffer;
    this->size = num_ele;
    this->pre_size = pre_size;
    this->flags = LFT_32BIT | LFT_INTEGER;
  }

  ////////////////////////////////////////////////////////////////////////////
  template<>
  void line_buf::wrap(float *buffer, size_t num_ele, ui32 pre_size)
  {
    this->f32 = buffer;
    this->size = num_ele;
    this->pre_size = pre_size;
    this->flags = LFT_32BIT;
  }

  ////////////////////////////////////////////////////////////////////////////
  template<>
  void line_buf::wrap(si64 *buffer, size_t num_ele, ui32 pre_size)
  {
    this->i64 = buffer;
    this->size = num_ele;
    this->pre_size = pre_size;
    this->flags = LFT_64BIT | LFT_INTEGER;
  }

  ////////////////////////////////////////////////////////////////////////////
  //
  //
  //
  //
  //
  ////////////////////////////////////////////////////////////////////////////

  ////////////////////////////////////////////////////////////////////////////
  mem_elastic_allocator::stores_list*
  mem_elastic_allocator::allocate(mem_elastic_allocator::stores_list** list,
                                  ui32 extended_bytes)
  {
    ui32 bytes = ojph_max(extended_bytes, chunk_size);
    if (avail != NULL && avail->orig_size >= bytes)
    {
      *list = avail;
      avail = avail->next_store;
      (*list)->restart();
      return *list;
    }
    else
    {
      ui32 store_bytes = stores_list::eval_store_bytes(bytes);
      *list = (stores_list*) cached_malloc(store_bytes);
      total_allocated += store_bytes;
      return new (*list) stores_list(bytes);
    }
  }

  ////////////////////////////////////////////////////////////////////////////
  void mem_elastic_allocator::get_buffer(ui32 needed_bytes, coded_lists* &p)
  {
    // Round up so each coded_lists (and coded_lists::buf) stays 16-byte aligned
    // within the store; avoids alignment fault on 32-bit architectures
    ui32 raw = needed_bytes + (ui32)sizeof (coded_lists);
    ui32 extended_bytes = (raw + 15u) & ~15u;

    if (store == NULL)
      cur_store = store = allocate(&store, extended_bytes);
    else if (cur_store->available < extended_bytes)
      cur_store = allocate(&cur_store->next_store, extended_bytes);

    p = new (cur_store->data) coded_lists(needed_bytes);

    assert(cur_store->available >= extended_bytes);
    cur_store->available -= extended_bytes;
    cur_store->data += extended_bytes;
  }

  ////////////////////////////////////////////////////////////////////////////
  void mem_elastic_allocator::restart()
  {
    // move to the end of avail
    stores_list** p = &avail;
    while (*p != NULL)
      p = &((*p)->next_store);
    *p = store;
    cur_store = store = NULL;
  }

}
