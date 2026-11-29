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
// File: ojph_codeblock_fun.cpp
// Author: Aous Naman
// Date: 28 August 2019
//***************************************************************************/


#include <climits>
#include <cmath>

#include "ojph_file.h"
#include "ojph_mem.h"
#include "ojph_params.h"
#include "ojph_codestream.h"
#include "ojph_codestream_local.h"
#include "ojph_codeblock_fun.h"

#include "../transform/ojph_colour.h"
#include "../transform/ojph_transform.h"
#include "../coding/ojph_block_decoder.h"
#include "../coding/ojph_block_encoder.h"

namespace ojph {

  namespace local
  {

    //////////////////////////////////////////////////////////////////////////
    void gen_mem_clear(void* addr, size_t count);

    //////////////////////////////////////////////////////////////////////////
    ui32  gen_find_max_val32(ui32* address);
    ui64  gen_find_max_val64(ui64* address);

    //////////////////////////////////////////////////////////////////////////
    void  gen_rev_tx_to_cb32(const void *sp, ui32 *dp, ui32 K_max,
                             float delta_inv, ui32 count, ui32* max_val);
    void  gen_irv_tx_to_cb32(const void *sp, ui32 *dp, ui32 K_max,
                             float delta_inv, ui32 count, ui32* max_val);
    void  gen_rev_tx_to_cb64(const void *sp, ui64 *dp, ui32 K_max,
                             float delta_inv, ui32 count, ui64* max_val);

    //////////////////////////////////////////////////////////////////////////
    void  gen_rev_tx_from_cb16(const ui32 *sp, si16 *dp, ui32 K_max,
                               ui32 count);
    void  gen_rev_tx_from_cb32(const ui32 *sp, void *dp, ui32 K_max,
                               float delta, ui32 count);
    void  gen_irv_tx_from_cb32(const ui32 *sp, void *dp, ui32 K_max,
                               float delta, ui32 count);
    void  gen_rev_tx_from_cb64(const ui64 *sp, void *dp, ui32 K_max,
                               float delta, ui32 count);
    void  gen_irv_tx_from_cb64(const ui64 *sp, void *dp, ui32 K_max,
                               float delta, ui32 count);

#if defined(OJPH_ARCH_X86_64) || defined(OJPH_ARCH_I386)
    //////////////////////////////////////////////////////////////////////////
    // the one hand-written kernel kept (measured faster than its Highway
    // equivalent; see ojph_codestream_avx2.cpp)
    //////////////////////////////////////////////////////////////////////////
    void avx2_rev_tx_from_cb32(const ui32 *sp, void *dp, ui32 K_max,
                               float delta, ui32 count);
#endif

#ifdef OJPH_ENABLE_HWY
    //////////////////////////////////////////////////////////////////////////
    bool  hwy_encoder_available();
    bool  hwy_tx_kernels_available();
    bool  hwy_tx_kernels_use_avx3();
    ui32  find_max_val32(ui32* address);
    void  rev_tx_from_cb16(const ui32 *sp, si16 *dp, ui32 K_max,
                               ui32 count);
    void  rev_tx_from_cb32(const ui32 *sp, void *dp, ui32 K_max,
                               float delta, ui32 count);
    void  rev_tx_to_cb32(const void *sp, ui32 *dp, ui32 K_max,
                             float delta_inv, ui32 count, ui32* max_val);
    void  irv_tx_to_cb32(const void *sp, ui32 *dp, ui32 K_max,
                             float delta_inv, ui32 count, ui32* max_val);
    void  irv_tx_from_cb32(const ui32 *sp, void *dp, ui32 K_max,
                               float delta, ui32 count);
    void  rev_tx_from_cb64(const ui64 *sp, void *dp, ui32 K_max,
                               float delta, ui32 count);
#endif

    void codeblock_fun::init(bool reversible) {

      // The default path: the generic C++ implementations, which serve
      // all architectures.
      decode_cb32 = ojph_decode_codeblock32;
      decode_cb32_many = NULL;
      find_max_val32 = gen_find_max_val32;
      mem_clear = gen_mem_clear;
      tx_from_cb16 = gen_rev_tx_from_cb16;
      if (reversible) {
        tx_to_cb32 = gen_rev_tx_to_cb32;
        tx_from_cb32 = gen_rev_tx_from_cb32;
      }
      else
      {
        tx_to_cb32 = gen_irv_tx_to_cb32;
        tx_from_cb32 = gen_irv_tx_from_cb32;
      }
      encode_cb32 = ojph_encode_codeblock32;

      decode_cb64 = ojph_decode_codeblock64;
      find_max_val64 = gen_find_max_val64;
      if (reversible) {
        tx_to_cb64 = gen_rev_tx_to_cb64;
        tx_from_cb64 = gen_rev_tx_from_cb64;
      }
      else
      {
        tx_to_cb64 = NULL;
        tx_from_cb64 = gen_irv_tx_from_cb64;
      }
      encode_cb64 = ojph_encode_codeblock64;
      bool result = initialize_block_encoder_tables();
      assert(result); ojph_unused(result);

  #ifndef OJPH_DISABLE_SIMD

    #if (defined(OJPH_ARCH_X86_64) || defined(OJPH_ARCH_I386))

      // The two hand-written AVX2 survivors; both measured faster than
      // their Highway equivalents.
      if (get_cpu_ext_level() >= X86_CPU_EXT_LEVEL_AVX2) {
        // the decoder is built for BMI2 as well, which its bit-window
        // shifts use; CPUs with AVX2 have it, but a virtual machine can
        // hide it
        // init() runs for every codeblock, and cpuid is slow; query it
        // once (thread-safe magic statics)
        static const bool bmi2 = [] {
          uint32_t leaf7[4];
          run_cpuid(7, 0, leaf7);
          return (leaf7[1] & 0x100) != 0;
        }();
        static const bool vbmi2 = [] {
          uint32_t leaf7[4];
          run_cpuid(7, 0, leaf7);
          return (leaf7[2] & 0x40) != 0;
        }();
        if (bmi2) {
          decode_cb32 = ojph_decode_codeblock_avx2;
          decode_cb32_many = ojph_decode_codeblocks_avx2;
          // the AVX-512 build also needs VBMI2, which is not part of the
          // AVX-512 level
          if (get_cpu_ext_level() >= X86_CPU_EXT_LEVEL_AVX512 && vbmi2) {
            decode_cb32 = ojph_decode_codeblock_avx512;
            decode_cb32_many = ojph_decode_codeblocks_avx512;
          }
        }
        if (reversible)
          tx_from_cb32 = avx2_rev_tx_from_cb32;
      }

      #ifdef OJPH_ENABLE_HWY
        // init() runs for every codeblock, and each predicate queries
        // hwy::SupportedTargets(), which costs a few hundred cycles per
        // call; evaluate them once (thread-safe magic statics).  Target
        // forcing (hwy::DisableTargets) always precedes the first
        // codestream operation, so a one-time decision is safe -- the
        // same trade tile.cpp makes with its use_hwy static.
        static const bool encoder_available = hwy_encoder_available();
        static const bool tx_available = hwy_tx_kernels_available();
        static const bool tx_use_avx3 = hwy_tx_kernels_use_avx3();

        // The block encoder is compiled once per x86 target and picks
        // the best one at run time (hwy dynamic dispatch), so SSE4-class
        // CPUs are enough to use it; MSVC builds it for a single static
        // AVX2 target, which its predicate gates on AVX2.
        if (encoder_available) {
          encode_cb32 = ojph_encode_codeblock_simd;
          bool result = initialize_block_encoder_tables_simd();
          assert(result); ojph_unused(result);
        }

        // The Highway data-movement kernels dispatch at run time to the
        // best compiled-in target (SSE4, AVX2, AVX3, ...); install them
        // whenever any of those targets is available.
        if (tx_available) {
          tx_from_cb16 = rev_tx_from_cb16;
          // the hwy tx_to_cb32 kernels accumulate max_val as a vector,
          // so pair them with the matching reduction (qualified, because
          // the member of the same name shadows the free function here)
          find_max_val32 = local::find_max_val32;
          if (reversible) {
            tx_to_cb32 = rev_tx_to_cb32;
            // the hand-written avx2_rev_tx_from_cb32 survivor keeps a
            // small edge on AVX2-class CPUs (43.0 vs 43.7 ns/1024 on a
            // Core Ultra 7 270K); the hwy kernel covers the SSE4-class
            // CPUs below it and wins clearly once an AVX-512 target is
            // available (40.7 vs 63.3 ns/1024 on a Sapphire Rapids
            // Xeon w5-2445)
            if (get_cpu_ext_level() < X86_CPU_EXT_LEVEL_AVX2 ||
                tx_use_avx3)
              tx_from_cb32 = rev_tx_from_cb32;
            tx_from_cb64 = rev_tx_from_cb64;
          }
          else {
            tx_to_cb32 = irv_tx_to_cb32;
            tx_from_cb32 = irv_tx_from_cb32;
          }
        }
      #endif // OJPH_ENABLE_HWY

    #endif // OJPH_ARCH_X86_64 || OJPH_ARCH_I386

  #endif // !OJPH_DISABLE_SIMD

    }
  }  // local
}  // ojph
