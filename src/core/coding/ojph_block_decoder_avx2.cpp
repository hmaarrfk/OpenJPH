//***************************************************************************/
// This software is released under the 2-Clause BSD license, included
// below.
//
// Copyright (c) 2022, Aous Naman
// Copyright (c) 2022, Kakadu Software Pty Ltd, Australia
// Copyright (c) 2022, The University of New South Wales, Australia
// Copyright (c) 2024, Intel Corporation
// Copyright (c) 2026, Osamu Watanabe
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
// File: ojph_block_decoder_avx2.cpp
//***************************************************************************/

//***************************************************************************/
/** @file ojph_block_decoder_avx2.cpp
 *  @brief implements a faster HTJ2K block decoder using avx2
 */

#include "ojph_arch.h"
#if defined(OJPH_ARCH_I386) || defined(OJPH_ARCH_X86_64)

#include <string>
#include <iostream>

#include <cassert>
#include <cstring>
#include "ojph_block_common.h"
#include "ojph_block_decoder.h"
#include "ojph_message.h"

#include <immintrin.h>

// ojph_block_decoder_avx512.cpp compiles this file a second time, for
// AVX-512, with OJPH_BLOCK_DECODER_AVX512 defined; each build keeps its
// own copy of the decoder in its own namespace
#ifdef OJPH_BLOCK_DECODER_AVX512
#define OJPH_BLOCK_DECODER_NS avx512_decoder
#else
#define OJPH_BLOCK_DECODER_NS avx2_decoder
#endif

namespace ojph {
  namespace local {
  namespace OJPH_BLOCK_DECODER_NS {

    //************************************************************************/
    /** @brief A table that decodes several MEL symbols in one lookup
     *
     *  The index is the MEL state k times 64 plus the next 6 MEL bits.
     *  An entry decodes as many complete symbols as these 6 bits hold,
     *  but no more than 32 events; it always decodes at least one symbol
     *  since a symbol has no more than 6 bits.  An entry packs the number
     *  of bits consumed in bits 0-5, the next state times 64 in bits 6-15,
     *  the number of events in bits 16-21, and the events, the first one
     *  in the LSB, in bits 32-63.
     */
    static ui64 mel_tbl[13 * 64];

    //************************************************************************/
    /** @brief Initializes mel_tbl
     */
    static bool mel_init_table()
    {
      static const int mel_exp[13] = { //MEL exponents
        0, 0, 0, 1, 1, 1, 2, 2, 2, 3, 3, 4, 5
      };
      for (int k0 = 0; k0 < 13; ++k0)
        for (ui32 v = 0; v < 64; ++v)
        {
          int k = k0;
          ui32 used = 0, count = 0;
          ui64 events = 0;
          while (true)
          {
            int eval = mel_exp[k];
            ui32 bit = (v >> (5 - used)) & 1;
            if (bit)
            { // a 1 bit stands for 2^eval zero events
              if (used + 1 > 6 || count + (1u << eval) > 32)
                break;
              count += 1u << eval;
              used += 1;
              k = k + 1 < 12 ? k + 1 : 12;
            }
            else
            { // a 0 bit then eval bits r stands for r zeros and a one
              if (used + 1 + (ui32)eval > 6)
                break;
              ui32 r = (v >> (6 - used - 1 - (ui32)eval))
                     & ((1u << eval) - 1);
              if (count + r + 1 > 32)
                break;
              count += r;
              events |= (ui64)1 << count;
              count += 1;
              used += 1 + (ui32)eval;
              k = k - 1 > 0 ? k - 1 : 0;
            }
            if (used == 6)
              break;
          }
          assert(used > 0);
          mel_tbl[k0 * 64 + (int)v] = used | ((ui64)k << 12)
            | ((ui64)count << 16) | (events << 32);
        }
      return true;
    }

    static bool mel_table_initialized = mel_init_table();

    //************************************************************************/
    /** @brief State for decoding the MEL segment into a bitmap of MEL
     *         events, on demand; see mel_decode_events
     */
    struct mel_events {
      const ui8* data;    // the next MEL byte to read
      int size;           // the number of MEL bytes left
      bool unstuff;       // the last byte read was 0xFF
      ui64 tmp;           // MEL bits, MSB first; the top bits are valid
      ui32 bits;          // number of valid bits in tmp
      ui32 kidx;          // state k times 64
      ui32 pos;           // number of decoded events
      ui32 word;          // index of the word that lo holds
      ui64 lo, hi;        // events of word, and of word + 1

      void init(const ui8* data, int size)
      {
        this->data = data; this->size = size; unstuff = false;
        tmp = 0; bits = 0; kidx = 0; pos = 0; word = 0; lo = hi = 0;
      }
    };

    //************************************************************************/
    /** @brief Decodes MEL events into a bitmap until there are at least
     *         target of them
     *
     *  Bit i of the bitmap is the ith MEL event.  The cleanup pass
     *  consumes MEL events in the same order whatever their values, so
     *  the bitmap holds the events that decoding MEL runs lazily would
     *  produce.  With the events in a bitmap, the decoder can pick an
     *  event with a shift and a mask, instead of a run counter whose
     *  branches are hard to predict when zero contexts are common.  The
     *  decoder asks for events in batches as its quads need them, so that
     *  codeblocks that use few MEL events do not pay for decoding the rest
     *  of the segment, which also holds the VLC bytes.
     *
     *  The MEL bits are read as mel_read of the other block decoders reads
     *  them: a byte following a 0xFF byte contributes only its 7 lower
     *  bits, the last byte of the segment has its 4 lower bits set (the
     *  MEL and VLC segments can overlap), and bits beyond the end of the
     *  segment read as 1s.
     *
     *  Out of line, since the quad loops call it rarely.
     *
     *  @param [in,out] m is the MEL state
     *  @param [out]    events must have room for (target + 63) / 64 + 1
     *                  words
     *  @param [in]     target is the number of events needed
     *  @return ui32 the number of decoded events
     */
    OJPH_NO_INLINE
    ui32 mel_decode_events(mel_events& m, ui64 *events, ui32 target)
    {
      ui64 tmp = m.tmp, lo = m.lo, hi = m.hi;
      ui32 bits = m.bits, kidx = m.kidx, pos = m.pos, word = m.word;
      while (pos < target)
      {
        if (bits <= 32)
        { // read and unstuff 4 bytes, as mel_read does
          ui32 val = 0xFFFFFFFF;       // feed in 0xFF if exhausted
          if (m.size > 4) {
            memcpy(&val, m.data, 4);
            m.data += 4;
            m.size -= 4;
          }
          else if (m.size > 0)
          {
            int i = 0;
            while (m.size > 1) {
              ui32 v = *m.data++;
              ui32 msk = ~(0xFFu << i);
              val = (val & msk) | (v << i);
              --m.size;
              i += 8;
            }
            ui32 v = *m.data++;          // the last byte
            v |= 0xF;                    // MEL and VLC segments can overlap
            ui32 msk = ~(0xFFu << i);
            val = (val & msk) | (v << i);
            --m.size;
          }
          int nb = 32 - m.unstuff;
          ui32 t = val & 0xFF;
          bool u = ((val & 0xFF) == 0xFF);
          nb -= u;
          t = t << (8 - u);
          t |= (val >> 8) & 0xFF;
          u = (((val >> 8) & 0xFF) == 0xFF);
          nb -= u;
          t = t << (8 - u);
          t |= (val >> 16) & 0xFF;
          u = (((val >> 16) & 0xFF) == 0xFF);
          nb -= u;
          t = t << (8 - u);
          t |= (val >> 24) & 0xFF;
          m.unstuff = (((val >> 24) & 0xFF) == 0xFF);
          tmp |= ((ui64)t) << (64 - (ui32)nb - bits);
          bits += (ui32)nb;
        }

        // decode as many MEL symbols as the next 6 bits hold
        ui64 e = mel_tbl[kidx + (ui32)(tmp >> 58)];
        tmp <<= (ui32)e & 0x3F;
        bits -= (ui32)e & 0x3F;
        kidx = ((ui32)e >> 6) & 0x3C0;
        ui32 count = ((ui32)e >> 16) & 0x3F;
        ui64 pattern = e >> 32;

        ui32 sh = pos & 63;
        lo |= pattern << sh;
        hi |= (pattern >> 1) >> (63 - sh);
        pos += count;
        events[word] = lo;
        bool cross = (pos >> 6) != word;
        lo = cross ? hi : lo;
        hi = cross ? 0 : hi;
        word += cross;
      }
      events[word] = lo;
      m.tmp = tmp; m.lo = lo; m.hi = hi;
      m.bits = bits; m.kidx = kidx; m.pos = pos; m.word = word;
      return pos;
    }

    //************************************************************************/
    /** @brief De-stuffs a forward-growing bitstream into a flat buffer
     *
     *  This replicates, in one pass, the bit production of the frwd_struct
     *  bitstream reader used by the other block decoders: a byte following
     *  a 0xFF byte contributes only 7 bits (its MSB -- guaranteed 0 by the
     *  encoder -- is OR'ed with the following bit), and bits beyond the
     *  end of the data
     *  read as X (1s for MagSgn, 0s for SPP).  With the stream flattened,
     *  bits for any quad can be fetched at an absolute bit position (see
     *  dload), removing the serial fetch/advance state from the decode
     *  loops.
     *
     *  Writes at most cap + 1 destuffed bytes followed by 64 bytes of
     *  padding; dst must have room for cap + 65 bytes.  cap must be
     *  no smaller than the maximum number of bits the decoder can consume
     *  divided by 8, so clipping the data at cap loses no decodable bits.
     *
     *  @tparam      X is the value fed in when the bitstream is exhausted
     *  @param [in]  src is a pointer to the start of the bitstream data
     *  @param [in]  size is the number of bytes in the bitstream data
     *  @param [in]  dst is the output buffer, of at least cap + 65 bytes
     *  @param [in]  cap is the maximum number of destuffed bytes to write
     *  @return ui32 clamp offset for dload; bytes at or beyond this
     *               offset hold no stream bits (they read as X)
     */
    template<int X>
    static inline
    ui32 destuff_frwd(const ui8* src, int size, ui8* dst, ui32 cap)
    {
      if (size < 0)
        size = 0;
      ui8* o = dst;
      ui8* o_end = dst + cap;
      const ui8* s = src;
      const ui8* s_end = src + size;
      ui64 acc = 0;       // partial output byte, low nb bits are valid
      ui32 nb = 0;        // number of valid bits in acc; always < 8
      bool prev_ff = false;

      // fast path; 16 source bytes at a time when they contain no 0xFF
      while (s + 16 <= s_end && o + 24 <= o_end)
      {
        __m128i v = _mm_loadu_si128((const __m128i*)s);
        int ff = _mm_movemask_epi8(_mm_cmpeq_epi8(v, _mm_set1_epi8(-1)));
        if (ff != 0 || prev_ff)
        { // process these 16 bytes one at a time
          for (int i = 0; i < 16; ++i) {
            ui8 b = *s++;
            acc |= (ui64)b << nb;
            nb += prev_ff ? 7u : 8u;
            prev_ff = (b == 0xFFu);
            if (nb >= 8) { *o++ = (ui8)acc; acc >>= 8; nb -= 8; }
          }
          continue;
        }
        ui64 v0, v1;
        memcpy(&v0, s, 8);
        memcpy(&v1, s + 8, 8);
        ui64 w0 = acc | (v0 << nb);
        ui64 w1 = (v1 << nb) | (nb ? (v0 >> (64 - nb)) : 0);
        memcpy(o, &w0, 8);
        memcpy(o + 8, &w1, 8);
        acc = nb ? (v1 >> (64 - nb)) : 0;
        o += 16;
        s += 16;
      }
      // tail; one byte at a time
      while (s < s_end && o < o_end)
      {
        ui8 b = *s++;
        acc |= (ui64)b << nb;
        nb += prev_ff ? 7u : 8u;
        prev_ff = (b == 0xFFu);
        if (nb >= 8) { *o++ = (ui8)acc; acc >>= 8; nb -= 8; }
      }
      // fill the bits above nb with X, and pad with X bytes
      ui32 fill = (X == 0xFF) ? (0xFFu << nb) : 0;
      *o = (ui8)((ui32)acc | fill);
      __m256i pad = _mm256_set1_epi8((char)X);
      _mm256_storeu_si256((__m256i*)(o + 1), pad);
      _mm256_storeu_si256((__m256i*)(o + 33), pad);
      return (ui32)(o - dst) + 1;
    }

    //************************************************************************/
    /** @brief Loads the 16 bytes of a destuffed MagSgn buffer that start
     *  with the byte holding bit position pos
     *
     *  The bits of interest start pos & 7 bits into the result; the
     *  caller adds that to the bit offsets it extracts samples at, rather
     *  than shifting the 128 bits.  Unlike a stateful bitstream reader,
     *  this carries no serial state; loads at independent positions can
     *  execute out of order.  The byte offset is clamped to limit so that
     *  positions past the end of the stream read as 1s without leaving the
     *  buffer.
     *
     *  @param [in]  dbuf is the destuffed MagSgn buffer
     *  @param [in]  limit is the clamp offset returned by destuff_frwd
     *  @param [in]  pos is the absolute bit position to fetch from
     */
    OJPH_FORCE_INLINE
    __m128i dload(const ui8* dbuf, ui32 limit, ui32 pos)
    {
      ui32 off = pos >> 3;
      off = off < limit ? off : limit;
      return _mm_loadu_si128((const __m128i*)(dbuf + off));
    }

    //************************************************************************/
    /** @brief Fetches at least 57 bits from a destuffed bitstream
     *
     *  Scalar counterpart of dload; returns the bits starting at bit
     *  position pos of a buffer produced by destuff_frwd, in the lower
     *  bits of the result.  Bits above 64 - (pos & 7) are garbage.
     *
     *  @param [in]  dbuf is the destuffed bitstream buffer
     *  @param [in]  limit is the clamp offset returned by destuff_frwd
     *  @param [in]  pos is the absolute bit position to fetch from
     */
    OJPH_FORCE_INLINE
    ui64 dfetch64(const ui8* dbuf, ui32 limit, ui32 pos)
    {
      ui32 off = pos >> 3;
      off = off < limit ? off : limit;
      ui64 v;
      memcpy(&v, dbuf + off, 8);
      return v >> (pos & 7);
    }

    //************************************************************************/
    /** @brief Branchless refill of a register-resident bit window
     *
     *  Loads 8 bytes from a destuffed buffer and inserts whole bytes
     *  above the bits remaining in the window, leaving 56 to 63 valid
     *  bits.  Because the inserted bits land above the remaining ones,
     *  consumers of the low bits need not wait for the load, keeping it
     *  off the critical dependency chain.  The read offset is clamped to
     *  limit so that, when consumption overruns the stream (truncated
     *  codeblocks), reads come from the zero padding -- the bytes there
     *  are exactly the fill the stream would produce -- instead of from
     *  uninitialized buffer memory.
     *
     *  @param [in,out]  val is the bit window; its low bits are valid
     *  @param [in,out]  bits is the number of valid bits in val
     *  @param [in,out]  off is the read offset in the destuffed buffer
     *  @param [in]      dbuf is the destuffed bitstream buffer
     *  @param [in]      limit is the clamp offset returned by destuff_vlc
     */
    OJPH_FORCE_INLINE
    void drefill(ui64& val, ui32& bits, ui32& off,
                 const ui8* dbuf, ui32 limit)
    {
      ui64 v;
      ui32 o = off < limit ? off : limit;
      memcpy(&v, dbuf + o, 8);
      val |= v << bits;
      off += (63 - bits) >> 3;
      bits |= 56;
    }

    //************************************************************************/
    /** @brief Consumes bits from a window refilled by drefill
     *
     *  @param [in,out]  val is the bit window
     *  @param [in,out]  bits is the number of valid bits in val
     *  @param [in]      num_bits is the number of bits to consume
     */
    OJPH_FORCE_INLINE
    void dconsume(ui64& val, ui32& bits, ui32 num_bits)
    {
      val >>= num_bits;
      bits -= num_bits;
    }

    //************************************************************************/
    /** @brief De-stuffs a backward-growing bitstream into a flat buffer
     *
     *  This replicates the bit production of the rev_struct bitstream
     *  reader used by the other block decoders, for both its VLC and MRP
     *  variants: reading backward from p, a byte contributes only 7 bits
     *  (its MSB -- guaranteed 0 by the encoder -- is OR'ed with the
     *  following bit) when the byte after it in memory is greater than
     *  0x8F and its own low 7 bits are all 1s.  Bits beyond the end of
     *  the data read as 0s, matching both readers.  The first byte is
     *  processed with the caller-provided unstuff state; after that the
     *  state always equals (p[1] > 0x8F), so the fast path can detect
     *  stuffing with a pairwise byte comparison within the segment.
     *
     *  Writes at most cap + 1 destuffed bytes followed by 64 bytes of
     *  zero padding; dst must have room for cap + 65 bytes.  cap must be
     *  no smaller than the maximum number of bits the decoder can consume
     *  divided by 8, so clipping the data at cap loses no decodable bits.
     *
     *  @param [in]  p is a pointer to the last byte of the segment, where
     *               backward reading starts
     *  @param [in]  size is the number of bytes in the segment
     *  @param [in]  unstuff is the initial unstuffing state
     *  @param [in]  acc holds bits produced by initialization, low nb bits
     *  @param [in]  nb is the number of valid bits in acc; less than 8
     *  @param [in]  dst is the output buffer, of at least cap + 65 bytes
     *  @param [in]  cap is the maximum number of destuffed bytes to write
     *  @return ui32 clamp offset for dload/dfetch64; bytes at or beyond
     *               this offset hold no stream bits (they read as 0s)
     */
    static inline
    ui32 destuff_rev(const ui8* p, int size, bool unstuff,
                     ui64 acc, ui32 nb, ui8* dst, ui32 cap)
    {
      ui8* o = dst;
      ui8* o_end = dst + cap;

      // process the first byte with the caller-provided unstuff state;
      // afterwards the state is implied by the byte at p[1], which the
      // fast path checks vectorially (and which stays inside the segment)
      if (size > 0 && o < o_end)
      {
        ui32 d = *p--;
        --size;
        acc |= (ui64)d << nb;
        nb += 8 - ((unstuff && ((d & 0x7F) == 0x7F)) ? 1u : 0u);
        unstuff = d > 0x8F;
        if (nb >= 8) { *o++ = (ui8)acc; acc >>= 8; nb -= 8; }
      }

      // fast path; 16 source bytes at a time when none needs unstuffing
      while (size >= 16 && o + 24 <= o_end)
      {
        __m128i v = _mm_loadu_si128((const __m128i*)(p - 15));
        __m128i nx = _mm_loadu_si128((const __m128i*)(p - 14));
        __m128i is7f = _mm_cmpeq_epi8(
            _mm_and_si128(v, _mm_set1_epi8(0x7F)), _mm_set1_epi8(0x7F));
        // le8f is 0xFF where the byte after (in memory) is <= 0x8F
        __m128i le8f = _mm_cmpeq_epi8(
            _mm_subs_epu8(nx, _mm_set1_epi8((char)0x8F)),
            _mm_setzero_si128());
        __m128i stuff = _mm_andnot_si128(le8f, is7f);
        if (!_mm_testz_si128(stuff, stuff))
        { // process these 16 bytes one at a time
          for (int i = 0; i < 16; ++i) {
            ui32 d = *p--;
            acc |= (ui64)d << nb;
            nb += 8 - ((unstuff && ((d & 0x7F) == 0x7F)) ? 1u : 0u);
            unstuff = d > 0x8F;
            if (nb >= 8) { *o++ = (ui8)acc; acc >>= 8; nb -= 8; }
          }
          size -= 16;
          continue;
        }
        __m128i r = _mm_shuffle_epi8(v,
            _mm_set_epi8(0, 1, 2, 3, 4, 5, 6, 7,
                         8, 9, 10, 11, 12, 13, 14, 15)); // reverse bytes
#ifdef OJPH_ARCH_X86_64
        ui64 v0 = (ui64)_mm_cvtsi128_si64(r);
        ui64 v1 = (ui64)_mm_extract_epi64(r, 1);
#else // 32-bit x86 lacks the 64-bit extract intrinsics
        ui64 v0 = (ui32)_mm_cvtsi128_si32(r)
                | ((ui64)(ui32)_mm_extract_epi32(r, 1) << 32);
        ui64 v1 = (ui32)_mm_extract_epi32(r, 2)
                | ((ui64)(ui32)_mm_extract_epi32(r, 3) << 32);
#endif
        ui64 w0 = acc | (v0 << nb);
        ui64 w1 = (v1 << nb) | (nb ? (v0 >> (64 - nb)) : 0);
        memcpy(o, &w0, 8);
        memcpy(o + 8, &w1, 8);
        acc = nb ? (v1 >> (64 - nb)) : 0;
        o += 16;
        p -= 16;
        size -= 16;
        unstuff = p[1] > 0x8F;
      }
      // tail; one byte at a time
      while (size > 0 && o < o_end)
      {
        ui32 d = *p--;
        --size;
        acc |= (ui64)d << nb;
        nb += 8 - ((unstuff && ((d & 0x7F) == 0x7F)) ? 1u : 0u);
        unstuff = d > 0x8F;
        if (nb >= 8) { *o++ = (ui8)acc; acc >>= 8; nb -= 8; }
      }
      // the bits above nb are already 0 = fill; pad with zero bytes
      *o = (ui8)acc;
      __m256i z = _mm256_setzero_si256();
      _mm256_storeu_si256((__m256i*)(o + 1), z);
      _mm256_storeu_si256((__m256i*)(o + 33), z);
      return (ui32)(o - dst) + 1;
    }

    //************************************************************************/
    /** @brief De-stuffs the VLC segment into a flat buffer
     *
     *  Performs the same initialization rev_init does -- the first byte
     *  contributes only its upper 4 bits (3 bits if its lower 3 bits are
     *  all 1s) -- then de-stuffs the remaining scup - 2 bytes backward;
     *  see destuff_rev.
     *
     *  @param [in]  data is a pointer to byte at the start of the cleanup
     *               pass
     *  @param [in]  lcup is the length of MagSgn+MEL+VLC segments
     *  @param [in]  scup is the length of MEL+VLC segments
     *  @param [in]  dst is the output buffer, of at least cap + 65 bytes
     *  @param [in]  cap is the maximum number of destuffed bytes to write
     *  @return ui32 clamp offset for dfetch64
     */
    static inline
    ui32 destuff_vlc(const ui8* data, int lcup, int scup,
                     ui8* dst, ui32 cap)
    {
      const ui8* p = data + lcup - 2;
      ui32 d = *p; // first byte, only the upper 4 bits are used
      ui64 acc = d >> 4;
      ui32 nb = 4 - ((acc & 7) == 7); // check standard
      bool unstuff = (d | 0xF) > 0x8F;
      return destuff_rev(p - 1, scup - 2, unstuff, acc, nb, dst, cap);
    }

    //************************************************************************/
    /** @brief De-stuffs the MRP segment into a flat buffer
     *
     *  Performs the same initialization rev_init_mrp does -- reading
     *  starts at the last byte of the SPP+MRP segments with the unstuff
     *  state set -- then de-stuffs backward; see destuff_rev.
     *
     *  @param [in]  data is a pointer to byte at the start of the cleanup
     *               pass
     *  @param [in]  lcup is the length of MagSgn+MEL+VLC segments
     *  @param [in]  len2 is the length of SPP+MRP segments
     *  @param [in]  dst is the output buffer, of at least cap + 65 bytes
     *  @param [in]  cap is the maximum number of destuffed bytes to write
     *  @return ui32 clamp offset for dfetch64
     */
    static inline
    ui32 destuff_mrp(const ui8* data, int lcup, int len2,
                     ui8* dst, ui32 cap)
    {
      return destuff_rev(data + lcup + len2 - 1, len2, true, 0, 0,
                         dst, cap);
    }

    //************************************************************************/
    /** @brief decodes twos consecutive quads (one octet), using 32 bit data
     *
     *  @param inf_u_q  decoded VLC code, with interleaved u values
     *  @param U_q      U values
     *  @param magsgn   structure for forward data buffer
     *  @param p        bitplane at which we are decoding
     *  @param vn       used for handling E values (stores v_n values)
     *  @return __m256i decoded two quads
     */
    OJPH_FORCE_INLINE
    __m256i decode_two_quad32_avx2(__m256i inf_u_q, __m256i U_q,
                                   const ui8* dbuf, ui32 limit, ui32& pos,
                                   ui32 p, __m128i& vn, bool decode_all) {
        __m256i row = _mm256_setzero_si256();

        // we keeps e_k, e_1, and rho in w2
        __m256i flags = _mm256_and_si256(inf_u_q, _mm256_set_epi32(0x8880, 0x4440, 0x2220, 0x1110, 0x8880, 0x4440, 0x2220, 0x1110));
        __m256i insig = _mm256_cmpeq_epi32(flags, _mm256_setzero_si256());

        if (decode_all ||
            (uint32_t)_mm256_movemask_epi8(insig) != (uint32_t)0xFFFFFFFF) //are all insignificant?
        {
            flags = _mm256_mullo_epi16(flags, _mm256_set_epi16(1, 1, 2, 2, 4, 4, 8, 8, 1, 1, 2, 2, 4, 4, 8, 8));

            // U_q holds U_q for this quad
            // flags has e_k, e_1, and rho such that e_k is sitting in the
            // 0x8000, e_1 in 0x800, and rho in 0x80

            // next e_k and m_n
            __m256i m_n;
            __m256i w0 = _mm256_srli_epi32(flags, 15); // e_k
            m_n = _mm256_sub_epi32(U_q, w0);
            m_n = _mm256_andnot_si256(insig, m_n);

            // find cumulative sums
            // to find at which bit in ms_vec the sample starts
            __m256i inc_sum = m_n; // inclusive scan
            inc_sum = _mm256_add_epi32(inc_sum, _mm256_bslli_epi128(inc_sum, 4));
            inc_sum = _mm256_add_epi32(inc_sum, _mm256_bslli_epi128(inc_sum, 8));
            ui32 total_mn1 = (ui32)_mm256_extract_epi16(inc_sum, 6);
            ui32 total_mn2 = (ui32)_mm256_extract_epi16(inc_sum, 14);

            ui32 pos1 = pos + total_mn1;
            __m128i ms_vec0 = dload(dbuf, limit, pos);
            __m128i ms_vec1 = dload(dbuf, limit, pos1);
            __m256i k = _mm256_inserti128_si256(
              _mm256_castsi128_si256(_mm_set1_epi32((int)(pos & 7))),
              _mm_set1_epi32((int)(pos1 & 7)), 0x1);
            pos += total_mn1 + total_mn2;

            __m256i ms_vec = _mm256_inserti128_si256(_mm256_castsi128_si256(ms_vec0), ms_vec1, 0x1);

            // exclusive scan, from the first bit of the loaded bytes
            __m256i ex_sum = _mm256_add_epi32(_mm256_bslli_epi128(inc_sum, 4), k);

            // find the starting byte and starting bit
            __m256i byte_idx = _mm256_srli_epi32(ex_sum, 3);
            __m256i bit_idx = _mm256_and_si256(ex_sum, _mm256_set1_epi32(7));
            byte_idx = _mm256_shuffle_epi8(byte_idx,
                _mm256_set_epi32(0x0C0C0C0C, 0x08080808, 0x04040404, 0x00000000, 0x0C0C0C0C, 0x08080808, 0x04040404, 0x00000000));
            byte_idx = _mm256_add_epi32(byte_idx, _mm256_set1_epi32(0x03020100));
            __m256i d0 = _mm256_shuffle_epi8(ms_vec, byte_idx);
#if defined(__AVX512VBMI2__) && defined(__AVX512VL__)
            // a sample of at most 30 bits starting at bit_idx < 8 lies within
            // the 64 bits of bytes byte_idx to byte_idx + 7
            byte_idx = _mm256_add_epi32(byte_idx, _mm256_set1_epi32(0x04040404));
            __m256i d1 = _mm256_shuffle_epi8(ms_vec, byte_idx);
            d0 = _mm256_shrdv_epi32(d0, d1, bit_idx);
#else
            byte_idx = _mm256_add_epi32(byte_idx, _mm256_set1_epi32(0x01010101));
            __m256i d1 = _mm256_shuffle_epi8(ms_vec, byte_idx);

            // shift samples values to correct location
            bit_idx = _mm256_or_si256(bit_idx, _mm256_slli_epi32(bit_idx, 16));

            __m128i a = _mm_set_epi8(1, 3, 7, 15, 31, 63, 127, -1, 1, 3, 7, 15, 31, 63, 127, -1);
            __m256i aa = _mm256_inserti128_si256(_mm256_castsi128_si256(a), a, 0x1);

            __m256i bit_shift = _mm256_shuffle_epi8(aa, bit_idx);
            bit_shift = _mm256_add_epi16(bit_shift, _mm256_set1_epi16(0x0101));
            d0 = _mm256_mullo_epi16(d0, bit_shift);
            d0 = _mm256_srli_epi16(d0, 8); // we should have 8 bits in the LSB
            d1 = _mm256_mullo_epi16(d1, bit_shift);
            d1 = _mm256_and_si256(d1, _mm256_set1_epi32((si32)0xFF00FF00)); // 8 in MSB
            d0 = _mm256_or_si256(d0, d1);
#endif

            // find location of e_k and mask
            __m256i shift;
            __m256i ones = _mm256_set1_epi32(1);
            __m256i twos = _mm256_set1_epi32(2);
            __m256i U_q_m1 = _mm256_sub_epi32(U_q, ones);
            U_q_m1 = _mm256_and_si256(U_q_m1, _mm256_set_epi32(0, 0, 0, 0x1F, 0, 0, 0, 0x1F));
            U_q_m1 = _mm256_shuffle_epi32(U_q_m1, 0);
            w0 = _mm256_sub_epi32(twos, w0);
            shift = _mm256_sllv_epi32(w0, U_q_m1); // U_q_m1 must be no more than 31
            ms_vec = _mm256_and_si256(d0, _mm256_sub_epi32(shift, ones));

            // next e_1
            w0 = _mm256_and_si256(flags, _mm256_set1_epi32(0x800));
            w0 = _mm256_cmpeq_epi32(w0, _mm256_setzero_si256());
            w0 = _mm256_andnot_si256(w0, shift);  // e_1 in correct position
            ms_vec = _mm256_or_si256(ms_vec, w0); // e_1
            w0 = _mm256_slli_epi32(ms_vec, 31);   // sign
            ms_vec = _mm256_or_si256(ms_vec, ones); // bin center
            __m256i tvn = ms_vec;
            ms_vec = _mm256_add_epi32(ms_vec, twos);// + 2
            ms_vec = _mm256_slli_epi32(ms_vec, (si32)p - 1);
            ms_vec = _mm256_or_si256(ms_vec, w0); // sign
            row = _mm256_andnot_si256(insig, ms_vec); // significant only

            ms_vec = _mm256_andnot_si256(insig, tvn); // significant only

            tvn = _mm256_shuffle_epi8(ms_vec, _mm256_set_epi32(-1, 0x0F0E0D0C, 0x07060504, -1, -1, -1, 0x0F0E0D0C, 0x07060504));

            vn = _mm_or_si128(vn, _mm256_castsi256_si128(tvn));
            vn = _mm_or_si128(vn, _mm256_extracti128_si256(tvn, 0x1));
        }
        return row;
    }


   //************************************************************************/
    /** @brief decodes twos consecutive quads (one octet), using 16 bit data
     *
     *  @param inf_u_q  decoded VLC code, with interleaved u values
     *  @param U_q      U values
     *  @param magsgn   structure for forward data buffer
     *  @param p        bitplane at which we are decoding
     *  @param vn       used for handling E values (stores v_n values)
     *  @return __m128i decoded quad
     */

    OJPH_FORCE_INLINE
    __m256i decode_four_quad16(const __m128i inf_u_q, __m128i U_q,
                               const ui8* dbuf, ui32 limit, ui32& pos,
                               ui32 p, __m128i& vn, bool decode_all) {

        __m256i w0;     // workers
        __m256i insig;  // lanes hold FF's if samples are insignificant
        __m256i flags;  // lanes hold e_k, e_1, and rho

        __m256i row = _mm256_setzero_si256();
        __m128i ddd = _mm_shuffle_epi8(inf_u_q,
            _mm_set_epi16(0x0d0c, 0x0d0c, 0x0908, 0x908, 0x0504, 0x0504, 0x0100, 0x0100));
        w0 = _mm256_permutevar8x32_epi32(_mm256_castsi128_si256(ddd),
            _mm256_setr_epi32(0, 0, 1, 1, 2, 2, 3, 3));
        // we keeps e_k, e_1, and rho in w2
        flags = _mm256_and_si256(w0,
            _mm256_set_epi16((si16)0x8880, 0x4440, 0x2220, 0x1110,
                             (si16)0x8880, 0x4440, 0x2220, 0x1110,
                             (si16)0x8880, 0x4440, 0x2220, 0x1110,
                             (si16)0x8880, 0x4440, 0x2220, 0x1110));
        insig = _mm256_cmpeq_epi16(flags, _mm256_setzero_si256());
        if (decode_all ||
            (uint32_t)_mm256_movemask_epi8(insig) != (uint32_t)0xFFFFFFFF) //are all insignificant?
        {
            ddd = _mm_or_si128(_mm_bslli_si128(U_q, 2), U_q);
            __m256i U_q_avx = _mm256_permutevar8x32_epi32(_mm256_castsi128_si256(ddd),
                _mm256_setr_epi32(0, 0, 1, 1, 2, 2, 3, 3));
            flags = _mm256_mullo_epi16(flags, _mm256_set_epi16(1, 2, 4, 8, 1, 2, 4, 8, 1, 2, 4, 8, 1, 2, 4, 8));

            // U_q holds U_q for this quad
            // flags has e_k, e_1, and rho such that e_k is sitting in the
            // 0x8000, e_1 in 0x800, and rho in 0x80

            // next e_k and m_n
            __m256i m_n;
            w0 = _mm256_srli_epi16(flags, 15); // e_k
            m_n = _mm256_sub_epi16(U_q_avx, w0);
            m_n = _mm256_andnot_si256(insig, m_n);

            // find cumulative sums
            // to find at which bit in ms_vec the sample starts
            __m256i inc_sum = m_n; // inclusive scan
            inc_sum = _mm256_add_epi16(inc_sum, _mm256_bslli_epi128(inc_sum, 2));
            inc_sum = _mm256_add_epi16(inc_sum, _mm256_bslli_epi128(inc_sum, 4));
            inc_sum = _mm256_add_epi16(inc_sum, _mm256_bslli_epi128(inc_sum, 8));
            ui32 total_mn1 = (ui32)_mm256_extract_epi16(inc_sum, 7);
            ui32 total_mn2 = (ui32)_mm256_extract_epi16(inc_sum, 15);
            ui32 pos1 = pos + total_mn1;
            __m128i ms_vec0 = dload(dbuf, limit, pos);
            __m128i ms_vec1 = dload(dbuf, limit, pos1);
            __m256i k = _mm256_inserti128_si256(
              _mm256_castsi128_si256(_mm_set1_epi16((si16)(pos & 7))),
              _mm_set1_epi16((si16)(pos1 & 7)), 0x1);
            pos += total_mn1 + total_mn2;

            // exclusive scan, from the first bit of the loaded bytes
            __m256i ex_sum = _mm256_add_epi16(_mm256_bslli_epi128(inc_sum, 2), k);

            __m256i ms_vec = _mm256_inserti128_si256(_mm256_castsi128_si256(ms_vec0), ms_vec1, 0x1);

            // find the starting byte and starting bit
            __m256i byte_idx = _mm256_srli_epi16(ex_sum, 3);
            __m256i bit_idx = _mm256_and_si256(ex_sum, _mm256_set1_epi16(7));
            byte_idx = _mm256_shuffle_epi8(byte_idx,
                _mm256_set_epi16(0x0E0E, 0x0C0C, 0x0A0A, 0x0808,
                    0x0606, 0x0404, 0x0202, 0x0000, 0x0E0E, 0x0C0C, 0x0A0A, 0x0808,
                    0x0606, 0x0404, 0x0202, 0x0000));
            byte_idx = _mm256_add_epi16(byte_idx, _mm256_set1_epi16(0x0100));
            __m256i d0 = _mm256_shuffle_epi8(ms_vec, byte_idx);
#if defined(__AVX512VBMI2__) && defined(__AVX512VL__)
            // a sample of at most 15 bits starting at bit_idx < 8 lies within
            // the 32 bits of bytes byte_idx to byte_idx + 3
            byte_idx = _mm256_add_epi16(byte_idx, _mm256_set1_epi16(0x0202));
            __m256i d1 = _mm256_shuffle_epi8(ms_vec, byte_idx);
            d0 = _mm256_shrdv_epi16(d0, d1, bit_idx);
#else
            byte_idx = _mm256_add_epi16(byte_idx, _mm256_set1_epi16(0x0101));
            __m256i d1 = _mm256_shuffle_epi8(ms_vec, byte_idx);

            // shift samples values to correct location
            __m256i bit_shift = _mm256_shuffle_epi8(
                _mm256_set_epi8(1, 3, 7, 15, 31, 63, 127, -1,
                    1, 3, 7, 15, 31, 63, 127, -1, 1, 3, 7, 15, 31, 63, 127, -1,
                    1, 3, 7, 15, 31, 63, 127, -1), bit_idx);
            bit_shift = _mm256_add_epi16(bit_shift, _mm256_set1_epi16(0x0101));
            d0 = _mm256_mullo_epi16(d0, bit_shift);
            d0 = _mm256_srli_epi16(d0, 8); // we should have 8 bits in the LSB
            d1 = _mm256_mullo_epi16(d1, bit_shift);
            d1 = _mm256_and_si256(d1, _mm256_set1_epi16((si16)0xFF00)); // 8 in MSB
            d0 = _mm256_or_si256(d0, d1);
#endif

            // find location of e_k and mask
            __m256i shift;
            __m256i ones = _mm256_set1_epi16(1);
            __m256i twos = _mm256_set1_epi16(2);
            // shift = (2 - e_k) << (U_q - 1); AVX2 has no _mm256_sllv_epi16,
            // so the variable shift is emulated with a pshufb power-of-two
            // lookup and a 16-bit multiply.  U_q - 1 <= 14 in this path;
            // for U_q == 0 the lookup indices have their MSB set, so pshufb
            // returns 0, the same shift value the former uniform 16-bit
            // shift emulation produced (it shifted by 31)
            __m256i kq = _mm256_sub_epi16(U_q_avx, ones);
#if defined(__AVX512BW__) && defined(__AVX512VL__)
            // for U_q == 0, kq is 0xFFFF and the shift gives 0, as below
            w0 = _mm256_sub_epi16(twos, w0);
            shift = _mm256_sllv_epi16(w0, kq);
#else
            __m256i idx = _mm256_or_si256(kq,
                _mm256_slli_epi16(_mm256_sub_epi16(kq,
                                            _mm256_set1_epi16(8)), 8));
            const __m256i pow2_tbl = _mm256_setr_epi8(
                1, 2, 4, 8, 16, 32, 64, (char)128, 0, 0, 0, 0, 0, 0, 0, 0,
                1, 2, 4, 8, 16, 32, 64, (char)128, 0, 0, 0, 0, 0, 0, 0, 0);
            __m256i pow2 = _mm256_shuffle_epi8(pow2_tbl, idx);
            w0 = _mm256_sub_epi16(twos, w0);
            shift = _mm256_mullo_epi16(w0, pow2);
#endif
            ms_vec = _mm256_and_si256(d0, _mm256_sub_epi16(shift, ones));

            // next e_1
            w0 = _mm256_and_si256(flags, _mm256_set1_epi16(0x800));
            w0 = _mm256_cmpeq_epi16(w0, _mm256_setzero_si256());
            w0 = _mm256_andnot_si256(w0, shift);  // e_1 in correct position
            ms_vec = _mm256_or_si256(ms_vec, w0); // e_1
            w0 = _mm256_slli_epi16(ms_vec, 15);   // sign
            ms_vec = _mm256_or_si256(ms_vec, ones); // bin center
            __m256i tvn = ms_vec;
            ms_vec = _mm256_add_epi16(ms_vec, twos);// + 2
            ms_vec = _mm256_slli_epi16(ms_vec, (si32)p - 1);
            ms_vec = _mm256_or_si256(ms_vec, w0); // sign
            row = _mm256_andnot_si256(insig, ms_vec); // significant only

            ms_vec = _mm256_andnot_si256(insig, tvn); // significant only

            __m256i ms_vec_shuffle1 = _mm256_shuffle_epi8(ms_vec,
                _mm256_set_epi16(-1, -1, -1, -1, 0x0706, 0x0302, -1, -1,
                                 -1, -1, -1, -1, -1, -1, 0x0706, 0x0302));
            __m256i ms_vec_shuffle2 = _mm256_shuffle_epi8(ms_vec,
                _mm256_set_epi16(-1, -1, -1, 0x0F0E, 0x0B0A, -1, -1, -1,
                                 -1, -1, -1, -1, -1, 0x0F0E, 0x0B0A, -1));
            ms_vec = _mm256_or_si256(ms_vec_shuffle1, ms_vec_shuffle2);

            vn = _mm_or_si128(vn, _mm256_castsi256_si128(ms_vec));
            vn = _mm_or_si128(vn, _mm256_extracti128_si256(ms_vec, 0x1));
        }
        return row;
    }

    // https://stackoverflow.com/a/58827596
    inline __m256i avx2_lzcnt_epi32(__m256i v) {
#if defined(__AVX512CD__) && defined(__AVX512VL__)
        return _mm256_lzcnt_epi32(v);
#else
        // prevent value from being rounded up to the next power of two
        v = _mm256_andnot_si256(_mm256_srli_epi32(v, 8), v);  // keep 8 MSB

        v = _mm256_castps_si256(_mm256_cvtepi32_ps(v));    // convert an integer to float
        v = _mm256_srli_epi32(v, 23);                   // shift down the exponent
        v = _mm256_subs_epu16(_mm256_set1_epi32(158), v);  // undo bias
        v = _mm256_min_epi16(v, _mm256_set1_epi32(32));    // clamp at 32

        return v;
#endif
    }

    //************************************************************************/
    /** @brief Decodes one codeblock, processing the cleanup, siginificance
     *         propagation, and magnitude refinement pass
     *
     *  @param [in]   coded_data is a pointer to bitstream
     *  @param [in]   decoded_data is a pointer to decoded codeblock data buf.
     *  @param [in]   missing_msbs is the number of missing MSBs
     *  @param [in]   num_passes is the number of passes: 1 if CUP only,
     *                2 for CUP+SPP, and 3 for CUP+SPP+MRP
     *  @param [in]   lengths1 is the length of cleanup pass
     *  @param [in]   lengths2 is the length of refinement passes (either SPP
     *                only or SPP+MRP)
     *  @param [in]   width is the decoded codeblock width
     *  @param [in]   height is the decoded codeblock height
     *  @param [in]   stride is the decoded codeblock buffer stride
     *  @param [in]   stripe_causal is true for stripe causal mode
     */
    //************************************************************************/
    /** @brief Whether a codeblock's cleanup pass has under 1 bit per sample,
     *  which is when its quads are mostly insignificant; only such
     *  codeblocks take the paths that skip insignificant quads, which
     *  would cost codeblocks with many significant quads a little
     */
    OJPH_FORCE_INLINE
    bool cb_is_sparse(int lcup, ui32 width, ui32 height)
    {
      return (ui32)lcup * 8 < width * height;
    }

    //************************************************************************/
    /** @brief The state step 2 carries through a codeblock, for either of its
     *  two paths: the 16-bit path for codeblocks with mmsbp2 < 16, the 32-bit
     *  path for the others
     */
    struct step2_state
    {
      // the de-stuffed MagSgn segment; at most 4096 samples x 15 bits on the
      // 16-bit path, 4096 x 32 bits on the 32-bit path
      ui8 dbuf[4096 * 32 / 8 + 72];
      // the 16-bit path's v_n values of the row above, and U_q of this row
      ui16 v_n16[512 + 16];
      ui32 u_q16[512 + 16];
      // the 32-bit path's v_n values, followed by U_q
      ui32 v_n32[2 * (512 + 16)];
      ui16* scratch;
      ui32* decoded_data;
      ui32 width, height, stride, sstr, p, mmsbp2, limit, pos;
      bool decode_all;
      bool sparse; // see cb_is_sparse
      bool ok; // false once a sample needs more bits than the path holds
    };

    //************************************************************************/
    /** @brief The samples one step2_iteration decodes in each of two rows */
    template <bool use16>
    constexpr ui32 step2_columns() { return use16 ? 8 : 4; }

    //************************************************************************/
    template <bool use16>
    OJPH_FORCE_INLINE
    void step2_begin(step2_state& s, ui16* scratch, ui32* decoded_data,
                     ui8* coded_data, ui32 width, ui32 height, ui32 stride,
                     ui32 sstr, ui32 p, ui32 mmsbp2, int lcup, int scup)
    {
      s.scratch = scratch;
      s.decoded_data = decoded_data;
      s.width = width;
      s.height = height;
      s.stride = stride;
      s.sstr = sstr;
      s.mmsbp2 = mmsbp2;
      s.pos = 0;
      s.decode_all = false;
      s.sparse = cb_is_sparse(lcup, width, height);
      s.ok = true;
      if (use16)
      {
        // reduce bitplane by 16 because we now have 16 bits instead of 32
        s.p = p - 16;
#ifdef __MINGW64__
        memset(s.v_n16, 0, sizeof(s.v_n16));
        memset(s.u_q16, 0, sizeof(s.u_q16));
#else
        memset(s.v_n16 + (width >> 1) + 4, 0, 8 * sizeof(ui16));
#endif
        // maximum consumable MagSgn bits: 4096 samples x (mmsbp2 < 16) bits
        s.limit = destuff_frwd<0xFF>(coded_data, lcup - scup, s.dbuf,
                                     4096 * 15 / 8);
      }
      else
      {
        s.p = p;
#ifdef __MINGW64__
        memset(s.v_n32, 0, sizeof(s.v_n32));
#else
        memset(s.v_n32 + (width >> 1) + 2, 0, 14 * sizeof(ui32));
#endif
        // maximum consumable MagSgn bits: 4096 samples x (mmsbp2 <= 32) bits
        s.limit = destuff_frwd<0xFF>(coded_data, lcup - scup, s.dbuf,
                                     4096 * 32 / 8);
      }
    }

    //************************************************************************/
    /** @brief Step-2 for the initial quad row; a fixed_width of 0 takes the
     *  width from s
     */
    template <bool use16, ui32 fixed_width = 0>
    OJPH_FORCE_INLINE
    void step2_first_row(step2_state& s)
    {
      const ui32 width = fixed_width ? fixed_width : s.width;
      ui16 *sp = s.scratch;
      ui32 *dp = s.decoded_data;
      if (use16)
      {
        ui16 *vp = s.v_n16;
        vp[0] = 2; // for easy calculation of emax

        for (ui32 x = 0; x < width; x += 8, sp += 8, vp += 4, dp += 8) {
            ////process four quads
            __m128i inf_u_q = _mm_loadu_si128((__m128i*)sp);
            __m128i U_q = _mm_srli_epi32(inf_u_q, 16);
            __m128i w = _mm_cmpgt_epi32(U_q, _mm_set1_epi32((int)s.mmsbp2));
            if (!_mm_testz_si128(w, w)) {
                s.ok = false;
                return;
            }

            __m128i vn = _mm_set1_epi16(2);
            __m256i row = decode_four_quad16(inf_u_q, U_q, s.dbuf, s.limit,
                                             s.pos, s.p, vn, false);

            w = _mm_cvtsi32_si128(*(unsigned short const*)(vp));
            _mm_storeu_si128((__m128i*)vp, _mm_or_si128(w, vn));

            __m256i  w0 = _mm256_shuffle_epi8(row, _mm256_set_epi16(0x0D0C, -1, 0x0908, -1, 0x0504, -1, 0x0100, -1, 0x0D0C, -1, 0x0908, -1, 0x0504, -1, 0x0100, -1));
            __m256i  w1 = _mm256_shuffle_epi8(row, _mm256_set_epi16(0x0F0E, -1, 0x0B0A, -1, 0x0706, -1, 0x0302, -1, 0x0F0E, -1, 0x0B0A, -1, 0x0706, -1, 0x0302, -1));

            _mm256_storeu_si256((__m256i*)dp, w0);
            _mm256_storeu_si256((__m256i*)(dp + s.stride), w1);
        }
      }
      else
      {
        const __m256i avx_mmsbp2 = _mm256_set1_epi32((int)s.mmsbp2);
        ui32 *vp = s.v_n32;
        vp[0] = 2; // for easy calculation of emax

        for (ui32 x = 0; x < width; x += 4, sp += 4, vp += 2, dp += 4)
        {
          __m128i vn = _mm_set1_epi32(2);

          __m256i inf_u_q = _mm256_castsi128_si256(_mm_loadl_epi64((__m128i*)sp));
          inf_u_q = _mm256_permutevar8x32_epi32(inf_u_q, _mm256_setr_epi32(0, 0, 0, 0, 1, 1, 1, 1));

          __m256i U_q = _mm256_srli_epi32(inf_u_q, 16);
          __m256i w = _mm256_cmpgt_epi32(U_q, avx_mmsbp2);
          if (!_mm256_testz_si256(w, w)) {
              s.ok = false;
              return;
          }

          __m256i row = decode_two_quad32_avx2(inf_u_q, U_q, s.dbuf, s.limit,
                                               s.pos, s.p, vn, false);
          row = _mm256_permutevar8x32_epi32(row, _mm256_setr_epi32(0, 2, 4, 6, 1, 3, 5, 7));
          _mm_store_si128((__m128i*)dp, _mm256_castsi256_si128(row));
          _mm_store_si128((__m128i*)(dp + s.stride), _mm256_extracti128_si256(row, 0x1));

          __m128i w0 = _mm_cvtsi32_si128(*(int const*)vp);
          w0 = _mm_or_si128(w0, vn);
          _mm_storeu_si128((__m128i*)vp, w0);
        }
      }
    }

    //************************************************************************/
    /** @brief Step-2 work for a non-initial quad row that comes before its
     *  samples: the U_q of each quad, from the row's u values and the v_n
     *  of the row above
     */
    template <bool use16, ui32 fixed_width = 0>
    OJPH_FORCE_INLINE
    void step2_row_prep(step2_state& s, ui32 y)
    {
      const ui32 width = fixed_width ? fixed_width : s.width;
      const ui32 sstr = fixed_width ? ((fixed_width + 2u) + 7u) & ~7u : s.sstr;
      const __m256i avx_mmsbp2 = _mm256_set1_epi32((int)s.mmsbp2);
      const __m256i avx_31 = _mm256_set1_epi32(31);
      const __m256i avx_f0 = _mm256_set1_epi32(0xF0);
      const __m256i avx_1 = _mm256_set1_epi32(1);
      const __m256i avx_0 = _mm256_setzero_si256();
      ui16* sp = s.scratch + (y >> 1) * sstr;
      if (use16)
      {
        // perform 15 - count_leading_zeros(*vp) here
        ui16 *vp = s.v_n16;
        ui32 *vp_32 = s.u_q16;
        for (ui32 x = 0; x <= width; x += 16, vp += 8, sp += 16, vp_32 += 8) {
          __m128i v = _mm_loadu_si128((__m128i*)vp);
          __m128i v_p1 = _mm_loadu_si128((__m128i*)(vp + 1));
          v = _mm_or_si128(v, v_p1);

          __m256i v_avx = _mm256_cvtepu16_epi32(v);
          v_avx = avx2_lzcnt_epi32(v_avx);
          v_avx = _mm256_sub_epi32(avx_31, v_avx);

          __m256i inf_u_q = _mm256_loadu_si256((__m256i*)sp);
          __m256i gamma = _mm256_and_si256(inf_u_q, avx_f0);
          __m256i w0 = _mm256_sub_epi32(gamma, avx_1);
          gamma = _mm256_and_si256(gamma, w0);
          gamma = _mm256_cmpeq_epi32(gamma, avx_0);

          v_avx = _mm256_andnot_si256(gamma, v_avx);
          v_avx = _mm256_max_epi32(v_avx, avx_1);

          inf_u_q = _mm256_srli_epi32(inf_u_q, 16);
          v_avx = _mm256_add_epi32(inf_u_q, v_avx);

          w0 = _mm256_cmpgt_epi32(v_avx, avx_mmsbp2);
          if (!_mm256_testz_si256(w0, w0)) {
              s.ok = false;
              return;
          }

          _mm256_storeu_si256((__m256i*)vp_32, v_avx);
        }
        s.v_n16[0] = 2; // for easy calculation of emax
      }
      else
      {
        // perform 31 - count_leading_zeros(*vp) here
        const int v_n_size = 512 + 16;
        ui32 *vp = s.v_n32;
        for (ui32 x = 0; x <= width; x += 16, vp += 8, sp += 16) {
          __m256i v = _mm256_loadu_si256((__m256i*)vp);
          __m256i v_p1 = _mm256_loadu_si256((__m256i*)(vp + 1));
          v = _mm256_or_si256(v, v_p1);
          v = avx2_lzcnt_epi32(v);
          v = _mm256_sub_epi32(avx_31, v);

          __m256i inf_u_q = _mm256_loadu_si256((__m256i*)sp);
          __m256i gamma = _mm256_and_si256(inf_u_q, avx_f0);
          __m256i w0 = _mm256_sub_epi32(gamma, avx_1);
          gamma = _mm256_and_si256(gamma, w0);
          gamma = _mm256_cmpeq_epi32(gamma, avx_0);

          v = _mm256_andnot_si256(gamma, v);
          v = _mm256_max_epi32(v, avx_1);

          inf_u_q = _mm256_srli_epi32(inf_u_q, 16);
          v = _mm256_add_epi32(inf_u_q, v);

          w0 = _mm256_cmpgt_epi32(v, avx_mmsbp2);
          if (!_mm256_testz_si256(w0, w0)) {
              s.ok = false;
              return;
          }

          _mm256_storeu_si256((__m256i*)(vp + v_n_size), v);
        }
        s.v_n32[0] = 2; // for easy calculation of emax
      }
      s.decode_all = false;
    }

    //************************************************************************/
    /** @brief Step-2 for the quads of a non-initial quad row that start at
     *  column x: four quads on the 16-bit path, two on the 32-bit path
     */
    template <bool use16>
    OJPH_FORCE_INLINE
    void step2_iteration(step2_state& s, ui32 y, ui32 x)
    {
      ui16 *sp = s.scratch + (y >> 1) * s.sstr + x;
      ui32 *dp = s.decoded_data + y * s.stride + x;
      if (use16)
      {
        ui16 *vp = s.v_n16 + (x >> 1);
        ui32 *vp_32 = s.u_q16 + (x >> 1);
        // decoding quads with no significant samples gives zeros, and
        // decides nothing; so, when any of the next eight quads has
        // significant samples, decode both quad quartets without
        // checking, which is easier to predict than a check per quartet
        if ((x & 8) == 0) {
          __m256i q = _mm256_loadu_si256((__m256i*)sp);
          s.decode_all = !_mm256_testz_si256(q, _mm256_set1_epi32(0xFFF0));
        }

        ////process four quads
        __m128i inf_u_q = _mm_loadu_si128((__m128i*)sp);
        __m128i U_q = _mm_loadu_si128((__m128i*)vp_32);

        __m128i vn = _mm_set1_epi16(2);
        __m256i row = decode_four_quad16(inf_u_q, U_q, s.dbuf, s.limit, s.pos,
                                         s.p, vn, s.decode_all);

        __m128i w = _mm_cvtsi32_si128(*(unsigned short const*)(vp));
        _mm_storeu_si128((__m128i*)vp, _mm_or_si128(w, vn));

        __m256i  w0 = _mm256_shuffle_epi8(row, _mm256_set_epi16(0x0D0C, -1, 0x0908, -1, 0x0504, -1, 0x0100, -1, 0x0D0C, -1, 0x0908, -1, 0x0504, -1, 0x0100, -1));
        __m256i  w1 = _mm256_shuffle_epi8(row, _mm256_set_epi16(0x0F0E, -1, 0x0B0A, -1, 0x0706, -1, 0x0302, -1, 0x0F0E, -1, 0x0B0A, -1, 0x0706, -1, 0x0302, -1));

        _mm256_storeu_si256((__m256i*)dp, w0);
        _mm256_storeu_si256((__m256i*)(dp + s.stride), w1);
      }
      else
      {
        const int v_n_size = 512 + 16;
        ui32 *vp = s.v_n32 + (x >> 1);
        // decoding a pair of quads with no significant samples gives
        // zeros, and decides nothing; so, when any of the next four
        // quads has significant samples, decode both pairs without
        // checking, which is easier to predict than a check per pair
        if ((x & 4) == 0) {
          ui64 qa, qb;
          memcpy(&qa, sp, 8);
          memcpy(&qb, sp + 4, 8);
          s.decode_all = ((qa | qb) & 0x0000FFF00000FFF0ull) != 0;
        }

        //process two quads
        __m128i vn = _mm_set1_epi32(2);

        __m256i inf_u_q = _mm256_castsi128_si256(_mm_loadl_epi64((__m128i*)sp));
        inf_u_q = _mm256_permutevar8x32_epi32(inf_u_q, _mm256_setr_epi32(0, 0, 0, 0, 1, 1, 1, 1));

        __m256i U_q = _mm256_castsi128_si256(_mm_loadl_epi64((__m128i*)(vp + v_n_size)));
        U_q = _mm256_permutevar8x32_epi32(U_q, _mm256_setr_epi32(0, 0, 0, 0, 1, 1, 1, 1));

        __m256i row = decode_two_quad32_avx2(inf_u_q, U_q, s.dbuf, s.limit,
                                             s.pos, s.p, vn, s.decode_all);
        row = _mm256_permutevar8x32_epi32(row, _mm256_setr_epi32(0, 2, 4, 6, 1, 3, 5, 7));
        _mm_store_si128((__m128i*)dp, _mm256_castsi256_si128(row));
        _mm_store_si128((__m128i*)(dp + s.stride), _mm256_extracti128_si256(row, 0x1));

        __m128i w0 = _mm_cvtsi32_si128(*(int const*)vp);
        w0 = _mm_or_si128(w0, vn);
        _mm_storeu_si128((__m128i*)vp, w0);
      }
    }

    //************************************************************************/
    /** @brief Whether no quad of the quad row that starts at sp has a
     *  significant sample; sp holds a VLC entry and a u value per quad, and
     *  a quad's significance pattern rho is in bits 4-7 of its VLC entry
     */
    template <ui32 fixed_width = 0>
    OJPH_FORCE_INLINE
    bool step2_row_is_empty(const ui16* sp, ui32 cb_width)
    {
      const ui32 width = fixed_width ? fixed_width : cb_width;
      const __m256i rho = _mm256_set1_epi32(0x00F0);
      __m256i any = _mm256_setzero_si256();
      ui32 x = 0;
      for (; x + 16 <= width; x += 16)
        any = _mm256_or_si256(any, _mm256_and_si256(
          _mm256_loadu_si256((const __m256i*)(sp + x)), rho));
      if (!_mm256_testz_si256(any, any))
        return false;
      for (; x < width; x += 2)
        if (sp[x] & 0xF0)
          return false;
      return true;
    }

    //************************************************************************/
    /** @brief Step-2 for a non-initial quad row in which no quad has a
     *  significant sample: its two rows of samples are 0, and each v_n of
     *  the row is 2, as step2_row_prep and step2_iteration would leave them
     */
    template <bool use16, ui32 fixed_width = 0>
    OJPH_FORCE_INLINE
    void step2_empty_row(step2_state& s, ui32 y)
    {
      const ui32 width = fixed_width ? fixed_width : s.width;
      ui32 *dp = s.decoded_data + y * s.stride;
      const __m256i zero = _mm256_setzero_si256();
      for (ui32 x = 0; x < width; x += 8) {
        _mm256_storeu_si256((__m256i*)(dp + x), zero);
        _mm256_storeu_si256((__m256i*)(dp + s.stride + x), zero);
      }
      // the last step2_iteration of a row stores v_n up to (width >> 1) + 4
      // on the 16-bit path, and up to (width >> 1) + 2 on the 32-bit path
      if (use16) {
        const ui32 n = (width >> 1) + 4;
        ui32 i = 0;
        for (; i + 16 <= n; i += 16)
          _mm256_storeu_si256((__m256i*)(s.v_n16 + i),
                              _mm256_set1_epi16(2));
        for (; i < n; ++i)
          s.v_n16[i] = 2;
      }
      else {
        const ui32 n = (width >> 1) + 2;
        ui32 i = 0;
        for (; i + 8 <= n; i += 8)
          _mm256_storeu_si256((__m256i*)(s.v_n32 + i), _mm256_set1_epi32(2));
        for (; i < n; ++i)
          s.v_n32[i] = 2;
      }
      s.decode_all = false;
    }

    //************************************************************************/
    /** @brief Step-2 for a whole codeblock; a fixed_width of 0 takes the
     *  width from s
     */
    template <bool use16, ui32 fixed_width = 0>
    OJPH_FORCE_INLINE
    bool step2_decode(step2_state& s)
    {
      const ui32 width = fixed_width ? fixed_width : s.width;
      step2_first_row<use16, fixed_width>(s);
      for (ui32 y = 2; y < s.height && s.ok; y += 2)
      {
        if (s.sparse && step2_row_is_empty<fixed_width>(
              s.scratch + (y >> 1) * s.sstr, s.width)) {
          step2_empty_row<use16, fixed_width>(s, y);
          continue;
        }
        step2_row_prep<use16, fixed_width>(s, y);
        if (!s.ok)
          break;
        for (ui32 x = 0; x < width; x += step2_columns<use16>())
          step2_iteration<use16>(s, y, x);
      }
      return s.ok;
    }

    //************************************************************************/
    /** @brief Step-2 MagSgn decode for the 16-bit (4-quad) path.
     *
     *  Outlined into its own function so that decode_four_quad16 can be
     *  force-inlined here without inflating register pressure in the
     *  much larger ojph_decode_codeblock_avx2 (which also hosts the
     *  mutually-exclusive 32-bit step-2 path). Returns false on a
     *  precision-overflow error, true otherwise.
     */
    OJPH_NO_INLINE
    bool decode_cb_step2_16bit(ui16* scratch, ui32* decoded_data,
                               ui8* coded_data, ui32 width, ui32 height,
                               ui32 stride, ui32 sstr, ui32 p, ui32 mmsbp2,
                               int lcup, int scup)
    {
      step2_state s;
      step2_begin<true>(s, scratch, decoded_data, coded_data, width, height,
                        stride, sstr, p, mmsbp2, lcup, scup);
      return step2_decode<true>(s);
    }

    //************************************************************************/
    /** @brief Step-2 MagSgn decode for the 32-bit (2-quad) path.
     *
     *  Outlined for the same reason as decode_cb_step2_16bit: it keeps the
     *  always-inlined decode_two_quad32_avx2 kernel in its own register
     *  allocation scope, isolated from step-1 and from the 16-bit path.
     *  Returns false on a precision-overflow error, true otherwise.
     */
    OJPH_NO_INLINE
    bool decode_cb_step2_32bit(ui16* scratch, ui32* decoded_data,
                               ui8* coded_data, ui32 width, ui32 height,
                               ui32 stride, ui32 sstr, ui32 p, ui32 mmsbp2,
                               int lcup, int scup)
    {
      step2_state s;
      step2_begin<false>(s, scratch, decoded_data, coded_data, width, height,
                         stride, sstr, p, mmsbp2, lcup, scup);
      return step2_decode<false>(s);
    }

    //************************************************************************/
    /** @brief Significance-Propagation and Magnitude-Refinement passes.
     *
     *  Outlined from ojph_decode_codeblock_avx2 so the (lossless cleanup-only)
     *  common path does not pay the register-allocation cost of this ~375-line
     *  block. Only runs when num_passes > 1.
     */
    OJPH_NO_INLINE
    void decode_cb_spp_mrp(ui16* scratch, ui32* decoded_data, ui8* coded_data,
                           ui32 width, ui32 height, ui32 stride, ui32 sstr,
                           ui32 p, ui32 num_passes, ui32 lengths1,
                           ui32 lengths2, bool stripe_causal)
    {
        // We use scratch again, we can divide it into multiple regions
        // sigma holds all the significant samples, and it cannot
        // be modified after it is set.  it will be used during the
        // Magnitude Refinement Pass
        ui16* const sigma = scratch;

        ui32 mstr = (width + 3u) >> 2;   // divide by 4, since each
                                         // ui16 contains 4 columns
        mstr = ((mstr + 2u) + 7u) & ~7u; // multiples of 8

        // We re-arrange quad significance, where each 4 consecutive
        // bits represent one quad, into column significance, where,
        // each 4 consequtive bits represent one column of 4 rows
        {
          ui32 y;

          const __m128i mask_3 = _mm_set1_epi32(0x30);
          const __m128i mask_C = _mm_set1_epi32(0xC0);
          const __m128i shuffle_mask = _mm_set_epi32(-1, -1, -1, 0x0C080400);
          for (y = 0; y < height; y += 4)
          {
            ui16* sp = scratch + (y >> 1) * sstr;
            ui16* dp = sigma + (y >> 2) * mstr;
            for (ui32 x = 0; x < width; x += 8, sp += 8, dp += 2)
            {
              __m128i s0, s1, u3, uC, t0, t1;

              s0 = _mm_loadu_si128((__m128i*)(sp));
              u3 = _mm_and_si128(s0, mask_3);
              u3 = _mm_srli_epi32(u3, 4);
              uC = _mm_and_si128(s0, mask_C);
              uC = _mm_srli_epi32(uC, 2);
              t0 = _mm_or_si128(u3, uC);

              s1 = _mm_loadu_si128((__m128i*)(sp + sstr));
              u3 = _mm_and_si128(s1, mask_3);
              u3 = _mm_srli_epi32(u3, 2);
              uC = _mm_and_si128(s1, mask_C);
              t1 = _mm_or_si128(u3, uC);

              __m128i r = _mm_or_si128(t0, t1);
              r = _mm_shuffle_epi8(r, shuffle_mask);

              ui32 t = (ui32)_mm_extract_epi32(r, 0);
              memcpy(dp, &t, 4);
            }
            dp[0] = 0; // set an extra entry on the right with 0
          }
          {
            // reset one row after the codeblock
            ui16* dp = sigma + (y >> 2) * mstr;
            __m128i zero = _mm_setzero_si128();
            for (ui32 x = 0; x < width; x += 32, dp += 8)
              _mm_storeu_si128((__m128i*)dp, zero);
            dp[0] = 0; // set an extra entry on the right with 0
          }
        }

        // We perform Significance Propagation Pass here
        {
          // This stores significance information of the previous
          // 4 rows.  Significance information in this array includes
          // all signicant samples in bitplane p - 1; that is,
          // significant samples for bitplane p (discovered during the
          // cleanup pass and stored in sigma) and samples that have recently
          // became significant (during the SPP) in bitplane p-1.
          // We store enough for the widest row, containing 1024 columns,
          // which is equivalent to 256 of ui16, since each stores 4 columns.
          // We add an extra 8 entries, just in case we need more
          ui16 prev_row_sig[256 + 8] = {0}; // 528 Bytes

          // maximum consumable SPP bits: 4096 samples x 2 bits (one
          // significance bit and one sign bit per sample)
          const ui32 spp_cap = 4096 * 2 / 8;
          ui8 spp_buf[spp_cap + 72];
          ui32 spp_limit = destuff_frwd<0>(coded_data + lengths1,
                                           (int)lengths2, spp_buf, spp_cap);
          ui32 spp_pos = 0;

          for (ui32 y = 0; y < height; y += 4)
          {
            ui32 pattern = 0xFFFFu; // a pattern needed samples
            if (height - y < 4) {
              pattern = 0x7777u;
              if (height - y < 3) {
                pattern = 0x3333u;
                if (height - y < 2)
                  pattern = 0x1111u;
              }
            }

            // prev holds sign. info. for the previous quad, together
            // with the rows on top of it and below it.
            ui32 prev = 0;
            ui16 *prev_sig = prev_row_sig;
            ui16 *cur_sig = sigma + (y >> 2) * mstr;
            ui32 *dpp = decoded_data + y * stride;
            for (ui32 x = 0; x < width; x += 4, dpp += 4, ++cur_sig, ++prev_sig)
            {
              // only rows and columns inside the stripe are included
              si32 s = (si32)x + 4 - (si32)width;
              s = ojph_max(s, 0);
              pattern = pattern >> (s * 4);

              // We first find locations that need to be tested (potential
              // SPP members); these location will end up in mbr
              // In each iteration, we produce 16 bits because cwd can have
              // up to 16 bits of significance information, followed by the
              // corresponding 16 bits of sign information; therefore, it is
              // sufficient to fetch 32 bit data per loop.

              // Althougth we are interested in 16 bits only, we load 32 bits.
              // For the 16 bits we are producing, we need the next 4 bits --
              // We need data for at least 5 columns out of 8.
              // Therefore loading 32 bits is easier than loading 16 bits
              // twice.
              ui32 ps, ns, cs;
              memcpy(&ps, prev_sig, 4);
              memcpy(&ns, cur_sig + mstr, 4);
              ui32 u = (ps & 0x88888888) >> 3; // the row on top
              if (!stripe_causal)
                u |= (ns & 0x11111111) << 3;   // the row below

              memcpy(&cs, cur_sig, 4);
              // vertical integration
              ui32 mbr =  cs;                // this sig. info.
              mbr |= (cs & 0x77777777) << 1; //above neighbors
              mbr |= (cs & 0xEEEEEEEE) >> 1; //below neighbors
              mbr |= u;
              // horizontal integration
              ui32 t = mbr;
              mbr |= t << 4;      // neighbors on the left
              mbr |= t >> 4;      // neighbors on the right
              mbr |= prev >> 12;  // significance of previous group

              // remove outside samples, and already significant samples
              mbr &= pattern;
              mbr &= ~cs;

              // find samples that become significant during the SPP
              ui32 new_sig = mbr;
              if (new_sig)
              {
                ui64 cwd = dfetch64(spp_buf, spp_limit, spp_pos);

                ui32 cnt = 0;
                ui32 col_mask = 0xFu;
                ui32 inv_sig = ~cs & pattern;
                for (int i = 0; i < 16; i += 4, col_mask <<= 4)
                {
                  if ((col_mask & new_sig) == 0)
                    continue;

                  //scan one column
                  ui32 sample_mask = 0x1111u & col_mask;
                  if (new_sig & sample_mask)
                  {
                    new_sig &= ~sample_mask;
                    if (cwd & 1)
                    {
                      ui32 t = 0x33u << i;
                      new_sig |= t & inv_sig;
                    }
                    cwd >>= 1; ++cnt;
                  }

                  sample_mask <<= 1;
                  if (new_sig & sample_mask)
                  {
                    new_sig &= ~sample_mask;
                    if (cwd & 1)
                    {
                      ui32 t = 0x76u << i;
                      new_sig |= t & inv_sig;
                    }
                    cwd >>= 1; ++cnt;
                  }

                  sample_mask <<= 1;
                  if (new_sig & sample_mask)
                  {
                    new_sig &= ~sample_mask;
                    if (cwd & 1)
                    {
                      ui32 t = 0xECu << i;
                      new_sig |= t & inv_sig;
                    }
                    cwd >>= 1; ++cnt;
                  }

                  sample_mask <<= 1;
                  if (new_sig & sample_mask)
                  {
                    new_sig &= ~sample_mask;
                    if (cwd & 1)
                    {
                      ui32 t = 0xC8u << i;
                      new_sig |= t & inv_sig;
                    }
                    cwd >>= 1; ++cnt;
                  }
                }

                if (new_sig)
                {
                  // the sign bits sit right after the cnt consumed bits
                  // of cwd; no reassembly is needed

                  // Spread new_sig, such that each bit is in one byte with a
                  // value of 0 if new_sig bit is 0, and 0xFF if new_sig is 1
                  __m128i new_sig_vec = _mm_set1_epi16((si16)new_sig);
                  new_sig_vec = _mm_shuffle_epi8(new_sig_vec,
                    _mm_set_epi8(1,1,1,1,1,1,1,1,0,0,0,0,0,0,0,0));
                  new_sig_vec = _mm_and_si128(new_sig_vec,
                    _mm_set1_epi64x((si64)0x8040201008040201));
                  new_sig_vec = _mm_cmpeq_epi8(new_sig_vec,
                    _mm_set1_epi64x((si64)0x8040201008040201));

                  // find cumulative sums
                  // to find which bit in cwd we should extract
                  __m128i inc_sum = new_sig_vec; // inclusive scan
                  inc_sum = _mm_abs_epi8(inc_sum); // cvrt to 0 or 1
                  inc_sum = _mm_add_epi8(inc_sum, _mm_bslli_si128(inc_sum, 1));
                  inc_sum = _mm_add_epi8(inc_sum, _mm_bslli_si128(inc_sum, 2));
                  inc_sum = _mm_add_epi8(inc_sum, _mm_bslli_si128(inc_sum, 4));
                  inc_sum = _mm_add_epi8(inc_sum, _mm_bslli_si128(inc_sum, 8));
                  cnt += (ui32)_mm_extract_epi16(inc_sum, 7) >> 8;
                  // exclusive scan
                  __m128i ex_sum = _mm_bslli_si128(inc_sum, 1);

                  // Spread cwd, such that each bit is in one byte
                  // with a value of 0 or 1.
                  __m128i cwd_vec = _mm_set1_epi16((si16)cwd);
                  cwd_vec = _mm_shuffle_epi8(cwd_vec,
                    _mm_set_epi8(1,1,1,1,1,1,1,1,0,0,0,0,0,0,0,0));
                  cwd_vec = _mm_and_si128(cwd_vec,
                    _mm_set1_epi64x((si64)0x8040201008040201));
                  cwd_vec = _mm_cmpeq_epi8(cwd_vec,
                    _mm_set1_epi64x((si64)0x8040201008040201));
                  cwd_vec = _mm_abs_epi8(cwd_vec);

                  // Obtain bit from cwd_vec correspondig to ex_sum
                  // Basically, collect needed bits from cwd_vec
                  __m128i v = _mm_shuffle_epi8(cwd_vec, ex_sum);

                  // load data and set spp coefficients
                  __m128i m =
                    _mm_set_epi8(-1,-1,-1,12,-1,-1,-1,8,-1,-1,-1,4,-1,-1,-1,0);
                  __m128i val = _mm_set1_epi32(3 << (p - 2));
                  ui32 *dp = dpp;
                  for (int c = 0; c < 4; ++ c) {
                    __m128i s0, s0_ns, s0_val;
                    // load coefficients
                    s0 = _mm_load_si128((__m128i*)dp);

                    // epi32 is -1 only for coefficient that
                    // are changed during the SPP
                    s0_ns = _mm_shuffle_epi8(new_sig_vec, m);
                    s0_ns = _mm_cmpeq_epi32(s0_ns, _mm_set1_epi32(0xFF));

                    // obtain sign for coefficients in SPP
                    s0_val = _mm_shuffle_epi8(v, m);
                    s0_val = _mm_slli_epi32(s0_val, 31);
                    s0_val = _mm_or_si128(s0_val, val);
                    s0_val = _mm_and_si128(s0_val, s0_ns);

                    // update vector
                    s0 = _mm_or_si128(s0, s0_val);
                    // store coefficients
                    _mm_store_si128((__m128i*)dp, s0);
                    // prepare for next row
                    dp += stride;
                    m = _mm_add_epi32(m, _mm_set1_epi32(1));
                  }
                }
                spp_pos += cnt;
              }

              new_sig |= cs;
              *prev_sig = (ui16)(new_sig);

              // vertical integration for the new sig. info.
              t = new_sig;
              new_sig |= (t & 0x7777) << 1; //above neighbors
              new_sig |= (t & 0xEEEE) >> 1; //below neighbors
              // add sig. info. from the row on top and below
              prev = new_sig | u;
              // we need only the bits in 0xF000
              prev &= 0xF000;
            }
          }
        }

        // We perform Magnitude Refinement Pass here
        if (num_passes > 2)
        {
          // de-stuff the MRP segment; consumption is at most 1 bit per
          // sample = 512 bytes, so 1024 bytes always suffice
          const ui32 mrp_cap = 1024;
          ui8 mrp_buf[mrp_cap + 72];
          ui32 mrp_limit = destuff_mrp(coded_data, (int)lengths1,
                                       (int)lengths2, mrp_buf, mrp_cap);
          ui32 mrp_pos = 0;

          for (ui32 y = 0; y < height; y += 4)
          {
            ui16 *cur_sig = sigma + (y >> 2) * mstr;
            ui32 *dpp = decoded_data + y * stride;
            for (ui32 i = 0; i < width; i += 4, dpp += 4)
            {
              //Process one entry from sigma array at a time
              // Each nibble (4 bits) in the sigma array represents 4 rows,
              ui64 cwd = dfetch64(mrp_buf, mrp_limit, mrp_pos);
              ui16 sig = *cur_sig++; // 16 bit that will be processed now
              int total_bits = 0;
              if (sig) // if any of the 32 bits are set
              {
                // We work on 4 rows, with 4 samples each, since
                // data is 32 bit (4 bytes)

                // spread the 16 bits in sig to 0 or 1 bytes in sig_vec
                __m128i sig_vec = _mm_set1_epi16((si16)sig);
                sig_vec = _mm_shuffle_epi8(sig_vec,
                  _mm_set_epi8(1,1,1,1,1,1,1,1,0,0,0,0,0,0,0,0));
                sig_vec = _mm_and_si128(sig_vec,
                  _mm_set1_epi64x((si64)0x8040201008040201));
                sig_vec = _mm_cmpeq_epi8(sig_vec,
                  _mm_set1_epi64x((si64)0x8040201008040201));
                sig_vec = _mm_abs_epi8(sig_vec);

                // find cumulative sums
                // to find which bit in cwd we should extract
                __m128i inc_sum = sig_vec; // inclusive scan
                inc_sum = _mm_add_epi8(inc_sum, _mm_bslli_si128(inc_sum, 1));
                inc_sum = _mm_add_epi8(inc_sum, _mm_bslli_si128(inc_sum, 2));
                inc_sum = _mm_add_epi8(inc_sum, _mm_bslli_si128(inc_sum, 4));
                inc_sum = _mm_add_epi8(inc_sum, _mm_bslli_si128(inc_sum, 8));
                total_bits = _mm_extract_epi16(inc_sum, 7) >> 8;
                __m128i ex_sum = _mm_bslli_si128(inc_sum, 1); // exclusive scan

                // Spread the 16 bits in cwd to inverted 0 or 1 bytes in
                // cwd_vec. Then, convert these to a form suitable
                // for coefficient modifications; in particular, a value
                // of 0 is presented as binary 11, and a value of 1 is
                // represented as binary 01
                __m128i cwd_vec = _mm_set1_epi16((si16)cwd);
                cwd_vec = _mm_shuffle_epi8(cwd_vec,
                  _mm_set_epi8(1,1,1,1,1,1,1,1,0,0,0,0,0,0,0,0));
                cwd_vec = _mm_and_si128(cwd_vec,
                  _mm_set1_epi64x((si64)0x8040201008040201));
                cwd_vec = _mm_cmpeq_epi8(cwd_vec,
                  _mm_set1_epi64x((si64)0x8040201008040201));
                cwd_vec = _mm_add_epi8(cwd_vec, _mm_set1_epi8(1));
                cwd_vec = _mm_add_epi8(cwd_vec, cwd_vec);
                cwd_vec = _mm_or_si128(cwd_vec, _mm_set1_epi8(1));

                // load data and insert the mrp bit
                __m128i m =
                  _mm_set_epi8(-1,-1,-1,12,-1,-1,-1,8,-1,-1,-1,4,-1,-1,-1,0);
                ui32 *dp = dpp;
                for (int c = 0; c < 4; ++c) {
                  __m128i s0, s0_sig, s0_idx, s0_val;
                  // load coefficients
                  s0 = _mm_load_si128((__m128i*)dp);
                  // find significant samples in this row
                  s0_sig = _mm_shuffle_epi8(sig_vec, m);
                  s0_sig = _mm_cmpeq_epi8(s0_sig, _mm_setzero_si128());
                  // get MRP bit index, and MRP pattern
                  s0_idx = _mm_shuffle_epi8(ex_sum, m);
                  s0_val = _mm_shuffle_epi8(cwd_vec, s0_idx);
                  // keep data from significant samples only
                  s0_val = _mm_andnot_si128(s0_sig, s0_val);
                  // move mrp bits to correct position, and employ
                  s0_val = _mm_slli_epi32(s0_val, (si32)p - 2);
                  s0 = _mm_xor_si128(s0, s0_val);
                  // store coefficients
                  _mm_store_si128((__m128i*)dp, s0);
                  // prepare for next row
                  dp += stride;
                  m = _mm_add_epi32(m, _mm_set1_epi32(1));
                }
              }
              // consume data according to the number of bits set
              mrp_pos += (ui32)total_bits;
            }
          }
        }
    }

    //************************************************************************/
    /** @brief The buffers step 1 reads from: the de-stuffed VLC segment and
     *  the MEL events decoded so far
     */
    struct step1_buffers {
      // de-stuff the VLC segment; its size is at most scup - 1 < 4095
      // bytes (scup is a 12-bit value), and consumption per quad pair is
      // at most 7 + 7 + 30 bits, so 4096 bytes always suffice
      ui8 vlc_buf[4096 + 72];
      // MEL events, decoded as the quads need them, 64 the first time
      // and twice as many each time after, up to 256; a quad pair uses
      // no more than 3 events
      ui64 events[64 + 2];
      mel_events mel;
      ui32 vlc_limit;
    };

    //************************************************************************/
    /** @brief The scalars step 1 carries from one quad pair to the next
     *
     *  Kept apart from step1_buffers, which holds arrays, so that the
     *  compiler can keep these in registers.
     */
    struct step1_state {
      ui64 vlc_val;
      ui32 vlc_off, vlc_bits;
      ui32 mel_idx, mel_avail, mel_batch;
      bool sparse; // see cb_is_sparse
    };


    //************************************************************************/
    OJPH_FORCE_INLINE
    void step1_begin(step1_buffers& b, step1_state& s, ui8* coded_data,
                     int lcup, int scup)
    {
      b.vlc_limit = destuff_vlc(coded_data, lcup, scup, b.vlc_buf, 4096);
      b.mel.init(coded_data + lcup - scup, scup - 1);
      s.vlc_val = 0;
      s.vlc_off = 0;
      s.vlc_bits = 0;
      s.mel_idx = 0;
      s.mel_avail = 0;
      s.mel_batch = 64;
    }

    //************************************************************************/
    OJPH_FORCE_INLINE
    void step1_mel_refill(step1_buffers& b, step1_state& s)
    {
      if (s.mel_idx + 3 > s.mel_avail)
      {
        ui32 target = s.mel_idx + s.mel_batch;
        s.mel_avail = mel_decode_events(b.mel, b.events,
          target < 64 * 64 ? target : 64 * 64);
        s.mel_batch = s.mel_batch < 256 ? s.mel_batch << 1 : 256;
      }
    }

    //************************************************************************/
    /** @brief Step-1 for the initial quad row */
    OJPH_FORCE_INLINE
    void step1_initial_row(step1_buffers& b, step1_state& s, ui16* scratch,
                           ui32 width)
    {
        ui32 c_q = 0;
        ui16 *sp = scratch;
        for (ui32 x = 0; x < width; sp += 4)
        {
          // decode VLC
          /////////////

          step1_mel_refill(b, s);

          // first quad
          drefill(s.vlc_val, s.vlc_bits, s.vlc_off, b.vlc_buf, b.vlc_limit);

          //decode VLC using the context c_q and the head of VLC bitstream
          ui16 t0 = vlc_tbl0[ c_q + (s.vlc_val & 0x7F) ];

          // if context is zero, use one MEL event; if the event is 0,
          // discard decoded data, since we will decode again using a
          // different context
          if (c_q == 0) //zero context
          {
            ui32 ev = (ui32)(b.events[s.mel_idx >> 6] >> (s.mel_idx & 63)) & 1u;
            if (ev == 0) t0 = 0;
            ++s.mel_idx;
          }
          sp[0] = t0;
          x += 2;

          // prepare context for the next quad; eqn. 1 in ITU T.814
          c_q = ((t0 & 0x10U) << 3) | ((t0 & 0xE0U) << 2);

          //remove data from vlc stream (0 bits are removed if vlc is not used)
          dconsume(s.vlc_val, s.vlc_bits, t0 & 0x7u);

          //second quad
          ui16 t1 = 0;

          //decode VLC using the context c_q and the head of VLC bitstream
          t1 = vlc_tbl0[c_q + (s.vlc_val & 0x7F)];

          // if context is zero, use one MEL event; if event is 0, discard
          // decoded t1
          if (c_q == 0 && x < width) //zero context
          {
            ui32 ev = (ui32)(b.events[s.mel_idx >> 6] >> (s.mel_idx & 63)) & 1u;
            if (ev == 0) t1 = 0;
            ++s.mel_idx;
          }
          t1 = x < width ? t1 : 0;
          sp[2] = t1;
          x += 2;

          //prepare context for the next quad, eqn. 1 in ITU T.814
          c_q = ((t1 & 0x10U) << 3) | ((t1 & 0xE0U) << 2);

          //remove data from vlc stream, if qinf is not used, cwdlen is 0
          dconsume(s.vlc_val, s.vlc_bits, t1 & 0x7u);

          // decode u
          /////////////
          // uvlc_mode is made up of u_offset bits from the quad pair
          ui32 uvlc_mode = ((t0 & 0x8U) << 3) | ((t1 & 0x8U) << 4);
          // if both u_offset are set, get an event from the MEL events,
          // and increment uvlc_mode by 0x40 if the event is 1
          {
            ui32 z = (uvlc_mode == 0xc0);
            ui32 ev = (ui32)(b.events[s.mel_idx >> 6] >> (s.mel_idx & 63)) & 1u;
            uvlc_mode += (z & ev) << 6;
            s.mel_idx += z;
          }

          //decode uvlc_mode to get u for both quads
          ui32 uvlc_entry = uvlc_tbl0[uvlc_mode + (s.vlc_val & 0x3F)];
          //remove total prefix length
          dconsume(s.vlc_val, s.vlc_bits, uvlc_entry & 0x7u);
          uvlc_entry >>= 3;
          //extract suffixes for quad 0 and 1
          ui32 len = uvlc_entry & 0xF;           //suffix length for 2 quads
          ui32 tmp = (ui32)s.vlc_val & ((1u << len) - 1); //suffix value, 2 quads
          dconsume(s.vlc_val, s.vlc_bits, len);
          uvlc_entry >>= 4;
          // quad 0 length
          len = uvlc_entry & 0x7; // quad 0 suffix length
          uvlc_entry >>= 3;
          ui16 u_q = (ui16)(1 + (uvlc_entry&7) + (tmp&~(0xFFU<<len))); //kap. 1
          sp[1] = u_q;
          u_q = (ui16)(1 + (uvlc_entry >> 3) + (tmp >> len));  //kappa == 1
          sp[3] = u_q;
        }
        sp[0] = sp[1] = 0;
    }

    //************************************************************************/
    /** @brief Writes into each quad's VLC entry of a non-initial quad row
     *  the part of its context that comes from the row above,
     *  sigma_q (nw, n, ne, nf), for step1_quad_pair to read
     *
     *  The context of quad q takes bit 0x80 of the VLC entry above and to
     *  the left, bits 0xA0 of the one above and bit 0x20 of the one above
     *  and to the right.  The row above is complete, so this is worked out
     *  for eight quads at a time instead of in the serial loop.  The u
     *  entries of the row are cleared; step1_quad_pair writes them.
     *
     *  @param [in] sp is the start of the row in the scratch
     *  @param [in] width is the codeblock width, in samples
     */
    OJPH_FORCE_INLINE
    void step1_above_context(ui16* sp, ui32 width, ui32 sstr)
    {
      const ui16* above = sp - sstr;
      ui32 quads = (width + 1) >> 1;
      ui32 q = 0;
      const __m256i vlc_mask = _mm256_set1_epi32(0xFFFF);
      __m256i left = _mm256_setzero_si256();
      for (; q + 8 <= quads; q += 8)
      {
        __m256i a = _mm256_and_si256(
          _mm256_loadu_si256((const __m256i*)(above + 2 * q)), vlc_mask);
        __m256i right = _mm256_and_si256(
          _mm256_loadu_si256((const __m256i*)(above + 2 * q + 2)), vlc_mask);
        __m256i a_left = _mm256_permutevar8x32_epi32(a,
          _mm256_setr_epi32(7, 0, 1, 2, 3, 4, 5, 6));
        a_left = _mm256_blend_epi32(a_left, left, 0x01);
        left = _mm256_permutevar8x32_epi32(a, _mm256_set1_epi32(7));
        __m256i c = _mm256_and_si256(a_left, _mm256_set1_epi32(0x80));
        c = _mm256_or_si256(c, _mm256_slli_epi32(
          _mm256_and_si256(a, _mm256_set1_epi32(0xA0)), 2));
        c = _mm256_or_si256(c, _mm256_slli_epi32(
          _mm256_and_si256(right, _mm256_set1_epi32(0x20)), 4));
        _mm256_storeu_si256((__m256i*)(sp + 2 * q), c);
      }
      for (; q < quads; ++q)
      {
        ui32 c = q > 0 ? above[2 * q - 2] & 0x80 : 0;
        c |= (above[2 * q] & 0xA0U) << 2;
        c |= (above[2 * q + 2] & 0x20U) << 4;
        sp[2 * q] = (ui16)c;
        sp[2 * q + 1] = 0;
      }
    }

    //************************************************************************/
    /** @brief Step-1 for one quad pair of a non-initial quad row
     *
     *  The pair's VLC entries hold, on entry, the context step1_above_context
     *  worked out from the row above.
     *
     *  @param [in,out] c_q is the context, partial on entry; it carries
     *                      the part that comes from the quad to the left
     *  @param [in,out] x is the column of the pair's first quad, in samples
     */
    template <bool sparse>
    OJPH_FORCE_INLINE
    void step1_quad_pair(step1_buffers& b, step1_state& s, ui16* sp,
                         ui32& c_q, ui32& x, ui32 width)
    {
            // decode VLC
            /////////////

            step1_mel_refill(b, s);

            // a pair with no context from the left or from the row above,
            // whose two MEL events are 0, has two insignificant quads that
            // take no VLC bits; their scratch entries are 0 already
            if (sparse && (c_q | sp[0] | sp[2]) == 0 && x + 2 < width) {
              ui32 i = s.mel_idx;
              ui32 e0 = (ui32)(b.events[i >> 6] >> (i & 63)) & 1u;
              ui32 e1 = (ui32)(b.events[(i + 1) >> 6] >> ((i + 1) & 63)) & 1u;
              if ((e0 | e1) == 0) {
                s.mel_idx = i + 2;
                x += 4;
                return;
              }
            }

            // sigma_q (nw, n, ne, nf)
            c_q |= sp[0];
            ui32 above1 = sp[2];

            // first quad
            drefill(s.vlc_val, s.vlc_bits, s.vlc_off, b.vlc_buf, b.vlc_limit);

            //decode VLC using the context c_q and the head of VLC bitstream
            ui16 t0 = vlc_tbl1[ c_q + (s.vlc_val & 0x7F) ];

            // if context is zero, use one MEL event; if the event is 0,
            // discard decoded data, since we will decode again using a
            // different context
            if (c_q == 0) //zero context
            {
              ui32 ev = (ui32)(b.events[s.mel_idx >> 6] >> (s.mel_idx & 63)) & 1u;
              if (ev == 0) t0 = 0;
              ++s.mel_idx;
            }
            sp[0] = t0;
            x += 2;

            // prepare context for the next quad; eqn. 2 in ITU T.814
            // sigma_q (w, sw), and sigma_q (nw, n, ne, nf) from above
            c_q = ((t0 & 0x40U) << 2) | ((t0 & 0x80U) << 1) | above1;

            //remove data from vlc stream (0 bits are removed if vlc is unused)
            dconsume(s.vlc_val, s.vlc_bits, t0 & 0x7u);

            //second quad
            ui16 t1 = 0;

            //decode VLC using the context c_q and the head of VLC bitstream
            t1 = vlc_tbl1[ c_q + (s.vlc_val & 0x7F)];

            // if context is zero, use one MEL event; if event is 0, discard
            // decoded t1
            if (c_q == 0 && x < width) //zero context
            {
              ui32 ev = (ui32)(b.events[s.mel_idx >> 6] >> (s.mel_idx & 63)) & 1u;
              if (ev == 0) t1 = 0;
              ++s.mel_idx;
            }
            t1 = x < width ? t1 : 0;
            sp[2] = t1;
            x += 2;

            // partial c_q, will be completed when we process the next quad
            // sigma_q (w, sw)
            c_q = ((t1 & 0x40U) << 2) | ((t1 & 0x80U) << 1);

            //remove data from vlc stream, if qinf is not used, cwdlen is 0
            dconsume(s.vlc_val, s.vlc_bits, t1 & 0x7u);

            // decode u using wide UVLC table
            /////////////
            ui32 uvlc_mode = (((t0 >> 3) & 1u) | (((t1 >> 3) & 1u) << 1));
            ui32 uvlc_entry =
              uvlc_tbl1_wide[(uvlc_mode << 10) | (s.vlc_val & 0x3FF)];
            ui32 total_bits = uvlc_entry & 0x1F;
            if (total_bits < 0x1F) {
              sp[1] = (ui16)((uvlc_entry >> 5) & 0xFF);
              sp[3] = (ui16)((uvlc_entry >> 13) & 0xFF);
              dconsume(s.vlc_val, s.vlc_bits, total_bits);
            } else {
              uvlc_mode = ((t0 & 0x8U) << 3) | ((t1 & 0x8U) << 4);
              uvlc_entry = uvlc_tbl1[uvlc_mode + (s.vlc_val & 0x3F)];
              dconsume(s.vlc_val, s.vlc_bits, uvlc_entry & 0x7u);
              uvlc_entry >>= 3;
              ui32 len = uvlc_entry & 0xF;
              ui32 tmp = (ui32)s.vlc_val & ((1u << len) - 1);
              dconsume(s.vlc_val, s.vlc_bits, len);
              uvlc_entry >>= 4;
              len = uvlc_entry & 0x7;
              uvlc_entry >>= 3;
              sp[1] = (ui16)((uvlc_entry & 7) + (tmp & ~(0xFFU << len)));
              sp[3] = (ui16)((uvlc_entry >> 3) + (tmp >> len));
            }
    }

    //************************************************************************/
    /** @brief Step-1: decode the VLC and MEL segments into the scratch buffer.
     *
     *  Outlined so the serial scalar VLC/MEL chain gets its own register
     *  allocation, isolated from the step-2 / SPP-MRP code paths.
     */
    OJPH_NO_INLINE
    void decode_cb_step1_vlc(ui16* scratch, ui8* coded_data, int lcup,
                             int scup, ui32 width, ui32 height, ui32 sstr)
    {
        step1_buffers b;
        step1_state s;
        step1_begin(b, s, coded_data, lcup, scup);
        s.sparse = cb_is_sparse(lcup, width, height);
        step1_initial_row(b, s, scratch, width);

        //non initial quad rows
        for (ui32 y = 2; y < height; y += 2)
        {
          ui32 c_q = 0;                           // context
          ui16 *sp = scratch + (y >> 1) * sstr;   // this row of quads
          step1_above_context(sp, width, sstr);
          if (s.sparse)
            for (ui32 x = 0; x < width; sp += 4)
              step1_quad_pair<true>(b, s, sp, c_q, x, width);
          else
            for (ui32 x = 0; x < width; sp += 4)
              step1_quad_pair<false>(b, s, sp, c_q, x, width);
          sp[0] = sp[1] = 0;
        }
    }

    //************************************************************************/
    /** @brief Clears the part of the scratch that step 1 and step 2 read
     *  before they write it
     */
    OJPH_FORCE_INLINE
    void step1_zero_scratch(ui16* scratch, ui32 height, ui32 sstr)
    {
      ui32 quad_rows = (height + 1u) >> 1;
      size_t scratch_zero = (size_t)(quad_rows + 1) * sstr;
      if (scratch_zero > 8 * 513) scratch_zero = 8 * 513;
      memset(scratch, 0, scratch_zero * sizeof(ui16));
    }

    //************************************************************************/
    /** @brief Decodes the MagSgn segment and the SgnProp and MagRef passes
     *  once step 1 has filled the scratch
     */
    static bool decode_cb_after_step1(ui16* scratch, ui32* decoded_data,
                                      ui8* coded_data, ui32 missing_msbs,
                                      ui32 num_passes, ui32 lengths1,
                                      ui32 lengths2, ui32 width, ui32 height,
                                      ui32 stride, ui32 sstr, int lcup,
                                      int scup, bool stripe_causal)
    {
      ui32 p = 30 - missing_msbs; // The least significant bitplane for CUP
      ui32 mmsbp2 = missing_msbs + 2;

      // step2 we decode magsgn
      // mmsbp2 equals K_max + 1 (we decode up to K_max bits + 1 sign bit)
      // The 32 bit path decode 16 bits data, for which one would think
      // 16 bits are enough, because we want to put in the center of the
      // bin.
      // If you have mmsbp2 equals 16 bit, and reversible coding, and
      // no bitplanes are missing, then we can decoding using the 16 bit
      // path, but we are not doing this here.
      if (mmsbp2 >= 16)
      {
        if (!decode_cb_step2_32bit(scratch, decoded_data, coded_data,
                                   width, height, stride, sstr, p, mmsbp2,
                                   lcup, scup))
          return false;
      }
      else {
        if (!decode_cb_step2_16bit(scratch, decoded_data, coded_data,
                                   width, height, stride, sstr, p, mmsbp2,
                                   lcup, scup))
          return false;
      }

      if (num_passes > 1)
        decode_cb_spp_mrp(scratch, decoded_data, coded_data, width, height,
                          stride, sstr, p, num_passes, lengths1, lengths2,
                          stripe_causal);

      return true;
    }

    bool ojph_decode_codeblock_avx2(ui8* coded_data, ui32* decoded_data,
                                    ui32 missing_msbs, ui32 num_passes,
                                    ui32 lengths1, ui32 lengths2,
                                    ui32 width, ui32 height, ui32 stride,
                                    bool stripe_causal)
    {
      static bool insufficient_precision = false;
      static bool modify_code = false;
      static bool truncate_spp_mrp = false;

      if (num_passes > 1 && lengths2 == 0)
      {
        OJPH_WARN(0x00010001, "A malformed codeblock that has more than "
                              "one coding pass, but zero length for "
                              "2nd and potential 3rd pass.");
        num_passes = 1;
      }

      if (num_passes > 3)
      {
        OJPH_WARN(0x00010002, "We do not support more than 3 coding passes; "
                              "This codeblocks has %d passes.",
                              num_passes);
        return false;
      }

      if (missing_msbs > 30) // p < 0
      {
        if (insufficient_precision == false)
        {
          insufficient_precision = true;
          OJPH_WARN(0x00010003, "32 bits are not enough to decode this "
                                "codeblock. This message will not be "
                                "displayed again.");
        }
        return false;
      }
      else if (missing_msbs == 30) // p == 0
      { // not enough precision to decode and set the bin center to 1
        if (modify_code == false) {
          modify_code = true;
          OJPH_WARN(0x00010004, "Not enough precision to decode the cleanup "
                                "pass. The code can be modified to support "
                                "this case. This message will not be "
                                "displayed again.");
        }
         return false;         // 32 bits are not enough to decode this
       }
      else if (missing_msbs == 29) // if p is 1, then num_passes must be 1
      {
        if (num_passes > 1) {
          num_passes = 1;
          if (truncate_spp_mrp == false) {
            truncate_spp_mrp = true;
            OJPH_WARN(0x00010005, "Not enough precision to decode the SgnProp "
                                  "nor MagRef passes; both will be skipped. "
                                  "This message will not be displayed "
                                  "again.");
          }
        }
      }
      // There is a way to handle the case of p == 0, but a different path
      // is required

      if (lengths1 < 2)
      {
        OJPH_WARN(0x00010006, "Wrong codeblock length.");
        return false;
      }

      // read scup and fix the bytes there
      int lcup, scup;
      lcup = (int)lengths1;  // length of CUP
      //scup is the length of MEL + VLC
      scup = (((int)coded_data[lcup-1]) << 4) + (coded_data[lcup-2] & 0xF);
      if (scup < 2 || scup > lcup || scup > 4079) //something is wrong
        return false;

      // The temporary storage scratch holds two types of data in an
      // interleaved fashion. The interleaving allows us to use one
      // memory pointer.
      // We have one entry for a decoded VLC code, and one entry for UVLC.
      // Entries are 16 bits each, corresponding to one quad,
      // but since we want to use XMM registers of the SSE family
      // of SIMD; we allocated 16 bytes or more per quad row; that is,
      // the width is no smaller than 16 bytes (or 8 entries), and the
      // height is 512 quads
      // Each VLC entry contains, in the following order, starting
      // from MSB
      // e_k (4bits), e_1 (4bits), rho (4bits), useless for step 2 (4bits)
      // Each entry in UVLC contains u_q
      // One extra row to handle the case of SPP propagating downwards
      // when codeblock width is 4
      // We need an extra two entries (one inf and one u_q) beyond
      // the last column.
      // If the block width is 4 (2 quads), then we use sstr of 8
      // (enough for 4 quads). If width is 8 (4 quads) we use
      // sstr is 16 (enough for 8 quads). For a width of 16 (8
      // quads), we use 24 (enough for 12 quads).
      ui32 sstr = ((width + 2u) + 7u) & ~7u; // multiples of 8

#ifdef __MINGW64__
      ui16 scratch[8 * 513] = {0};
#else
      ui16 scratch[8 * 513];
      step1_zero_scratch(scratch, height, sstr);
#endif

      assert((stride & 0x3) == 0);

      // The cleanup pass is decoded in two steps; in step one,
      // the VLC and MEL segments are decoded, generating a record that
      // has 2 bytes per quad. The 2 bytes contain, u, rho, e^1 & e^k.
      // This information should be sufficient for the next step.
      // In step 2, we decode the MagSgn segment.

      // step 1: decode VLC and MEL segments into scratch
      decode_cb_step1_vlc(scratch, coded_data, lcup, scup, width, height, sstr);

      return decode_cb_after_step1(scratch, decoded_data, coded_data,
                                   missing_msbs, num_passes, lengths1,
                                   lengths2, width, height, stride, sstr,
                                   lcup, scup, stripe_causal);
    }

    //************************************************************************/
    /** @brief Whether a codeblock can take the path that overlaps codeblocks,
     *  which leaves out the cases ojph_decode_codeblock_avx2 warns about or
     *  rejects; it also finds the codeblock's lcup and scup
     */
    static bool cb_chainable(const decode_cb32_args& cb, int& lcup, int& scup)
    {
      if (cb.num_passes == 0 || cb.num_passes > 3)
        return false;
      if (cb.num_passes > 1 && cb.lengths2 == 0)
        return false;
      if (cb.missing_msbs > 28 || cb.lengths1 < 2)
        return false;
      lcup = (int)cb.lengths1;
      scup = (((int)cb.coded_data[lcup-1]) << 4) + (cb.coded_data[lcup-2] & 0xF);
      return scup >= 2 && scup <= lcup && scup <= 4079;
    }

    //************************************************************************/
    /** @brief Step-1 for a whole codeblock, begun with step1_begin; a
     *  fixed_width of 0 takes the width from the argument
     */
    template <ui32 fixed_width, bool sparse>
    OJPH_FORCE_INLINE
    void step1_rows(step1_buffers& b, step1_state& s, ui16* scratch,
                    ui32 cb_width, ui32 height)
    {
      const ui32 width = fixed_width ? fixed_width : cb_width;
      const ui32 sstr = ((width + 2u) + 7u) & ~7u;
      step1_initial_row(b, s, scratch, width);
      for (ui32 y = 2; y < height; y += 2)
      {
        ui32 c_q = 0;
        ui16 *sp = scratch + (y >> 1) * sstr;
        step1_above_context(sp, width, sstr);
        for (ui32 x = 0; x < width; sp += 4)
          step1_quad_pair<sparse>(b, s, sp, c_q, x, width);
        sp[0] = sp[1] = 0;
      }
    }

    //************************************************************************/
    /** @brief Step-2 of one codeblock, with step-1 of the next, of the same
     *  size, in the same loop
     *
     *  Step 1 is a serial chain of scalar table lookups; step 2 is vector
     *  work bounded by shuffles; a core runs the two side by side when they
     *  come in the same loop, two quad pairs of step 1 for each four quads
     *  of step 2 (one for each two on the 32-bit path).
     *
     *  The width is a template argument for the common 64-sample width,
     *  which leaves the loop the registers its bounds and offsets would
     *  take; a width of 0 takes it from s2.
     *
     *  @param [in,out] s2 holds the step-2 state of the codeblock begun
     *  @param [in]     b1 holds the step-1 buffers of the next codeblock,
     *                  begun with step1_begin
     */
    template <bool use16, ui32 fixed_width, bool sparse>
    OJPH_FORCE_INLINE
    void step2_with_step1(step2_state& s2, step1_buffers& b1,
                          step1_state& s1, ui16* next_scratch)
    {
      const ui32 width = fixed_width ? fixed_width : s2.width;
      const ui32 height = s2.height;
      const ui32 sstr = fixed_width ? ((fixed_width + 2u) + 7u) & ~7u : s2.sstr;
      step1_initial_row(b1, s1, next_scratch, width);
      step2_first_row<use16, fixed_width>(s2);
      for (ui32 y = 2; y < height; y += 2)
      {
        ui16 *sp = next_scratch + (y >> 1) * sstr;
        step1_above_context(sp, width, sstr);
        // once step 2 fails, its result is false and what it goes on to
        // write is never used; reads stay within its de-stuffed buffer
        ui32 c_q = 0, x1 = 0;
        if (s2.sparse && step2_row_is_empty<fixed_width>(
              s2.scratch + (y >> 1) * sstr, width)) {
          step2_empty_row<use16, fixed_width>(s2, y);
          for (; x1 < width; sp += 4)
            step1_quad_pair<sparse>(b1, s1, sp, c_q, x1, width);
          sp[0] = sp[1] = 0;
          continue;
        }
        step2_row_prep<use16, fixed_width>(s2, y);
        for (ui32 x = 0; x < width; x += step2_columns<use16>())
        {
          step2_iteration<use16>(s2, y, x);
          if (x1 < width) {
            step1_quad_pair<sparse>(b1, s1, sp, c_q, x1, width);
            sp += 4;
          }
          if (use16 && x1 < width) {
            step1_quad_pair<sparse>(b1, s1, sp, c_q, x1, width);
            sp += 4;
          }
        }
        sp[0] = sp[1] = 0;
      }
    }

    //************************************************************************/
    void ojph_decode_codeblocks_avx2(const decode_cb32_args* cbs, ui32 count,
                                     bool* results)
    {
      // the scratch of the codeblock whose step 1 is done and step 2 is not,
      // and the scratch of the next
#ifdef __MINGW64__
      ui16 scratch[2][8 * 513] = {{0}};
#else
      ui16 scratch[2][8 * 513];
#endif
      step1_buffers b1;
      step2_state s2;

      // the codeblock whose step 1 is done and step 2 is not, if any
      bool pending = false;
      ui32 pi = 0, pslot = 0;
      int plcup = 0, pscup = 0;

      auto begin_pending_step2 = [&](ui32 sstr) -> bool {
        const decode_cb32_args& cb = cbs[pi];
        bool use16 = cb.missing_msbs + 2 < 16;
        if (use16)
          step2_begin<true>(s2, scratch[pslot], cb.decoded_data, cb.coded_data,
                            cb.width, cb.height, cb.stride, sstr,
                            30 - cb.missing_msbs, cb.missing_msbs + 2,
                            plcup, pscup);
        else
          step2_begin<false>(s2, scratch[pslot], cb.decoded_data, cb.coded_data,
                             cb.width, cb.height, cb.stride, sstr,
                             30 - cb.missing_msbs, cb.missing_msbs + 2,
                             plcup, pscup);
        return use16;
      };
      auto finish_pending = [&](bool step2_done) {
        const decode_cb32_args& cb = cbs[pi];
        ui32 sstr = ((cb.width + 2u) + 7u) & ~7u;
        if (!step2_done) {
          bool use16 = begin_pending_step2(sstr);
          if (cb.width == 64 && use16)
            step2_decode<true, 64>(s2);
          else if (cb.width == 64)
            step2_decode<false, 64>(s2);
          else if (use16)
            step2_decode<true>(s2);
          else
            step2_decode<false>(s2);
        }
        results[pi] = s2.ok;
        if (s2.ok && cb.num_passes > 1)
          decode_cb_spp_mrp(scratch[pslot], cb.decoded_data, cb.coded_data,
                            cb.width, cb.height, cb.stride, sstr,
                            30 - cb.missing_msbs, cb.num_passes, cb.lengths1,
                            cb.lengths2, cb.stripe_causal);
        pending = false;
      };

      for (ui32 i = 0; i < count; ++i)
      {
        const decode_cb32_args& cb = cbs[i];
        assert((cb.stride & 0x3) == 0);
        if (i + 1 < count)
        {
          const char* next = (const char*)cbs[i + 1].coded_data;
          ui32 bytes = cbs[i + 1].lengths1 + cbs[i + 1].lengths2;
          for (ui32 b = 0; b < bytes; b += 64)
            _mm_prefetch(next + b, _MM_HINT_T0);
        }
        int lcup, scup;
        if (!cb_chainable(cb, lcup, scup))
        {
          if (pending)
            finish_pending(false);
          results[i] = ojph_decode_codeblock_avx2(cb.coded_data,
            cb.decoded_data, cb.missing_msbs, cb.num_passes, cb.lengths1,
            cb.lengths2, cb.width, cb.height, cb.stride, cb.stripe_causal);
          continue;
        }

        ui32 sstr = ((cb.width + 2u) + 7u) & ~7u; // multiples of 8
        if (pending && (cbs[pi].width != cb.width
                        || cbs[pi].height != cb.height))
          finish_pending(false);

        ui32 slot = pending ? 1 - pslot : 0;
#ifndef __MINGW64__
        step1_zero_scratch(scratch[slot], cb.height, sstr);
#else
        memset(scratch[slot], 0, sizeof(scratch[slot]));
#endif
        step1_state s1;
        step1_begin(b1, s1, cb.coded_data, lcup, scup);
        s1.sparse = cb_is_sparse(lcup, cb.width, cb.height);
        if (pending)
        {
          bool use16 = begin_pending_step2(sstr);
          // the step 1 loops of sparse codeblocks are their own instances,
          // so the skip they take costs the others nothing
          if (s1.sparse) {
            if (cb.width == 64 && use16)
              step2_with_step1<true, 64, true>(s2, b1, s1, scratch[slot]);
            else if (cb.width == 64)
              step2_with_step1<false, 64, true>(s2, b1, s1, scratch[slot]);
            else if (use16)
              step2_with_step1<true, 0, true>(s2, b1, s1, scratch[slot]);
            else
              step2_with_step1<false, 0, true>(s2, b1, s1, scratch[slot]);
          }
          else {
            if (cb.width == 64 && use16)
              step2_with_step1<true, 64, false>(s2, b1, s1, scratch[slot]);
            else if (cb.width == 64)
              step2_with_step1<false, 64, false>(s2, b1, s1, scratch[slot]);
            else if (use16)
              step2_with_step1<true, 0, false>(s2, b1, s1, scratch[slot]);
            else
              step2_with_step1<false, 0, false>(s2, b1, s1, scratch[slot]);
          }
          finish_pending(true);
        }
        else if (cb.width == 64 && s1.sparse)
          step1_rows<64, true>(b1, s1, scratch[slot], cb.width, cb.height);
        else if (cb.width == 64)
          step1_rows<64, false>(b1, s1, scratch[slot], cb.width, cb.height);
        else if (s1.sparse)
          step1_rows<0, true>(b1, s1, scratch[slot], cb.width, cb.height);
        else
          step1_rows<0, false>(b1, s1, scratch[slot], cb.width, cb.height);
        pending = true;
        pi = i;
        pslot = slot;
        plcup = lcup;
        pscup = scup;
      }
      if (pending)
        finish_pending(false);
    }

  } // namespace OJPH_BLOCK_DECODER_NS

#ifdef OJPH_BLOCK_DECODER_AVX512
    bool ojph_decode_codeblock_avx512(ui8* coded_data, ui32* decoded_data,
                                      ui32 missing_msbs, ui32 num_passes,
                                      ui32 lengths1, ui32 lengths2,
                                      ui32 width, ui32 height, ui32 stride,
                                      bool stripe_causal)
#else
    bool ojph_decode_codeblock_avx2(ui8* coded_data, ui32* decoded_data,
                                    ui32 missing_msbs, ui32 num_passes,
                                    ui32 lengths1, ui32 lengths2,
                                    ui32 width, ui32 height, ui32 stride,
                                    bool stripe_causal)
#endif
    {
      return OJPH_BLOCK_DECODER_NS::ojph_decode_codeblock_avx2(coded_data,
        decoded_data, missing_msbs, num_passes, lengths1, lengths2, width,
        height, stride, stripe_causal);
    }

#ifdef OJPH_BLOCK_DECODER_AVX512
    void ojph_decode_codeblocks_avx512(const decode_cb32_args* cbs,
                                       ui32 count, bool* results)
#else
    void ojph_decode_codeblocks_avx2(const decode_cb32_args* cbs, ui32 count,
                                     bool* results)
#endif
    {
      OJPH_BLOCK_DECODER_NS::ojph_decode_codeblocks_avx2(cbs, count, results);
    }

  }
}

#endif
