//***************************************************************************/
// This software is released under the 2-Clause BSD license, included
// below.
//
// Copyright (c) Mark Harfouche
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
// File: test_encoder_conformance.cpp
// Author: Mark Harfouche
// Date: 24 December 2026
//***************************************************************************/

// What the encoder writes in the packet headers and in the CAP and QCD marker
// segments must follow ISO/IEC 15444-1 and ISO/IEC 15444-15, also where the
// decoder reaches the same samples without it.

#include <algorithm>
#include <cstdint>
#include <cstdlib>
#include <string>
#include <vector>

#include "ojph_mem.h"
#include "ojph_file.h"
#include "ojph_codestream.h"
#include "ojph_params.h"
#include "gtest/gtest.h"

namespace {

typedef std::vector<ojph::ui8> bytes;

// qstep < 0 selects reversible coding
static bytes encode(const std::vector<ojph::si32>& image, ojph::ui32 width,
                    ojph::ui32 height, ojph::ui32 bit_depth,
                    ojph::ui32 num_decomps, float qstep)
{
  ojph::mem_outfile file;
  file.open();
  ojph::codestream codestream;
  ojph::param_siz siz = codestream.access_siz();
  siz.set_image_extent(ojph::point(width, height));
  siz.set_num_components(1);
  siz.set_component(0, ojph::point(1, 1), bit_depth, false);
  ojph::param_cod cod = codestream.access_cod();
  cod.set_num_decomposition(num_decomps);
  cod.set_reversible(qstep < 0.0f);
  if (qstep >= 0.0f)
    codestream.access_qcd().set_irrev_quant(qstep);
  codestream.set_planar(false);
  codestream.write_headers(&file);
  ojph::ui32 comp;
  ojph::line_buf* line = codestream.exchange(NULL, comp);
  for (ojph::ui32 y = 0; y < height; ++y)
  {
    std::copy_n(image.data() + (size_t)y * width, width, line->i32);
    line = codestream.exchange(line, comp);
  }
  codestream.flush();
  bytes data(file.get_data(), file.get_data() + file.get_used_size());
  codestream.close();
  return data;
}

static ojph::ui32 read_u16(const bytes& data, size_t i)
{
  return ((ojph::ui32)data[i] << 8) | data[i + 1];
}

// Position of a main header marker, or of the first SOD
static size_t find_marker(const bytes& data, ojph::ui32 marker)
{
  size_t i = 2; // skip SOC
  while (read_u16(data, i) != marker)
    i += 2 + read_u16(data, i + 2);
  return i;
}

} // namespace

///////////////////////////////////////////////////////////////////////////////
// ISO/IEC 15444-1, B.10.2: a tag tree node is the minimum of the nodes below
// it. With 3 x 2 codeblocks the right node of the middle level has only the
// two codeblocks of column 2 below it.
TEST(TestEncoderConformance, TagTreeNodeIsTheMinimumOfItsChildren) {
  const ojph::ui32 width = 192, height = 128;
  std::vector<ojph::si32> image((size_t)width * height, 128);
  for (ojph::ui32 y = 64; y < height; ++y) // only codeblock (0, 1) has data
    for (ojph::ui32 x = 0; x < 64; ++x)
      image[(size_t)y * width + x] = (ojph::si32)((y * 64 + x) % 256);
  bytes data = encode(image, width, height, 8, 0, -1.0f);

  size_t packet = find_marker(data, 0xFF93) + 2;
  std::string bits;
  for (size_t i = 0; i < 17; ++i)
    bits += ((data[packet + i / 8] >> (7 - i % 8)) & 1) ? '1' : '0';
  EXPECT_EQ(bits,
    "1"           // the packet is not empty
    "110"         // codeblock (0, 0): top node, left node, not included
    "0"           // codeblock (1, 0): not included
    "0"           // codeblock (2, 0): nothing below the right node is included
    "1"           // codeblock (0, 1): included
    "1100000001"  // its zero bit-planes: 0 at the top and left nodes, then 7
  );
}

///////////////////////////////////////////////////////////////////////////////
// The exponent of a step size has 5 bits (ISO/IEC 15444-1, Table A.30), and
// Ccap15 must bound the magnitudes of every subband (ISO/IEC 15444-15, A.3.7
// and 8.7.3).
TEST(TestEncoderConformance, FineStepSizesFitTheMarkerSegments) {
  const ojph::ui32 width = 64, height = 64;
  std::vector<ojph::si32> image((size_t)width * height);
  for (size_t i = 0; i < image.size(); ++i)
    image[i] = (ojph::si32)(((i * 2654435761u) >> 16) & 0xFFFF);

  struct { ojph::ui32 num_decomps; float qstep; } cases[] = {
    { 13, 1.0f / 65536.0f }, { 14, 1.0f / 65536.0f }, { 17, 1.0f / 65536.0f },
    { 32, 1.0f / 65536.0f }, { 5, 1e-9f }, { 5, 0.0f }
  };
  for (const auto& c : cases)
  {
    SCOPED_TRACE(testing::Message() << c.num_decomps << " decompositions, step "
                                    << c.qstep);
    bytes data = encode(image, width, height, 16, c.num_decomps, c.qstep);

    ojph::si32 P = data[find_marker(data, 0xFF50) + 9] & 0x1F;
    ojph::si32 B = P == 0 ? 8 : P < 20 ? P + 8 : P < 31 ? 4 * (P - 19) + 27 : 74;
    size_t qcd = find_marker(data, 0xFF5C);
    ojph::si32 guard_bits = data[qcd + 4] >> 5;
    ojph::si32 previous = 32;
    for (ojph::ui32 s = 0; s < 1 + 3 * c.num_decomps; ++s)
    {
      ojph::si32 exponent = (ojph::si32)read_u16(data, qcd + 5 + 2 * s) >> 11;
      ojph::si32 level = (ojph::si32)(c.num_decomps - (s ? (s - 1) / 3 : 0));
      EXPECT_LE(exponent + guard_bits - 1, std::min(31, B + level - 1))
        << "subband " << s;
      if (s % 3 == 0) // LL, then HH of each level: coarser and coarser steps
      {
        EXPECT_LE(exponent, previous) << "subband " << s;
        previous = exponent;
      }
    }

    ojph::mem_infile infile;
    infile.open(data.data(), data.size());
    ojph::codestream codestream;
    codestream.read_headers(&infile);
    codestream.create();
    ojph::si32 largest_error = 0;
    for (ojph::ui32 y = 0; y < height; ++y)
    {
      ojph::ui32 comp;
      ojph::line_buf* line = codestream.pull(comp);
      for (ojph::ui32 x = 0; x < width; ++x)
        largest_error = std::max(largest_error,
          std::abs(line->i32[x] - image[(size_t)y * width + x]));
    }
    codestream.close();
    EXPECT_LE(largest_error, 1);
  }
}
