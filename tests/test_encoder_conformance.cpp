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
