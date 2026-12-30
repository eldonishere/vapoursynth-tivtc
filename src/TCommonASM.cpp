/*
**   Helper methods for TIVTC and TDeint
**
**
**   Copyright (C) 2004-2007 Kevin Stone, additional work (C) 2020 pinterf
**
**   This program is free software; you can redistribute it and/or modify
**   it under the terms of the GNU General Public License as published by
**   the Free Software Foundation; either version 2 of the License, or
**   (at your option) any later version.
**
**   This program is distributed in the hope that it will be useful,
**   but WITHOUT ANY WARRANTY; without even the implied warranty of
**   MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
**   GNU General Public License for more details.
**
**   You should have received a copy of the GNU General Public License
**   along with this program; if not, write to the Free Software
**   Foundation, Inc., 59 Temple Place, Suite 330, Boston, MA  02111-1307  USA
*/

#include "TCommonASM.h"
#include <algorithm>
#include <array>
#include <vector>




template<typename pixel_t>
void buildABSDiffMask_c(const uint8_t* __restrict prvp, const uint8_t* __restrict nxtp,
  uint8_t* __restrict dstp, ptrdiff_t prv_pitch, ptrdiff_t nxt_pitch, ptrdiff_t dst_pitch, int width, int height)
{
  if (width <= 0)
    return;

  for (int y = 0; y < height; ++y)
  {
    const pixel_t *p1 = reinterpret_cast<const pixel_t*>(prvp);
    const pixel_t *p2 = reinterpret_cast<const pixel_t*>(nxtp);
    pixel_t *d = reinterpret_cast<pixel_t*>(dstp);
    for (int x = 0; x < width; x++)
      d[x] = (pixel_t)std::abs((int)p1[x] - (int)p2[x]);
    prvp += prv_pitch;
    nxtp += nxt_pitch;
    dstp += dst_pitch;
  }
}

template<typename pixel_t>
void do_buildABSDiffMask(const uint8_t* prvp, const uint8_t* nxtp, uint8_t* tbuffer,
  ptrdiff_t prv_pitch, ptrdiff_t nxt_pitch, ptrdiff_t tpitch, int width, int height)
{
  buildABSDiffMask_c<pixel_t>(prvp, nxtp, tbuffer, prv_pitch, nxt_pitch, tpitch, width, height);
}
// instantiate
template void do_buildABSDiffMask<uint8_t>(const uint8_t* prvp, const uint8_t* nxtp, uint8_t* tbuffer,
  ptrdiff_t prv_pitch, ptrdiff_t nxt_pitch, ptrdiff_t tpitch, int width, int height);
template void do_buildABSDiffMask<uint16_t>(const uint8_t* prvp, const uint8_t* nxtp, uint8_t* tbuffer,
  ptrdiff_t prv_pitch, ptrdiff_t nxt_pitch, ptrdiff_t tpitch, int width, int height);


template<typename pixel_t>
void do_buildABSDiffMask2(const uint8_t* prvp, const uint8_t* nxtp, uint8_t* dstp,
  ptrdiff_t prv_pitch, ptrdiff_t nxt_pitch, ptrdiff_t dst_pitch, int width, int height, int bits_per_pixel)
{
  buildABSDiffMask2_c<pixel_t>(prvp, nxtp, dstp, prv_pitch, nxt_pitch, dst_pitch, width, height, bits_per_pixel);
}
// instantiate
template void do_buildABSDiffMask2<uint8_t>(const uint8_t* prvp, const uint8_t* nxtp, uint8_t* dstp,
  ptrdiff_t prv_pitch, ptrdiff_t nxt_pitch, ptrdiff_t dst_pitch, int width, int height, int bits_per_pixel);
template void do_buildABSDiffMask2<uint16_t>(const uint8_t* prvp, const uint8_t* nxtp, uint8_t* dstp,
  ptrdiff_t prv_pitch, ptrdiff_t nxt_pitch, ptrdiff_t dst_pitch, int width, int height, int bits_per_pixel);

// Finally this is common for TFM and TDeint, planar (luma, luma+chroma))
// This C code replaces some thousand line of copy pasted original inline asm lines
// (plus handles 10+bits)

// Bit-parallel combing-map analysis. Each threshold test is evaluated for 64 columns at a
// time with bitsets; the per-pixel result only takes a few branchless bitwise operations.
template<typename pixel_t, int bits_per_pixel>
void AnalyzeDiffMask_Planar(uint8_t* __restrict dstp, ptrdiff_t dst_pitch, const uint8_t* __restrict tbuffer8, ptrdiff_t tpitch, int Width, int Height)
{
  tpitch /= sizeof(pixel_t);
  const pixel_t* __restrict tbuffer = reinterpret_cast<const pixel_t*>(tbuffer8);

  const int rows = Height >> 1;
  const int lasty = 2 * rows - 4;
  const int lastyy = 2 * rows - 6;
  const int words = (Width + 63) >> 6;
  const int t3 = 3 << (bits_per_pixel - 8);
  const int t19 = 19 << (bits_per_pixel - 8);

  std::vector<uint64_t> smallBits((size_t)rows * words);
  std::vector<uint64_t> highBits((size_t)rows * words);
  for (int r = 0; r < rows; ++r)
  {
    const pixel_t *row = tbuffer + (size_t)r * tpitch;
    uint64_t *sm = smallBits.data() + (size_t)r * words;
    uint64_t *hi = highBits.data() + (size_t)r * words;
    for (int w = 0; w < words; ++w)
    {
      const int base = w << 6;
      const int end = std::min(base + 64, Width);
      uint64_t smv = 0, hiv = 0;
      for (int x = base; x < end; ++x)
      {
        const int v = row[x];
        const uint64_t bit = uint64_t(1) << (x - base);
        if (v <= t3) smv |= bit;
        if (v > t19) hiv |= bit;
      }
      sm[w] = smv;
      hi[w] = hiv;
    }
  }

  std::vector<uint64_t> winBits((size_t)rows * words);
  std::vector<uint8_t> winBuilt(rows, 0);

  auto shifted = [words](const uint64_t *b, int w, int delta) -> uint64_t {
    if (delta > 0)
    {
      uint64_t v = b[w] >> delta;
      if (w + 1 < words) v |= b[w + 1] << (64 - delta);
      return v;
    }
    if (delta < 0)
    {
      const int s = -delta;
      uint64_t v = b[w] << s;
      if (w > 0) v |= b[w - 1] >> (64 - s);
      return v;
    }
    return b[w];
  };

  auto ensureWin = [&](int r) {
    if (winBuilt[r]) return;
    winBuilt[r] = 1;
    const uint64_t *hi = highBits.data() + (size_t)r * words;
    uint64_t *win = winBits.data() + (size_t)r * words;
    for (int w = 0; w < words; ++w)
    {
      uint64_t v = hi[w];
      for (int d = 1; d <= 4; ++d)
        v |= shifted(hi, w, d) | shifted(hi, w, -d);
      win[w] = v;
    }
  };

  static const auto expand8 = []() {
    std::array<uint64_t, 256> t{};
    for (int m = 0; m < 256; ++m)
    {
      uint64_t v = 0;
      for (int k = 0; k < 8; ++k)
        if (m & (1 << k))
          v |= uint64_t(1) << (8 * k);
      t[m] = v;
    }
    return t;
  }();

  for (int y = 2; y <= lasty; y += 2)
  {
    const int r = y >> 1;
    ensureWin(r - 1);
    ensureWin(r + 1);
    if (r >= 2) ensureWin(r - 2);
    if (r <= rows - 3) ensureWin(r + 2);

    const uint64_t *smDp = smallBits.data() + (size_t)r * words;
    const uint64_t *smDpp = smallBits.data() + (size_t)(r - 1) * words;
    const uint64_t *smDpn = smallBits.data() + (size_t)(r + 1) * words;
    const uint64_t *hiDp = highBits.data() + (size_t)r * words;
    const uint64_t *hiDpp = highBits.data() + (size_t)(r - 1) * words;
    const uint64_t *hiDpn = highBits.data() + (size_t)(r + 1) * words;
    const uint64_t *winDpp = winBits.data() + (size_t)(r - 1) * words;
    const uint64_t *winDpn = winBits.data() + (size_t)(r + 1) * words;
    const uint64_t *winDppp = r >= 2 ? winBits.data() + (size_t)(r - 2) * words : nullptr;
    const uint64_t *winDpnn = r <= rows - 3 ? winBits.data() + (size_t)(r + 2) * words : nullptr;

    for (int w = 0; w < words; ++w)
    {
      const int base = w << 6;
      uint64_t valid = ~uint64_t(0);
      if ((w << 6) + 64 > Width)
      {
        const int rem = Width - base;
        valid = rem >= 64 ? ~uint64_t(0) : ((uint64_t(1) << rem) - 1);
      }
      if (w == 0) valid &= ~uint64_t(1);
      const int lastBit = (Width - 1) - base;
      if (lastBit >= 0 && lastBit < 64) valid &= ~(uint64_t(1) << lastBit);

      const uint64_t sdp = smDp[w];
      const uint64_t sdpp = smDpp[w];
      const uint64_t sdpn = smDpn[w];
      const uint64_t allNeighborsSmall =
        shifted(smDp, w, -1) & shifted(smDp, w, 1) &
        shifted(smDpp, w, -1) & sdpp & shifted(smDpp, w, 1) &
        shifted(smDpn, w, -1) & sdpn & shifted(smDpn, w, 1);
      const uint64_t C = (~sdp) & (~allNeighborsSmall) & valid;
      const uint64_t hdp = hiDp[w];
      const uint64_t D = C & hdp;

      uint64_t b0 = 0, b1 = 0, b2 = 0, b3 = 0;
      auto addMask = [&](uint64_t m) {
        uint64_t c = m;
        uint64_t t = b0 ^ c; c = b0 & c; b0 = t;
        t = b1 ^ c; c = b1 & c; b1 = t;
        t = b2 ^ c; c = b2 & c; b2 = t;
        b3 ^= c;
      };
      const uint64_t hdpp_m = shifted(hiDpp, w, -1);
      const uint64_t hdpp_0 = hiDpp[w];
      const uint64_t hdpp_p = shifted(hiDpp, w, 1);
      const uint64_t hdp_m = shifted(hiDp, w, -1);
      const uint64_t hdp_p = shifted(hiDp, w, 1);
      const uint64_t hdpn_m = shifted(hiDpn, w, -1);
      const uint64_t hdpn_0 = hiDpn[w];
      const uint64_t hdpn_p = shifted(hiDpn, w, 1);
      addMask(hdpp_m); addMask(hdpp_0); addMask(hdpp_p);
      addMask(hdp_m); addMask(hdp_p);
      addMask(hdpn_m); addMask(hdpn_0); addMask(hdpn_p);

      const uint64_t ge3 = b3 | b2 | (b1 & b0);
      const uint64_t ge5 = b3 | (b2 & (b1 | b0));
      const uint64_t anyDpp = hdpp_m | hdpp_0 | hdpp_p;
      const uint64_t anyDpn = hdpn_m | hdpn_0 | hdpn_p;
      const uint64_t upper = anyDpp | winDpp[w];
      const uint64_t lower = anyDpn | winDpn[w];
      const uint64_t upper2 = winDppp ? winDppp[w] : 0;
      const uint64_t lower2 = winDpnn ? winDpnn[w] : 0;

      const uint64_t add2cond = (upper & (lower | upper2)) | (~upper & lower & lower2);
      const uint64_t deep = D & ge3;
      const uint64_t out3 = deep & add2cond;
      const uint64_t out5 = deep & ~add2cond & ge5;

      for (int off = 0; off < 64; off += 8)
      {
        const int px = base + off;
        if (px >= Width) break;
        const uint8_t c8 = (uint8_t)(C >> off);
        const uint8_t o3 = (uint8_t)(out3 >> off);
        const uint8_t o5 = (uint8_t)(out5 >> off);
        const uint64_t v = expand8[c8] | (expand8[o3] << 1) | (expand8[o5] << 2);
        const int n = std::min(8, Width - px);
        memcpy(dstp + px, &v, n);
      }
    }
    dstp += dst_pitch;
  }
}
// instantiate
template void AnalyzeDiffMask_Planar<uint8_t,8>(uint8_t* __restrict dstp, ptrdiff_t dst_pitch, const uint8_t* __restrict tbuffer8, ptrdiff_t tpitch, int Width, int Height);
template void AnalyzeDiffMask_Planar<uint16_t, 10>(uint8_t* __restrict dstp, ptrdiff_t dst_pitch, const uint8_t* __restrict tbuffer8, ptrdiff_t tpitch, int Width, int Height);
template void AnalyzeDiffMask_Planar<uint16_t, 12>(uint8_t* __restrict dstp, ptrdiff_t dst_pitch, const uint8_t* __restrict tbuffer8, ptrdiff_t tpitch, int Width, int Height);
template void AnalyzeDiffMask_Planar<uint16_t, 14>(uint8_t* __restrict dstp, ptrdiff_t dst_pitch, const uint8_t* __restrict tbuffer8, ptrdiff_t tpitch, int Width, int Height);
template void AnalyzeDiffMask_Planar<uint16_t, 16>(uint8_t* __restrict dstp, ptrdiff_t dst_pitch, const uint8_t* __restrict tbuffer8, ptrdiff_t tpitch, int Width, int Height);

// HBD ready
template<typename pixel_t>
void buildABSDiffMask2_c(const uint8_t* __restrict prvp, const uint8_t* __restrict nxtp,
  uint8_t* __restrict dstp, ptrdiff_t prv_pitch, ptrdiff_t nxt_pitch, ptrdiff_t dst_pitch, int width, int height, int bits_per_pixel)
{
  if (width <= 0)
    return;

  const int Const19 = 19 << (bits_per_pixel - 8);
  const int Const3 = 3 << (bits_per_pixel - 8);
  for (int y = 0; y < height; ++y)
  {
    const pixel_t *p1 = reinterpret_cast<const pixel_t *>(prvp);
    const pixel_t *p2 = reinterpret_cast<const pixel_t *>(nxtp);
    for (int x = 0; x < width; ++x)
    {
      const int diff = std::abs((int)p1[x] - (int)p2[x]);
      dstp[x] = (uint8_t)(diff > Const19 ? 3 : (diff > Const3 ? 1 : 0));
    }
    prvp += prv_pitch;
    nxtp += nxt_pitch;
    dstp += dst_pitch;
  }
}





template<typename pixel_t>
void check_combing_c(const pixel_t* __restrict srcp, uint8_t* __restrict cmkp, int width, int height, ptrdiff_t src_pitch, ptrdiff_t cmk_pitch, int cthresh)
{
  // cthresh is scaled to actual bit depth.
  // The four neighbouring rows are addressed off srcp rather than tracked as their own pointers:
  // one induction variable per row instead of five, and x86 addresses them for free.
  const int cthresh6 = cthresh * 6;
  // no luma masking
  for (int y = 0; y < height; ++y)
  {
    const pixel_t *__restrict upp = srcp - src_pitch;
    const pixel_t *__restrict dn = srcp + src_pitch;
    const pixel_t *__restrict upp2 = srcp - src_pitch * 2;
    const pixel_t *__restrict dn2 = srcp + src_pitch * 2;
    for (int x = 0; x < width; ++x)
    {
      const int sFirst = (int)srcp[x] - (int)upp[x];
      const int sSecond = (int)srcp[x] - (int)dn[x];
      const int edge = ((sFirst > cthresh) & (sSecond > cthresh)) |
        ((sFirst < -cthresh) & (sSecond < -cthresh));
      const int comb = (int)upp2[x] + ((int)srcp[x] << 2) + (int)dn2[x]
        - 3 * ((int)upp[x] + (int)dn[x]);
      cmkp[x] = (uint8_t)(-(edge & (std::abs(comb) > cthresh6)));
    }
    srcp += src_pitch;
    cmkp += cmk_pitch;
  }
}
// instantiate
template void check_combing_c<uint8_t>(const uint8_t* srcp, uint8_t* __restrict cmkp, int width, int height, ptrdiff_t src_pitch, ptrdiff_t cmk_pitch, int cthresh);
template void check_combing_c<uint16_t>(const uint16_t* srcp, uint8_t* __restrict cmkp, int width, int height, ptrdiff_t src_pitch, ptrdiff_t cmk_pitch, int cthresh);

template<typename pixel_t, typename safeint_t>
void check_combing_c_Metric1(const pixel_t* __restrict srcp, uint8_t* __restrict cmkp, int width, int height, ptrdiff_t src_pitch, ptrdiff_t cmk_pitch, safeint_t cthreshsq)
{
  // cthresh is scaled to actual bit depth
  for (int y = 0; y < height; ++y)
  {
    const pixel_t *__restrict upp = srcp - src_pitch;
    const pixel_t *__restrict dn = srcp + src_pitch;
    for (int x = 0; x < width; ++x)
    {
      const int cond = (safeint_t)(srcp[x] - upp[x]) * (safeint_t)(srcp[x] - dn[x]) > cthreshsq;
      cmkp[x] = (uint8_t)(-cond);
    }
    srcp += src_pitch;
    cmkp += cmk_pitch;
  }
}
// instantiate
template void check_combing_c_Metric1<uint8_t, int>(const uint8_t* srcp, uint8_t* __restrict cmkp, int width, int height, ptrdiff_t src_pitch, ptrdiff_t cmk_pitch, int cthreshsq);
template void check_combing_c_Metric1<uint16_t, int64_t>(const uint16_t* srcp, uint8_t* __restrict cmkp, int width, int height, ptrdiff_t src_pitch, ptrdiff_t cmk_pitch, int64_t cthreshsq);













// instantiate for 8x8

void copyFrame(VSFrame *dst, const VSFrame *src, const VSAPI *vsapi)
{
  // bit depth independent
    const VSVideoFormat *format = vsapi->getVideoFrameFormat(src);
  const int np = format->numPlanes;
  for (int b = 0; b < np; ++b)
  {
    const int plane = b;
    vsh::bitblt(vsapi->getWritePtr(dst, plane), vsapi->getStride(dst, plane), vsapi->getReadPtr(src, plane),
      vsapi->getStride(src, plane), vsapi->getFrameWidth(src, plane) * format->bytesPerSample, vsapi->getFrameHeight(src, plane));
  }
}

// fast blend routine for 50:50 case
// instantiate

template<typename pixel_t>
void blend_5050_c(uint8_t* __restrict dstp, const uint8_t* srcp1, const uint8_t* srcp2, int width, int height, ptrdiff_t dst_pitch, ptrdiff_t src1_pitch, ptrdiff_t src2_pitch)
{
  for (int y = 0; y < height; ++y)
  {
    for (int x = 0; x < width; ++x)
      reinterpret_cast<pixel_t*>(dstp)[x] = (reinterpret_cast<const pixel_t*>(srcp1)[x] + reinterpret_cast<const pixel_t*>(srcp2)[x] + 1) >> 1;
    srcp1 += src1_pitch;
    srcp2 += src2_pitch;
    dstp += dst_pitch;
  }
}

// instantiate
template void blend_5050_c<uint8_t>(uint8_t* dstp, const uint8_t* srcp1, const uint8_t* srcp2, int width, int height, ptrdiff_t dst_pitch, ptrdiff_t src1_pitch, ptrdiff_t src2_pitch);
template void blend_5050_c<uint16_t>(uint8_t* dstp, const uint8_t* srcp1, const uint8_t* srcp2, int width, int height, ptrdiff_t dst_pitch, ptrdiff_t src1_pitch, ptrdiff_t src2_pitch);

// like HandleChromaCombing in TDeinterlace
// used by isCombedTIVTC as well
// mask only, no hbd needed
template<int planarType>
void do_FillCombedPlanarUpdateCmaskByUV(uint8_t* cmkp, uint8_t* cmkpU, uint8_t* cmkpV, int Width, int Height, ptrdiff_t cmk_pitch, ptrdiff_t cmk_pitchUV)
{
  // 420 only
  uint8_t* cmkpn = cmkp + cmk_pitch;
  uint8_t* cmkpp = cmkp - cmk_pitch;
  uint8_t* cmkpnn = cmkpn + cmk_pitch;

  uint8_t* cmkppU = cmkpU - cmk_pitchUV;
  uint8_t* cmkpnU = cmkpU + cmk_pitchUV;

  uint8_t* cmkppV = cmkpV - cmk_pitchUV;
  uint8_t* cmkpnV = cmkpV + cmk_pitchUV;
  for (int y = 1; y < Height - 1; ++y)
  {
    if (planarType == 420) {
      cmkp += cmk_pitch * 2;
      cmkpn += cmk_pitch * 2;
      cmkpp += cmk_pitch * 2;
      cmkpnn += cmk_pitch * 2;
    }
    else {
      cmkp += cmk_pitch;
    }
    cmkppV += cmk_pitchUV;
    cmkpV += cmk_pitchUV;
    cmkpnV += cmk_pitchUV;
    cmkppU += cmk_pitchUV;
    cmkpU += cmk_pitchUV;
    cmkpnU += cmk_pitchUV;
    for (int x = 1; x < Width - 1; ++x)
    {
      if (
        (cmkpV[x] == 0xFF &&
          (cmkpV[x - 1] == 0xFF || cmkpV[x + 1] == 0xFF ||
            cmkppV[x - 1] == 0xFF || cmkppV[x] == 0xFF || cmkppV[x + 1] == 0xFF ||
            cmkpnV[x - 1] == 0xFF || cmkpnV[x] == 0xFF || cmkpnV[x + 1] == 0xFF
            )
          ) ||
        (cmkpU[x] == 0xFF &&
          (cmkpU[x - 1] == 0xFF || cmkpU[x + 1] == 0xFF ||
            cmkppU[x - 1] == 0xFF || cmkppU[x] == 0xFF || cmkppU[x + 1] == 0xFF ||
            cmkpnU[x - 1] == 0xFF || cmkpnU[x] == 0xFF || cmkpnU[x + 1] == 0xFF
            )
          )
        )
      {
        if (planarType == 420) {
          ((uint16_t*)cmkp)[x] = (uint16_t)0xFFFF;
          ((uint16_t*)cmkpn)[x] = (uint16_t)0xFFFF;
          if (y & 1)
            ((uint16_t*)cmkpp)[x] = (uint16_t)0xFFFF;
          else
            ((uint16_t*)cmkpnn)[x] = (uint16_t)0xFFFF;
        }
        else if (planarType == 422) {
          ((uint16_t*)cmkp)[x] = (uint16_t)0xFFFF;
        }
        else if (planarType == 444) {
          cmkp[x] = 0xFF;
        }
        else if (planarType == 411) {
          ((uint32_t*)cmkp)[x] = (uint32_t)0xFFFFFFFF;
        }
      }
    }
  }
}

template void do_FillCombedPlanarUpdateCmaskByUV<411>(uint8_t* cmkp, uint8_t* cmkpU, uint8_t* cmkpV, int Width, int Height, ptrdiff_t cmk_pitch, ptrdiff_t cmk_pitchUV);
template void do_FillCombedPlanarUpdateCmaskByUV<420>(uint8_t* cmkp, uint8_t* cmkpU, uint8_t* cmkpV, int Width, int Height, ptrdiff_t cmk_pitch, ptrdiff_t cmk_pitchUV);
template void do_FillCombedPlanarUpdateCmaskByUV<422>(uint8_t* cmkp, uint8_t* cmkpU, uint8_t* cmkpV, int Width, int Height, ptrdiff_t cmk_pitch, ptrdiff_t cmk_pitchUV);
template void do_FillCombedPlanarUpdateCmaskByUV<444>(uint8_t* cmkp, uint8_t* cmkpU, uint8_t* cmkpV, int Width, int Height, ptrdiff_t cmk_pitch, ptrdiff_t cmk_pitchUV);

