/*
**                    TIVTC for AviSynth 2.6 interface
**
**   TIVTC includes a field matching filter (TFM) and a decimation
**   filter (TDecimate) which can be used together to achieve an
**   IVTC or for other uses. TIVTC supports 8-16 bit planar YUV
**   (4:4:4, 4:2:2 and 4:2:0).
**
**   Copyright (C) 2004-2008 Kevin Stone, additional work (C) 2020 pinterf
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

#include <cstring>
#include <memory>
#include "TFM.h"
#include "TFMPP.h"
#include "TCommonASM.h"


const VSFrame *TFMPP::GetFrame(int n, int activationReason, VSFrameContext *frameCtx, VSCore *core)
{
  if (n < 0) n = 0;
  else if (n > nfrms) n = nfrms;

  if (activationReason == arInitial) {
      vsapi->requestFrameFilter(n, child, frameCtx);
      return nullptr;
  } else if (activationReason != arAllFramesReady) {
      return nullptr;
  }

  bool combed;
  int fieldSrc, field;
  const VSFrame *src = vsapi->getFrameFilter(n, child, frameCtx);
  getProperties(src, fieldSrc, combed);
  if (!combed)
  {
    return src;
  }

  getSetOvr(n);

  // Clean frames are returned immediately above, so neighbouring TFM frames (needed only by
  // the motion-adaptive PP modes) and clip2 frame n (used only when post-processing) are not
  // requested until a frame is known to be combed. Returning nullptr with pending requests
  // makes the core call us again once they are ready, and avoids evaluating clip2 and the
  // two extra TFM frames for every clean frame in the clip.
  const bool needNeighbours = PP > 4;
  const VSFrame *prv = nullptr;
  const VSFrame *nxt = nullptr;
  const VSFrame *frame2 = nullptr;
  bool requested = false;
  if (needNeighbours)
  {
    const int prvN = std::max(0, n - 1);
    const int nxtN = std::min(n + 1, nfrms);
    prv = vsapi->getFrameFilter(prvN, child, frameCtx);
    if (!prv)
    {
      vsapi->requestFrameFilter(prvN, child, frameCtx);
      requested = true;
    }
    nxt = vsapi->getFrameFilter(nxtN, child, frameCtx);
    if (!nxt)
    {
      vsapi->requestFrameFilter(nxtN, child, frameCtx);
      requested = true;
    }
  }
  if (uC2)
  {
    frame2 = vsapi->getFrameFilter(n, clip2, frameCtx);
    if (!frame2)
    {
      vsapi->requestFrameFilter(n, clip2, frameCtx);
      requested = true;
    }
  }
  if (requested)
  {
    if (prv) vsapi->freeFrame(prv);
    if (nxt) vsapi->freeFrame(nxt);
    if (frame2) vsapi->freeFrame(frame2);
    vsapi->freeFrame(src);
    return nullptr;
  }

  VSFrame *dst;
  if (PP > 4)
  {
    int use = 0;

    getProperties(prv, field, combed);
    if (!combed && field != -1 && n != 0) ++use;
    getProperties(nxt, field, combed);
    if (!combed && field != -1 && n != nfrms) use += 2;
    if (use > 0)
    {
      dst = vsapi->newVideoFrame(&vi->format, vi->width, vi->height, src, core);
      buildMotionMask(prv, src, nxt, mmask, use);
      if (uC2)
        maskClip2(src, frame2, mmask, dst);
      else
      {
        if (PP == 5)
          BlendDeint(src, mmask, dst, false);
        else
        {
          if (PP == 6)
          {
            copyField(dst, src, fieldSrc);
            CubicDeint(src, mmask, dst, false, fieldSrc);
          }
          else
          {
            copyFrame(dst, src, vsapi);
            elaDeint(dst, mmask, src, false, fieldSrc);
          }
        }
      }
    }
    else
    {
      if (uC2)
      {
        // With no display text there is nothing to attach to the frame, so hand the clip2
        // frame straight through instead of making a shallow copy of it.
        if (!display)
        {
          vsapi->freeFrame(prv);
          vsapi->freeFrame(nxt);
          vsapi->freeFrame(src);
          return frame2;
        }
        dst = vsapi->copyFrame(frame2, core);
      }
      else
      {
        dst = vsapi->newVideoFrame(&vi->format, vi->width, vi->height, src, core);
        if (PP == 5) 
          BlendDeint(src, mmask, dst, true);
        else
        {
          if (PP == 6)
          {
            copyField(dst, src, fieldSrc);
            CubicDeint(src, mmask, dst, true, fieldSrc);
          }
          else
          {
            copyFrame(dst, src, vsapi);
            elaDeint(dst, mmask, src, true, fieldSrc);
          }
        }
      }
    }
    vsapi->freeFrame(prv);
    vsapi->freeFrame(nxt);
  }
  else
  {
    // PP <= 4
    if (uC2)
    {
      if (!display)
      {
        vsapi->freeFrame(src);
        return frame2;
      }
      dst = vsapi->copyFrame(frame2, core);
    }
    else
    {
      dst = vsapi->newVideoFrame(&vi->format, vi->width, vi->height, src, core);
      if (PP == 2)
        BlendDeint(src, mmask, dst, true);
      else
      {
        if (PP == 3)
        {
          copyField(dst, src, fieldSrc);
          CubicDeint(src, mmask, dst, true, fieldSrc);
        }
        else
        {
          copyFrame(dst, src, vsapi);
          elaDeint(dst, mmask, src, true, fieldSrc);
        }
      }
    }
  }
  vsapi->freeFrame(src);
  if (uC2) vsapi->freeFrame(frame2);
  if (display) writeDisplay(dst, n, fieldSrc);
  return dst;
}

void TFMPP::buildMotionMask(const VSFrame *prv, const VSFrame *src, const VSFrame *nxt,
  VSFrame *mask, int use) const
{
  if (vi->format.bytesPerSample == 1)
    buildMotionMask_core<uint8_t>(prv, src, nxt, mask, use);
  else
    buildMotionMask_core<uint16_t>(prv, src, nxt, mask, use);
}

template<typename pixel_t>
void TFMPP::buildMotionMask_core(const VSFrame *prv, const VSFrame *src, const VSFrame *nxt,
  VSFrame* mask, int use) const
{

  const int np = vi->format.numPlanes;
  for (int b = 0; b < np; ++b)
  {
    const int plane = b;
    const pixel_t *__restrict prvpp = reinterpret_cast<const pixel_t *>(vsapi->getReadPtr(prv, plane));
    const ptrdiff_t prv_pitch = vsapi->getStride(prv, plane) / sizeof(pixel_t);

    const pixel_t *__restrict srcpp = reinterpret_cast<const pixel_t*>(vsapi->getReadPtr(src, plane));
    const ptrdiff_t src_pitch = vsapi->getStride(src, plane) / sizeof(pixel_t);
    
    const int width = vsapi->getFrameWidth(src, plane);
    const int height = vsapi->getFrameHeight(src, plane);


    const pixel_t *__restrict nxtpp = reinterpret_cast<const pixel_t*>(vsapi->getReadPtr(nxt, plane));
    const ptrdiff_t nxt_pitch = vsapi->getStride(nxt, plane) / sizeof(pixel_t);

    uint8_t *__restrict maskw = vsapi->getWritePtr(mask, b);
    const ptrdiff_t msk_pitch = vsapi->getStride(mask, b);

    maskw += msk_pitch;
    
    const int mthresh_scaled = mthresh << (vi->format.bitsPerSample - 8);

    if (use == 1)
    {
      memset(maskw - msk_pitch, 0xFF, msk_pitch*height);
      for (int y = 1; y < height - 1; ++y)
      {
        const pixel_t *__restrict p0 = prvpp;
        const pixel_t *__restrict p1 = prvpp + prv_pitch;
        const pixel_t *__restrict p2 = prvpp + 2 * prv_pitch;
        const pixel_t *__restrict s0 = srcpp;
        const pixel_t *__restrict s1 = srcpp + src_pitch;
        const pixel_t *__restrict s2 = srcpp + 2 * src_pitch;
        for (int x = 0; x < width; ++x)
        {
          const int d0 = std::abs((int)p0[x] - (int)s0[x]);
          const int d1 = std::abs((int)p1[x] - (int)s1[x]);
          const int d2 = std::abs((int)p2[x] - (int)s2[x]);
          maskw[x] = (d0 > mthresh_scaled || d1 > mthresh_scaled || d2 > mthresh_scaled) ? 0xFF : 0;
        }
        prvpp += prv_pitch;
        srcpp += src_pitch;
        maskw += msk_pitch;
      }
    }
    else if (use == 2)
    {
      memset(maskw - msk_pitch, 0xFF, msk_pitch*height);
      for (int y = 1; y < height - 1; ++y)
      {
        const pixel_t *__restrict n0p = nxtpp;
        const pixel_t *__restrict n1 = nxtpp + nxt_pitch;
        const pixel_t *__restrict n2p = nxtpp + 2 * nxt_pitch;
        const pixel_t *__restrict s0 = srcpp;
        const pixel_t *__restrict s1 = srcpp + src_pitch;
        const pixel_t *__restrict s2 = srcpp + 2 * src_pitch;
        for (int x = 0; x < width; ++x)
        {
          const int d0 = std::abs((int)n0p[x] - (int)s0[x]);
          const int d1 = std::abs((int)n1[x] - (int)s1[x]);
          const int d2 = std::abs((int)n2p[x] - (int)s2[x]);
          maskw[x] = (d0 > mthresh_scaled || d1 > mthresh_scaled || d2 > mthresh_scaled) ? 0xFF : 0;
        }
        srcpp += src_pitch;
        nxtpp += nxt_pitch;
        maskw += msk_pitch;
      }
    }
    else
    {
      // use not 1 or 2
      memset(maskw - msk_pitch, 0xFF, msk_pitch*height);
      for (int y = 1; y < height - 1; ++y)
      {
        const pixel_t *__restrict p0p = prvpp;
        const pixel_t *__restrict pc = prvpp + prv_pitch;
        const pixel_t *__restrict p2p = prvpp + 2 * prv_pitch;
        const pixel_t *__restrict n0p = nxtpp;
        const pixel_t *__restrict nc = nxtpp + nxt_pitch;
        const pixel_t *__restrict n2p = nxtpp + 2 * nxt_pitch;
        const pixel_t *__restrict s0 = srcpp;
        const pixel_t *__restrict sc = srcpp + src_pitch;
        const pixel_t *__restrict s2 = srcpp + 2 * src_pitch;
        for (int x = 0; x < width; ++x)
        {
          const bool a = std::abs((int)p0p[x] - (int)s0[x]) > mthresh_scaled;
          const bool b = std::abs((int)n0p[x] - (int)s0[x]) > mthresh_scaled;
          const bool c = std::abs((int)pc[x] - (int)sc[x]) > mthresh_scaled;
          const bool d = std::abs((int)nc[x] - (int)sc[x]) > mthresh_scaled;
          const bool e = std::abs((int)p2p[x] - (int)s2[x]) > mthresh_scaled;
          const bool f = std::abs((int)n2p[x] - (int)s2[x]) > mthresh_scaled;
          maskw[x] = ((c && (b || d || f)) ||
            (d && (a || c || e)) ||
            (a && e && (b || f)) ||
            ((a || e) && b && f)) ? 0xFF : 0;
        }
        prvpp += prv_pitch;
        srcpp += src_pitch;
        nxtpp += nxt_pitch;
        maskw += msk_pitch;
      }
    }
  }

    denoisePlanar(mask);
    if (vi->format.subSamplingW == 1 && vi->format.subSamplingH == 1)
      linkPlanar<420>(mask);
    else if (vi->format.subSamplingW == 1 && vi->format.subSamplingH == 0)
      linkPlanar<422>(mask);
    else if (vi->format.subSamplingW == 0 && vi->format.subSamplingH == 0)
      linkPlanar<444>(mask);
    else if (vi->format.subSamplingW == 2 && vi->format.subSamplingH == 0)
      linkPlanar<411>(mask);
}




// not the same as in TDeint. Here 0xFF instead of 0x3C

// mask-only no need HBD here
// Differences
// TFMPP::denoisePlanar: const VSFrame, 0xFF, TDeinterlace:PVideoFrame 0x3C
void TFMPP::denoisePlanar(VSFrame *mask) const
{
  const int np = vsapi->getVideoFrameFormat(mask)->numPlanes;
  for (int b = 0; b < np; ++b)
  {
    uint8_t *base = vsapi->getWritePtr(mask, b);
    const ptrdiff_t msk_pitch = vsapi->getStride(mask, b);
    const int Height = vsapi->getFrameHeight(mask, b);
    const int Width = vsapi->getFrameWidth(mask, b);
    std::vector<uint8_t> rowCopy(Width);
    for (int y = 1; y < Height - 1; ++y)
    {
      const uint8_t *__restrict orig = rowCopy.data();
      uint8_t *__restrict cur = base + y * msk_pitch;
      memcpy(rowCopy.data(), cur, Width);
      const uint8_t *__restrict prev = base + (y - 1) * msk_pitch;
      const uint8_t *__restrict next = base + (y + 1) * msk_pitch;
      for (int x = 1; x < Width - 1; ++x)
      {
        // Mask values are only 0 or 0xFF, so clearing an isolated set pixel is just
        // center & (OR of its eight neighbours), with no branches. A set neighbour is
        // never cleared while adjacent to this pixel, so the row copy gives the same
        // result as the original left-to-right in-place update and can be vectorised.
        cur[x] = orig[x] & (prev[x - 1] | prev[x] | prev[x + 1] |
          orig[x - 1] | orig[x + 1] |
          next[x - 1] | next[x] | next[x + 1]);
      }
    }
  }
}

template<int planarType>
void TFMPP::linkPlanar(VSFrame* mask) const
{
  uint8_t* maskpY = vsapi->getWritePtr(mask, 0);
  uint8_t* maskpV = vsapi->getWritePtr(mask, 1);
  uint8_t* maskpU = vsapi->getWritePtr(mask, 2);
  const ptrdiff_t mask_pitchY = vsapi->getStride(mask, 0);
  const ptrdiff_t mask_pitchUV = vsapi->getStride(mask, 2);
  const int HeightUV = vsapi->getFrameHeight(mask, 2);
  const int WidthUV = vsapi->getFrameWidth(mask, 2);

  if constexpr (planarType == 420) 
  {
    uint8_t* maskppY = maskpY - mask_pitchY; // prev Y use at 420
    uint8_t* maskpnY = maskpY + mask_pitchY; // next Y
    uint8_t* maskpnnY = maskpY + 2 * mask_pitchY; // nextnextY used at 420
    for (int y = 1; y < HeightUV - 1; ++y)
    {
      maskppY = maskpnY; // prev = next
      maskpY = maskpnnY; // current = nextnext
      maskpnY += mask_pitchY * 2; // YV12 vertical subsampling
      maskpnnY += mask_pitchY * 2;
      maskpV += mask_pitchUV;
      maskpU += mask_pitchUV;
      for (int x = 0; x < WidthUV; ++x)
      {
        if ((((unsigned short*)maskpY)[x] == (unsigned short)0xFFFF) &&
          (((unsigned short*)maskpnY)[x] == (unsigned short)0xFFFF) &&
          (((y & 1) && (((unsigned short*)maskppY)[x] == (unsigned short)0xFFFF)) ||
            (!(y & 1) && (((unsigned short*)maskpnnY)[x] == (unsigned short)0xFFFF))))
        {
          maskpV[x] = maskpU[x] = 0xFF;
        }
      }
    }
  }
  else { // 422 444 411
    for (int y = 1; y < HeightUV - 1; ++y)
    {
      maskpY += mask_pitchY;
      maskpV += mask_pitchUV;
      maskpU += mask_pitchUV;
      for (int x = 0; x < WidthUV; ++x)
      {
        if constexpr (planarType == 422) {
          if (((unsigned short*)maskpY)[x] == (unsigned short)0xFFFF) // horizontal subsampling
          {
            maskpV[x] = maskpU[x] = 0xFF;
          }
        }
        else if constexpr (planarType == 444) {
          if (maskpY[x] == 0xFF)
          {
            maskpV[x] = maskpU[x] = 0xFF;
          }
        }
        else if constexpr (planarType == 411) {
          if (((uint32_t*)maskpY)[x] == (uint32_t)0xFFFFFFFF) // horizontal subsampling
          {
            maskpV[x] = maskpU[x] = 0xFF;
          }
        }
      }
    }
  }
}

void TFMPP::BlendDeint(const VSFrame *src, const VSFrame* mask, VSFrame *dst,
  bool nomask) const
{
  if (vi->format.bitsPerSample == 8)
    BlendDeint_core<uint8_t>(src, mask, dst, nomask);
  else
    BlendDeint_core<uint16_t>(src, mask, dst, nomask);
}

template<typename pixel_t>
void TFMPP::BlendDeint_core(const VSFrame *src, const VSFrame* mask, VSFrame *dst,
  bool nomask) const
{

  const int np = vi->format.numPlanes;

  for (int b = 0; b < np; ++b)
  {
    const int plane = b;
    const pixel_t *srcp = reinterpret_cast<const pixel_t *>(vsapi->getReadPtr(src, plane));
    const ptrdiff_t src_pitch = vsapi->getStride(src, plane) / sizeof(pixel_t);

    const int width = vsapi->getFrameWidth(src, plane);
    const int height = vsapi->getFrameHeight(src, plane);

    const pixel_t* srcpp = srcp - src_pitch;
    const pixel_t* srcpn = srcp + src_pitch;

    pixel_t *dstp = reinterpret_cast<pixel_t*>(vsapi->getWritePtr(dst, plane));
    const ptrdiff_t dst_pitch = vsapi->getStride(dst, plane) / sizeof(pixel_t);

    const uint8_t *maskp = vsapi->getReadPtr(mask, b);
    const ptrdiff_t msk_pitch = vsapi->getStride(mask, b);
    
    // top line
    for (int x = 0; x < width; ++x)
      dstp[x] = (srcp[x] + srcpn[x] + 1) >> 1;
    srcpp += src_pitch;
    srcp += src_pitch;
    srcpn += src_pitch;
    dstp += dst_pitch;
    maskp += msk_pitch;
    const int lines_to_process = height - 2;
    if (nomask)
    {
      blendDeintMask_C<pixel_t, false>(srcp, dstp, nullptr, src_pitch, dst_pitch, 0, width, lines_to_process);
    }
    else
    {
      // with mask
      blendDeintMask_C<pixel_t, true>(srcp, dstp, maskp, src_pitch, dst_pitch, msk_pitch, width, lines_to_process);
    }
    srcpp += src_pitch * lines_to_process;
    srcp += src_pitch * lines_to_process;
    // srcpn += src_pitch * lines_to_process; // no forther use
    // maskp += msk_pitch * lines_to_process; // no further use
    dstp += dst_pitch * lines_to_process;
    // bottom line
    for (int x = 0; x < width; ++x)
      dstp[x] = (srcpp[x] + srcp[x] + 1) >> 1;
  }
}




template<typename pixel_t, bool with_mask>
void blendDeintMask_C(const pixel_t* srcp, pixel_t* dstp,
  const uint8_t* maskp, ptrdiff_t src_pitch, ptrdiff_t dst_pitch, ptrdiff_t msk_pitch,
  int width, int height)
{
  while (height--) {
    const pixel_t* srcpp = srcp - src_pitch;
    const pixel_t* srcpn = srcp + src_pitch;
    for (int x = 0; x < width; ++x)
    {
      if (!with_mask || (with_mask && maskp[x] == 0xFF))
        dstp[x] = (srcpp[x] + (srcp[x] << 1) + srcpn[x] + 2) >> 2;
      else
        dstp[x] = srcp[x];
    }
    srcp += src_pitch;
    dstp += dst_pitch;
    if constexpr (with_mask)
      maskp += msk_pitch;
  }
}

void TFMPP::CubicDeint(const VSFrame *src, const VSFrame *mask, VSFrame *dst, bool nomask,
  int field) const
{
    switch (vi->format.bitsPerSample) {
    case 8: CubicDeint_core<uint8_t, 8>(src, mask, dst, nomask, field); break;
    case 10: CubicDeint_core<uint16_t, 10>(src, mask, dst, nomask, field); break;
    case 12: CubicDeint_core<uint16_t, 12>(src, mask, dst, nomask, field); break;
    case 14: CubicDeint_core<uint16_t, 14>(src, mask, dst, nomask, field); break;
    case 16: CubicDeint_core<uint16_t, 16>(src, mask, dst, nomask, field); break;
    }
}

template<typename pixel_t, int bits_per_pixel>
void TFMPP::CubicDeint_core(const VSFrame *src, const VSFrame* mask, VSFrame *dst, bool nomask,
  int field) const
{

  const int np = vi->format.numPlanes;

  for (int b = 0; b < np; ++b)
  {
    const int plane = b;

    const pixel_t *srcp = reinterpret_cast<const pixel_t *>(vsapi->getReadPtr(src, plane));
    // !! yes, double;
    const ptrdiff_t src_pitch = vsapi->getStride(src, plane) * 2 / sizeof(pixel_t);

    const int width = vsapi->getFrameWidth(src, plane);
    const int rowsize = width * sizeof(pixel_t);
    const int height = vsapi->getFrameHeight(src, plane);

    pixel_t *dstp = reinterpret_cast<pixel_t*>(vsapi->getWritePtr(dst, plane));
    const ptrdiff_t dst_pitch = (vsapi->getStride(dst, plane) << 1) / sizeof(pixel_t);

    const uint8_t *maskp = vsapi->getReadPtr(mask, b);
    const ptrdiff_t msk_pitch = vsapi->getStride(mask, b) << 1;
    
    srcp += (src_pitch >> 1)*(3 - field);
    dstp += (dst_pitch >> 1)*(2 - field);
    maskp += (msk_pitch >> 1)*(2 - field);

    const pixel_t *srcpp = srcp - src_pitch;
    const pixel_t *srcppp = srcpp - src_pitch;
    const pixel_t* srcpn = srcp + src_pitch;
    const pixel_t*srcr = srcp - (src_pitch >> 1);

    // top orphan
    if (field == 0)
      vsh::bitblt(vsapi->getWritePtr(dst, plane), (dst_pitch >> 1) * sizeof(pixel_t),
        vsapi->getReadPtr(src, plane) + (src_pitch >> 1) * sizeof(pixel_t), (src_pitch >> 1) * sizeof(pixel_t), rowsize, 1);
    
    if (nomask)
    {
      // top
      for (int x = 0; x < width; ++x)
        dstp[x] = (srcp[x] + srcpp[x] + 1) >> 1;
      srcppp += src_pitch;
      srcpp += src_pitch;
      srcp += src_pitch;
      srcpn += src_pitch;
      dstp += dst_pitch;
      // middle
      const int lines_to_process = height / 2 - 3;
      cubicDeintMask_C<pixel_t, bits_per_pixel, false>(srcp, dstp, nullptr, src_pitch, dst_pitch, 0, width, lines_to_process);
      srcppp += src_pitch * lines_to_process;
      srcpp += src_pitch * lines_to_process;
      srcp += src_pitch * lines_to_process;
      srcpn += src_pitch * lines_to_process;
      dstp += dst_pitch * lines_to_process;
      // bottom
      for (int x = 0; x < width; ++x)
        dstp[x] = (srcp[x] + srcpp[x] + 1) >> 1;
    }
    else
    {
      // with mask
      // top
      for (int x = 0; x < width; ++x)
      {
        if (maskp[x] == 0xFF)
          dstp[x] = (srcp[x] + srcpp[x] + 1) >> 1;
        else dstp[x] = srcr[x];
      }
      srcppp += src_pitch;
      srcpp += src_pitch;
      srcr += src_pitch;
      srcp += src_pitch;
      srcpn += src_pitch;
      maskp += msk_pitch;
      dstp += dst_pitch;
      // middle
      const int lines_to_process = height / 2 - 3;
      cubicDeintMask_C<pixel_t, bits_per_pixel, true>(srcp, dstp, maskp, src_pitch, dst_pitch, msk_pitch, width, lines_to_process);
      srcppp += src_pitch * lines_to_process;
      srcpp += src_pitch * lines_to_process;
      srcr += src_pitch * lines_to_process;
      srcp += src_pitch * lines_to_process;
      srcpn += src_pitch * lines_to_process;
      maskp += msk_pitch * lines_to_process;
      dstp += dst_pitch * lines_to_process;
      // bottom
      for (int x = 0; x < width; ++x)
      {
        if (maskp[x] == 0xFF)
          dstp[x] = (srcp[x] + srcpp[x] + 1) >> 1;
        else
          dstp[x] = srcr[x];
      }
    }
    // bottom orphan
    if (field == 1)
      vsh::bitblt(vsapi->getWritePtr(dst, plane) + (height - 1)*(dst_pitch >> 1) * sizeof(pixel_t), (dst_pitch >> 1) * sizeof(pixel_t),
        vsapi->getReadPtr(src, plane) + (height - 2)*(src_pitch >> 1) * sizeof(pixel_t), (src_pitch >> 1) * sizeof(pixel_t), rowsize, 1);
  }
}



template<typename pixel_t, int bits_per_pixel, bool with_mask>
void cubicDeintMask_C(const pixel_t* srcp, pixel_t* dstp,
  const uint8_t* maskp, ptrdiff_t src_pitch, ptrdiff_t dst_pitch, ptrdiff_t msk_pitch,
  int width, int height)
{
  while (height--) {
    const pixel_t* srcppp = srcp - src_pitch * 2;
    const pixel_t* srcpp = srcp - src_pitch;
    const pixel_t* srcpn = srcp + src_pitch;
    const pixel_t* srcr = srcp - (src_pitch >> 1); // came doubled
    for (int x = 0; x < width; ++x)
    {
      if (!with_mask || (with_mask && maskp[x] == 0xFF))
      {
        const int temp = cubicInt<bits_per_pixel>(srcppp[x], srcpp[x], srcp[x], srcpn[x]);
        dstp[x] = temp;
      }
      else 
        dstp[x] = srcr[x];
    }
    srcp += src_pitch;
    dstp += dst_pitch;
    if constexpr (with_mask)
      maskp += msk_pitch;
  }
}


void TFMPP::getProperties(const VSFrame *src, int& field, bool& combed) const
{
    field = -1; combed = false;

    const VSMap *props = vsapi->getFramePropertiesRO(src);

    if (vsapi->mapNumElements(props, PROP_TFMField) == 1)
        field = vsh::int64ToIntS(vsapi->mapGetInt(props, PROP_TFMField, 0, nullptr));

    if (vsapi->mapNumElements(props, PROP_Combed) == 1)
        combed = !!vsapi->mapGetInt(props, PROP_Combed, 0, nullptr);
}

void TFMPP::getSetOvr(int n)
{
  if (setArray.size() == 0) return;
  mthresh = mthresh_origSaved;
  PP = PP_origSaved;
  for (int x = 0; x < (int)setArray.size(); x += 4)
  {
    if (n >= setArray[x + 1] && n <= setArray[x + 2])
    {
      if (setArray[x] == 'P') PP = setArray[x + 3]; // P
      else if (setArray[x] == 'M') mthresh = setArray[x + 3]; // M
    }
  }
}

// Effective PP for frame n: base PP with any matching 'P' override from the ovr file
// applied, WITHOUT mutating member state. Used by arInitial so the frames it requests
// match what arAllFramesReady (via getSetOvr) will actually consume for frame n.
int TFMPP::getEffectivePP(int n) const
{
  int pp = PP_origSaved;
  for (int x = 0; x < (int)setArray.size(); x += 4)
  {
    if (n >= setArray[x + 1] && n <= setArray[x + 2] && setArray[x] == 'P') // P override
      pp = setArray[x + 3];
  }
  return pp;
}

void TFMPP::copyField(VSFrame *dst, const VSFrame *src, int field) const
{
  // bit depth independent
    const VSVideoFormat *format = vsapi->getVideoFrameFormat(src);
  const int np = format->numPlanes;

  for (int b = 0; b < np; ++b)
  {
    const int plane = b;
    const ptrdiff_t dst_pitch = vsapi->getStride(dst, plane);
    const ptrdiff_t src_pitch = vsapi->getStride(src, plane);
    uint8_t *dstp = vsapi->getWritePtr(dst, plane);
    const uint8_t *srcp = vsapi->getReadPtr(src, plane);
    const int width = vsapi->getFrameWidth(src, plane);
    const int height = vsapi->getFrameHeight(src, plane);
    if (field == 0)
      vsh::bitblt(dstp, dst_pitch, srcp + src_pitch,
        src_pitch, width * format->bytesPerSample, 1);
    vsh::bitblt(dstp + dst_pitch *(1 - field),
      dst_pitch * 2, srcp + src_pitch *(1 - field),
      src_pitch * 2, width * format->bytesPerSample, height >> 1);
    if (field == 1)
      vsh::bitblt(dstp + dst_pitch *(height - 1),
        dst_pitch, srcp + src_pitch *(height - 2),
        src_pitch, width * format->bytesPerSample, 1);
  }
}

void TFMPP::writeDisplay(VSFrame *dst, int n, int field) const
{

    std::string text = "TFMPP " VERSION " by tritical\n";

  text += std::format("field = {}  PP = {}  mthresh = {} ", field, PP, mthresh);

  text += std::format("frame: {}  (COMBED - DEINTERLACED)! ", n);

  VSMap *props = vsapi->getFramePropertiesRW(dst);
  vsapi->mapSetData(props, PROP_TFMDisplay, text.c_str(), (int)text.size(), dtUtf8, maReplace);
}

void TFMPP::elaDeint(VSFrame *dst, const VSFrame* mask, const VSFrame *src, bool nomask, int field) const
{
    switch (vi->format.bitsPerSample) {
    case 8: elaDeintPlanar<uint8_t, 8>(dst, mask, src, nomask, field); break;
    case 10: elaDeintPlanar<uint16_t, 10>(dst, mask, src, nomask, field); break;
    case 12: elaDeintPlanar<uint16_t, 12>(dst, mask, src, nomask, field); break;
    case 14: elaDeintPlanar<uint16_t, 14>(dst, mask, src, nomask, field); break;
    case 16: elaDeintPlanar<uint16_t, 16>(dst, mask, src, nomask, field); break;
    }
}

// totally different from TDeinterlace ELADeintPlanar
template<typename pixel_t, int bits_per_pixel>
void TFMPP::elaDeintPlanar(VSFrame *dst, const VSFrame *mask, const VSFrame *src, bool nomask, int field) const
{
  const pixel_t *srcpY = reinterpret_cast<const pixel_t *>(vsapi->getReadPtr(src, 0));
  const pixel_t *srcpV = reinterpret_cast<const pixel_t*>(vsapi->getReadPtr(src, 2));
  const pixel_t *srcpU = reinterpret_cast<const pixel_t*>(vsapi->getReadPtr(src, 1));
  ptrdiff_t src_pitchY = vsapi->getStride(src, 0) / sizeof(pixel_t);
  ptrdiff_t src_pitchUV = vsapi->getStride(src, 2) / sizeof(pixel_t);
  
  const int WidthY = vsapi->getFrameWidth(src, 0);
  const int WidthUV = vsapi->getFrameWidth(src, 2);
  const int HeightY = vsapi->getFrameHeight(src, 0);
  const int HeightUV = vsapi->getFrameHeight(src, 2);
  
  pixel_t *__restrict dstpY = reinterpret_cast<pixel_t*>(vsapi->getWritePtr(dst, 0));
  pixel_t *__restrict dstpV = reinterpret_cast<pixel_t*>(vsapi->getWritePtr(dst, 2));
  pixel_t *__restrict dstpU = reinterpret_cast<pixel_t*>(vsapi->getWritePtr(dst, 1));
  ptrdiff_t dst_pitchY = vsapi->getStride(dst, 0) / sizeof(pixel_t);
  ptrdiff_t dst_pitchUV = vsapi->getStride(dst, 2) / sizeof(pixel_t);

  const uint8_t *maskpY = vsapi->getReadPtr(mask, 0);
  const uint8_t *maskpV = vsapi->getReadPtr(mask, 2);
  const uint8_t *maskpU = vsapi->getReadPtr(mask, 1);
  ptrdiff_t mask_pitchY = vsapi->getStride(mask, 0);
  ptrdiff_t mask_pitchUV = vsapi->getStride(mask, 2);

  srcpY += src_pitchY*(3 - field);
  srcpV += src_pitchUV*(3 - field);
  srcpU += src_pitchUV*(3 - field);
  dstpY += dst_pitchY*(2 - field);
  dstpV += dst_pitchUV*(2 - field);
  dstpU += dst_pitchUV*(2 - field);
  maskpY += mask_pitchY*(2 - field);
  maskpV += mask_pitchUV*(2 - field);
  maskpU += mask_pitchUV*(2 - field);
  src_pitchY <<= 1;
  src_pitchUV <<= 1;
  dst_pitchY <<= 1;
  dst_pitchUV <<= 1;
  mask_pitchY <<= 1;
  mask_pitchUV <<= 1;

  int stopx = WidthY;
  int startxuv = 0;
  int x, y;
  int stopxuv = WidthUV;
  int Iy1, Iy2, Iye;
  int Ix1, Ix2;
  int edgeS1, edgeS2;
  int sum, sumsq;
  int temp, temp1, temp2;
  int minN, maxN;
  double dir1, dir2, dir, dirF;

  constexpr int bitshift_to_8 = (bits_per_pixel - 8);

  auto square = [](int i)
  {
    return i * i;
  };

  for (y = 2 - field; y < HeightY - 1; y += 2)
  {
    for (x = 0; x < stopx; ++x)
    {
      if (nomask || maskpY[x] == 0xFF)
      {
        if (y > 2 && y < HeightY - 3 && x>3 && x < WidthY - 4)
        {
          // stay in safe 32 bit int by using 8 bit normalized data
          Iy1 = (-srcpY[x - 1] - srcpY[x] - srcpY[x] - srcpY[x + 1] + srcpY[x - 1 - 2 * src_pitchY] + srcpY[x - 2 * src_pitchY] + srcpY[x - 2 * src_pitchY] + srcpY[x + 1 - 2 * src_pitchY]) >> bitshift_to_8;
          Iy2 = (-srcpY[x - 1 + src_pitchY] - srcpY[x + src_pitchY] - srcpY[x + src_pitchY] - srcpY[x + 1 + src_pitchY] + srcpY[x - 1 - src_pitchY] + srcpY[x - src_pitchY] + srcpY[x - src_pitchY] + srcpY[x + 1 - src_pitchY]) >> bitshift_to_8;
          Ix1 = (srcpY[x + 1 - 2 * src_pitchY] + srcpY[x + 1 - src_pitchY] + srcpY[x + 1 - src_pitchY] + srcpY[x + 1] - srcpY[x - 1 - 2 * src_pitchY] - srcpY[x - 1 - src_pitchY] - srcpY[x - 1 - src_pitchY] - srcpY[x - 1]) >> bitshift_to_8;
          Ix2 = (srcpY[x + 1 - src_pitchY] + srcpY[x + 1] + srcpY[x + 1] + srcpY[x + 1 + src_pitchY] - srcpY[x - 1 - src_pitchY] - srcpY[x - 1] - srcpY[x - 1] - srcpY[x - 1 + src_pitchY]) >> bitshift_to_8;
          edgeS1 = Ix1 * Ix1 + Iy1 * Iy1;
          edgeS2 = Ix2 * Ix2 + Iy2 * Iy2;
          if (edgeS1 < 1600 && edgeS2 < 1600)
          {
            dstpY[x] = (srcpY[x - src_pitchY] + srcpY[x] + 1) >> 1;
            continue;
          }
          constexpr int Const10 = 10 << bitshift_to_8;
          if (abs(srcpY[x - src_pitchY] - srcpY[x]) < Const10 && (edgeS1 < 1600 || edgeS2 < 1600))
          {
            dstpY[x] = (srcpY[x - src_pitchY] + srcpY[x] + 1) >> 1;
            continue;
          }
          // stay in safe 32 bit int by using 8 bit normalized data
          sum = (srcpY[x - 1 - src_pitchY] + srcpY[x - src_pitchY] + srcpY[x + 1 - src_pitchY] + srcpY[x - 1] + srcpY[x] + srcpY[x + 1]) >> bitshift_to_8;
          sumsq =
            square(srcpY[x - 1 - src_pitchY] >> bitshift_to_8) +
            square(srcpY[x - src_pitchY] >> bitshift_to_8) +
            square(srcpY[x + 1 - src_pitchY] >> bitshift_to_8) +
            square(srcpY[x - 1] >> bitshift_to_8) +
            square(srcpY[x] >> bitshift_to_8) +
            square(srcpY[x + 1] >> bitshift_to_8);
          if (6 * sumsq - square(sum) < 432)
          {
            dstpY[x] = (srcpY[x - src_pitchY] + srcpY[x] + 1) >> 1;
            continue;
          }
          if (Ix1 == 0) dir1 = 3.1415926;
          else
          {
            dir1 = atan(Iy1 / (Ix1*2.0f)) + 1.5707963;
            if (Iy1 >= 0) { if (Ix1 < 0) dir1 += 3.1415927; }
            else { if (Ix1 >= 0) dir1 += 3.1415927; }
            if (dir1 >= 3.1415927) dir1 -= 3.1415927;
          }
          if (Ix2 == 0) dir2 = 3.1415926;
          else
          {
            dir2 = atan(Iy2 / (Ix2*2.0f)) + 1.5707963;
            if (Iy2 >= 0) { if (Ix2 < 0) dir2 += 3.1415927; }
            else { if (Ix2 >= 0) dir2 += 3.1415927; }
            if (dir2 >= 3.1415927) dir2 -= 3.1415927;
          }
          if (fabs(dir1 - dir2) < 0.5)
          {
            if (edgeS1 >= 3600 && edgeS2 >= 3600) dir = (dir1 + dir2) * 0.5;
            else dir = edgeS1 >= edgeS2 ? dir1 : dir2;
          }
          else
          {
            if (edgeS1 >= 5000 && edgeS2 >= 5000)
            {
              // stay in safe 32 bit int by using 8 bit normalized data
              Iye = (-srcpY[x - 1] - srcpY[x] - srcpY[x] - srcpY[x + 1] + srcpY[x - 1 - src_pitchY] + srcpY[x - src_pitchY] + srcpY[x - src_pitchY] + srcpY[x + 1 - src_pitchY]) >> bitshift_to_8;
              if ((Iy1*Iye > 0) && (Iy2*Iye < 0)) dir = dir1;
              else if ((Iy1*Iye < 0) && (Iy2*Iye > 0)) dir = dir2;
              else
              {
                if (abs(Iye - Iy1) <= abs(Iye - Iy2)) dir = dir1;
                else dir = dir2;
              }
            }
            else dir = edgeS1 >= edgeS2 ? dir1 : dir2;
          }
          dirF = 0.5f / tan(dir);
          // dirF is the interpolation direction in half-pixel steps. Rung k blends the two
          // neighbouring offsets k and k+1; from 2.0 to 2.5 the pixel four columns out is taken
          // directly, and past 2.5 the direction is too shallow to trust so a vertical cubic is
          // used instead. The sign of dirF only mirrors the offsets, which is why this used to be
          // two identical five-deep if/else ladders.
          {
            const double aF = dirF >= 0.0 ? dirF : -dirF;
            const int s = dirF >= 0.0 ? 1 : -1;
            if (aF > 2.50f)
            {
              temp1 = temp2 = srcpY[x];
              temp = cubicInt<bits_per_pixel>(srcpY[x - 2 * src_pitchY], srcpY[x - src_pitchY], srcpY[x], srcpY[x + src_pitchY]);
            }
            else if (aF >= 2.0f)
            {
              temp1 = srcpY[x + s * 4 - src_pitchY];
              temp2 = srcpY[x - s * 4];
              temp = (srcpY[x + s * 4 - src_pitchY] + srcpY[x - s * 4] + 1) >> 1;
            }
            else
            {
              const int k = (int)(aF * 2.0);          // 0..3; the multiply by two is exact
              const double w = aF - k * 0.5;
              const double w2 = (k + 1) * 0.5 - aF;
              const int hi = s * (k + 1), lo = s * k;
              temp1 = (int)(w*(srcpY[x + hi - src_pitchY]) + w2*(srcpY[x + lo - src_pitchY]) + 0.5f);
              temp2 = (int)(w*(srcpY[x - hi]) + w2*(srcpY[x - lo]) + 0.5f);
              temp = (int)(w*(srcpY[x + hi - src_pitchY] + srcpY[x - hi]) + w2*(srcpY[x + lo - src_pitchY] + srcpY[x - lo]) + 0.5f);
            }
          }

          constexpr int Const20 = 20 << bitshift_to_8;
          constexpr int Const25 = 25 << bitshift_to_8;
          constexpr int Const60 = 60 << bitshift_to_8;

          minN = std::min(srcpY[x - src_pitchY], srcpY[x]) - Const25;
          maxN = std::max(srcpY[x - src_pitchY], srcpY[x]) + Const25;
          if (abs(temp1 - temp2) > Const20 || abs(srcpY[x - src_pitchY] + srcpY[x] - temp - temp) > Const60 || temp < minN || temp > maxN)
          {
            temp = cubicInt<bits_per_pixel>(srcpY[x - 2 * src_pitchY], srcpY[x - src_pitchY], srcpY[x], srcpY[x + src_pitchY]);
          }
          else {
            // clamp to valid. cubicint clamps O.K.
            constexpr int max_pixel_value = (1 << bits_per_pixel) - 1;
            if (temp > max_pixel_value) temp = max_pixel_value;
            else if (temp < 0) temp = 0;
          }
          dstpY[x] = temp;
        }
        else
        {
          if (y<3 || y>HeightY - 4) dstpY[x] = ((srcpY[x] + srcpY[x - src_pitchY] + 1) >> 1);
          else dstpY[x] = cubicInt<bits_per_pixel>(srcpY[x - 2 * src_pitchY], srcpY[x - src_pitchY], srcpY[x], srcpY[x + src_pitchY]);
        }
      }
    }
  srcpY += src_pitchY;
    maskpY += mask_pitchY;
    dstpY += dst_pitchY;
  }
  for (y = 2 - field; y < HeightUV - 1; y += 2)
  {
    for (x = startxuv; x < stopxuv; ++x)
    {
      if (nomask || maskpV[x] == 0xFF)
      {
        if (y<3 || y>HeightUV - 4) dstpV[x] = ((srcpV[x] + srcpV[x - src_pitchUV] + 1) >> 1);
        else dstpV[x] = cubicInt<bits_per_pixel>(srcpV[x - 2 * src_pitchUV], srcpV[x - src_pitchUV], srcpV[x], srcpV[x + src_pitchUV]);
      }
      if (nomask || maskpU[x] == 0xFF)
      {
        if (y<3 || y>HeightUV - 4) dstpU[x] = ((srcpU[x] + srcpU[x - src_pitchUV] + 1) >> 1);
        else dstpU[x] = cubicInt<bits_per_pixel>(srcpU[x - 2 * src_pitchUV], srcpU[x - src_pitchUV], srcpU[x], srcpU[x + src_pitchUV]);
      }
    }
  srcpV += src_pitchUV;
  srcpU += src_pitchUV;
    maskpV += mask_pitchUV;
    maskpU += mask_pitchUV;
    dstpV += dst_pitchUV;
    dstpU += dst_pitchUV;
  }
}

// hbd ready
void TFMPP::maskClip2(const VSFrame *src, const VSFrame *deint, const VSFrame *mask,
  VSFrame *dst) const
{

  const uint8_t *srcp, *maskp, *dntp;
  uint8_t *dstp;
  ptrdiff_t src_pitch, msk_pitch, dst_pitch, dnt_pitch;

  const int np = vi->format.numPlanes;
  const int pixelsize = vi->format.bytesPerSample;

  for (int b = 0; b < np; ++b)
  {
    const int plane = b;
    srcp = vsapi->getReadPtr(src, plane);
    const int width = vsapi->getFrameWidth(src, plane);
    const int height = vsapi->getFrameHeight(src, plane);
    src_pitch = vsapi->getStride(src, plane);

    maskp = vsapi->getReadPtr(mask, b);
    msk_pitch = vsapi->getStride(mask, b);

    dntp = vsapi->getReadPtr(deint, plane);
    dnt_pitch = vsapi->getStride(deint, plane);
    dstp = vsapi->getWritePtr(dst, plane);
    dst_pitch = vsapi->getStride(dst, plane);

    if (pixelsize == 1)
      maskClip2_C<uint8_t>(srcp, dntp, maskp, dstp, src_pitch, dnt_pitch, msk_pitch, dst_pitch, width, height);
    else if (pixelsize == 2)
      maskClip2_C<uint16_t>(srcp, dntp, maskp, dstp, src_pitch, dnt_pitch, msk_pitch, dst_pitch, width, height);
    else
      return; // n/a no float support
  }
}


template<typename pixel_t>
void maskClip2_C(const uint8_t* srcp, const uint8_t* dntp,
  const uint8_t* maskp, uint8_t* __restrict dstp, ptrdiff_t src_pitch, ptrdiff_t dnt_pitch,
  ptrdiff_t msk_pitch, ptrdiff_t dst_pitch, int width, int height)
{
  // The mask is 8 bits per pixel no matter the format. Uniform stretches (the common case
  // after the motion mask has been denoised) are copied a row/run at a time; mixed chunks
  // use a branchless select so the compiler can vectorise them.
  auto load8 = [](const uint8_t *p) {
    uint64_t v;
    memcpy(&v, p, sizeof(v));
    return v;
  };
  for (int y = 0; y < height; ++y)
  {
    const pixel_t *s = reinterpret_cast<const pixel_t*>(srcp);
    const pixel_t *d = reinterpret_cast<const pixel_t*>(dntp);
    pixel_t *o = reinterpret_cast<pixel_t*>(dstp);

    int x = 0;
    while (x + 8 <= width)
    {
      const uint64_t first = load8(maskp + x);
      if (first == 0 || first == ~uint64_t(0))
      {
        const int start = x;
        x += 8;
        while (x + 8 <= width && load8(maskp + x) == first)
          x += 8;
        const pixel_t *from = first == 0 ? s : d;
        memcpy(o + start, from + start, (size_t)(x - start) * sizeof(pixel_t));
      }
      else
      {
        for (int k = 0; k < 8; ++k)
          o[x + k] = maskp[x + k] == 0xFF ? d[x + k] : s[x + k];
        x += 8;
      }
    }
    for (; x < width; ++x)
      o[x] = maskp[x] == 0xFF ? d[x] : s[x];

    maskp += msk_pitch;
    srcp += src_pitch;
    dntp += dnt_pitch;
    dstp += dst_pitch;
  }
}


// 8 bit only


// Parse the ovr= override file: one pass to count the M/P entries so setArray can be sized,
// then one to fill it. Returns early when the file holds no usable entries (this was a
// `goto emptyovrFM` out of the middle of the constructor).
void TFMPP::parseOvrFile()
{
  if (!ovr.size()) return;

  int w, i = 0, z, b, q, countOvrS;
  char linein[1024], *linep, *linet;
  std::unique_ptr<FILE, decltype (&fclose)> f(nullptr, nullptr);
    if ((f = decltype(f) (tivtc_fopen(ovr.c_str(), "r"), &fclose)) != nullptr)
    {
      countOvrS = 0;
      while (fgets(linein, 1024, f.get()) != nullptr)
      {
        if (isBlankOrCommentLine(linein))
          continue;
        linep = linein;
        while (*linep != 'M' && *linep != 'P' && *linep != 0) linep++;
        if (*linep != 0) ++countOvrS;
      }

      if (countOvrS == 0) return;
      ++countOvrS;
      countOvrS *= 4;
      setArray.resize(countOvrS, 0xffffffff);
      if ((f = decltype(f) (tivtc_fopen(ovr.c_str(), "r"), &fclose)) != nullptr)
      {
        while (fgets(linein, 1024, f.get()) != nullptr)
        {
          if (isBlankOrCommentLine(linein))
            continue;
          linep = linein;
          while (*linep != 0 && *linep != ' ' && *linep != ',') linep++;
          if (*linep == ' ')
          {
            linet = linein;
            while (*linet != 0)
            {
              if (*linet != ' ' && *linet != 10) break;
              linet++;
            }
            if (*linet == 0) { continue; }
            linep++;
            if (*linep == 'M' || *linep == 'P')
            {
              z = -1; // a failed parse must fail the range check below
              sscanf(linein, "%d", &z);
              if (z<0 || z>nfrms)
              {
                throw TIVTCError("TFMPP:  ovr input error (out of range frame #)!");
              }
              linep = linein;
              while (*linep != ' ' && *linep != 0) linep++;
              if (*linep != 0)
              {
                linep++;
                if (*linep == 'P' || *linep == 'M')
                {
                  q = *linep;
                  linep++;
                  linep++;
                  if (*linep == 0) continue;
                  if (sscanf(linep, "%d", &b) != 1) continue;
                  if (q == 'P' && (b < 0 || b > 7))
                  {
                    throw TIVTCError("TFMPP:  ovr input error (bad PP value)!");
                  }
                  else if (q != 80 && q != 77) continue;
                  setArray[i] = q; ++i;
                  setArray[i] = z; ++i;
                  setArray[i] = z; ++i;
                  setArray[i] = b; ++i;
                }
              }
            }
          }
          else if (*linep == ',')
          {
            while (*linep != ' ' && *linep != 0) linep++;
            if (*linep == 0) continue;
            linep++;
            if (*linep == 'P' || *linep == 'M')
            {
              z = -1; w = -1; // ditto, and a partial parse must not leave a stale range end
              sscanf(linein, "%d,%d", &z, &w);
              if (w == 0) w = nfrms;
              if (z<0 || z>nfrms || w<0 || w>nfrms || w < z)
              {
                throw TIVTCError("TFMPP: ovr input error (invalid frame range)!");
              }
              linep = linein;
              while (*linep != ' ' && *linep != 0) linep++;
              if (*linep != 0)
              {
                linep++;
                if (*linep == 'M' || *linep == 'P')
                {
                  q = *linep;
                  linep++;
                  linep++;
                  if (*linep == 0) continue;
                  if (sscanf(linep, "%d", &b) != 1) continue;
                  if (q == 'P' && (b < 0 || b > 7))
                  {
                    throw TIVTCError("TFMPP:  ovr input error (bad PP value)!");
                  }
                  else if (q != 77 && q != 80) continue;
                  setArray[i] = q; ++i;
                  setArray[i] = z; ++i;
                  setArray[i] = w; ++i;
                  setArray[i] = b; ++i;
                }
              }
            }
          }
        }
      }
      else {
          throw TIVTCError("TFMPP:  ovr file error (could not open file)!");
      }
    }
    else {
        throw TIVTCError("TFMPP:  ovr input error (could not open ovr file)!");
    }
}

TFMPP::TFMPP(VSNode *_child, int _PP, int _mthresh, const char* _ovr, bool _display,
  VSNode *_clip2, [[maybe_unused]] bool _usehints, const VSAPI *_vsapi, VSCore *core)
    : vsapi(_vsapi), child(_child),
  PP(_PP), mthresh(_mthresh), ovr(_ovr), display(_display), clip2(_clip2)
{
    vi = vsapi->getVideoInfo(child);

  mmask = nullptr;



  if (vi->format.bitsPerSample > 16)
    throw TIVTCError("TFMPP:  only 8-16 bit formats supported!");
  if (vi->format.sampleType != stInteger)
      throw TIVTCError("TFMPP: only integer formats supported!");
  if (vi->format.colorFamily != cfYUV)
    throw TIVTCError("TFMPP:  YUV data only!");
  if (vi->height & 1 || vi->width & 1)
    throw TIVTCError("TFMPP:  height and width must be divisible by 2!");
  if (PP < 2 || PP > 7)
    throw TIVTCError("TFMPP:  PP must be set to 2, 3, 4, 5, 6, or 7!");
  if (clip2)
  {
    uC2 = true;
    const VSVideoInfo *vi2 = vsapi->getVideoInfo(clip2);
//    if (vi2.BitsPerComponent() != vi.BitsPerComponent())
//      throw TIVTCError("TFMPP:  clip2 bit depth do not match input clip!!");
//    if (!vi2.IsYUV())
//      throw TIVTCError("TFMPP:  clip2 must be in YUV colorspace!");
    if (!vsh::isSameVideoFormat(&vi->format, &vi2->format))
      throw TIVTCError("TFMPP:  clip2 colorspace must be the same as input clip!");
    if (vi2->height != vi->height || vi2->width != vi->width)
      throw TIVTCError("TFMPP:  clip2 frame dimensions do not match input clip!");
    if (vi2->numFrames != vi->numFrames)
      throw TIVTCError("TFMPP:  clip2 does not have the same number of frames as input clip!");
  }
  else 
    uC2 = false;

//  child->SetCacheHints(CACHE_GENERIC, 3); // fixed to diameter (07/30/2005)


  nfrms = vi->numFrames - 1;
  PP_origSaved = PP;
  mthresh_origSaved = mthresh;
  parseOvrFile();
  mmask = vsapi->newVideoFrame(&vi->format, vi->width, vi->height, nullptr, core);
}

TFMPP::~TFMPP()
{
  if (mmask) vsapi->freeFrame(mmask);

  vsapi->freeNode(child);
  vsapi->freeNode(clip2);
}

