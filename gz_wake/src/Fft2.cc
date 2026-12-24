/*
 * Copyright (C) 2026 Honu Robotics
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 *
 *     http://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 *
 */
#include "Fft2.hh"

#include <algorithm>
#include <cmath>
#include <utility>

namespace gz::sim::wake
{
namespace
{
constexpr double kPi = 3.14159265358979323846;
}  // namespace

//////////////////////////////////////////////////
Fft2::Fft2(int _n)
  : n(_n), cosines(_n / 2), sines(_n / 2), reversed(_n), scratch(_n * _n)
{
  int bits = 0;
  while ((1 << bits) < this->n)
    ++bits;
  for (int k = 0; k < this->n / 2; ++k)
  {
    const double a = 2.0 * kPi * k / this->n;
    this->cosines[k] = static_cast<float>(std::cos(a));
    this->sines[k] = static_cast<float>(std::sin(a));
  }
  for (int i = 0; i < this->n; ++i)
  {
    int r = 0;
    for (int b = 0; b < bits; ++b)
    {
      if (i & (1 << b))
        r |= 1 << (bits - 1 - b);
    }
    this->reversed[i] = r;
  }
}

//////////////////////////////////////////////////
void Fft2::Columns(float *_re, float *_im, bool _inverse) const
{
  const int size = this->n;
  for (int i = 0; i < size; ++i)
  {
    const int r = this->reversed[i];
    if (r > i)
    {
      std::swap_ranges(_re + i * size, _re + (i + 1) * size, _re + r * size);
      std::swap_ranges(_im + i * size, _im + (i + 1) * size, _im + r * size);
    }
  }
  // e^-i for the forward transform, e^+i for the inverse
  const float sign = _inverse ? 1.0f : -1.0f;
  for (int len = 2; len <= size; len <<= 1)
  {
    const int half = len / 2;
    const int stride = size / len;
    for (int i = 0; i < size; i += len)
    {
      for (int k = 0; k < half; ++k)
      {
        const float wr = this->cosines[k * stride];
        const float wi = sign * this->sines[k * stride];
        float *__restrict ar = _re + (i + k) * size;
        float *__restrict ai = _im + (i + k) * size;
        float *__restrict br = _re + (i + k + half) * size;
        float *__restrict bi = _im + (i + k + half) * size;
        for (int c = 0; c < size; ++c)
        {
          const float xr = br[c] * wr - bi[c] * wi;
          const float xi = br[c] * wi + bi[c] * wr;
          br[c] = ar[c] - xr;
          bi[c] = ai[c] - xi;
          ar[c] += xr;
          ai[c] += xi;
        }
      }
    }
  }
}

//////////////////////////////////////////////////
void Fft2::Transpose(float *_a)
{
  const int size = this->n;
  const int block = std::min(size, 32);
  float *t = this->scratch.data();
  for (int i0 = 0; i0 < size; i0 += block)
  {
    for (int j0 = 0; j0 < size; j0 += block)
    {
      for (int i = i0; i < i0 + block; ++i)
      {
        for (int j = j0; j < j0 + block; ++j)
          t[j * size + i] = _a[i * size + j];
      }
    }
  }
  std::copy(t, t + size * size, _a);
}

//////////////////////////////////////////////////
void Fft2::Run(float *_re, float *_im, bool _inverse)
{
  this->Columns(_re, _im, _inverse);
  this->Transpose(_re);
  this->Transpose(_im);
  this->Columns(_re, _im, _inverse);
}
}  // namespace gz::sim::wake
