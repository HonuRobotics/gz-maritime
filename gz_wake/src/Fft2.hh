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
#ifndef GZ_WAKE_FFT2_HH_
#define GZ_WAKE_FFT2_HH_

#include <vector>

namespace gz::sim::wake
{
/// \brief A 2D FFT of an N x N complex field kept as two planes, real and
/// imaginary, row-major. Radix 2, iterative: each butterfly runs along a
/// whole row at once, so the compiler vectorizes it and the memory is read
/// in order; a transpose turns the rows into columns for the second pass.
/// The result is left transposed, which a field that only depends on |k|
/// does not mind, and the inverse undoes the transpose. Not normalized: a
/// forward and an inverse multiply by N^2.
class Fft2
{
  /// \param[in] _n The size, a power of two.
  public: explicit Fft2(int _n);

  /// \brief Transform in place: forward (e^-i) or inverse (e^+i).
  public: void Run(float *_re, float *_im, bool _inverse);

  /// \brief The size.
  public: int Size() const { return this->n; }

  /// \brief One pass along the first index, every column at once.
  private: void Columns(float *_re, float *_im, bool _inverse) const;

  /// \brief Transpose in place, through the scratch plane.
  private: void Transpose(float *_a);

  private: int n;
  private: std::vector<float> cosines;
  private: std::vector<float> sines;
  private: std::vector<int> reversed;
  private: std::vector<float> scratch;
};
}  // namespace gz::sim::wake

#endif  // GZ_WAKE_FFT2_HH_
