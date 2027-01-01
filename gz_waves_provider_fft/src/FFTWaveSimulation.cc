/*
 * Copyright (C) 2026 Honu Robotics
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 *
 *     http://www.apache.org/licenses/LICENSE-2.0
 */

#include "gz/sim/waves/FFTWaveSimulation.hh"

#include <algorithm>
#include <atomic>
#include <cmath>
#include <condition_variable>
#include <mutex>
#include <string>
#include <thread>
#include <utility>

#include <gz/common/Console.hh>
#include <gz/math/Helpers.hh>  // GZ_PI
#include <tbb/task_arena.h>

#include "gz/sim/waves/Wavefield.hh"

#include "ehukai/All.h"

namespace gz::sim::waves
{

namespace
{
/// Forward-difference step [s] for the lazy particle-velocity computation.
constexpr double kVelDt = 0.05;

/// Most TBB threads the update computed ahead may use (see
/// EhukaiState::Run).
constexpr int kAheadThreads = 4;

/// The tile and grid when neither the world nor a sea state sets them.
constexpr double kDefaultTile = 200.0;
constexpr std::size_t kDefaultGrid = 128;

/// The tile and grid of a sea state: the tile in wavelengths of the
/// spectrum's peak. gz_waves_provider_fft/verification has the trade-offs.
constexpr double kSeaStateTileWaves = 8.0;
constexpr std::size_t kSeaStateGrid = 256;

/// Peak of a fully developed sea (Pierson-Moskowitz): omega_p * V / g, for the
/// wind V at 19.5 m.
constexpr double kDevelopedPeak = 0.879;

//////////////////////////////////////////////////
/// \brief Fetch at which JONSWAP's peak reaches that of a fully developed
/// sea. Its peak is at omega_p = 2 pi 3.5 (g / U) (g F / U^2)^-0.33, and
/// beyond this fetch the formula would keep lengthening the waves.
/// \param[in] _omegaP Peak angular frequency [rad/s].
/// \param[in] _gravity Gravity [m/s^2].
/// \return Fetch [km].
double DevelopedFetch(double _omegaP, double _gravity)
{
  const double wind = kDevelopedPeak * _gravity / _omegaP;
  return std::pow(2.0 * GZ_PI * 3.5 / kDevelopedPeak, 1.0 / 0.33) * wind *
      wind / _gravity / 1000.0;
}

/// Row-major float matrix, the layout of Ehukai's spatial buffers (our grids
/// are column-major double).
using RowMatF = Eigen::Matrix<float, Eigen::Dynamic, Eigen::Dynamic,
                              Eigen::RowMajor>;

/// One of Ehukai's padded spatial buffers, read with its own row length.
using TileMap = Eigen::Map<const RowMatF, 0, Eigen::OuterStride<>>;

/// \brief The grids one update fills: what the queries and the renderer
/// read.
struct Grids
{
  /// \brief Surface elevation [m].
  Eigen::MatrixXd height;
  /// \brief Final horizontal displacement x [m], choppiness included.
  Eigen::MatrixXd dispX;
  /// \brief Final horizontal displacement y [m].
  Eigen::MatrixXd dispY;
};

//////////////////////////////////////////////////
/// \brief The tile of one of Ehukai's spatial grids, indexed as our grids
/// are: element (i, j) is the cell at x index i, y index j.
///
/// Ehukai pads each grid with a wrapped border, so a row holds n + 1 cells,
/// of which the first n are the tile; read as n cells per row, every row
/// would be shifted one cell more than the one before. Its x runs along a
/// row, ours along the first index, so the view is transposed.
/// \param[in] _field The padded grid.
/// \return A view of the n x n tile, valid while `_field` is.
Eigen::Transpose<const TileMap> TileView(
    const ehukai::RealSpatialField2D<float> &_field)
{
  const Eigen::Index n = _field.unpaddedWidth();
  return Eigen::Transpose<const TileMap>(TileMap(
      _field.cdata(), n, n,
      Eigen::OuterStride<>(static_cast<Eigen::Index>(_field.stride()))));
}

//////////////////////////////////////////////////
/// \brief Ehukai's propagated state as our grids: float to double, at our
/// amplitude scale. The folding metric is not among them: ToFoamGrid,
/// on request.
/// \param[in] _state The propagated state.
/// \param[in] _scale Amplitude scale: ramp, scale to Hs and gain.
/// \param[in] _chopScale The same times the choppiness.
/// \param[out] _height Surface elevation.
/// \param[out] _dispX Final horizontal displacement x.
/// \param[out] _dispY Final horizontal displacement y.
void ToGrids(const ehukai::PropagatedStatef &_state, double _scale,
             double _chopScale, Eigen::MatrixXd &_height,
             Eigen::MatrixXd &_dispX, Eigen::MatrixXd &_dispY)
{
  // View+cast assignment lets Eigen vectorize the float→double conversion;
  // the scale folds into the same expression.
  _height = TileView(_state.Height).cast<double>() * _scale;
  // WaveField2D carries the FINAL horizontal displacement, so the Tessendorf
  // choppiness multiplier folds in here (the shader applies dx/dy as-is; a
  // shader-side chopFactor would invert the Gerstner engine's baked chop).
  _dispX = TileView(_state.Dx).cast<double>() * _chopScale;
  _dispY = TileView(_state.Dy).cast<double>() * _chopScale;
}

//////////////////////////////////////////////////
/// \brief Ehukai's folding metric as our grid. Ehukai computes MinE = -(min
/// eigenvalue of the displacement Jacobian) at its internal amplitude. At
/// our amplitude the minimum eigenvalue is 1 - scale*(MinE + 1).
/// Jacobian() bilinear-samples this; Eval::FoamMask turns values below its
/// threshold into whitecaps. At t=0 (scale=0) the surface is flat ->
/// eigenvalue 1 -> no foam.
/// \param[in] _state The propagated state, its MinE filled for this time.
/// \param[in] _scale Amplitude scale: ramp, scale to Hs and gain.
/// \param[out] _minE Folding metric, 1 = flat.
void ToFoamGrid(const ehukai::PropagatedStatef &_state, double _scale,
                Eigen::MatrixXd &_minE)
{
  _minE = (1.0 - _scale *
      (TileView(_state.MinE).cast<double>().array() + 1.0)).matrix();
}

//////////////////////////////////////////////////
/// Returns the integer log2 of n if n is a positive power of two; -1 otherwise.
int Log2Pow2(std::size_t _n)
{
  if (_n == 0 || (_n & (_n - 1)) != 0) return -1;
  int r = 0;
  while ((static_cast<std::size_t>(1u) << r) < _n) ++r;
  return r;
}

//////////////////////////////////////////////////
/// Smallest power of two >= n (>= 1).
std::size_t CeilPow2(std::size_t _n)
{
  std::size_t p = 1;
  while (p < _n) p <<= 1;
  return p;
}

//////////////////////////////////////////////////
// ---- Human-readable names for the Ehukai model enums (logging) --------
const char *SpectrumName(ehukai::SpectrumType _t)
{
  switch (_t)
  {
    case ehukai::kPiersonMoskowitzSpectrum: return "pms";
    case ehukai::kJONSWAPSpectrum:          return "jonswap";
    case ehukai::kTMASpectrum:              return "tma";
    default:                                     return "?";
  }
}

//////////////////////////////////////////////////
const char *DispersionName(ehukai::DispersionType _t)
{
  switch (_t)
  {
    case ehukai::kDeepDispersion:        return "deep";
    case ehukai::kFiniteDepthDispersion: return "finite";
    case ehukai::kCapillaryDispersion:   return "capillary";
    default:                                  return "?";
  }
}

//////////////////////////////////////////////////
const char *SpreadingName(ehukai::DirectionalSpreadingType _t)
{
  switch (_t)
  {
    case ehukai::kPosCosThetaSqrDirectionalSpreading: return "poscos2";
    case ehukai::kMitsuyasuDirectionalSpreading:      return "mitsuyasu";
    case ehukai::kHasselmannDirectionalSpreading:     return "hasselmann";
    case ehukai::kDonelanBannerDirectionalSpreading:  return "donelanbanner";
    default:                                               return "?";
  }
}

//////////////////////////////////////////////////
const char *FilterName(ehukai::FilterType _t)
{
  switch (_t)
  {
    case ehukai::kNullFilter:                   return "none";
    case ehukai::kSmoothInvertibleBandPassFilter: return "bandpass";
    default:                                         return "?";
  }
}

//////////////////////////////////////////////////
// ---- <spectrum>/<spreading>/<dispersion> SDF strings -> Ehukai enums ---
// Names match the *Name() helpers above and the SDF tag values. Return false on
// an unrecognised value so the caller can warn and keep the Ehukai default.
bool SpectrumFromString(const std::string &_s, ehukai::SpectrumType &_out)
{
  if (_s == "pms" || _s == "pm") _out = ehukai::kPiersonMoskowitzSpectrum;
  else if (_s == "jonswap")     _out = ehukai::kJONSWAPSpectrum;
  else if (_s == "tma")         _out = ehukai::kTMASpectrum;
  else return false;
  return true;
}

//////////////////////////////////////////////////
bool DispersionFromString(const std::string &_s,
                          ehukai::DispersionType &_out)
{
  if (_s == "deep")           _out = ehukai::kDeepDispersion;
  else if (_s == "finite" || _s == "finite_depth")
                             _out = ehukai::kFiniteDepthDispersion;
  else if (_s == "capillary") _out = ehukai::kCapillaryDispersion;
  else return false;
  return true;
}

//////////////////////////////////////////////////
bool SpreadingFromString(const std::string &_s,
                         ehukai::DirectionalSpreadingType &_out)
{
  if (_s == "poscos2" || _s == "poscossqr")
    _out = ehukai::kPosCosThetaSqrDirectionalSpreading;
  else if (_s == "mitsuyasu")
    _out = ehukai::kMitsuyasuDirectionalSpreading;
  else if (_s == "hasselmann")
    _out = ehukai::kHasselmannDirectionalSpreading;
  else if (_s == "donelanbanner" || _s == "donelan")
    _out = ehukai::kDonelanBannerDirectionalSpreading;
  else return false;
  return true;
}

//////////////////////////////////////////////////
// Map the SDF spectrum selectors and numeric knobs onto `ep`. Unknown selector
// values warn and leave the Ehukai default in place. The numeric knobs default
// (via WaveParameters) to Ehukai's own defaults, so an SDF that sets none of
// them reproduces the stock Horvath "good ocean" config.
void ApplyEhukaiParams(ehukai::Parametersf &_ep, const WaveParameters &_p)
{
  if (!SpectrumFromString(_p.spectrum, _ep.spectrum.type))
    gzerr << "[FFTWaveSimulation] ignoring unknown <spectrum>='"
          << _p.spectrum << "' (want pms|jonswap|tma)" << '\n';
  if (!DispersionFromString(_p.dispersion, _ep.dispersion.type))
    gzerr << "[FFTWaveSimulation] ignoring unknown <dispersion>='"
          << _p.dispersion << "' (want deep|finite|capillary)" << '\n';
  if (!SpreadingFromString(_p.spreading, _ep.directionalSpreading.type))
    gzerr << "[FFTWaveSimulation] ignoring unknown <spreading>='"
          << _p.spreading
          << "' (want poscos2|mitsuyasu|hasselmann|donelanbanner)"
          << '\n';

  _ep.gravity       = static_cast<float>(_p.gravity);
  _ep.depth         = static_cast<float>(_p.depth);
  _ep.fetch         = static_cast<float>(_p.fetch);
  _ep.directionalSpreading.swell = static_cast<float>(_p.swell);
  _ep.troughDamping = static_cast<float>(_p.troughDamping);

  // Optional spectral band-pass over wavelength: keep wavelengths within
  // [filter_min_wl, filter_max_wl] m and roll off outside over filter_soft.
  // filter_min raises the suppression floor (0 = full cut); filter_invert turns
  // the band into a notch. Enabled when a band edge is given. The amplitude
  // scale makes up for the energy removed, so the filter reshapes *which*
  // wavelengths survive rather than the overall sea height.
  if (_p.filterMinWavelength > 0.0 || _p.filterMaxWavelength > 0.0)
  {
    _ep.filter.type = ehukai::kSmoothInvertibleBandPassFilter;
    _ep.filter.smallWavelength = static_cast<float>(_p.filterMinWavelength);
    if (_p.filterMaxWavelength > 0.0)
      _ep.filter.bigWavelength = static_cast<float>(_p.filterMaxWavelength);
    _ep.filter.min    = static_cast<float>(_p.filterMin);
    _ep.filter.invert = _p.filterInvert;
    // A zero soft width collapses the smoothstep edges (NaN spectrum); default
    // a positive transition from the lower cutoff when none was supplied.
    _ep.filter.softWidth = (_p.filterSoftWidth > 0.0)
        ? static_cast<float>(_p.filterSoftWidth)
        : std::max(0.25f * _ep.filter.smallWavelength, 1.0f);
  }
}

//////////////////////////////////////////////////
/// \brief Fill in the spectrum, fetch, tile and grid the world leaves open,
/// from its sea state when it has one.
/// \param[in] _p Parameters, the sea state applied (WithSeaState).
/// \return The parameters, complete.
WaveParameters Complete(const WaveParameters &_p)
{
  WaveParameters p = _p;
  SeaStateSpec sea;
  const bool hasSea = SeaStateFromCode(p.seaState, sea, p.gravity) &&
      sea.significantWaveHeight > 0.0;
  if (p.spectrum.empty())
    p.spectrum = hasSea ? "pms" : "tma";
  if (p.gridSize == 0)
    p.gridSize = hasSea ? kSeaStateGrid : kDefaultGrid;
  if (p.fetch <= 0.0)
    p.fetch = DevelopedFetch(2.0 * GZ_PI / p.period, p.gravity);
  if (p.tileSize <= 0.0)
  {
    p.tileSize = kDefaultTile;
    if (hasSea)
    {
      double omegaP = 2.0 * GZ_PI / sea.peakPeriod;
      // The others peak where the fetch puts them.
      if (p.spectrum != "pms" && p.spectrum != "pm")
      {
        omegaP = ehukai::modalAngularFrequencyJONSWAP<double>(
            p.gravity, sea.windSpeed, p.fetch);
      }
      p.tileSize = kSeaStateTileWaves * 2.0 * GZ_PI * p.gravity /
          (omegaP * omegaP);
    }
  }
  return p;
}

//////////////////////////////////////////////////
/// \brief Variance of the sea a spectrum specifies, the band-pass filter
/// included: its integral over every wavenumber.
/// \param[in] _ep Ehukai's parameters, for the filter.
/// \param[in] _spectrum Spectrum, over angular frequency.
/// \param[in] _dispersion Dispersion relation.
/// \return Variance of the elevation [m^2].
template <typename SpectrumT, typename DispersionT>
double SpectrumVariance(const ehukai::Parametersf &_ep,
                        const SpectrumT &_spectrum,
                        const DispersionT &_dispersion)
{
  const ehukai::SmoothInvertibleBandPassFilter<float> filter(_ep);
  const bool filtered = _ep.filter.type != ehukai::kNullFilter;
  // Even steps in log k, from waves of 100 km to waves of 1 mm.
  constexpr int kSteps = 4000;
  const double low = std::log(2.0 * GZ_PI / 1e5);
  const double step = (std::log(2.0 * GZ_PI / 1e-3) - low) / kSteps;
  double sum = 0.0;
  for (int i = 0; i < kSteps; ++i)
  {
    const float k = static_cast<float>(std::exp(low + (i + 0.5) * step));
    float omega, slope;
    _dispersion(k, omega, slope);
    const double gain = filtered ? filter(k) : 1.0;
    const double density = _spectrum(omega);
    if (std::isfinite(density))
      sum += density * gain * gain * slope * k * step;
  }
  return sum;
}

//////////////////////////////////////////////////
/// \brief SpectrumVariance of the selected spectrum and dispersion.
/// \param[in] _ep Ehukai's parameters.
/// \return Variance of the elevation [m^2].
double SpecifiedVariance(const ehukai::Parametersf &_ep)
{
  auto with = [&_ep](const auto &_spectrum)
  {
    switch (_ep.dispersion.type)
    {
      case ehukai::kDeepDispersion:
        return SpectrumVariance(_ep, _spectrum,
                                ehukai::DeepDispersion<float>(_ep));
      case ehukai::kFiniteDepthDispersion:
        return SpectrumVariance(_ep, _spectrum,
                                ehukai::FiniteDepthDispersion<float>(_ep));
      default:
        return SpectrumVariance(_ep, _spectrum,
                                ehukai::CapillaryDispersion<float>(_ep));
    }
  };
  switch (_ep.spectrum.type)
  {
    case ehukai::kPiersonMoskowitzSpectrum:
      return with(ehukai::PiersonMoskowitzSpectrum<float>(_ep));
    case ehukai::kJONSWAPSpectrum:
      return with(ehukai::JONSWAPSpectrum<float>(_ep));
    default:
      return with(ehukai::TMASpectrum<float>(_ep));
  }
}

}  // namespace

//-----------------------------------------------------------------------------
// EhukaiState — pimpl that holds the vendored Horvath-spectrum library's
// per-instance state. Defined here (not in the header) so Ehukai headers
// stay out of the public include surface.
//-----------------------------------------------------------------------------
struct FFTWaveSimulation::EhukaiState
{
  /// Propagate a state to a time with Ehukai, the folding metric only when
  /// asked. Every computation of the metric is counted, by whoever makes
  /// it, so a test sees one that Update makes by mistake.
  /// \param[in] _propagation The propagation scratch to use.
  /// \param[out] _out The state.
  /// \param[in] _t Time, s.
  /// \param[in] _foam Whether to compute the folding metric too.
  void Propagate(ehukai::Propagationf &_propagation,
                 ehukai::PropagatedStatef &_out, float _t, bool _foam)
  {
    _propagation.propagate(this->params, *this->initial, _out, _t, _foam);
    if (_foam)
      ++this->foamPasses;
  }

  /// How many times the folding metric was computed, on any thread.
  std::atomic<std::uint64_t> foamPasses{0};

  ehukai::Parametersf params;
  std::unique_ptr<ehukai::InitialStatef> initial;
  std::unique_ptr<ehukai::Propagationf>   propagation;
  std::unique_ptr<ehukai::PropagatedStatef> state;
  /// Scratch state propagated at t+dt to finite-difference particle velocity;
  /// filled lazily by ParticleVelocity(), not by Update().
  std::unique_ptr<ehukai::PropagatedStatef> scratch;

  // ---- The update computed ahead (Prepare) -------------------------------
  // A worker thread propagates the hinted time into a working set of its
  // own, so the caller's thread never waits on it unless the hinted update
  // comes due before it is done. The worker shares only `params` and
  // `initial` with the caller, both read only after SetParameters.

  /// The worker's propagation scratch (Ehukai's is per instance).
  std::unique_ptr<ehukai::Propagationf> aheadPropagation;
  /// The state the worker propagates into; swapped with `state` when taken.
  std::unique_ptr<ehukai::PropagatedStatef> aheadState;
  /// The grids the worker fills; copied into the live ones when taken.
  Grids aheadGrids;

  /// Guards everything below, and the swap of `state` and `aheadState`.
  std::mutex mutex;
  /// Wakes the worker for a job, and the caller when the worker is done.
  std::condition_variable cv;
  /// The worker; started by the first Prepare.
  std::thread worker;
  /// Tells the worker to leave.
  bool quit{false};
  /// A job waits for the worker, or the worker is on one.
  bool pending{false};
  /// The time of that job, and its amplitude scales.
  double jobTime{0.0};
  double jobScale{0.0};
  double jobChopScale{0.0};
  /// `aheadState` and `aheadGrids` hold the update for `readyTime`.
  bool ready{false};
  double readyTime{0.0};

  /// \brief Stop the worker.
  ~EhukaiState()
  {
    {
      std::lock_guard<std::mutex> lock(this->mutex);
      this->quit = true;
    }
    this->cv.notify_all();
    if (this->worker.joinable())
      this->worker.join();
  }

  /// \brief The worker: propagate each job into the ahead working set.
  void Run()
  {
    // Ehukai runs its loops and transforms on TBB, by default on every
    // core. Here that crowds the thread being spared: with the update off
    // the caller's thread but spread over all cores, a step was slower than
    // with no worker at all. A few threads finish a 128 x 128 update in
    // about half a millisecond and leave the caller's core alone.
    const int threads = std::clamp(
        static_cast<int>(std::thread::hardware_concurrency()) / 2,
        1, kAheadThreads);
    tbb::task_arena arena(threads);

    std::unique_lock<std::mutex> lock(this->mutex);
    while (true)
    {
      this->cv.wait(lock, [this] { return this->quit || this->pending; });
      if (this->quit)
        return;
      const double t = this->jobTime;
      const double scale = this->jobScale;
      const double chopScale = this->jobChopScale;
      // Nobody swaps aheadState while a job is pending.
      ehukai::PropagatedStatef &out = *this->aheadState;
      lock.unlock();
      arena.execute([&]
      {
        // Without the folding metric: foam is computed on request, by
        // whoever asks for it, from the state this becomes.
        this->Propagate(*this->aheadPropagation, out, static_cast<float>(t),
                        /*_foam=*/false);
      });
      ToGrids(out, scale, chopScale, this->aheadGrids.height,
              this->aheadGrids.dispX, this->aheadGrids.dispY);
      lock.lock();
      this->pending = false;
      this->ready = true;
      this->readyTime = t;
      this->cv.notify_all();
    }
  }
};

FFTWaveSimulation::~FFTWaveSimulation() = default;

FFTWaveSimulation::FFTWaveSimulation() = default;

//////////////////////////////////////////////////
FFTWaveSimulation::FFTWaveSimulation(const WaveParameters &_p,
                                     double _tile,
                                     std::size_t _grid,
                                     std::uint32_t _seed)
{
  // The constructor's tile/grid/seed arguments override whatever the params
  // struct carries (callers and tests rely on this). Fold them into a params
  // copy and route through the single SetParameters setup path.
  WaveParameters q = _p;
  q.tileSize = _tile;
  q.gridSize = _grid;
  q.seed     = _seed;
  this->SetParameters(q);
}

//////////////////////////////////////////////////
void FFTWaveSimulation::SetParameters(const WaveParameters &_params)
{
  // Resolve <sea_state> (if set) into period/gain before configuring, then
  // what the world leaves to it.
  const WaveParameters p = Complete(WithSeaState(_params));
  this->tileSize   = p.tileSize;
  this->gridSize   = p.gridSize;
  this->gain       = p.gain;
  this->tau        = p.tau;
  this->choppiness = p.choppiness;
  // Never serve velocity or foam grids computed under the previous recipe.
  this->velTime    = -1.0;
  this->foamTime   = -1.0;
  const std::uint32_t seed = p.seed;

  // Ehukai requires a power-of-two grid; round up if the SDF asks for
  // something else.
  if (Log2Pow2(this->gridSize) < 0)
  {
    const std::size_t adjusted = CeilPow2(this->gridSize);
    gzerr << "[FFTWaveSimulation] grid_size=" << this->gridSize
          << " is not a power of two (required by the FFT spectrum); using "
          << adjusted << '\n';
    this->gridSize = adjusted;
  }

  // PMS relation: peak omega <-> wind speed at 19.5 m. period -> omegaP -> V19.
  const double omegaP = 2.0 * GZ_PI / p.period;
  this->windSpeed = kDevelopedPeak * p.gravity / omegaP;

  const int N = static_cast<int>(this->gridSize);
  this->heightGrid = Eigen::MatrixXd::Zero(N, N);
  this->dispXGrid  = Eigen::MatrixXd::Zero(N, N);
  this->dispYGrid  = Eigen::MatrixXd::Zero(N, N);
  this->minEGrid   = Eigen::MatrixXd::Constant(N, N, 1.0);  // 1 = no foam
  this->velXGrid   = Eigen::MatrixXd::Zero(N, N);
  this->velYGrid   = Eigen::MatrixXd::Zero(N, N);
  this->velZGrid   = Eigen::MatrixXd::Zero(N, N);

  // Build the Ehukai spectral state -- the spectral engine the fft system
  // is built on. The <spectrum>/<spreading>/<dispersion> SDF selectors choose
  // the spectral models (Complete picked the spectrum if the world did not).
  this->ehukai = std::make_unique<EhukaiState>();
  auto &ep = this->ehukai->params;
  ep.resolutionPowerOfTwo = Log2Pow2(this->gridSize);
  ep.domain        = static_cast<float>(this->tileSize);
  ep.windSpeed     = static_cast<float>(this->windSpeed);
  ep.amplitudeGain = static_cast<float>(this->gain);
  ep.random.seed   = static_cast<int>(seed);

  // Map the SDF spectrum selectors + numeric/filter knobs onto Ehukai.
  ApplyEhukaiParams(ep, p);

  this->ehukai->initial =
      std::make_unique<ehukai::InitialStatef>(ep);
  this->ehukai->propagation =
      std::make_unique<ehukai::Propagationf>(ep, /*nthreads=*/-1);
  this->ehukai->state =
      std::make_unique<ehukai::PropagatedStatef>(ep);
  this->ehukai->scratch =
      std::make_unique<ehukai::PropagatedStatef>(ep);
  // The working set of the update computed ahead. Built here, on the
  // caller's thread: Ehukai's converters set a process-wide thread cap when
  // constructed, which must not race an execution.
  this->ehukai->aheadPropagation =
      std::make_unique<ehukai::Propagationf>(ep, /*nthreads=*/-1);
  this->ehukai->aheadState =
      std::make_unique<ehukai::PropagatedStatef>(ep);
  this->ehukai->aheadGrids.height = Eigen::MatrixXd::Zero(N, N);
  this->ehukai->aheadGrids.dispX  = Eigen::MatrixXd::Zero(N, N);
  this->ehukai->aheadGrids.dispY  = Eigen::MatrixXd::Zero(N, N);

  // --- Amplitude -----------------------------------------------------------
  // Ehukai's sea has the height its spectrum specifies. Pierson-Moskowitz is
  // specified by the wind, so by the height too: Hs = 0.21 * V19.5^2 / g.
  // The other spectra give another height for the same wind, and a band-pass
  // takes energy away, so those are scaled to that Hs. The scale comes from
  // the integral of the spectrum, not from the sea generated: the height
  // varies with the seed, as between records of one sea, and a tile that
  // cannot hold the waves shows as a low sea instead of passing unseen.
  this->ehukaiScale = 1.0;
  if (ep.spectrum.type != ehukai::kPiersonMoskowitzSpectrum ||
      ep.filter.type != ehukai::kNullFilter)
  {
    const double sigmaTarget =
        0.21 / (4.0 * p.gravity) * this->windSpeed * this->windSpeed;
    const double variance = SpecifiedVariance(ep);
    if (variance > 0.0)
      this->ehukaiScale = sigmaTarget / std::sqrt(variance);
  }

  gzmsg << "[FFTWaveSimulation] Ehukai spectrum library active "
        << "(res=" << ep.resolution() << " domain=" << ep.domain
        << "m wind=" << ep.windSpeed << "m/s seed=" << ep.random.seed
        << " spectrum=" << SpectrumName(ep.spectrum.type)
        << " dispersion=" << DispersionName(ep.dispersion.type)
        << " spreading=" << SpreadingName(ep.directionalSpreading.type)
        << " depth=" << ep.depth << "m fetch=" << ep.fetch << "km"
        << " swell=" << ep.directionalSpreading.swell
        << " troughDamp=" << ep.troughDamping
        << " filter=" << FilterName(ep.filter.type)
        << " ampScale=" << this->ehukaiScale
        << " targetHs=" << (4.0 * 0.21 / (4.0 * p.gravity) *
                            this->windSpeed * this->windSpeed)
        << "m)" << '\n';

  this->Update(0.0);
}

//////////////////////////////////////////////////
void FFTWaveSimulation::Update(double _simTime)
{
  // Idempotent: the field at a given time is deterministic, so a repeat call
  // for the same time is a no-op. Lets the source system and any number of
  // WaveBuoyancy consumers that advance the same instance to the same tick
  // share a single recompute instead of each paying for a full propagation.
  if (_simTime == this->lastUpdateT)
    return;
  this->lastUpdateT = _simTime;

  if (!this->ehukai || !this->ehukai->propagation)
    return;  // default-constructed, not yet configured

  // The folding metric is not computed here, by either path below: three
  // of the six transforms, which only the renderer reads. Jacobian() and
  // Foam() compute it on request, for this time (foamTime no longer matches
  // it, lastUpdateT having moved).

  auto &e = *this->ehukai;

  // The update computed ahead, when Prepare was given this very time: wait
  // for the worker if it is still on it, then take its result. It ran the
  // same propagation on the same inputs, so the field is the same either
  // way.
  {
    std::unique_lock<std::mutex> lock(e.mutex);
    if (e.pending && e.jobTime == _simTime)
      e.cv.wait(lock, [&e] { return !e.pending; });
    if (e.ready && e.readyTime == _simTime && !e.pending)
    {
      // In place, as a synchronous update writes them: a Field() view taken
      // earlier keeps pointing at the live data. ParticleVelocity reads
      // `state`, so that follows too.
      std::swap(e.state, e.aheadState);
      this->heightGrid = e.aheadGrids.height;
      this->dispXGrid = e.aheadGrids.dispX;
      this->dispYGrid = e.aheadGrids.dispY;
      e.ready = false;
      return;
    }
  }

  e.Propagate(*e.propagation, *e.state, static_cast<float>(_simTime),
              /*_foam=*/false);
  const double scale = this->AmplitudeScale(_simTime);
  ToGrids(*e.state, scale, scale * this->choppiness,
          this->heightGrid, this->dispXGrid, this->dispYGrid);

  // The particle-velocity grids are NOT refreshed here: their finite
  // difference needs a second full propagation at t+dt, which would double
  // the per-tick cost for consumers that never query velocity (the renderer
  // reads Field() only). ParticleVelocity() fills them lazily, keyed on
  // lastUpdateT.
}

//////////////////////////////////////////////////
double FFTWaveSimulation::AmplitudeScale(double _simTime) const
{
  // Combined output scale per update:
  //  * ramp         — fade the field in over `tau`;
  //  * this->ehukaiScale — amplitude scale to the Hs of a PM sea
  //                   (Ehukai's amplitudeGain doesn't scale the height);
  //  * this->gain        — the SDF <gain> user multiplier (a no-op via Ehukai's
  //                   amplitudeGain, so we apply it here to make it work).
  return StartupRamp(_simTime, this->tau) * this->ehukaiScale * this->gain;
}

//////////////////////////////////////////////////
void FFTWaveSimulation::EnsureFoam() const
{
  // Lazily, on the caller's thread, like ParticleVelocity: Ehukai's three
  // derivative transforms for the last Update's time, from the state that
  // update left (the worker's, after a prepared one), into the live grid.
  if (!this->ehukai || !this->ehukai->propagation ||
      this->foamTime == this->lastUpdateT)
  {
    return;
  }
  auto &e = *this->ehukai;
  e.propagation->propagateMinE(*e.initial, *e.state,
                               static_cast<float>(this->lastUpdateT));
  ToFoamGrid(*e.state, this->AmplitudeScale(this->lastUpdateT),
             this->minEGrid);
  this->foamTime = this->lastUpdateT;
  ++e.foamPasses;
}

//////////////////////////////////////////////////
void FFTWaveSimulation::Prepare(double _nextSimTime)
{
  if (!this->ehukai || !this->ehukai->aheadPropagation ||
      _nextSimTime == this->lastUpdateT)
  {
    return;
  }
  auto &e = *this->ehukai;
  std::unique_lock<std::mutex> lock(e.mutex);
  if (e.pending && e.jobTime == _nextSimTime)
    return;
  // A job for another time: let it finish, its working set is in use.
  e.cv.wait(lock, [&e] { return !e.pending; });
  if (e.ready && e.readyTime == _nextSimTime)
    return;
  // The worker first, while nothing is pending: if it cannot start, the
  // exception leaves no job posted that an Update could wait on forever.
  // Nothing catches it, so a thread that cannot start ends the run rather
  // than hanging it. Once started it blocks on the mutex until the job is
  // posted.
  if (!e.worker.joinable())
  {
    e.worker = std::thread(&EhukaiState::Run, &e);
  }
  e.ready = false;
  e.jobTime = _nextSimTime;
  e.jobScale = this->AmplitudeScale(_nextSimTime);
  e.jobChopScale = e.jobScale * this->choppiness;
  e.pending = true;
  lock.unlock();
  e.cv.notify_all();
}

//////////////////////////////////////////////////
double FFTWaveSimulation::BilinearSample(const Eigen::MatrixXd &_grid,
                                         double _x, double _y) const
{
  const int N = static_cast<int>(this->gridSize);
  const double L = this->tileSize;

  // Wrap query into [0, L). Grid cell (i, j) corresponds to world position
  // (i·L/N, j·L/N) — the IFFT output's natural layout, no centring shift.
  auto wrap = [L](double v) {
    double r = std::fmod(v, L);
    if (r < 0.0) r += L;
    return r;
  };
  const double wx = wrap(_x);
  const double wy = wrap(_y);

  // Grid index in [0, N).
  const double fi = wx / L * N;
  const double fj = wy / L * N;
  int i0 = static_cast<int>(std::floor(fi)) % N;
  int j0 = static_cast<int>(std::floor(fj)) % N;
  if (i0 < 0) i0 += N;
  if (j0 < 0) j0 += N;
  const int i1 = (i0 + 1) % N;
  const int j1 = (j0 + 1) % N;
  const double fx = fi - std::floor(fi);
  const double fy = fj - std::floor(fj);

  return _grid(i0, j0) * (1 - fx) * (1 - fy)
       + _grid(i1, j0) * fx       * (1 - fy)
       + _grid(i0, j1) * (1 - fx) * fy
       + _grid(i1, j1) * fx       * fy;
}

//////////////////////////////////////////////////
double FFTWaveSimulation::Elevation(double _x, double _y, double /*_t*/) const
{
  // Caller is expected to have called Update(t) ≤ this tick (the source
  // system does this in PreUpdate). The bilinear sample is time-free.
  return this->BilinearSample(this->heightGrid, _x, _y);
}

//////////////////////////////////////////////////
gz::math::Vector3d FFTWaveSimulation::ParticleVelocity(
  double _x, double _y, double /*_t*/) const
{
  // Particle velocity = Eulerian time derivative of the displacement field
  // (∂Dx/∂t, ∂Dy/∂t, ∂η/∂t). Ehukai exposes no velocity field and no
  // public spectral coefficients, so finite-difference a scratch propagation a
  // small step ahead — done LAZILY on the first velocity query after an
  // Update, because the extra propagation roughly doubles the engine's
  // per-tick cost and most consumers never ask for velocity. The mutable fill
  // relies on the same external serialisation as Update() (one ECM thread on
  // the server; WaterVisual's mutex in the GUI). The same amplitude scale is
  // applied to both samples, so it factors out as the wave motion's velocity
  // (the startup ramp's own d/dt is intentionally excluded — it's a
  // transient, not water motion).
  if (this->ehukai && this->ehukai->propagation &&
      this->velTime != this->lastUpdateT)
  {
    this->ehukai->Propagate(*this->ehukai->propagation, *this->ehukai->scratch,
                            static_cast<float>(this->lastUpdateT + kVelDt),
                            /*_foam=*/false);
    const double scale = StartupRamp(this->lastUpdateT, this->tau) *
                         this->ehukaiScale * this->gain;
    const double velK = scale / kVelDt;
    // Horizontal velocity uses the choppiness-scaled displacement so it
    // tracks the surface's actual motion.
    const double velKxy = velK * this->choppiness;
    this->velZGrid = velK *
        (TileView(this->ehukai->scratch->Height)
           - TileView(this->ehukai->state->Height)).cast<double>();
    this->velXGrid = velKxy *
        (TileView(this->ehukai->scratch->Dx)
           - TileView(this->ehukai->state->Dx)).cast<double>();
    this->velYGrid = velKxy *
        (TileView(this->ehukai->scratch->Dy)
           - TileView(this->ehukai->state->Dy)).cast<double>();
    this->velTime = this->lastUpdateT;
  }

  // Bilinear-sample the cached velocity grids. Caller is expected to have
  // called Update(t) ≤ this tick.
  return gz::math::Vector3d(
      this->BilinearSample(this->velXGrid, _x, _y),
      this->BilinearSample(this->velYGrid, _x, _y),
      this->BilinearSample(this->velZGrid, _x, _y));
}

//////////////////////////////////////////////////
gz::math::Vector3d FFTWaveSimulation::Normal(
  double _x, double _y, double /*_t*/) const
{
  // Finite-difference normal from the height grid (a derivative-grid path via
  // FFT would be more accurate but is not yet wired up).
  const double L = this->tileSize;
  const double h = L / static_cast<double>(this->gridSize);
  const double dx =
    (this->BilinearSample(this->heightGrid, _x + h, _y) -
     this->BilinearSample(this->heightGrid, _x - h, _y)) / (2.0 * h);
  const double dy =
    (this->BilinearSample(this->heightGrid, _x, _y + h) -
     this->BilinearSample(this->heightGrid, _x, _y - h)) / (2.0 * h);
  gz::math::Vector3d n(-dx, -dy, 1.0);
  n.Normalize();
  return n;
}

//////////////////////////////////////////////////
double FFTWaveSimulation::Jacobian(double _x, double _y, double /*_t*/) const
{
  // Bilinear-sample the per-cell minimum eigenvalue of the displacement
  // Jacobian (1 = flat, < 1 → folding). Eval::FoamMask turns values below its
  // threshold into whitecap intensity, so foam appears on the pinched crests.
  this->EnsureFoam();
  return this->BilinearSample(this->minEGrid, _x, _y);
}

//////////////////////////////////////////////////
const WaveField2D *FFTWaveSimulation::Field() const
{
  // Repopulate the view on each call: SetParameters reallocates the grids
  // (Update refreshes them in place), so a view cached across a reconfigure
  // would dangle. Eigen is column-major, matching WaveField2D's documented
  // (i + j*N) layout. The renderer finite-diffs η for normals; foam is the
  // Ehukai MinE folding metric.
  this->field.n    = this->gridSize;
  this->field.tile = this->tileSize;
  this->field.dz   = this->heightGrid.data();
  this->field.dx   = this->dispXGrid.data();
  this->field.dy   = this->dispYGrid.data();
  return &this->field;
}

//////////////////////////////////////////////////
std::uint64_t FFTWaveSimulation::FoamComputations() const
{
  return this->ehukai ? this->ehukai->foamPasses.load() : 0u;
}

//////////////////////////////////////////////////
const double *FFTWaveSimulation::Foam() const
{
  this->EnsureFoam();
  return this->minEGrid.size() > 0 ? this->minEGrid.data() : nullptr;
}

//////////////////////////////////////////////////
/// \brief Factory used to register the FFT engine under the "fft" token (see
/// RegisterWaveEngineFactory). Returns a default-constructed engine; the caller
/// applies SetParameters.
std::shared_ptr<IWaveField> MakeFFTWaveField()
{
  return std::make_shared<FFTWaveSimulation>();
}

}  // namespace gz::sim::waves
