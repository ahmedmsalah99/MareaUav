#include "heave_estimator/fft_identifier.hpp"

#include <algorithm>
#include <cmath>
#include <numeric>
#include <stdexcept>

namespace heave_estimator {

FFTIdentifier::FFTIdentifier(int window_size, double sample_rate,
                             double peak_threshold, double min_omega)
    : sample_rate_(sample_rate), peak_threshold_(peak_threshold), min_omega_(min_omega)
{
    // Round down to nearest power of 2 (required by Cooley-Tukey FFT)
    window_size_ = 1;
    while (window_size_ * 2 <= window_size) window_size_ *= 2;
    buffer_.reserve(window_size_);
}

void FFTIdentifier::addSample(double heave_vel)
{
    buffer_.push_back(heave_vel);
    // Keep only the latest window_size_ samples
    if (static_cast<int>(buffer_.size()) > window_size_) {
        buffer_.erase(buffer_.begin());
    }
}

// Cooley-Tukey FFT (N must be power of 2)
void FFTIdentifier::fft(std::vector<std::complex<double>>& x)
{
    const int N = static_cast<int>(x.size());
    if (N <= 1) return;

    // Bit-reversal permutation
    for (int i = 1, j = 0; i < N; ++i) {
        int bit = N >> 1;
        for (; j & bit; bit >>= 1) j ^= bit;
        j ^= bit;
        if (i < j) std::swap(x[i], x[j]);
    }

    // FFT butterfly
    for (int len = 2; len <= N; len <<= 1) {
        double angle = -2.0 * M_PI / len;
        std::complex<double> wlen(std::cos(angle), std::sin(angle));
        for (int i = 0; i < N; i += len) {
            std::complex<double> w(1.0, 0.0);
            for (int j = 0; j < len / 2; ++j) {
                std::complex<double> u = x[i + j];
                std::complex<double> v = x[i + j + len / 2] * w;
                x[i + j] = u + v;
                x[i + j + len / 2] = u - v;
                w *= wlen;
            }
        }
    }
}

bool FFTIdentifier::identify(std::vector<HeaveMode>& modes)
{
    if (!isReady()) return false;

    const int N = window_size_;

    // Subtract mean before windowing so any DC bias in the measured velocity does
    // not leak into frequency bins via the Hann window sidelobes.
    double mean = 0.0;
    for (int i = 0; i < N; ++i) mean += buffer_[i];
    mean /= N;
    last_mean_ = mean;

    // Apply Hann window to reduce spectral leakage
    std::vector<std::complex<double>> X(N);
    for (int i = 0; i < N; ++i) {
        double w = 0.5 * (1.0 - std::cos(2.0 * M_PI * i / (N - 1)));
        X[i] = std::complex<double>((buffer_[i] - mean) * w, 0.0);
    }

    fft(X);

    // Frequency resolution [rad/s]
    double df_hz = sample_rate_ / N;          // Hz per bin
    double df_rad = 2.0 * M_PI * df_hz;       // rad/s per bin

    // Only use positive frequencies (bins 1 .. N/2-1)
    // Convert velocity spectrum -> position spectrum: A_pos = A_vel / omega
    int n_pos = N / 2;
    std::vector<double> amp_pos(n_pos, 0.0);
    std::vector<double> phase_pos(n_pos, 0.0);

    // Coherent gain of the Hann window: mean(w) = 0.5, so windowing scales every
    // tone by 0.5 and (2/N)*|X[k]| recovers only HALF the true amplitude. Divide
    // it back out, otherwise every identified mode is reported at half strength
    // and the EKF is seeded with an amplitude that disagrees with the data it is
    // about to be fed.
    static constexpr double kHannCoherentGain = 0.5;

    for (int k = 1; k < n_pos; ++k) {
        double omega = k * df_rad;
        double amp_vel = (2.0 / N) * std::abs(X[k]) / kHannCoherentGain;  // two-sided -> one-sided

        // z(t)   = A cos(omega t + phi)
        // zdot(t) = -A omega sin(omega t + phi) = A omega cos(omega t + phi + pi/2)
        // so the velocity spectrum leads position by pi/2 and is scaled by omega.
        amp_pos[k]   = amp_vel / omega;
        phase_pos[k] = std::arg(X[k]) - M_PI_2;
    }

    modes = detectPeaks(amp_pos, phase_pos, df_rad);

    // Refine each peak and express its phase at the LAST sample of the window,
    // which is the instant the EKF is seeded at. The raw bin phase refers to the
    // window START and the bin frequency is off by up to half a bin, so seeding
    // with it put the oscillator up to a quarter period out of phase (with a
    // short window the bins are coarse, so this matters).
    //  * frequency: parabolic interpolation of |X| around the peak bin;
    //  * amplitude: corrected for the Hann response at that offset;
    //  * phase: taken at the window CENTRE (where a Hann-windowed tone's DFT phase
    //    is accurate even off-bin) and propagated with the refined frequency to
    //    the last sample.
    const double c = 0.5 * (N - 1);                 // centre sample index
    for (HeaveMode& m : modes) {
        int k = static_cast<int>(std::lround(m.frequency / df_rad));
        if (k < 1 || k >= n_pos - 1) continue;
        double a = std::abs(X[k - 1]), b = std::abs(X[k]), d = std::abs(X[k + 1]);
        double den = a - 2.0 * b + d;
        double delta = (std::abs(den) > 1e-12) ? 0.5 * (a - d) / den : 0.0;
        delta = std::clamp(delta, -0.5, 0.5);
        double omega = (k + delta) * df_rad;

        // Hann main-lobe response at an offset of delta bins (1 at delta = 0).
        double hann = 1.0;
        if (std::abs(delta) > 1e-6) {
            double pd = M_PI * delta;
            hann = std::sin(pd) / pd / (1.0 - delta * delta);
        }
        double amp_vel = (2.0 / N) * b / kHannCoherentGain / hann;

        double phase_c   = std::arg(X[k]) + 2.0 * M_PI * k * c / N;   // velocity phase at centre
        double phase_end = phase_c + omega * c / sample_rate_;          // ... at the last sample
        m.frequency = omega;
        m.amplitude = amp_vel / omega;
        m.phase     = std::remainder(phase_end - M_PI_2, 2.0 * M_PI); // position phase
    }
    return !modes.empty();
}

std::vector<HeaveMode> FFTIdentifier::detectPeaks(const std::vector<double>& amp_pos,
                                                    const std::vector<double>& phase_pos,
                                                    double df_rad)
{
    std::vector<HeaveMode> modes;
    if (amp_pos.empty()) return modes;

    double max_amp = *std::max_element(amp_pos.begin(), amp_pos.end());
    double threshold = peak_threshold_ * max_amp;
    last_threshold_amp_ = threshold;

    // Track the single strongest local-max candidate regardless of the
    // min_omega cutoff, so a caller can tell "there IS a real peak, it's
    // just below min_omega" apart from "there's genuinely no signal".
    last_candidate_freq_ = 0.0;
    last_candidate_amp_  = 0.0;

    int n = static_cast<int>(amp_pos.size());
    for (int k = 1; k < n - 1; ++k) {
        double omega_k = k * df_rad;
        bool is_local_max = amp_pos[k] > amp_pos[k - 1] && amp_pos[k] > amp_pos[k + 1];

        if (is_local_max && amp_pos[k] > threshold && amp_pos[k] > last_candidate_amp_) {
            last_candidate_freq_ = omega_k;
            last_candidate_amp_  = amp_pos[k];
        }

        if (omega_k < min_omega_) continue;   // reject DC/drift artifacts below wave range

        if (amp_pos[k] > threshold && is_local_max)
        {
            HeaveMode m;
            m.amplitude = amp_pos[k];
            m.frequency = omega_k;
            m.phase     = phase_pos[k];
            modes.push_back(m);
        }
    }

    // Sort by amplitude descending, keep top 6 to bound state size
    std::sort(modes.begin(), modes.end(),
              [](const HeaveMode& a, const HeaveMode& b) {
                  return a.amplitude > b.amplitude;
              });
    if (static_cast<int>(modes.size()) > 6) modes.resize(6);

    return modes;
}

}  // namespace heave_estimator
