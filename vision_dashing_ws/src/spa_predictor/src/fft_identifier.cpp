#include <algorithm>
#include <cmath>
#include "spa_predictor/fft_identifier.hpp"

#include <algorithm>

namespace spa_predictor {

FFTIdentifier::FFTIdentifier(int window_size, double sample_rate,
                             double peak_threshold, double min_freq_hz)
    : sample_rate_(sample_rate), peak_threshold_(peak_threshold), min_freq_hz_(min_freq_hz)
{
    // Round down to nearest power of 2 (required by Cooley-Tukey FFT)
    window_size_ = 1;
    while (window_size_ * 2 <= window_size) window_size_ *= 2;
    buffer_.reserve(window_size_);
}

void FFTIdentifier::addSample(double s)
{
    buffer_.push_back(s);
    if (static_cast<int>(buffer_.size()) > window_size_) {
        buffer_.erase(buffer_.begin());
    }
}

// Cooley-Tukey in-place FFT (N must be power of 2)
void FFTIdentifier::fft(std::vector<std::complex<double>>& x)
{
    const int N = static_cast<int>(x.size());
    if (N <= 1) return;

    for (int i = 1, j = 0; i < N; ++i) {
        int bit = N >> 1;
        for (; j & bit; bit >>= 1) j ^= bit;
        j ^= bit;
        if (i < j) std::swap(x[i], x[j]);
    }

    for (int len = 2; len <= N; len <<= 1) {
        double angle = -2.0 * M_PI / len;
        std::complex<double> wlen(std::cos(angle), std::sin(angle));
        for (int i = 0; i < N; i += len) {
            std::complex<double> w(1.0, 0.0);
            for (int j = 0; j < len / 2; ++j) {
                std::complex<double> u = x[i + j];
                std::complex<double> v = x[i + j + len / 2] * w;
                x[i + j]           = u + v;
                x[i + j + len / 2] = u - v;
                w *= wlen;
            }
        }
    }
}

bool FFTIdentifier::identify(std::vector<Mode>& modes)
{
    if (!isReady()) return false;

    const int N = window_size_;

    // Subtract mean before windowing to prevent any DC bias from leaking
    // into frequency bins via the Hann window sidelobes.
    double mean = 0.0;
    for (int i = 0; i < N; ++i) mean += buffer_[i];
    mean /= N;

    // Apply Hann window to reduce spectral leakage
    std::vector<std::complex<double>> X(N);
    for (int i = 0; i < N; ++i) {
        double w = 0.5 * (1.0 - std::cos(2.0 * M_PI * i / (N - 1)));
        X[i] = std::complex<double>((buffer_[i] - mean) * w, 0.0);
    }

    fft(X);

    // Frequency resolution [Hz/bin]
    double df = sample_rate_ / N;

    // Build one-sided amplitude and phase spectra (bins 1 .. N/2-1)
    int n_pos = N / 2;
    std::vector<double> amp(n_pos, 0.0);
    std::vector<double> phase(n_pos, 0.0);

    for (int k = 1; k < n_pos; ++k) {
        amp[k]   = (2.0 / N) * std::abs(X[k]);   // two-sided → one-sided
        phase[k] = std::arg(X[k]);                 // [rad], no ω² conversion needed
    }

    modes = detectPeaks(amp, phase, df);

    // Refine each peak and give its phase at the LAST sample of the window (the
    // instant the observer is seeded at), in the cosine convention
    //   s(t_last) = A cos(phase).
    //  * frequency: parabolic interpolation of |X| around the peak bin (the bin
    //    alone is off by up to half a bin = 0.02 Hz at 256 samples / 10 Hz,
    //    ~14 deg of phase error over a 1.9 s prediction);
    //  * amplitude: corrected for the Hann window (coherent gain 0.5, and its
    //    response at the interpolated offset);
    //  * phase: read at the window centre (accurate for a Hann-windowed tone
    //    even off-bin), carried to the last sample with the refined frequency.
    const double c = 0.5 * (N - 1);
    for (Mode& m : modes) {
        int k = static_cast<int>(std::lround(m.frequency / df));
        if (k < 1 || k >= n_pos - 1) continue;
        double a = std::abs(X[k - 1]), b = std::abs(X[k]), d = std::abs(X[k + 1]);
        double den = a - 2.0 * b + d;
        double delta = (std::abs(den) > 1e-12) ? 0.5 * (a - d) / den : 0.0;
        delta = std::clamp(delta, -0.5, 0.5);
        double f = (k + delta) * df;
        double hann = 1.0;
        if (std::abs(delta) > 1e-6) {
            double pd = M_PI * delta;
            hann = std::sin(pd) / pd / (1.0 - delta * delta);
        }
        double phase_c = std::arg(X[k]) + 2.0 * M_PI * k * c / N;
        m.frequency = f;
        m.amplitude = (2.0 / N) * b / 0.5 / hann;
        m.phase     = std::remainder(phase_c + 2.0 * M_PI * f * c / sample_rate_, 2.0 * M_PI);
    }
    return !modes.empty();
}

std::vector<Mode> FFTIdentifier::detectPeaks(const std::vector<double>& amp,
                                               const std::vector<double>& phase,
                                               double df_hz)
{
    std::vector<Mode> modes;
    if (amp.empty()) return modes;

    double max_amp  = *std::max_element(amp.begin(), amp.end());
    double threshold = peak_threshold_ * max_amp;

    int n = static_cast<int>(amp.size());
    for (int k = 1; k < n - 1; ++k) {
        if (k * df_hz < min_freq_hz_) continue;   // reject DC/drift artifacts
        if (amp[k] > threshold &&
            amp[k] > amp[k - 1] &&
            amp[k] > amp[k + 1])
        {
            Mode m;
            m.amplitude = amp[k];
            m.frequency = k * df_hz;   // Hz
            m.phase     = phase[k];
            modes.push_back(m);
        }
    }

    // Keep top 6 by amplitude
    std::sort(modes.begin(), modes.end(),
              [](const Mode& a, const Mode& b) { return a.amplitude > b.amplitude; });
    if (static_cast<int>(modes.size()) > 6) modes.resize(6);

    return modes;
}

}  // namespace spa_predictor
