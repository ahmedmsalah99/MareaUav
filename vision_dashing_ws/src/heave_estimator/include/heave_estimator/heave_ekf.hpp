#pragma once

#include <cmath>
#include <vector>
#include <Eigen/Dense>
#include "heave_estimator/fft_identifier.hpp"

namespace heave_estimator {

// Extended Kalman Filter for heave estimation (Küchler et al., IFAC 2011).
//
// State per mode j (3 states): x_j = [z_j, zdot_j, omega_j]^T
// omega_j modelled as random walk so the EKF can track slow frequency changes.
// Plus one offset state: x_off  (absorbs any bias in the measured velocity)
// Total state dim = 3*Nm + 1
//
// Measurement (scalar): heave_vel = sum_j(zdot_j) + x_off
//
// The measurement is the pad's vertical VELOCITY, taken from the nav filter,
// which has already done attitude compensation and gravity removal. It enters
// the state linearly, so H is constant and independent of omega.
//
// This replaces an earlier acceleration measurement, az = sum_j(-omega_j^2 *
// z_j) + x_off, fed from the raw body-frame IMU z axis. That model had to
// recover a few-millimetre displacement by implicit double integration of a
// signal sitting at the accelerometer's noise floor, scaled the state by
// omega^2, made H depend on the estimated omega, and -- fatally -- could not
// distinguish heave from the gravity component that platform roll/pitch
// projects onto the body z axis at exactly the same wave frequency.
//
// Covariance update uses the symmetric Joseph form to maintain positive-
// definiteness and prevent numerical divergence.
class HeaveEKF {
public:
    // q_pos, q_vel, q_off are RELATIVE: per second, as a fraction of the
    // measured heave-velocity variance (tracked online), so the same values work
    // for a 0.01 m/s and a 0.5 m/s sea. r_meas is only the FLOOR of the
    // measurement noise; the actual R is estimated online from the innovations
    // (r_tau_s time constant). After max_rejects consecutive gated samples the
    // covariance is re-inflated and the sample accepted, so the filter can never
    // coast on its own model for longer than that.
    HeaveEKF(double dt, double q_pos, double q_vel, double q_omega,
             double q_off, double r_meas,
             double omega_max, double nis_gate,
             double vel_limit, double r_tau_s, int max_rejects);

    // (Re-)initialize with identified modes. Reuses existing states when possible.
    // measured_offset is the DC mean of the velocity window the modes were
    // identified from (FFTIdentifier::lastMean()); it seeds the offset state on
    // the first call, so the filter does not assume a bias-free input.
    void initialize(const std::vector<HeaveMode>& modes, double measured_offset);

    // Discard all state so the next initialize() starts fresh (no state reuse).
    // Used to recover cleanly after a divergence.
    void reset() { initialized_ = false; healthy_ = true; }

    // EKF predict + update step, given a measured vertical velocity [m/s]
    // (up-positive, same convention as the published heave). Returns false if
    // not yet initialized.
    bool update(double heave_vel_meas);

    double heavePosision() const { return heave_pos_; }
    double measNoiseStd() const { return std::sqrt(r_hat_); }   // current adaptive R [m/s]
    int    recoveries() const { return recoveries_; }            // gate recoveries so far
    int    rejectedTotal() const { return rejected_total_; }     // gated samples so far
    double heaveVelocity() const { return heave_vel_; }
    bool isInitialized() const { return initialized_; }

    // Predict the heave position and velocity T seconds into the future by
    // propagating the identified harmonic modes forward in closed form
    // (same z̈ + ω²z = 0 solution as the one-step transition, with dt -> T).
    // Outputs 0 and does nothing if not yet initialized.
    void predict(double T, double& pos_pred, double& vel_pred) const;

    // False when the filter has diverged this step (output non-finite or beyond
    // physical limits). The node uses this to withhold the estimate and force a
    // re-identification instead of publishing garbage.
    bool isHealthy() const { return healthy_; }

    // Sum of the identified mode amplitudes [m] behind the current state --
    // the scale the estimate is expected to stay within. Reported alongside a
    // divergence so it is obvious whether the filter outgrew its own model.
    double identifiedAmplitude() const { return amp_sum_; }

private:
    double dt_;
    double q_pos_, q_vel_, q_omega_, q_off_, r_meas_;

    // Physical / robustness bounds.
    double omega_max_;   // max mode frequency [rad/s] — swell is well under this
    double nis_gate_;    // reject a measurement if innov^2/S exceeds this
    double vel_limit_;   // |heave velocity| beyond this [m/s] => diverged
    bool   healthy_ = true;

    // Scale-free noise: online statistics of the measurement and innovations.
    double r_alpha_;          // EMA weight per step, dt / r_tau_s
    int    max_rejects_;      // consecutive gated samples before recovery
    double r_hat_   = 0.0;    // adaptive measurement-noise variance [(m/s)^2]
    double sig_var_ = 0.0;    // EMA of the measured velocity's variance [(m/s)^2]
    double sig_mean_ = 0.0;   // EMA of the measured velocity [m/s]
    bool   stats_init_ = false;
    int    consecutive_rejects_ = 0;
    int    recoveries_ = 0;
    int    rejected_total_ = 0;

    // Sum of the amplitudes of the modes the filter was last initialised with:
    // the largest heave the identification actually supports. The estimate is
    // physically not allowed to exceed it by much, so it doubles as a tight
    // divergence check -- much tighter than the fixed 5 m/s velocity limit,
    // which a filter tracking accelerometer noise stays comfortably inside
    // while still being several times too large.
    double amp_sum_ = 0.0;

    bool initialized_ = false;
    int nm_        = 0;
    int state_dim_ = 0;

    Eigen::VectorXd x_;   // state estimate
    Eigen::MatrixXd P_;   // covariance (kept s.p.d. via Joseph form)

    double heave_pos_ = 0.0;
    double heave_vel_ = 0.0;

    Eigen::Vector3d modeTransition(const Eigen::Vector3d& xj) const;
    Eigen::Matrix3d modeJacobian(const Eigen::Vector3d& xj) const;
    Eigen::MatrixXd buildQ() const;
    void            checkObservability();
    void            inflateCovariance();

    int modeOffset(int j) const { return j * 3; }
};

}  // namespace heave_estimator
