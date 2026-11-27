#pragma once
// Causal visuomotor operator model for the planar (CoreXY) SIL benchmark. docs/Planar2D.md section 4.
//
// It generalises firmware/sim/operator_model.h to a closed 2-D corridor, in the path frame:
//   * along the path: velocity servo with muscle saturation (intrinsic viscosity on the true velocity, delayed
//     proprioceptive correction), slowing for previewed curvature and after perceived contacts;
//   * across the path: equilibrium-point control (intrinsic limb stiffness/damping about a commanded point,
//     no delay) whose command = previewed path point + delayed visual correction + Schmidt-law command noise;
//   * physiological tremor (8-11 Hz resonators, one per Cartesian axis) that grows with grip co-contraction;
//   * signal-dependent motor noise; grip from previewed demand + startle + OU stress (causal) or OU only (null).
// What the simulated human can use: delayed vision of the carriage and of the drawn corridor ahead, delayed
// proprioceptive velocity, delayed contact buzz. Never: true lateral error, wall penetration, controller state.
//
// Parameters that differ from the 1-D model, and why. They were calibrated on Mode A (no damping) data of
// development seed 1001 ONLY; assisted dev runs made with the earlier, uncalibrated values were discarded
// (docs/Planar2D_preregistration.md section 1):
//   k_limb_n / b_limb_n: the hand now holds a ~1.9 kg carriage with the whole arm (endpoint impedance), not a
//   60 g stylus with the fingertips, so 1-D fingertip values (60 N/m, 2.6 N*s/m) are replaced by values of the
//   same order of magnitude as measured human arm endpoint stiffness and damping (e.g. Mussa-Ivaldi et al.
//   1985; Tsuji et al. 1995); they are not fitted to those data. g_visual: 8 -> 2, because the 1-D gain made
//   the heavier carriage oscillate at 0.5-2 Hz in Mode A. tremor_n: arm tremor force acts on both axes.

#include <math.h>
#include <stdint.h>
#include <random>
#include <vector>
#include <algorithm>
#include "plant2d.h"
#include "operator_model.h"     // GripModel

struct Operator2DParams {
    // Trial-level (drawn once per run, shared by every mode)
    float pace_scale      = 1.0f;
    float tremor_scale    = 1.0f;
    float tremor_freq_hz  = 9.5f;
    int   visual_delay    = 50;       // ticks
    // Population parameters
    int   proprio_delay   = 15;
    int   audio_delay     = 30;
    float v_cruise        = 0.095f;   // m/s
    float b_intrinsic_t   = 12.0f;    // N*s/m intrinsic viscosity about the intended along-path speed
    float k_v             = 15.0f;    // N*s/m delayed proprioceptive speed correction
    float f_max           = 6.0f;     // N muscle saturation (along the path)
    float curve_slowdown  = 0.8f;
    float startle_slowdown = 0.35f;
    float preview_near    = 0.005f;   // m of arc length ahead of the perceived position
    float preview_far     = 0.015f;
    float k_limb_n        = 250.0f;   // N/m endpoint stiffness across the path
    float b_limb_n        = 20.0f;    // N*s/m endpoint damping across the path (Mode A calibration, dev seed 1001)
    float g_visual        = 2.0f;     // 1/s visual correction gain (Mode A calibration, dev seed 1001; 1-D: 8)
    float lead_time       = 0.06f;    // s aim lead
    float tremor_n        = 0.15f;    // N RMS physiological tremor per Cartesian axis at rest
    float cocontraction_k = 1.0f;
    float sdn_base_n      = 0.010f;
    float sdn_gain        = 0.020f;
    // Schmidt's law: command noise across the path, SD = schmidt_k x (speed of the commanded aim point
    // perpendicular to the hand's own perceived heading). On a straight path this is zero, as in 1-D.
    float schmidt_k       = 0.04f;    // s
    // Reach-and-hold task
    float slow_dist       = 0.015f;   // m: along-path speed tapers as sqrt(d / slow_dist) near the target
    float hold_switch     = 0.002f;   // m: perceived distance at which the operator switches to holding
    float hold_drift_m    = 0.0001f;  // m RMS postural drift of the hold equilibrium (OU, tau 0.5 s, per axis)
    GripModel grip_model  = GripModel::Causal;
};

class Operator2D {
public:
    Operator2D(const Operator2DParams& op, const Plant2D& plant, uint32_t noise_seed)
        : op_(op), plant_(plant), rng_(noise_seed), gauss_(0.0f, 1.0f) {
        const int hist = std::max(op_.visual_delay, std::max(op_.proprio_delay, op_.audio_delay)) + 2;
        hx_.assign(hist, 0.0f); hy_.assign(hist, 0.0f); hvx_.assign(hist, 0.0f); hvy_.assign(hist, 0.0f);
        hc_.assign(hist, 0);
        const float w = 2.0f * 3.14159265f * op_.tremor_freq_hz * CONTROL_DT_SEC;
        const float r = 1.0f - w / (2.0f * 4.0f);
        tr_a1_ = 2.0f * r * cosf(w);
        tr_a2_ = -r * r;
        tr_gain_ = 1.0f;
        tr_gain_ = 1.0f / measureResonatorRms();
        const Plant2DState& s = plant_.state();
        for (int i = 0; i < hist; ++i) { hx_[i] = (float)s.x; hy_[i] = (float)s.y; }
        theta_v_ = atan2(s.y, s.x);
    }

    float gripNewtons() const { return grip_n_; }
    uint16_t gripAdc() {
        const float a = grip_n_ / (grip_n_ + FSR_FORCE_SCALE_N);
        int v = (int)lroundf(a * ADC_FULL_SCALE + 6.0f * gauss_(rng_));
        if (v < 0) v = 0;
        if (v > 16383) v = 16383;
        return (uint16_t)v;
    }

    HandInput2D tick(int tick_index) {
        const float dt = CONTROL_DT_SEC;
        const float t = tick_index * dt;
        const Plant2DState& s = plant_.state();

        // ---- perception (delayed, noisy) ----
        const int n = (int)hx_.size();
        hx_[head_] = (float)s.x; hy_[head_] = (float)s.y; hvx_[head_] = (float)s.vx; hvy_[head_] = (float)s.vy;
        hc_[head_] = s.contact_event ? 1 : 0;
        auto past = [&](const std::vector<float>& h, int d) { return h[(head_ - d + n * 4) % n]; };
        const float x_v = past(hx_, op_.visual_delay) + 0.0001f * gauss_(rng_);
        const float y_v = past(hy_, op_.visual_delay) + 0.0001f * gauss_(rng_);
        const float vx_p = past(hvx_, op_.proprio_delay) + 0.002f * gauss_(rng_);
        const float vy_p = past(hvy_, op_.proprio_delay) + 0.002f * gauss_(rng_);
        const bool heard_contact = hc_[(head_ - op_.audio_delay + n * 4) % n] != 0;
        head_ = (head_ + 1) % n;
        if (plant_.isReach()) return reachTick(tick_index, t, x_v, y_v, vx_p, vy_p);

        // Perceived path parameter (continuous angle) and along-path speed.
        double th_raw = atan2((double)y_v, (double)x_v);
        double d = th_raw - wrapPi(theta_v_);
        d = wrapPi(d);
        theta_v_ += d;
        double vtx, vty;
        plant_.tangent(theta_v_, vtx, vty);
        const float s_p = (float)(vx_p * vtx + vy_p * vty);       // perceived along-path speed (delayed)

        // Internal forward model compensates (imperfectly) for the visual delay; the hand pushes along the
        // path tangent at the PREDICTED position (steering with the delayed heading would bias the carriage
        // sideways on every curve, which no skilled operator does).
        const double dth_ds = 1.0 / plant_.dsdtheta(theta_v_);
        const double th_pred = theta_v_ + 0.9 * s_p * (op_.visual_delay * dt) * dth_ds;
        double ptx, pty;
        plant_.tangent(th_pred, ptx, pty);
        const float s_true = (float)(s.vx * ptx + s.vy * pty);    // used only by intrinsic muscle viscosity

        // ---- previewed demand: mean |curvature deviation| ahead, 0..1 ----
        const double k0 = 1.0 / plant_.params().r0, kscale = plant_.curvatureScale();
        float d_prev = 0.0f;
        int n_prev = 0;
        for (float ds = op_.preview_near; ds <= op_.preview_far + 1e-6f; ds += 0.001f, ++n_prev) {
            const double th = th_pred + ds / plant_.dsdtheta(th_pred);
            d_prev += (float)std::min(1.0, fabs(plant_.curvature(th) - k0) / kscale);
        }
        d_prev /= (float)n_prev;
        demand_ += (1.0f - expf(-dt / 0.15f)) * (d_prev - demand_);

        if (heard_contact) startle_ = std::min(1.5f, startle_ + 1.0f);
        startle_ *= expf(-dt / 0.8f);

        // ---- grip ----
        const float rho_s = expf(-dt / ((op_.grip_model == GripModel::Causal) ? 2.0f : 1.0f));
        const float sig_s = (op_.grip_model == GripModel::Causal) ? 0.6f : 1.4f;
        stress_ = rho_s * stress_ + sig_s * sqrtf(1.0f - rho_s * rho_s) * gauss_(rng_);
        float grip_cmd = 2.0f + stress_;
        if (op_.grip_model == GripModel::Causal) grip_cmd += 3.5f * demand_ + 2.5f * std::min(1.0f, startle_);
        if (grip_cmd < 0.3f) grip_cmd = 0.3f;
        grip_n_ = (tick_index == 0) ? grip_cmd : grip_n_ + (1.0f - expf(-dt / 0.06f)) * (grip_cmd - grip_n_);
        const float grip_norm = std::min(1.0f, std::max(0.0f, (grip_n_ - 2.0f) / 6.0f));

        // ---- along-path velocity servo ----
        const float env = 1.0f - expf(-t / 0.16f);
        const float v_des = env * op_.v_cruise * op_.pace_scale / (1.0f + op_.curve_slowdown * demand_)
                          * (1.0f - op_.startle_slowdown * std::min(1.0f, startle_));
        const float f_reach = op_.f_max * tanhf((op_.b_intrinsic_t * (v_des - s_true) + op_.k_v * (v_des - s_p)) / op_.f_max);

        // ---- noise ----
        const float rho_n = expf(-dt / 0.015f);
        const float sig_t = op_.sdn_base_n + op_.sdn_gain * fabsf(f_reach);
        nt_ = rho_n * nt_ + sig_t * sqrtf(1.0f - rho_n * rho_n) * gauss_(rng_);
        const float trem_amp = op_.tremor_scale * (1.0f + 1.5f * grip_norm);
        const float trem_x = op_.tremor_n * trem_amp * resonate(trx_);
        const float trem_y = op_.tremor_n * trem_amp * resonate(try_);

        // ---- across-path equilibrium point ----
        const float lead = std::min(0.010f, std::max(0.0f, s_p * op_.lead_time));
        const double th_aim = th_pred + lead * dth_ds;
        double atx, aty;
        plant_.tangent(th_aim, atx, aty);
        const double anx = aty, any = -atx;                       // outward normal at the aim point
        const float e_v = (float)plant_.lateralErrorAt(x_v, y_v); // perceived (delayed) lateral error
        corr_ += dt * (op_.g_visual * (-e_v) - 0.5f * corr_);
        // Schmidt-law command noise: aim-point velocity component perpendicular to the perceived heading.
        const float vp = sqrtf(vx_p * vx_p + vy_p * vy_p);
        float steer_rate = 0.0f;
        if (vp > 0.005f) {
            const float hx = vx_p / vp, hy = vy_p / vp;
            steer_rate = fabsf(s_p * (float)(atx * hy - aty * hx));
        }
        steer_f_ += (1.0f - expf(-dt / 0.05f)) * (steer_rate - steer_f_);
        const float rho_c = expf(-dt / 0.05f);
        ncmd_ = rho_c * ncmd_ + op_.schmidt_k * steer_f_ * sqrtf(1.0f - rho_c * rho_c) * gauss_(rng_);
        const double off = corr_ + ncmd_;
        const double ex = plant_.pathX(th_aim) + anx * off, ey = plant_.pathY(th_aim) + any * off;
        const float f_lat_est = fabsf(op_.k_limb_n * (float)off);
        const float sig_n = 0.004f + op_.sdn_gain * f_lat_est;
        nn_ = rho_n * nn_ + sig_n * sqrtf(1.0f - rho_n * rho_n) * gauss_(rng_);

        // Co-contraction stiffens the limb across the path (damping scaled to keep the damping ratio).
        const float stiff = 1.0f + op_.cocontraction_k * grip_norm;
        const float kn = op_.k_limb_n * stiff, bn = op_.b_limb_n * sqrtf(stiff);
        HandInput2D h;
        // Across-path impedance about the equilibrium point, oriented by the aim-point normal.
        h.kxx = (float)(kn * anx * anx); h.kxy = (float)(kn * anx * any); h.kyy = (float)(kn * any * any);
        h.dxx = (float)(bn * anx * anx); h.dxy = (float)(bn * anx * any); h.dyy = (float)(bn * any * any);
        h.x_eq = (float)ex; h.y_eq = (float)ey;
        // Along-path drive along the perceived tangent, plus noise and tremor.
        h.fx = (float)((f_reach + nt_) * ptx + nn_ * anx) + trem_x;
        h.fy = (float)((f_reach + nt_) * pty + nn_ * any) + trem_y;
        return h;
    }

private:
    // Grip (co-contraction) for the reach task; returns the normalised grip used for limb stiffening.
    // Same structure and constants as the corridor grip below (rest + demand + OU stress).
    float updateGrip(int tick_index, float d_target) {
        const float dt = CONTROL_DT_SEC;
        demand_ += (1.0f - expf(-dt / 0.15f)) * (d_target - demand_);
        const float rho_s = expf(-dt / ((op_.grip_model == GripModel::Causal) ? 2.0f : 1.0f));
        const float sig_s = (op_.grip_model == GripModel::Causal) ? 0.6f : 1.4f;
        stress_ = rho_s * stress_ + sig_s * sqrtf(1.0f - rho_s * rho_s) * gauss_(rng_);
        float grip_cmd = 2.0f + stress_;
        if (op_.grip_model == GripModel::Causal) grip_cmd += 3.5f * demand_;
        if (grip_cmd < 0.3f) grip_cmd = 0.3f;
        grip_n_ = (tick_index == 0) ? grip_cmd : grip_n_ + (1.0f - expf(-dt / 0.06f)) * (grip_cmd - grip_n_);
        return std::min(1.0f, std::max(0.0f, (grip_n_ - 2.0f) / 6.0f));
    }

    // Reach-and-hold: along-line velocity servo that tapers into the target, then 2-D equilibrium-point
    // holding with delayed visual correction and postural drift. Precision demand (and, in the causal grip
    // model, grip) rises over the last 20 mm and stays high while holding.
    HandInput2D reachTick(int tick_index, float t, float x_v, float y_v, float vx_p, float vy_p) {
        const float dt = CONTROL_DT_SEC;
        const Plant2DState& s = plant_.state();
        const double ux = plant_.headingX(), uy = plant_.headingY(), nx = -uy, ny = ux;
        const double tx = plant_.targetX(), ty = plant_.targetY();
        const float sp = (float)(vx_p * ux + vy_p * uy);                     // perceived speed along the line
        const float s_true = (float)(s.vx * ux + s.vy * uy);
        const double s_pred = plant_.reachAlongAt(x_v, y_v) + 0.9 * sp * (op_.visual_delay * dt);
        const double d_rem = plant_.params().reach_dist - s_pred;
        const double dist_v = std::hypot(x_v - tx, y_v - ty);
        if (dist_v < op_.hold_switch) holding_ = true;
        const float d_target = holding_ ? 1.0f : (float)std::min(1.0, std::max(0.0, 1.0 - d_rem / 0.020));
        const float grip_norm = updateGrip(tick_index, d_target);

        const float rho_n = expf(-dt / 0.015f);
        const float trem_amp = op_.tremor_scale * (1.0f + 1.5f * grip_norm);
        const float trem_x = op_.tremor_n * trem_amp * resonate(trx_);
        const float trem_y = op_.tremor_n * trem_amp * resonate(try_);
        const float stiff = 1.0f + op_.cocontraction_k * grip_norm;
        const float kn = op_.k_limb_n * stiff, bn = op_.b_limb_n * sqrtf(stiff);
        HandInput2D h;
        if (!holding_) {
            const float env = 1.0f - expf(-t / 0.16f);
            const float taper = (float)std::sqrt(std::min(1.0, std::max(0.0, d_rem / op_.slow_dist)));
            const float v_des = env * op_.v_cruise * op_.pace_scale * taper;
            const float f_reach = op_.f_max * tanhf((op_.b_intrinsic_t * (v_des - s_true) + op_.k_v * (v_des - sp)) / op_.f_max);
            const float sig_t = op_.sdn_base_n + op_.sdn_gain * fabsf(f_reach);
            nt_ = rho_n * nt_ + sig_t * sqrtf(1.0f - rho_n * rho_n) * gauss_(rng_);
            // Across the line: equilibrium point on the line, delayed visual correction.
            const float e_v = (float)plant_.reachLateralAt(x_v, y_v);
            corr_ += dt * (op_.g_visual * (-e_v) - 0.5f * corr_);
            const double s_aim = std::min((double)plant_.params().reach_dist, s_pred + std::max(0.0f, sp * op_.lead_time));
            h.x_eq = (float)(s_aim * ux + corr_ * nx); h.y_eq = (float)(s_aim * uy + corr_ * ny);
            h.kxx = (float)(kn * nx * nx); h.kxy = (float)(kn * nx * ny); h.kyy = (float)(kn * ny * ny);
            h.dxx = (float)(bn * nx * nx); h.dxy = (float)(bn * nx * ny); h.dyy = (float)(bn * ny * ny);
            h.fx = (float)((f_reach + nt_) * ux) + trem_x;
            h.fy = (float)((f_reach + nt_) * uy) + trem_y;
        } else {
            // Holding: isotropic endpoint impedance about the target + visual correction + postural drift.
            hcx_ += dt * (op_.g_visual * (float)(tx - x_v) - 0.5f * hcx_);
            hcy_ += dt * (op_.g_visual * (float)(ty - y_v) - 0.5f * hcy_);
            const float rho_d = expf(-dt / 0.5f);
            dfx_ = rho_d * dfx_ + op_.hold_drift_m * sqrtf(1.0f - rho_d * rho_d) * gauss_(rng_);
            dfy_ = rho_d * dfy_ + op_.hold_drift_m * sqrtf(1.0f - rho_d * rho_d) * gauss_(rng_);
            const float sig_h = op_.sdn_base_n;
            nt_ = rho_n * nt_ + sig_h * sqrtf(1.0f - rho_n * rho_n) * gauss_(rng_);
            nn_ = rho_n * nn_ + sig_h * sqrtf(1.0f - rho_n * rho_n) * gauss_(rng_);
            h.x_eq = (float)tx + hcx_ + dfx_; h.y_eq = (float)ty + hcy_ + dfy_;
            h.kxx = h.kyy = kn; h.kxy = 0.0f;
            h.dxx = h.dyy = bn; h.dxy = 0.0f;
            h.fx = nt_ + trem_x;
            h.fy = nn_ + trem_y;
        }
        return h;
    }

    static double wrapPi(double a) {
        const double PI = 3.14159265358979323846;
        while (a > PI) a -= 2.0 * PI;
        while (a < -PI) a += 2.0 * PI;
        return a;
    }
    struct Res { float y1 = 0.0f, y2 = 0.0f; };
    float resonate(Res& r) {
        const float y = tr_a1_ * r.y1 + tr_a2_ * r.y2 + tr_gain_ * gauss_(rng_);
        r.y2 = r.y1; r.y1 = y;
        return y;
    }
    float measureResonatorRms() {
        std::mt19937 tmp(12345);
        std::normal_distribution<float> g(0.0f, 1.0f);
        float y1 = 0, y2 = 0; double acc = 0; const int N = 40000;
        for (int i = 0; i < N; ++i) {
            const float y = tr_a1_ * y1 + tr_a2_ * y2 + g(tmp);
            y2 = y1; y1 = y;
            if (i >= 2000) acc += (double)y * y;
        }
        return (float)sqrt(acc / (N - 2000));
    }

    Operator2DParams op_;
    const Plant2D& plant_;
    std::mt19937 rng_;
    std::normal_distribution<float> gauss_;
    std::vector<float> hx_, hy_, hvx_, hvy_;
    std::vector<uint8_t> hc_;
    int head_ = 0;
    double theta_v_ = 0.0;
    float demand_ = 0.0f, startle_ = 0.0f, stress_ = 0.0f, grip_n_ = 2.0f;
    float nt_ = 0.0f, nn_ = 0.0f, corr_ = 0.0f, steer_f_ = 0.0f, ncmd_ = 0.0f;
    bool holding_ = false;
    float hcx_ = 0.0f, hcy_ = 0.0f, dfx_ = 0.0f, dfy_ = 0.0f;
    float tr_a1_, tr_a2_, tr_gain_;
    Res trx_, try_;
};
