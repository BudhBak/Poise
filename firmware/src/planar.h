#pragma once
// SymbioGrip PlanarEngine: 500 Hz damping control for a 2-DOF CoreXY haptic stabilizer.
//
// One source file is shared verbatim by the RA4M1 firmware (src.ino, SG_AXES = 2), the planar SIL
// benchmark (firmware/sim/planar_bench.cpp) and the cycle-budget probe (firmware/sim/arm_probe.cpp).
// Design, derivations and the pre-registered evaluation: docs/Planar2D.md.
//
// Blindness contract (same as the 1-D HapticEngine): the only inputs are the grip ADC reading and the two
// quadrature encoder counts (belt A, belt B) at a fixed 500 Hz rate, plus the experimenter-selected mode.
// No task geometry, path, wall, lateral error, trial identity or time is visible to the controller.
//
// Kinematics (CoreXY, constant Jacobian):
//   s_a = x + y,  s_b = x - y          x = (s_a + s_b) / 2,  y = (s_a - s_b) / 2
//   F_x = F_a + F_b,  F_y = F_a - F_b   F_a = (F_x + F_y) / 2, F_b = (F_x - F_y) / 2
//
// Modes:
//   A  motors coast (no assistance)
//   I  isotropic fixed damper        B = b_iso * I                        (v2 mode B lifted to 2-D)
//   C  isotropic adaptive damper     B = b(difficulty) * I               (v2 mode C lifted to 2-D)
//   X  world-axis anisotropic damper B = diag(b_par, b_perp)             (control: fixed axes)
//   F  tangent-aligned damper        B = b_perp I - (b_perp - b_par') t t^T (fixed b_perp)
//   T  tangent-aligned adaptive      as F, b_perp = b(difficulty) in [PERP_MIN, PERP_MAX]
//   V  speed-scheduled isotropic     B = b_par' I                         (control: same motion-state
//                                    schedule as F without direction; separates scheduling from alignment)
// where t is the unit direction of the 4 Hz low-passed (voluntary) velocity, rotated forward by its own
// turning rate times the filter group delay, and b_par' = b_perp - w (b_perp - b_par) with the speed
// confidence w = s^2 / (s^2 + S0^2): at rest the damper is isotropic at b_perp; while moving, damping
// along the direction of motion drops to b_par and damping across it stays at b_perp.
//
// B is symmetric positive semi-definite at every tick, so F.v = -v^T B v <= 0 in continuous time however
// fast t turns. Sampled-data effects are covered by the per-motor zero-order-hold passivity observer and
// the passivity controller (identical construction to admittance.h, applied to each belt coordinate).
//
// Plain C++11, no Arduino dependencies.

#include <stdint.h>
#include <math.h>
#include "config.h"
#include "admittance.h"     // ActuatorParams, MotorCommand, EngineFault, shared filter coefficients

// The per-axis filter code is written once and expanded twice (no loop): the RA4M1 static cycle bound
// (telemetry/scripts/arm_cycle_budget.py) charges every loop 16 iterations, so straight-line code is what
// makes that bound describe the instructions that actually execute.
#if defined(__GNUC__)
#define SG_ALWAYS_INLINE inline __attribute__((always_inline))
#else
#define SG_ALWAYS_INLINE __forceinline
#endif

struct PlanarCommand {
    MotorCommand a;          // belt-A motor, duty sign = force along +s_a
    MotorCommand b;          // belt-B motor, duty sign = force along +s_b
};

class PlanarEngine {
public:
    // 2nd-order Butterworth low-pass on raw Cartesian velocity, fc = 4 Hz, fs = 500 Hz (direction estimate).
    // Parsed and checked against a fresh design by telemetry/scripts/verify_planar.py.
    static constexpr float DIR_B0 = 6.098547187e-04f, DIR_B1 = 1.219709437e-03f, DIR_B2 = 6.098547187e-04f;
    static constexpr float DIR_A1 = -1.928942263f, DIR_A2 = 0.9313816821f;

    explicit PlanarEngine(const ActuatorParams& p = defaultActuatorParams())
        : act_(p), mode_('T'), pc_enabled_(true), lead_enabled_(true),
          b_iso_(PLANAR_B_ISO_FIXED), b_par_(PLANAR_B_PAR), b_perp_fixed_(PLANAR_B_PERP_FIXED),
          b_axis_x_(PLANAR_B_PAR), b_axis_y_(PLANAR_B_PERP_FIXED), deadband_(PLANAR_VEL_DEADBAND) {
        reset(0, 0);
    }

    // ---- Simulation / verification setters (the firmware keeps the config.h values) ----
    void setPassivityControllerEnabled(bool on) { pc_enabled_ = on; }
    void setDirectionLeadEnabled(bool on)       { lead_enabled_ = on; }
    void setVelocityDeadband(float v)           { deadband_ = v < 0.0f ? 0.0f : v; }
    void setIsoDamping(float b)                 { b_iso_ = clampB(b); }
    void setParDamping(float b)                 { b_par_ = clampB(b); }
    void setPerpFixedDamping(float b)           { b_perp_fixed_ = clampB(b); }
    void setAxisDamping(float bx, float by)     { b_axis_x_ = clampB(bx); b_axis_y_ = clampB(by); }

    static bool validMode(char m) {
        return m == 'A' || m == 'I' || m == 'C' || m == 'X' || m == 'F' || m == 'T' || m == 'V';
    }

    void setMode(char mode, int32_t counts_a, int32_t counts_b) {
        if (validMode(mode)) mode_ = mode;
        reset(counts_a, counts_b);
    }

    // Full state hygiene: every filter, estimator, observer and latch returns to its initial value.
    void reset(int32_t counts_a, int32_t counts_b) {
        prev_a_ = counts_a; prev_b_ = counts_b;
        first_sample_ = true;
        x_m_ = 0.5f * (float)(counts_a + counts_b) / COUNTS_PER_METER;
        y_m_ = 0.5f * (float)(counts_a - counts_b) / COUNTS_PER_METER;
        resetAxis(0);
        resetAxis(1);
        tremor_ms_ = tremor_rms_ = 0.0f;
        grip_n_ = grip_norm_ = tremor_norm_ = difficulty_ = 0.0f;
        grip_base_ = grip_excess_norm_ = difficulty_rel_ = 0.0f;
        omega_f_ = 0.0f;
        tx_ = 1.0f; ty_ = 0.0f; w_dir_ = 0.0f; lead_rad_ = 0.0f;

        const float b0 = adaptiveFloor();
        slewed_b_ = b_adapt_ = b0;
        sm_x1_ = sm_x2_ = sm_y1_ = sm_y2_ = b0;
        bxx_ = byy_ = bxy_ = 0.0f;
        b_along_ = b_across_ = 0.0f;

        beta_ = 0.0f;
        energy_j_ = 0.0f;
        prev_coast_ = true;
        fx_cmd_ = fy_cmd_ = ia_cmd_ = ib_cmd_ = 0.0f;
        last_.a.duty = last_.b.duty = 0.0f;
        last_.a.coast = last_.b.coast = true;
        fault_ = FAULT_NONE;
        pc_activations_ = 0;
        sat_ticks_ = 0;
    }

    // One 500 Hz control step. Inputs are raw sensor counts only.
    PlanarCommand step(uint16_t grip_adc, int32_t counts_a, int32_t counts_b) {
        const float dt = CONTROL_DT_SEC;
        if (first_sample_) { prev_a_ = counts_a; prev_b_ = counts_b; }
        const int32_t da = counts_a - prev_a_;
        const int32_t db = counts_b - prev_b_;
        prev_a_ = counts_a; prev_b_ = counts_b;
        if (da > ENCODER_MAX_JUMP || da < -ENCODER_MAX_JUMP || db > ENCODER_MAX_JUMP || db < -ENCODER_MAX_JUMP) {
            fault_ = FAULT_ENCODER_JUMP;
        }
        const float dsa = (float)da / COUNTS_PER_METER;
        const float dsb = (float)db / COUNTS_PER_METER;
        x_m_ = 0.5f * (float)(counts_a + counts_b) / COUNTS_PER_METER;
        y_m_ = 0.5f * (float)(counts_a - counts_b) / COUNTS_PER_METER;

        // ---- 1. Passivity observer: exact ZOH bound, summed over the two motors (belt coordinates) ----
        //   E_out,i <= (kt/R) V_i ds_i - b_emf ds_i^2 / T      (Cauchy-Schwarz, as in admittance.h)
        if (!prev_coast_) {
            const float g = act_.kt_eff / act_.r_ohm, be = act_.bEmf();
            const float e_out = g * (prev_volts_[0] * dsa + prev_volts_[1] * dsb) - be * (dsa * dsa + dsb * dsb) / dt;
            energy_j_ -= e_out;
            if (energy_j_ > PO_ENERGY_CAP_J) energy_j_ = PO_ENERGY_CAP_J;
        }

        // ---- 2. Cartesian velocity: backward difference + 25 Hz Butterworth (per axis) ----
        vr_[0] = 0.5f * (dsa + dsb) / dt;
        vr_[1] = 0.5f * (dsa - dsb) / dt;
        const float acc_ms = axisFilters(0, dt) + axisFilters(1, dt);
        tremor_ms_ += TREMOR_MS_ALPHA * (acc_ms - tremor_ms_);
        tremor_rms_ = sqrtf(tremor_ms_);

        // ---- 5. Grip and difficulty (identical to the 1-D engine) ----
        float a = (float)grip_adc / ADC_FULL_SCALE;
        if (a > 0.995f) a = 0.995f;
        if (a < 0.0f) a = 0.0f;
        const float grip_inst_n = FSR_FORCE_SCALE_N * a / (1.0f - a);
        grip_n_ = first_sample_ ? grip_inst_n : grip_n_ + GRIP_LP_ALPHA * (grip_inst_n - grip_n_);
        grip_norm_ = clamp01((grip_n_ - GRIP_REST_N) / (GRIP_FULL_N - GRIP_REST_N));
        tremor_norm_ = clamp01((tremor_rms_ - TREMOR_RMS_FLOOR) / TREMOR_RMS_SPAN);
        difficulty_ = clamp01(DIFF_W_GRIP * grip_norm_ + DIFF_W_TREMOR * tremor_norm_);
        // Mode T reads grip RELATIVE to a slow personal baseline (rises with tau 30 s, falls with tau 1 s), so a
        // firm resting grip is not mistaken for difficulty (the v2 Mode C failure found in the v3 lab).
        if (first_sample_) grip_base_ = grip_n_;
        else grip_base_ += ((grip_n_ > grip_base_) ? PLANAR_GRIP_BASE_UP_ALPHA : PLANAR_GRIP_BASE_DOWN_ALPHA) * (grip_n_ - grip_base_);
        grip_excess_norm_ = clamp01((grip_n_ - grip_base_) / (GRIP_FULL_N - GRIP_REST_N));
        difficulty_rel_ = clamp01(DIFF_W_GRIP * grip_excess_norm_ + DIFF_W_TREMOR * tremor_norm_);
        first_sample_ = false;

        // ---- 6. Adaptive coefficient (modes C and T): v2 slew limiter + critically damped smoother ----
        if (mode_ == 'C' || mode_ == 'T') {
            const float lo = adaptiveFloor(), hi = (mode_ == 'C') ? DAMPING_MAX : PLANAR_B_PERP_MAX;
            const float b_target = lo + ((mode_ == 'C') ? difficulty_ : difficulty_rel_) * (hi - lo);
            const float max_rise = DAMPING_SLEW_ATTACK * dt, max_fall = DAMPING_SLEW_RELEASE * dt;
            if (b_target - slewed_b_ > max_rise)       slewed_b_ += max_rise;
            else if (slewed_b_ - b_target > max_fall)  slewed_b_ -= max_fall;
            else                                       slewed_b_ = b_target;
            b_adapt_ = HapticEngine::SM_B0 * slewed_b_ + HapticEngine::SM_B1 * sm_x1_ + HapticEngine::SM_B2 * sm_x2_
                     - HapticEngine::SM_A1 * sm_y1_ - HapticEngine::SM_A2 * sm_y2_;
            sm_x2_ = sm_x1_; sm_x1_ = slewed_b_;
            sm_y2_ = sm_y1_; sm_y1_ = b_adapt_;
        }

        // ---- 7. Direction of voluntary motion, with lead compensation of the filter delay ----
        const float s2 = vd_[0] * vd_[0] + vd_[1] * vd_[1];
        const float s02 = PLANAR_DIR_SPEED0 * PLANAR_DIR_SPEED0;
        w_dir_ = s2 / (s2 + s02);
        lead_rad_ = 0.0f;
        if (s2 > 0.04f * s02) {                       // s > S0 / 5: direction is defined
            const float inv_s = 1.0f / sqrtf(s2);
            float tx = vd_[0] * inv_s, ty = vd_[1] * inv_s;
            if (lead_enabled_) {
                // Turning rate of the voluntary velocity: omega = (v x dv/dt) / |v|^2.
                const float ax = (vd_[0] - prev_vd_[0]) / dt, ay = (vd_[1] - prev_vd_[1]) / dt;
                // The rate is low-passed (PLANAR_DIR_RATE_ALPHA, ~1.5 Hz) before use: unfiltered, the lead
                // differentiates the tremor-band wobble of the direction estimate and rotates the low-damping
                // axis toward the instantaneous tremor velocity (measured: cross-track damping 24 -> 7..16 N*s/m
                // at 6-12 Hz, planar_bench --verify "heading").
                omega_f_ += PLANAR_DIR_RATE_ALPHA * ((vd_[0] * ay - vd_[1] * ax) / s2 - omega_f_);
                float d = PLANAR_DIR_LEAD_S * omega_f_;
                if (d > PLANAR_DIR_LEAD_MAX) d = PLANAR_DIR_LEAD_MAX;
                if (d < -PLANAR_DIR_LEAD_MAX) d = -PLANAR_DIR_LEAD_MAX;
                const float d2 = d * d;
                const float c = 1.0f - 0.5f * d2 + d2 * d2 / 24.0f;      // |error| < 2e-5 for |d| <= 0.6
                const float sn = d * (1.0f - d2 / 6.0f + d2 * d2 / 120.0f);
                const float rx = tx * c - ty * sn, ry = tx * sn + ty * c;
                const float n = 1.0f / sqrtf(rx * rx + ry * ry);
                tx = rx * n; ty = ry * n;
                lead_rad_ = d;
            }
            tx_ = tx; ty_ = ty;
        }

        // ---- 8. Damping matrix (symmetric, positive semi-definite by construction) ----
        switch (mode_) {
            case 'I': setIso(b_iso_); break;
            case 'C': setIso(b_adapt_); break;
            case 'X': bxx_ = b_axis_x_; byy_ = b_axis_y_; bxy_ = 0.0f; b_along_ = b_axis_x_; b_across_ = b_axis_y_; break;
            case 'F': setTangent(b_perp_fixed_, w_dir_); break;
            case 'T': {
                // Difficulty also withdraws the anisotropy: relaxed and moving -> free along the path;
                // gripping hard or trembling -> held steady in every direction.
                const float r = clamp01((b_adapt_ - PLANAR_B_PERP_MIN) / (PLANAR_B_PERP_MAX - PLANAR_B_PERP_MIN));
                setTangent(b_adapt_, w_dir_ * (1.0f - r));
                break;
            }
            case 'V': setIso(b_perp_fixed_ - w_dir_ * (b_perp_fixed_ - b_par_)); break;
            default:  bxx_ = byy_ = bxy_ = 0.0f; b_along_ = b_across_ = 0.0f; break;
        }

        // ---- 9. Passivity controller: isotropic extra damping on the UNFILTERED velocity ----
        const float vr2 = vr_[0] * vr_[0] + vr_[1] * vr_[1];
        beta_ = 0.0f;
        if (pc_enabled_ && mode_ != 'A' && energy_j_ < 0.0f && vr2 > VEL_DEADBAND * VEL_DEADBAND) {
            beta_ = -energy_j_ / (vr2 * dt);
            if (beta_ > PC_BETA_MAX) beta_ = PC_BETA_MAX;
            pc_activations_++;
        }

        // ---- 10. Actuation: Cartesian force -> belt forces -> currents -> voltages ----
        const float vf2 = vf_[0] * vf_[0] + vf_[1] * vf_[1];
        if (vf2 > VEL_FAULT * VEL_FAULT) fault_ = FAULT_OVERSPEED;
        fx_cmd_ = -(bxx_ * vf_[0] + bxy_ * vf_[1]) - beta_ * vr_[0];
        fy_cmd_ = -(bxy_ * vf_[0] + byy_ * vf_[1]) - beta_ * vr_[1];

        PlanarCommand cmd;
        cmd.a.duty = cmd.b.duty = 0.0f;
        cmd.a.coast = cmd.b.coast = true;
        const bool drive = (mode_ != 'A') && (fault_ == FAULT_NONE) &&
                           (vf2 >= deadband_ * deadband_ || beta_ > 0.0f);
        if (drive) {
            float ia = 0.5f * (fx_cmd_ + fy_cmd_) / act_.kt_eff;
            float ib = 0.5f * (fx_cmd_ - fy_cmd_) / act_.kt_eff;
            // Current limit by uniform scaling: keeps the Cartesian force direction, so a dissipative
            // force stays dissipative (per-motor clipping would rotate it).
            const float imax = fabsf(ia) > fabsf(ib) ? fabsf(ia) : fabsf(ib);
            if (imax > act_.i_max) {
                const float k = act_.i_max / imax;
                ia *= k; ib *= k;
                sat_ticks_++;
            }
            ia_cmd_ = ia; ib_cmd_ = ib;
            // Back-EMF feed-forward per motor on the filtered belt velocity; dropped while beta > 0
            // (plain voltage drive keeps 2 K_t^2/R of electrical damping in x-y; see admittance.h).
            const float comp = (beta_ > 0.0f) ? 0.0f : act_.bemf_comp;
            const float va_f = vf_[0] + vf_[1], vb_f = vf_[0] - vf_[1];
            cmd.a.duty = clampDuty((ia * act_.r_ohm + comp * act_.kt_eff * va_f) / act_.v_supply);
            cmd.b.duty = clampDuty((ib * act_.r_ohm + comp * act_.kt_eff * vb_f) / act_.v_supply);
            cmd.a.coast = cmd.b.coast = false;
        } else {
            fx_cmd_ = fy_cmd_ = 0.0f;
            ia_cmd_ = ib_cmd_ = 0.0f;
        }
        prev_volts_[0] = cmd.a.coast ? 0.0f : cmd.a.duty * act_.v_supply;
        prev_volts_[1] = cmd.b.coast ? 0.0f : cmd.b.duty * act_.v_supply;
        prev_coast_ = cmd.a.coast;
        last_ = cmd;
        return cmd;
    }

    // ---- Accessors ----
    char  mode() const              { return mode_; }
    float x() const                 { return x_m_; }
    float y() const                 { return y_m_; }
    float vx() const                { return vf_[0]; }
    float vy() const                { return vf_[1]; }
    float tangentX() const          { return tx_; }
    float tangentY() const          { return ty_; }
    float directionWeight() const   { return w_dir_; }
    float leadRad() const           { return lead_rad_; }
    float dampingAlong() const      { return (mode_ == 'A') ? 0.0f : b_along_ + beta_; }
    float dampingAcross() const     { return (mode_ == 'A') ? 0.0f : b_across_ + beta_; }
    // Dose = mean eigenvalue of the applied damping matrix (tr(B)/2), including the PC term.
    float dampingDose() const       { return (mode_ == 'A') ? 0.0f : 0.5f * (bxx_ + byy_) + beta_; }
    float bxx() const               { return bxx_; }
    float bxy() const               { return bxy_; }
    float byy() const               { return byy_; }
    float passivityBeta() const     { return beta_; }
    // Difficulty the active mode uses: v2 absolute-grip difficulty (C) or baseline-relative difficulty (T).
    float difficulty() const        { return (mode_ == 'T') ? difficulty_rel_ : difficulty_; }
    float gripBaseline() const      { return grip_base_; }
    float tremorRms() const         { return tremor_rms_; }
    float gripNewtons() const       { return grip_n_; }
    float observerEnergy() const    { return energy_j_; }
    float forceX() const            { return fx_cmd_; }
    float forceY() const            { return fy_cmd_; }
    float currentA() const          { return ia_cmd_; }     // commanded motor currents after the limit
    float currentB() const          { return ib_cmd_; }
    PlanarCommand lastCommand() const { return last_; }
    uint8_t fault() const           { return (uint8_t)fault_; }
    uint32_t pcActivations() const  { return pc_activations_; }
    uint32_t saturatedTicks() const { return sat_ticks_; }
    const ActuatorParams& actuator() const { return act_; }

private:
    static float clamp01(float v) { return v < 0.0f ? 0.0f : (v > 1.0f ? 1.0f : v); }
    static float clampB(float b)  { return b < 0.0f ? 0.0f : (b > PLANAR_B_MAX ? PLANAR_B_MAX : b); }
    static float clampDuty(float d) { return d > 1.0f ? 1.0f : (d < -1.0f ? -1.0f : d); }
    // Steps 2-4 for one Cartesian axis i (0 = x, 1 = y); returns the squared band-passed acceleration.
    SG_ALWAYS_INLINE float axisFilters(int i, float dt) {
        // ---- 2. 25 Hz Butterworth on the raw backward-difference velocity ----
        vf_[i] = HapticEngine::LP_B0 * vr_[i] + HapticEngine::LP_B1 * lp_x1_[i] + HapticEngine::LP_B2 * lp_x2_[i]
               - HapticEngine::LP_A1 * lp_y1_[i] - HapticEngine::LP_A2 * lp_y2_[i];
        lp_x2_[i] = lp_x1_[i]; lp_x1_[i] = vr_[i];
        lp_y2_[i] = lp_y1_[i]; lp_y1_[i] = vf_[i];

        // ---- 3. Tremor: 5-25 Hz acceleration band, vector magnitude ----
        const float acc = first_sample_ ? 0.0f : (vf_[i] - prev_vf_[i]) / dt;
        acc_hp_[i] = HapticEngine::HP_B0 * acc + HapticEngine::HP_B1 * prev_acc_[i] - HapticEngine::HP_A1 * acc_hp_[i];
        prev_acc_[i] = acc;
        prev_vf_[i] = vf_[i];

        // ---- 4. Voluntary-velocity estimate for the direction of motion: 4 Hz Butterworth ----
        prev_vd_[i] = vd_[i];
        vd_[i] = DIR_B0 * vr_[i] + DIR_B1 * dr_x1_[i] + DIR_B2 * dr_x2_[i] - DIR_A1 * dr_y1_[i] - DIR_A2 * dr_y2_[i];
        dr_x2_[i] = dr_x1_[i]; dr_x1_[i] = vr_[i];
        dr_y2_[i] = dr_y1_[i]; dr_y1_[i] = vd_[i];
        return acc_hp_[i] * acc_hp_[i];
    }

    SG_ALWAYS_INLINE void resetAxis(int i) {
        vr_[i] = vf_[i] = prev_vf_[i] = 0.0f;
        lp_x1_[i] = lp_x2_[i] = lp_y1_[i] = lp_y2_[i] = 0.0f;
        prev_acc_[i] = acc_hp_[i] = 0.0f;
        vd_[i] = prev_vd_[i] = 0.0f;
        dr_x1_[i] = dr_x2_[i] = dr_y1_[i] = dr_y2_[i] = 0.0f;
        prev_volts_[i] = 0.0f;
    }

    float adaptiveFloor() const { return (mode_ == 'C') ? DAMPING_MIN : PLANAR_B_PERP_MIN; }

    void setIso(float b) {
        bxx_ = byy_ = b; bxy_ = 0.0f;
        b_along_ = b_across_ = b;
    }
    void setTangent(float b_perp, float w) {
        const float b_par_eff = b_perp - w * (b_perp - b_par_);
        const float d = b_perp - b_par_eff;            // >= 0 whenever b_perp >= b_par
        bxx_ = b_perp - d * tx_ * tx_;
        byy_ = b_perp - d * ty_ * ty_;
        bxy_ = -d * tx_ * ty_;
        b_along_ = b_par_eff;
        b_across_ = b_perp;
    }

    ActuatorParams act_;
    char mode_;
    bool pc_enabled_, lead_enabled_;
    float b_iso_, b_par_, b_perp_fixed_, b_axis_x_, b_axis_y_, deadband_;

    int32_t prev_a_, prev_b_;
    bool first_sample_;
    float x_m_, y_m_;
    float vr_[2], vf_[2], prev_vf_[2];
    float lp_x1_[2], lp_x2_[2], lp_y1_[2], lp_y2_[2];
    float prev_acc_[2], acc_hp_[2];
    float vd_[2], prev_vd_[2];
    float dr_x1_[2], dr_x2_[2], dr_y1_[2], dr_y2_[2];
    float tremor_ms_, tremor_rms_;
    float grip_n_, grip_norm_, tremor_norm_, difficulty_;
    float grip_base_, grip_excess_norm_, difficulty_rel_;
    float tx_, ty_, w_dir_, lead_rad_;
    float omega_f_;
    float slewed_b_, b_adapt_;
    float sm_x1_, sm_x2_, sm_y1_, sm_y2_;
    float bxx_, byy_, bxy_, b_along_, b_across_;
    float beta_, energy_j_;
    float prev_volts_[2];
    bool prev_coast_;
    float fx_cmd_, fy_cmd_, ia_cmd_, ib_cmd_;
    PlanarCommand last_;
    EngineFault fault_;
    uint32_t pc_activations_, sat_ticks_;
};
