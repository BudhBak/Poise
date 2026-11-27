#pragma once
// SymbioGrip planar plant: CoreXY 2-DOF haptic stabilizer, 4 kHz physics under the 500 Hz controller.
// Used by firmware/sim/planar_bench.cpp (SIL benchmark and verification modes). docs/Planar2D.md section 3.
//
// Mechanics:  carriage + hand + gantry on two MGN12 axes. Mass matrix diag(m_x, m_y): the X carriage rides
//             on the gantry, the gantry moves in Y, and the two grounded motors add an isotropic reflected
//             rotor inertia 2 m_r (s_a = x + y, s_b = x - y  =>  KE_rotor = m_r (vx^2 + vy^2)).
//             Viscous friction (isotropic) + smoothed Coulomb friction on each rail axis.
// Motors:     two brushed DC gearmotors, one per belt, each driven by one TB6612FNG channel (average-voltage
//             model; coast = zero current). F_x = F_a + F_b, F_y = F_a - F_b.
// Tasks:      0 = FLOWER: a closed corridor r(theta) = R0 + A sin(N theta), half-width w, traversed once CCW.
//                 The corridor covers every heading, so no fixed axis is privileged (this is what separates
//                 a direction-adaptive damper from a fixed anisotropic one). The stylus on the carriage
//                 touches stiff walls when |lateral error| >= w; contact logic identical to the firmware.
//             1 = REACH-AND-HOLD: move 60 mm along a per-trial heading to a target, then hold the stylus on
//                 it for 2 s (soldering / pointing). No walls; the trial ends 2 s after the stylus first
//                 comes within 1 mm of the target.
// Sensors:    one quadrature encoder per belt idler, floor-quantised at COUNTS_PER_METER.

#include <math.h>
#include <stdint.h>
#include <cmath>
#include "../src/config.h"
#include "../src/planar.h"

struct Plant2DParams {
    float m_carriage  = 0.12f;    // kg
    float m_gantry    = 0.25f;    // kg, moves in Y only
    float m_hand      = 0.20f;    // kg, effective hand/forearm mass coupled to the handle (both axes)
    float m_rotor     = 0.70f;    // kg, reflected rotor inertia of ONE motor at its belt (as in the 1-D plant)
    float b_fric      = PLANAR_B_FRICTION_EST;   // N*s/m isotropic
    float coulomb_n   = 0.20f;    // N per rail axis, tanh(v / 5 mm/s)
    float k_wall      = 18000.0f; // N/m
    float b_wall      = 50.0f;    // N*s/m
    // Task geometry (known to the plant and to the human's eyes, never to the controller)
    float r0          = 0.040f;   // m, mean radius
    float a_wobble    = 0.0023f;  // m, radial wobble amplitude (same as the 1-D wire amplitude)
    int   n_lobes     = 4;        // lobe arc length ~ 63 mm (1-D wire wavelength 60 mm)
    float corridor_r  = 0.00135f; // m, half-width (2.70 mm slot, as in 1-D)
    // Reach-and-hold task
    int   task          = 0;        // 0 flower, 1 reach-and-hold
    float reach_dist    = 0.060f;   // m
    float reach_heading = 0.0f;     // rad, drawn per trial by the bench (identical across modes)
    float hold_s        = 2.0f;     // s of holding after the first entry
    float entry_radius  = 0.001f;   // m
    bool  walls         = true;     // corridor walls active (flower task); verification scenarios turn them off
    ActuatorParams motor = defaultActuatorParams();

    float massX() const { return m_carriage + m_hand + 2.0f * m_rotor; }
    float massY() const { return m_carriage + m_gantry + m_hand + 2.0f * m_rotor; }
};

// Hand action held constant over one 2 ms control period:
//   F = f + K (p_eq - p) - D v,   K and D symmetric 2x2.
struct HandInput2D {
    float fx = 0.0f, fy = 0.0f;
    float x_eq = 0.0f, y_eq = 0.0f;
    float kxx = 0.0f, kxy = 0.0f, kyy = 0.0f;
    float dxx = 0.0f, dxy = 0.0f, dyy = 0.0f;
};

struct Plant2DState {
    double x = 0.0, y = 0.0, vx = 0.0, vy = 0.0;
    double theta_unwrapped = 0.0;     // progress angle along the corridor (CCW positive)
    double motor_work_j = 0.0;        // exact work done BY both motors on the carriage
    float  max_abs_current = 0.0f;
    float  fa = 0.0f, fb = 0.0f;      // motor forces along s_a, s_b (last substep)
    bool contact_now = false, contact_event = false;
    int32_t contacts = 0;
    int refractory = 0;
    int32_t ticks = 0;                // control ticks advanced
    int32_t entry_tick = -1;          // reach task: first tick within entry_radius of the target
};

class Plant2D {
public:
    static const int SUBSTEPS = 8;

    explicit Plant2D(const Plant2DParams& p = Plant2DParams()) : p_(p) { reset(); }

    // Start on the corridor centreline at theta = 0, i.e. (R0, 0), at rest.
    void reset() {
        s_ = Plant2DState();
        s_.x = isReach() ? 0.0 : radius(0.0);
        s_.y = 0.0;
        theta_prev_ = 0.0;
        x0_ = s_.x; y0_ = s_.y;
    }

    const Plant2DParams& params() const { return p_; }
    const Plant2DState& state() const { return s_; }

    // ---- Corridor geometry (polar curve) ----
    double radius(double th) const  { return p_.r0 + p_.a_wobble * sin(p_.n_lobes * th); }
    double dradius(double th) const { return p_.a_wobble * p_.n_lobes * cos(p_.n_lobes * th); }
    double ddradius(double th) const { return -p_.a_wobble * p_.n_lobes * p_.n_lobes * sin(p_.n_lobes * th); }
    double curvature(double th) const {
        const double r = radius(th), r1 = dradius(th), r2 = ddradius(th);
        return (r * r + 2.0 * r1 * r1 - r * r2) / pow(r * r + r1 * r1, 1.5);
    }
    // Curvature deviation scale of the wobble: |kappa - 1/R0| <~ A (N^2 - 1) / R0^2.
    double curvatureScale() const {
        return p_.a_wobble * (double)(p_.n_lobes * p_.n_lobes - 1) / (p_.r0 * p_.r0);
    }
    double pathX(double th) const { return radius(th) * cos(th); }
    double pathY(double th) const { return radius(th) * sin(th); }
    // Unit tangent (direction of increasing theta) and outward unit normal at theta.
    void tangent(double th, double& tx, double& ty) const {
        const double r = radius(th), r1 = dradius(th);
        const double dx = r1 * cos(th) - r * sin(th), dy = r1 * sin(th) + r * cos(th);
        const double n = sqrt(dx * dx + dy * dy);
        tx = dx / n; ty = dy / n;
    }
    double dsdtheta(double th) const { const double r = radius(th), r1 = dradius(th); return sqrt(r * r + r1 * r1); }
    // Signed lateral error of a point (positive outward), first-order normal distance to the polar curve.
    double lateralErrorAt(double px, double py) const {
        const double rho = sqrt(px * px + py * py), th = atan2(py, px);
        const double r = radius(th), r1 = dradius(th);
        return (rho - r) * r / sqrt(r * r + r1 * r1);
    }
    double lateralError() const { return isReach() ? reachLateralAt(s_.x, s_.y) : lateralErrorAt(s_.x, s_.y); }
    double progressTheta() const { return s_.theta_unwrapped; }
    bool finished() const {
        if (isReach()) return s_.entry_tick >= 0 && s_.ticks >= s_.entry_tick + (int32_t)lround(p_.hold_s / CONTROL_DT_SEC);
        return s_.theta_unwrapped >= 2.0 * 3.14159265358979323846;
    }

    // ---- Reach-and-hold geometry (start at the origin) ----
    bool isReach() const { return p_.task == 1; }
    double headingX() const { return cos((double)p_.reach_heading); }
    double headingY() const { return sin((double)p_.reach_heading); }
    double targetX() const { return p_.reach_dist * headingX(); }
    double targetY() const { return p_.reach_dist * headingY(); }
    double reachAlongAt(double px, double py) const { return px * headingX() + py * headingY(); }
    double reachLateralAt(double px, double py) const { return -px * headingY() + py * headingX(); }
    double distanceToTarget() const { return std::hypot(s_.x - targetX(), s_.y - targetY()); }

    // Belt coordinates relative to the start position (encoders are zeroed at the start).
    double beltA() const { return (s_.x - x0_) + (s_.y - y0_); }
    double beltB() const { return (s_.x - x0_) - (s_.y - y0_); }
    int32_t countsA() const { return (int32_t)floor(beltA() * (double)COUNTS_PER_METER); }
    int32_t countsB() const { return (int32_t)floor(beltB() * (double)COUNTS_PER_METER); }

    void advance(const HandInput2D& h, const PlanarCommand& cmd) {
        const double dt = (double)CONTROL_DT_SEC / SUBSTEPS;
        const double mx = p_.massX(), my = p_.massY();
        bool touched = false;
        for (int i = 0; i < SUBSTEPS; ++i) {
            const double va = s_.vx + s_.vy, vb = s_.vx - s_.vy;
            const float ia = cmd.a.coast ? 0.0f : (float)((cmd.a.duty * p_.motor.v_supply - p_.motor.kt_eff * va) / p_.motor.r_ohm);
            const float ib = cmd.b.coast ? 0.0f : (float)((cmd.b.duty * p_.motor.v_supply - p_.motor.kt_eff * vb) / p_.motor.r_ohm);
            const double fa = p_.motor.kt_eff * ia, fb = p_.motor.kt_eff * ib;
            s_.fa = (float)fa; s_.fb = (float)fb;
            if (fabsf(ia) > s_.max_abs_current) s_.max_abs_current = fabsf(ia);
            if (fabsf(ib) > s_.max_abs_current) s_.max_abs_current = fabsf(ib);
            double fx = fa + fb, fy = fa - fb;

            // Friction
            fx += -p_.b_fric * s_.vx - p_.coulomb_n * tanh(s_.vx / 0.005);
            fy += -p_.b_fric * s_.vy - p_.coulomb_n * tanh(s_.vy / 0.005);

            // Hand
            const double ex = h.x_eq - s_.x, ey = h.y_eq - s_.y;
            fx += h.fx + h.kxx * ex + h.kxy * ey - h.dxx * s_.vx - h.dxy * s_.vy;
            fy += h.fy + h.kxy * ex + h.kyy * ey - h.dxy * s_.vx - h.dyy * s_.vy;

            // Corridor walls along the local normal
            const double err = isReach() ? 0.0 : lateralErrorAt(s_.x, s_.y);
            if (p_.walls && !isReach() && fabs(err) >= p_.corridor_r) {
                const double th = atan2(s_.y, s_.x);
                double tx, ty;
                tangent(th, tx, ty);
                const double nx = ty, ny = -tx;                 // outward normal for a CCW curve
                const double pen = fabs(err) - p_.corridor_r;
                const double vn = s_.vx * nx + s_.vy * ny;
                const double fn = -p_.k_wall * pen * (err > 0 ? 1.0 : -1.0) - p_.b_wall * vn;
                fx += fn * nx; fy += fn * ny;
                touched = true;
            }

            // Semi-implicit Euler
            s_.vx += fx / mx * dt;  s_.vy += fy / my * dt;
            s_.x += s_.vx * dt;     s_.y += s_.vy * dt;
            s_.motor_work_j += (fa * (s_.vx + s_.vy) + fb * (s_.vx - s_.vy)) * dt;
        }
        updateProgress();
        s_.ticks++;
        if (isReach() && s_.entry_tick < 0 && distanceToTarget() < p_.entry_radius) s_.entry_tick = s_.ticks;

        if (s_.refractory > 0) s_.refractory--;
        s_.contact_event = false;
        if (touched && !s_.contact_now && s_.refractory == 0) {
            s_.contacts++;
            s_.contact_event = true;
            s_.refractory = CONTACT_REFRACTORY_TICKS;
        }
        s_.contact_now = touched;
    }

    // Verification helper: the carriage follows a prescribed Cartesian trajectory (infinitely stiff hand),
    // moving linearly to (x_t, y_t) over one control period; the motors' work is integrated per substep.
    void prescribe(double x_t, double y_t, const PlanarCommand& cmd) {
        const double dt = (double)CONTROL_DT_SEC / SUBSTEPS;
        const double vx = (x_t - s_.x) / (double)CONTROL_DT_SEC, vy = (y_t - s_.y) / (double)CONTROL_DT_SEC;
        const double va = vx + vy, vb = vx - vy;
        for (int i = 0; i < SUBSTEPS; ++i) {
            const double ia = cmd.a.coast ? 0.0 : (cmd.a.duty * p_.motor.v_supply - p_.motor.kt_eff * va) / p_.motor.r_ohm;
            const double ib = cmd.b.coast ? 0.0 : (cmd.b.duty * p_.motor.v_supply - p_.motor.kt_eff * vb) / p_.motor.r_ohm;
            s_.motor_work_j += p_.motor.kt_eff * (ia * va + ib * vb) * dt;
            s_.x += vx * dt; s_.y += vy * dt;
        }
        s_.vx = vx; s_.vy = vy;
        s_.x = x_t; s_.y = y_t;
    }

    void setPosition(double x, double y) {           // verification only (also re-zeroes the encoders)
        s_.x = x; s_.y = y; s_.vx = s_.vy = 0.0;
        x0_ = x; y0_ = y;
        theta_prev_ = atan2(y, x);
        s_.theta_unwrapped = 0.0;
    }

private:
    void updateProgress() {
        const double th = atan2(s_.y, s_.x);
        double d = th - theta_prev_;
        if (d > 3.14159265358979323846) d -= 2.0 * 3.14159265358979323846;
        if (d < -3.14159265358979323846) d += 2.0 * 3.14159265358979323846;
        s_.theta_unwrapped += d;
        theta_prev_ = th;
    }

    Plant2DParams p_;
    Plant2DState s_;
    double theta_prev_ = 0.0;
    double x0_ = 0.0, y0_ = 0.0;
};
