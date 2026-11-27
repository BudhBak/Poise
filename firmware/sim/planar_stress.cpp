// SymbioGrip planar stress and edge-case tests (raw numbers as JSON; telemetry/scripts/verify_planar.py
// P13-P16 judges them and plot_benchmarks.py --planar draws them).
//
//   planar_stress --json <out.json>
//
// Uses the frozen controller / plant headers read-only (no change to the pre-registered study):
//   E  16-bit encoder extension (firmware/src/encoder_ext.h, the code the SG_AXES = 2 firmware runs):
//      wrap-around across 65535 <-> 0 at belt speeds up to 150 m/s, reversals straddling the boundary,
//      the aliasing limit, and bit-identical engine output fed with extended vs true counts.
//   S  force saturation under extreme diagonal loads: every 5 deg (incl. the pure-diagonal headings where
//      CoreXY loads ONE motor only) x speeds up to just below VEL_FAULT, plus 20,000 random states in all
//      modes: realised force direction vs commanded, and both currents <= i_max.
//   T  tremor-frequency sweep 5-25 Hz (cross-path damping, tremor estimate), a 4-tone tremor in closed loop,
//      and grip step transients (mode T: slew limits, range, closed-loop motor work).
//   C  corner overshoot (30 mm square of equilibrium points at 0.1 m/s) and wall contact (static press with
//      tremor, and a slam at the wall) with the corridor walls active.
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <fstream>
#include <iostream>
#include <random>
#include <string>
#include <vector>
#include <algorithm>

#include "../src/planar.h"
#include "../src/encoder_ext.h"
#include "plant2d.h"

static const double PI = 3.14159265358979323846;

static int32_t cnt(double m) { return (int32_t)std::floor(m * (double)COUNTS_PER_METER); }

// ===================================================================================== E: encoder
static void encoderTests(std::ostream& js) {
    js << "  \"encoder\": {\n    \"sweeps\": [\n";
    const int32_t offsets[] = {0, 1, 32767, 32768, 65534, 65535};
    // peak motion per tick = 1.63 x speed x dt x counts/m; 150 m/s -> ~29,300 counts (< 32,767 exact limit)
    const double speeds[] = {0.1, 0.5, 5.0, 50.0, 150.0, -0.1, -0.5, -5.0, -50.0, -150.0};
    bool first = true;
    int64_t worst_err = 0;
    for (int32_t off : offsets) {
        for (double v : speeds) {
            Enc16Extender e;
            e.reset((uint16_t)off);
            const double cpt = v * CONTROL_DT_SEC * COUNTS_PER_METER;     // counts per tick
            int64_t err = 0, wraps = 0;
            uint16_t prev = (uint16_t)off;
            for (int k = 1; k <= 20000; ++k) {
                // forward motion plus a 3 Hz reversal component of the same amplitude scale
                const int64_t truth = (int64_t)std::llround(cpt * k * 0.5 + cpt * 30.0 * std::sin(2 * PI * 3.0 * k * CONTROL_DT_SEC));
                const uint16_t raw = (uint16_t)(uint32_t)(off + truth);
                const int32_t ext = e.update(raw);
                if ((prev > 49152 && raw < 16384) || (prev < 16384 && raw > 49152)) wraps++;
                prev = raw;
                err = std::max<int64_t>(err, std::llabs((int64_t)ext - truth));
            }
            worst_err = std::max(worst_err, err);
            js << (first ? "" : ",\n") << "      {\"offset\": " << off << ", \"speed_mps\": " << v
               << ", \"counts_per_tick_max\": " << std::fabs(cpt) * (0.5 + 30.0 * 2 * PI * 3.0 * CONTROL_DT_SEC)
               << ", \"wraps\": " << wraps << ", \"max_abs_error\": " << err << "}";
            first = false;
        }
    }
    js << "\n    ],\n";
    // aliasing limit: one update with +32767 is exact, +32768 is not
    Enc16Extender a;
    a.reset(65000);
    const int32_t s1 = a.update((uint16_t)((65000u + 32767u) & 0xFFFFu));
    Enc16Extender b;
    b.reset(65000);
    const int32_t s2 = b.update((uint16_t)((65000u + 32768u) & 0xFFFFu));
    js << "    \"step_plus_32767\": " << s1 << ", \"step_plus_32768\": " << s2 << ",\n";

    // engine equivalence: belt B starts 300 counts below the wrap and travels ~54,000 counts
    PlanarEngine e_true, e_ext;
    e_true.setMode('F', 0, 0);
    e_ext.setMode('F', 0, 0);
    Enc16Extender ext;
    const int32_t raw_off = 65235;
    ext.reset((uint16_t)raw_off);
    double max_diff = 0.0;
    int64_t wraps = 0;
    uint16_t prev = (uint16_t)raw_off;
    for (int k = 0; k < 1000; ++k) {
        const double t = k * CONTROL_DT_SEC;
        const double x = 0.45 * t, y = 0.0008 * std::sin(2 * PI * 9.0 * t);
        const int32_t ca = cnt(x + y), cb = cnt(x - y);
        const uint16_t raw_b = (uint16_t)(uint32_t)(raw_off + cb);
        if ((prev > 49152 && raw_b < 16384) || (prev < 16384 && raw_b > 49152)) wraps++;
        prev = raw_b;
        e_true.step(9000, ca, cb);
        e_ext.step(9000, ca, ext.update(raw_b));
        max_diff = std::max(max_diff, (double)std::fabs(e_true.forceX() - e_ext.forceX()));
        max_diff = std::max(max_diff, (double)std::fabs(e_true.forceY() - e_ext.forceY()));
        max_diff = std::max(max_diff, (double)std::fabs(e_true.currentB() - e_ext.currentB()));
    }
    js << "    \"engine_equivalence\": {\"wraps\": " << wraps << ", \"max_abs_output_diff\": " << max_diff
       << ", \"fault_true\": " << (int)e_true.fault() << ", \"fault_ext\": " << (int)e_ext.fault() << "},\n";
    js << "    \"worst_sweep_error\": " << worst_err << "\n  },\n";
}

// ===================================================================================== S: saturation
struct SatSample { double ang_deg, speed, cmd_dir, real_dir, scale, ia, ib; };

static void saturationTests(std::ostream& js) {
    const float i_max = defaultActuatorParams().i_max;
    double worst = 0.0, worst_i = 0.0;
    int64_t sat_ticks = 0, one_motor_sat = 0, diag_ticks = 0;
    std::vector<SatSample> curve;
    const double speeds[] = {0.15, 0.30, 0.45};
    for (double v : speeds) {
        for (int a = 0; a < 360; a += 5) {
            PlanarEngine eng;
            eng.setIsoDamping(PLANAR_B_MAX);
            eng.setMode('I', 0, 0);
            const double phi = a * PI / 180.0;
            SatSample last = {};
            for (int k = 0; k < 400; ++k) {
                const double d = v * k * CONTROL_DT_SEC;
                eng.step(9000, cnt(d * std::cos(phi) + d * std::sin(phi)), cnt(d * std::cos(phi) - d * std::sin(phi)));
                if (k < 200) continue;
                const double ia = eng.currentA(), ib = eng.currentB();
                const double rfx = ia + ib, rfy = ia - ib;                 // realised force / K_t
                const double fx = eng.forceX(), fy = eng.forceY();
                const double ang = std::fabs(std::atan2(rfx * fy - rfy * fx, rfx * fx + rfy * fy));
                const double fmag = std::hypot(fx, fy), rmag = MOTOR_KT_EFF * std::hypot(rfx, rfy);
                const bool sat = std::fabs(ia) >= i_max * 0.999 || std::fabs(ib) >= i_max * 0.999;
                worst_i = std::max(worst_i, std::max(std::fabs(ia), std::fabs(ib)));
                if (sat) {
                    sat_ticks++;
                    worst = std::max(worst, ang);
                    const bool only_one = (std::fabs(ia) >= i_max * 0.999) != (std::fabs(ib) >= i_max * 0.999);
                    if (a % 90 == 45) { diag_ticks++; if (only_one && std::min(std::fabs(ia), std::fabs(ib)) < 1e-3) one_motor_sat++; }
                }
                last = {(double)a, v, std::atan2(fy, fx), std::atan2(rfy, rfx), fmag > 0 ? rmag / fmag : 1.0, ia, ib};
            }
            curve.push_back(last);
        }
    }
    // random states, every mode, PC enabled, random grip
    std::mt19937 rng(424242);
    std::uniform_real_distribution<double> U(0.0, 1.0);
    const char modes[] = {'I', 'C', 'X', 'F', 'T', 'V'};
    double worst_rand = 0.0, worst_i_rand = 0.0;
    int64_t rand_sat = 0;
    for (int trial = 0; trial < 200; ++trial) {
        PlanarEngine eng;
        eng.setIsoDamping(PLANAR_B_MAX);
        eng.setPerpFixedDamping(PLANAR_B_MAX);
        eng.setMode(modes[trial % 6], 0, 0);
        const double phi = 2 * PI * U(rng), v = 0.05 + 0.43 * U(rng), f = 2.0 + 20.0 * U(rng), amp = 0.002 * U(rng);
        const uint16_t grip = (uint16_t)(16383.0 * (0.2 + 0.75 * U(rng)));
        for (int k = 0; k < 100; ++k) {
            const double t = k * CONTROL_DT_SEC, along = v * t, across = amp * std::sin(2 * PI * f * t);
            const double x = along * std::cos(phi) - across * std::sin(phi), y = along * std::sin(phi) + across * std::cos(phi);
            eng.step(grip, cnt(x + y), cnt(x - y));
            if (k < 20 || eng.fault()) continue;
            const double ia = eng.currentA(), ib = eng.currentB(), rfx = ia + ib, rfy = ia - ib;
            const double fx = eng.forceX(), fy = eng.forceY();
            worst_i_rand = std::max(worst_i_rand, std::max(std::fabs(ia), std::fabs(ib)));
            if (std::fabs(ia) >= i_max * 0.999 || std::fabs(ib) >= i_max * 0.999) {
                rand_sat++;
                worst_rand = std::max(worst_rand, std::fabs(std::atan2(rfx * fy - rfy * fx, rfx * fx + rfy * fy)));
            }
        }
    }
    js << "  \"saturation\": {\"i_max\": " << i_max << ", \"saturated_ticks\": " << sat_ticks
       << ", \"worst_direction_error_rad\": " << worst << ", \"worst_abs_current\": " << worst_i
       << ", \"diagonal_saturated_ticks\": " << diag_ticks << ", \"diagonal_single_motor_ticks\": " << one_motor_sat
       << ", \"random_saturated_ticks\": " << rand_sat << ", \"random_worst_direction_error_rad\": " << worst_rand
       << ", \"random_worst_abs_current\": " << worst_i_rand << ",\n    \"curve\": [";
    for (size_t i = 0; i < curve.size(); ++i) {
        const SatSample& c = curve[i];
        js << (i ? ", " : "") << "[" << c.ang_deg << ", " << c.speed << ", " << c.cmd_dir << ", " << c.real_dir << ", "
           << c.scale << ", " << c.ia << ", " << c.ib << "]";
    }
    js << "]},\n";
}

// ===================================================================================== T: tremor + grip
static uint16_t gripAdc(double newtons) { return (uint16_t)(ADC_FULL_SCALE * newtons / (newtons + FSR_FORCE_SCALE_N)); }

static void tremorTests(std::ostream& js) {
    js << "  \"tremor_sweep\": [";
    const double freqs[] = {5, 6, 8, 10, 12, 15, 18, 20, 22, 25};
    const char modes[] = {'F', 'I'};
    bool first = true;
    for (char m : modes) {
        for (double f : freqs) {
            PlanarEngine eng;
            eng.setMode(m, 0, 0);
            const double phi = 30.0 * PI / 180.0, c = std::cos(phi), s = std::sin(phi);
            const double v0 = 0.05, amp = 0.010 / (2 * PI * f);           // 10 mm/s cross-path velocity amplitude
            double nt = 0, dt_ = 0, nn = 0, dn = 0, trem = 0;
            int n = 0;
            for (int k = 0; k < 2000; ++k) {
                const double t = k * CONTROL_DT_SEC, al = v0 * t, ac = amp * std::sin(2 * PI * f * t);
                const double x = al * c - ac * s, y = al * s + ac * c;
                eng.step(gripAdc(2.0), cnt(x + y), cnt(x - y));
                if (t < 2.0) continue;
                const double fx = eng.forceX(), fy = eng.forceY(), vx = eng.vx(), vy = eng.vy();
                const double ft = fx * c + fy * s, fn = -fx * s + fy * c, vt = vx * c + vy * s, vn = -vx * s + vy * c;
                nt += -ft * vt; dt_ += vt * vt; nn += -fn * vn; dn += vn * vn;
                trem += eng.tremorRms();
                n++;
            }
            js << (first ? "" : ",\n    ") << "{\"mode\": \"" << m << "\", \"freq_hz\": " << f << ", \"b_along\": " << nt / dt_
               << ", \"b_across\": " << nn / dn << ", \"tremor_rms\": " << trem / n << "}";
            first = false;
        }
    }
    js << "],\n";

    // Grip step transients, mode T, prescribed glide: 2 N -> 8 N -> 2 N -> 8 N (steps at 2, 5, 8 s)
    {
        PlanarEngine eng;
        eng.setMode('T', 0, 0);
        double bmin = 1e9, bmax = -1e9, rise = 0.0, fall = 0.0, prev = -1.0, dmin = 1e9, dmax = -1e9;
        double b_at[4] = {0, 0, 0, 0};
        for (int k = 0; k < 6000; ++k) {
            const double t = k * CONTROL_DT_SEC;
            const double g = (t < 2.0) ? 2.0 : (t < 5.0) ? 8.0 : (t < 8.0) ? 2.0 : 8.0;
            const double x = 0.04 * t, y = 0.0002 * std::sin(2 * PI * 8.0 * t);
            eng.step(gripAdc(g), cnt(x + y), cnt(x - y));
            const double b = eng.dampingAcross() - eng.passivityBeta();
            if (t > 0.1) {
                bmin = std::min(bmin, b); bmax = std::max(bmax, b);
                dmin = std::min(dmin, (double)eng.difficulty()); dmax = std::max(dmax, (double)eng.difficulty());
                if (prev >= 0) { rise = std::max(rise, (b - prev) / CONTROL_DT_SEC); fall = std::max(fall, (prev - b) / CONTROL_DT_SEC); }
            }
            prev = b;
            if (k == 999) b_at[0] = b;
            if (k == 2499) b_at[1] = b;
            if (k == 3999) b_at[2] = b;
            if (k == 5999) b_at[3] = b;
        }
        js << "  \"grip_steps\": {\"b_perp_min\": " << bmin << ", \"b_perp_max\": " << bmax << ", \"max_rise_per_s\": " << rise
           << ", \"max_fall_per_s\": " << fall << ", \"difficulty_min\": " << dmin << ", \"difficulty_max\": " << dmax
           << ", \"b_end_of_phase\": [" << b_at[0] << ", " << b_at[1] << ", " << b_at[2] << ", " << b_at[3] << "]"
           << ", \"fault\": " << (int)eng.fault() << "},\n";
    }

    // Closed loop: 4-tone tremor (5, 11, 19, 25 Hz) + grip square wave, compliant hand, walls off
    js << "  \"closed_loop_multitone\": [";
    const char cl_modes[] = {'F', 'T', 'I', 'C'};
    for (int mi = 0; mi < 4; ++mi) {
        Plant2DParams pp;
        pp.walls = false;
        Plant2D plant(pp);
        plant.setPosition(0.0, 0.0);
        PlanarEngine eng;
        eng.setMode(cl_modes[mi], plant.countsA(), plant.countsB());
        double vmax = 0.0, emin = 0.0;
        for (int k = 0; k < (int)(15.0 / CONTROL_DT_SEC); ++k) {
            const double t = k * CONTROL_DT_SEC;
            const uint16_t grip = gripAdc(((int)(t * 1.0) % 2) ? 8.0 : 2.0);
            const PlanarCommand cmd = eng.step(grip, plant.countsA(), plant.countsB());
            HandInput2D h;
            h.x_eq = (float)(0.03 * std::cos(2 * PI * 0.3 * t));
            h.y_eq = (float)(0.03 * std::sin(2 * PI * 0.6 * t));
            h.kxx = h.kyy = 80.0f; h.dxx = h.dyy = 3.0f;
            const double tr = 0.25 * (std::sin(2 * PI * 5 * t) + std::sin(2 * PI * 11 * t + 1.0) + std::sin(2 * PI * 19 * t + 2.0) +
                                      std::sin(2 * PI * 25 * t + 3.0));
            h.fx = (float)(tr * 0.8);
            h.fy = (float)(tr * 0.6);
            plant.advance(h, cmd);
            vmax = std::max(vmax, std::hypot(plant.state().vx, plant.state().vy));
            emin = std::min(emin, (double)eng.observerEnergy());
        }
        js << (mi ? ",\n    " : "") << "{\"mode\": \"" << cl_modes[mi] << "\", \"true_motor_work_j\": " << plant.state().motor_work_j
           << ", \"observer_min_j\": " << emin << ", \"pc_activations\": " << eng.pcActivations() << ", \"max_speed\": " << vmax
           << ", \"fault\": " << (int)eng.fault() << "}";
    }
    js << "],\n";
}

// ===================================================================================== C: corners + walls
static void cornerTests(std::ostream& js) {
    js << "  \"corners\": [";
    const char modes[] = {'A', 'I', 'F', 'T', 'C', 'X'};
    const double L = 0.030, v = 0.10, seg_t = L / v;
    for (int mi = 0; mi < 6; ++mi) {
        Plant2DParams pp;
        pp.walls = false;
        Plant2D plant(pp);
        plant.setPosition(0.0, 0.0);
        PlanarEngine eng;
        eng.setMode(modes[mi], plant.countsA(), plant.countsB());
        const double vx_[4] = {1, 0, -1, 0}, vy_[4] = {0, 1, 0, -1};
        const double cx[4] = {L, L, 0, 0}, cy[4] = {0, L, L, 0};          // corner at the end of segment i
        double over[4] = {0, 0, 0, 0}, settle_dev[4] = {0, 0, 0, 0};
        const int N = (int)(4 * seg_t / CONTROL_DT_SEC) + (int)(0.6 / CONTROL_DT_SEC);
        for (int k = 0; k < N; ++k) {
            const double t = k * CONTROL_DT_SEC;
            int seg = std::min(3, (int)(t / seg_t));
            const double tau = std::min(t - seg * seg_t, seg_t);
            const double sx = (seg == 0) ? 0 : cx[seg - 1], sy = (seg == 0) ? 0 : cy[seg - 1];
            HandInput2D h;
            h.x_eq = (float)(sx + vx_[seg] * v * tau);
            h.y_eq = (float)(sy + vy_[seg] * v * tau);
            h.kxx = h.kyy = 300.0f; h.dxx = h.dyy = 5.0f;
            const PlanarCommand cmd = eng.step(gripAdc(2.0), plant.countsA(), plant.countsB());
            plant.advance(h, cmd);
            const double px = plant.state().x, py = plant.state().y;
            for (int c = 0; c < 4; ++c) {
                const double t_c = (c + 1) * seg_t;                         // equilibrium reaches corner c
                if (t >= t_c && t < t_c + 0.4) {
                    over[c] = std::max(over[c], (px - cx[c]) * vx_[c] + (py - cy[c]) * vy_[c]);
                }
                if (t >= t_c + 0.4 && t < t_c + 0.5 && c < 3) {             // deviation from the next segment line
                    const double nx = -vy_[c + 1], ny = vx_[c + 1];
                    settle_dev[c] = std::max(settle_dev[c], std::fabs((px - cx[c]) * nx + (py - cy[c]) * ny));
                }
            }
        }
        js << (mi ? ",\n    " : "") << "{\"mode\": \"" << modes[mi] << "\", \"overshoot_m\": ["
           << over[0] << ", " << over[1] << ", " << over[2] << ", " << over[3] << "], \"settle_dev_m\": ["
           << settle_dev[0] << ", " << settle_dev[1] << ", " << settle_dev[2] << "], \"true_motor_work_j\": "
           << plant.state().motor_work_j << ", \"fault\": " << (int)eng.fault() << "}";
    }
    js << "],\n";

    // Walls: static press (eq 5 mm outside the wall, 300 N/m, 9 Hz tremor) and slam (eq 20 mm out, 600 N/m)
    js << "  \"walls\": [";
    const char wmodes[] = {'A', 'I', 'F', 'T'};
    bool first = true;
    for (int scenario = 0; scenario < 2; ++scenario) {
        for (char m : wmodes) {
            Plant2D plant;                                               // flower corridor, walls active
            const double r0 = plant.radius(0.0);
            plant.setPosition(r0, 0.0);
            PlanarEngine eng;
            eng.setMode(m, plant.countsA(), plant.countsB());
            const double push = scenario == 0 ? 0.005 : 0.020, k_h = scenario == 0 ? 300.0 : 600.0;
            double pen = 0.0, vmax = 0.0;
            int32_t contacts_last_s = 0, c_before = 0;
            const int N = (int)(3.0 / CONTROL_DT_SEC);
            for (int k = 0; k < N; ++k) {
                const double t = k * CONTROL_DT_SEC;
                if (k == N - (int)(1.0 / CONTROL_DT_SEC)) c_before = plant.state().contacts;
                const PlanarCommand cmd = eng.step(gripAdc(4.0), plant.countsA(), plant.countsB());
                HandInput2D h;
                h.x_eq = (float)(r0 + push);
                h.y_eq = 0.0f;
                h.kxx = h.kyy = (float)k_h; h.dxx = h.dyy = 4.0f;
                h.fx = (float)(0.4 * std::sin(2 * PI * 9.0 * t));
                h.fy = (float)(0.4 * std::cos(2 * PI * 9.0 * t));
                plant.advance(h, cmd);
                pen = std::max(pen, std::fabs(plant.lateralError()) - (double)Plant2DParams().corridor_r);
                vmax = std::max(vmax, std::hypot(plant.state().vx, plant.state().vy));
            }
            contacts_last_s = plant.state().contacts - c_before;
            js << (first ? "" : ",\n    ") << "{\"scenario\": \"" << (scenario == 0 ? "press" : "slam") << "\", \"mode\": \"" << m
               << "\", \"max_penetration_m\": " << pen << ", \"max_speed\": " << vmax << ", \"contact_events\": "
               << plant.state().contacts << ", \"contact_events_last_1s\": " << contacts_last_s
               << ", \"true_motor_work_j\": " << plant.state().motor_work_j << ", \"pc_activations\": " << eng.pcActivations()
               << ", \"fault\": " << (int)eng.fault() << "}";
            first = false;
        }
    }
    js << "]\n";
}

int main(int argc, char** argv) {
    std::string out;
    for (int i = 1; i < argc; ++i) {
        const std::string a = argv[i];
        if (a == "--json" && i + 1 < argc) out = argv[++i];
    }
    if (out.empty()) {
        std::cerr << "usage: planar_stress --json <out.json>\n";
        return 2;
    }
    std::ofstream js(out);
    js.precision(9);
    js << "{\n  \"generator\": \"firmware/sim/planar_stress.cpp\",\n";
    encoderTests(js);
    saturationTests(js);
    tremorTests(js);
    cornerTests(js);
    js << "}\n";
    std::cout << "planar stress data written to " << out << "\n";
    return 0;
}
