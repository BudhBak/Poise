// SymbioGrip planar (CoreXY) SIL benchmark and verification harness: 4 kHz plant / 500 Hz PlanarEngine.
//
// The controller under test is the unmodified firmware PlanarEngine::step() (firmware/src/planar.h): it
// receives the 14-bit grip ADC reading and the two floor-quantised belt encoder counts, and returns two
// TB6612 duty/coast commands that the plant's motor models turn into force.
//
// Benchmark:
//   planar_bench --out <dir> [--grip causal|null] [--runs 10] [--seed 2026] [--modes AICXFT] [--log-div 5]
//                [--schmidt-k S] [--b-iso B] [--b-perp B] [--b-par B] [--no-lead] [--pace SCALE]
//   Fairness: per run, every trial-level parameter AND the per-tick noise stream (common random numbers)
//   are identical across modes; only the controller mode differs.
//
// Verification (raw numbers as JSON; telemetry/scripts/verify_planar.py judges them):
//   planar_bench --verify <file.json>

#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <cmath>
#include <fstream>
#include <iostream>
#include <random>
#include <sstream>
#include <string>
#include <vector>
#include <filesystem>

#include "../src/planar.h"
#include "plant2d.h"
#include "operator2d.h"

namespace fs = std::filesystem;
static const double PI = 3.14159265358979323846;

struct TrialSummary {
    int run; char mode; bool completed; double duration_s; int contacts;
    float max_current_a; uint32_t pc_activations; uint32_t sat_ticks; int fault; double motor_work_j;
};

static void usage() {
    std::cerr << "usage: planar_bench --out <dir> [--grip causal|null] [--runs N] [--seed S] [--modes AICXFT]\n"
                 "                    [--log-div K] [--schmidt-k S] [--b-iso B] [--b-perp B] [--b-par B] [--no-lead]\n"
                 "                    [--task flower|reach] [--pace SCALE]\n"
                 "       planar_bench --verify <out.json>\n";
}

// =====================================================================================================
// Verification
// =====================================================================================================

// Compliant 2-D hand: equilibrium point circling at 0.4 Hz, 9 Hz tremor force, grip alternating.
static void closedLoop(std::ostream& js, const char* label, char mode, float bemf_comp, bool pc, float b_perp, float b_iso) {
    ActuatorParams ap = defaultActuatorParams();
    ap.bemf_comp = bemf_comp;
    Plant2DParams pp;
    pp.motor = defaultActuatorParams();           // the TRUE motor keeps nominal constants
    pp.walls = false;                             // free x-y workspace: the hand, not a corridor, bounds the motion
    Plant2D plant(pp);
    plant.setPosition(0.0, 0.0);
    PlanarEngine eng(ap);
    eng.setPassivityControllerEnabled(pc);
    eng.setPerpFixedDamping(b_perp);
    eng.setIsoDamping(b_iso);
    eng.setMode(mode, plant.countsA(), plant.countsB());
    std::mt19937 rng(7);
    std::normal_distribution<float> g(0.0f, 1.0f);
    double w_min = 0.0, max_v = 0.0;
    uint32_t pc_ticks = 0;
    const int N = (int)(20.0 / CONTROL_DT_SEC);
    for (int k = 0; k < N; ++k) {
        const double t = k * CONTROL_DT_SEC;
        const uint16_t grip = (uint16_t)(16383.0 * (((k / 400) % 2) ? 0.70 : 0.80));
        const PlanarCommand cmd = eng.step(grip, plant.countsA(), plant.countsB());
        HandInput2D h;
        h.x_eq = (float)(0.03 * cos(2 * PI * 0.4 * t));
        h.y_eq = (float)(0.03 * sin(2 * PI * 0.4 * t));
        h.kxx = h.kyy = 50.0f; h.dxx = h.dyy = 2.0f;
        const double ang = 0.7 + 0.3 * sin(2 * PI * 0.05 * t);
        const float ft = (float)(0.4 * sin(2 * PI * 9.0 * t));
        h.fx = (float)(ft * cos(ang)) + 0.05f * g(rng);
        h.fy = (float)(ft * sin(ang)) + 0.05f * g(rng);
        plant.advance(h, cmd);
        if (eng.observerEnergy() < w_min) w_min = eng.observerEnergy();
        if (eng.passivityBeta() > 0.0f) pc_ticks++;
        const double v = std::hypot(plant.state().vx, plant.state().vy);
        if (v > max_v) max_v = v;
    }
    js << "    \"" << label << "\": {\"mode\": \"" << mode << "\", \"bemf_comp\": " << bemf_comp << ", \"pc\": " << (pc ? "true" : "false")
       << ", \"true_motor_work_j\": " << plant.state().motor_work_j << ", \"observer_energy_j\": " << eng.observerEnergy()
       << ", \"observer_min_j\": " << w_min << ", \"pc_ticks\": " << pc_ticks << ", \"max_speed\": " << max_v
       << ", \"fault\": " << (int)eng.fault() << "}";
}

// Prescribed fast-turning trajectories (stiff hand): small circles and a figure-eight at high turning rates.
static void turning(std::ostream& js, const char* label, int shape, bool pc) {
    Plant2D plant;
    plant.setPosition(0.0, 0.0);
    PlanarEngine eng;
    eng.setPassivityControllerEnabled(pc);
    eng.setPerpFixedDamping(PLANAR_B_MAX);
    eng.setMode('F', plant.countsA(), plant.countsB());
    double w_min = 0.0;
    uint32_t pc_ticks = 0;
    const int N = (int)(10.0 / CONTROL_DT_SEC);
    for (int k = 1; k <= N; ++k) {
        const double t = k * CONTROL_DT_SEC;
        double x, y;
        if (shape == 0)      { x = 0.003 * cos(2 * PI * 3.0 * t) - 0.003; y = 0.003 * sin(2 * PI * 3.0 * t); }   // 19 rad/s
        else if (shape == 1) { x = 0.015 * sin(2 * PI * 1.0 * t); y = 0.008 * sin(2 * PI * 2.0 * t); }          // figure-eight
        else                 { x = 0.02 * sin(2 * PI * 0.7 * t) + 0.0004 * sin(2 * PI * 9.0 * t);                 // zig-zag + tremor
                               y = 0.0004 * cos(2 * PI * 11.0 * t) + 0.01 * ((std::fmod(t, 1.0) < 0.5) ? 1.0 : -1.0) * std::fmod(t, 0.5); }
        const PlanarCommand cmd = eng.step(9000, plant.countsA(), plant.countsB());
        plant.prescribe(x, y, cmd);
        if (eng.observerEnergy() < w_min) w_min = eng.observerEnergy();
        if (eng.passivityBeta() > 0.0f) pc_ticks++;
    }
    js << "    \"" << label << "\": {\"shape\": " << shape << ", \"pc\": " << (pc ? "true" : "false")
       << ", \"true_motor_work_j\": " << plant.state().motor_work_j << ", \"observer_min_j\": " << w_min
       << ", \"pc_ticks\": " << pc_ticks << "}";
}

// Straight glides at heading phi with a 9 Hz cross-track oscillation: measured along/across damping.
static void heading(std::ostream& js, char mode, double phi_deg, bool last) {
    PlanarEngine eng;
    eng.setMode(mode, 0, 0);
    const double phi = phi_deg * PI / 180.0, c = cos(phi), s = sin(phi);
    const double v0 = 0.10, amp = 0.0002, f = 9.0;
    double num_t = 0, den_t = 0, num_n = 0, den_n = 0, dir_err = 0;
    int cnt = 0;
    const int N = (int)(3.0 / CONTROL_DT_SEC);
    for (int k = 0; k < N; ++k) {
        const double t = k * CONTROL_DT_SEC;
        const double along = v0 * t, across = amp * sin(2 * PI * f * t);
        const double x = along * c - across * s, y = along * s + across * c;
        const int32_t ca = (int32_t)floor((x + y) * COUNTS_PER_METER), cb = (int32_t)floor((x - y) * COUNTS_PER_METER);
        eng.step(9000, ca, cb);
        if (t > 1.5) {
            const double fx = eng.forceX(), fy = eng.forceY(), vx = eng.vx(), vy = eng.vy();
            const double ft = fx * c + fy * s, fn = -fx * s + fy * c, vt = vx * c + vy * s, vn = -vx * s + vy * c;
            num_t += -ft * vt; den_t += vt * vt; num_n += -fn * vn; den_n += vn * vn;
            dir_err += fabs(std::atan2(-eng.tangentX() * s + eng.tangentY() * c, eng.tangentX() * c + eng.tangentY() * s));
            cnt++;
        }
    }
    js << "      {\"mode\": \"" << mode << "\", \"heading_deg\": " << phi_deg << ", \"b_along\": " << num_t / den_t
       << ", \"b_across\": " << num_n / den_n << ", \"mean_dir_err_rad\": " << dir_err / cnt << "}" << (last ? "\n" : ",\n");
}

// Quantisation-only motion: tremor estimate must stay below its floor.
static double quantGlides() {
    double worst = 0.0;
    for (double phi_deg : {0.0, 22.5, 45.0, 67.5, 90.0, 135.0}) {
        for (double v : {0.01, 0.03, 0.06, 0.10, 0.20}) {
            PlanarEngine eng;
            eng.setMode('T', 0, 0);
            const double phi = phi_deg * PI / 180.0;
            for (int k = 0; k < 6000; ++k) {
                const double t = k * CONTROL_DT_SEC;
                const double along = v * t + 0.0003 * sin(2 * PI * 0.37 * t);
                const double x = along * cos(phi), y = along * sin(phi);
                eng.step((uint16_t)(2.0 / 3.0 * 16383), (int32_t)floor((x + y) * COUNTS_PER_METER), (int32_t)floor((x - y) * COUNTS_PER_METER));
                if (k > 1000 && eng.tremorRms() > worst) worst = eng.tremorRms();
            }
        }
    }
    return worst;
}

// Current limit: realised Cartesian force direction vs commanded direction when saturated.
static void saturation(std::ostream& js) {
    PlanarEngine eng;
    eng.setIsoDamping(PLANAR_B_MAX);
    eng.setMode('I', 0, 0);
    double worst_angle = 0.0;
    uint32_t sat = 0;
    for (double phi_deg : {10.0, 30.0, 45.0, 75.0, 120.0, 200.0, 300.0}) {
        eng.setMode('I', 0, 0);
        const double phi = phi_deg * PI / 180.0, v = 0.35;
        for (int k = 0; k < 400; ++k) {
            const double d = v * k * CONTROL_DT_SEC;
            const double x = d * cos(phi), y = d * sin(phi);
            eng.step(9000, (int32_t)floor((x + y) * COUNTS_PER_METER), (int32_t)floor((x - y) * COUNTS_PER_METER));
            if (k > 200) {
                const double rfx = eng.currentA() + eng.currentB(), rfy = eng.currentA() - eng.currentB();
                const double cross = rfx * eng.forceY() - rfy * eng.forceX(), dot = rfx * eng.forceX() + rfy * eng.forceY();
                const double ang = fabs(std::atan2(cross, dot));
                if (ang > worst_angle) worst_angle = ang;
            }
        }
        sat += eng.saturatedTicks();
    }
    js << "  \"saturation\": {\"saturated_ticks\": " << sat << ", \"worst_force_direction_error_rad\": " << worst_angle << "},\n";
}

// Direction estimate on a prescribed 40 mm circle at 0.09 m/s: mean heading error with / without lead.
static double circleDirError(bool lead) {
    PlanarEngine eng;
    eng.setDirectionLeadEnabled(lead);
    eng.setMode('F', 0, 0);
    const double R = 0.04, w = 0.09 / R;
    double err = 0.0;
    int cnt = 0;
    for (int k = 0; k < 4000; ++k) {
        const double t = k * CONTROL_DT_SEC;
        const double x = R * cos(w * t) - R, y = R * sin(w * t);
        eng.step(9000, (int32_t)floor((x + y) * COUNTS_PER_METER), (int32_t)floor((x - y) * COUNTS_PER_METER));
        if (t > 1.0) {
            const double tx = -sin(w * t), ty = cos(w * t);
            err += fabs(std::atan2(tx * eng.tangentY() - ty * eng.tangentX(), tx * eng.tangentX() + ty * eng.tangentY()));
            cnt++;
        }
    }
    return err / cnt;
}

static int runVerify(const std::string& path) {
    std::ofstream js(path);
    js << "{\n  \"generator\": \"firmware/sim/planar_bench.cpp --verify\",\n";
    js << "  \"config\": {\"b_par\": " << PLANAR_B_PAR << ", \"b_perp_fixed\": " << PLANAR_B_PERP_FIXED
       << ", \"b_perp_min\": " << PLANAR_B_PERP_MIN << ", \"b_perp_max\": " << PLANAR_B_PERP_MAX
       << ", \"b_iso_fixed\": " << PLANAR_B_ISO_FIXED << ", \"b_max\": " << PLANAR_B_MAX
       << ", \"dir_speed0\": " << PLANAR_DIR_SPEED0 << ", \"dir_lead_s\": " << PLANAR_DIR_LEAD_S
       << ", \"tremor_floor\": " << TREMOR_RMS_FLOOR << ", \"counts_per_meter\": " << COUNTS_PER_METER
       << ", \"motor_kt_eff\": " << MOTOR_KT_EFF << ", \"motor_r\": " << MOTOR_R_OHM << ", \"b_friction_xy\": " << PLANAR_B_FRICTION_EST
       << ", \"pc_beta_max\": " << PC_BETA_MAX << ", \"i_max\": " << DRIVER_I_MAX << "},\n";
    js << "  \"closed_loop\": {\n";
    closedLoop(js, "nominal_T", 'T', 1.0f, true, PLANAR_B_PERP_FIXED, PLANAR_B_ISO_FIXED); js << ",\n";
    closedLoop(js, "nominal_F_bmax", 'F', 1.0f, true, PLANAR_B_MAX, PLANAR_B_ISO_FIXED); js << ",\n";
    closedLoop(js, "nominal_I_bmax", 'I', 1.0f, true, PLANAR_B_PERP_FIXED, PLANAR_B_MAX); js << ",\n";
    closedLoop(js, "nominal_C", 'C', 1.0f, true, PLANAR_B_PERP_FIXED, PLANAR_B_ISO_FIXED); js << ",\n";
    closedLoop(js, "nominal_X", 'X', 1.0f, true, PLANAR_B_PERP_FIXED, PLANAR_B_ISO_FIXED); js << ",\n";
    closedLoop(js, "active_F_no_pc", 'F', 2.5f, false, PLANAR_B_MAX, PLANAR_B_ISO_FIXED); js << ",\n";
    closedLoop(js, "active_F_pc", 'F', 2.5f, true, PLANAR_B_MAX, PLANAR_B_ISO_FIXED); js << ",\n";
    closedLoop(js, "active_I_no_pc", 'I', 2.5f, false, PLANAR_B_PERP_FIXED, PLANAR_B_ISO_FIXED); js << ",\n";
    closedLoop(js, "active_I_pc", 'I', 2.5f, true, PLANAR_B_PERP_FIXED, PLANAR_B_ISO_FIXED); js << "\n  },\n";
    js << "  \"turning\": {\n";
    turning(js, "circle_3mm_3Hz_no_pc", 0, false); js << ",\n";
    turning(js, "figure8_no_pc", 1, false); js << ",\n";
    turning(js, "zigzag_tremor_no_pc", 2, false); js << ",\n";
    turning(js, "circle_3mm_3Hz_pc", 0, true); js << "\n  },\n";
    js << "  \"heading\": [\n";
    const double hs[] = {0, 15, 30, 45, 60, 75, 90, 105, 120, 135, 150, 165};
    for (char m : {'F', 'X'})
        for (size_t i = 0; i < sizeof(hs) / sizeof(hs[0]); ++i)
            heading(js, m, hs[i], m == 'X' && i + 1 == sizeof(hs) / sizeof(hs[0]));
    js << "  ],\n";
    js << "  \"quantisation_worst_tremor_rms\": " << quantGlides() << ",\n";
    saturation(js);
    js << "  \"circle_dir_err_rad\": {\"lead\": " << circleDirError(true) << ", \"no_lead\": " << circleDirError(false) << "}\n}\n";
    std::cout << "planar verification data written to " << path << "\n";
    return 0;
}

// =====================================================================================================
// Benchmark
// =====================================================================================================

int main(int argc, char** argv) {
    std::string out_dir, modes = "AICXFT", grip = "causal", verify;
    int runs = 10, log_div = 5;
    uint32_t seed = 2026;
    float schmidt_k = Operator2DParams().schmidt_k;
    float b_iso = PLANAR_B_ISO_FIXED, b_perp = PLANAR_B_PERP_FIXED, b_par = PLANAR_B_PAR;
    float pace_override = 0.0f;
    bool lead = true;
    std::string task = "flower";
    float deadband = PLANAR_VEL_DEADBAND;
    float op_gv = -1.0f, op_kn = -1.0f, op_bn = -1.0f;     // operator calibration overrides (Mode A only)
    for (int i = 1; i < argc; ++i) {
        std::string a = argv[i];
        auto next = [&]() -> std::string { if (i + 1 >= argc) { usage(); std::exit(2); } return argv[++i]; };
        if (a == "--out") out_dir = next();
        else if (a == "--verify") verify = next();
        else if (a == "--grip") grip = next();
        else if (a == "--runs") runs = std::atoi(next().c_str());
        else if (a == "--seed") seed = (uint32_t)std::strtoul(next().c_str(), nullptr, 10);
        else if (a == "--modes") modes = next();
        else if (a == "--log-div") log_div = std::atoi(next().c_str());
        else if (a == "--schmidt-k") schmidt_k = (float)std::atof(next().c_str());
        else if (a == "--b-iso") b_iso = (float)std::atof(next().c_str());
        else if (a == "--b-perp") b_perp = (float)std::atof(next().c_str());
        else if (a == "--b-par") b_par = (float)std::atof(next().c_str());
        else if (a == "--pace") pace_override = (float)std::atof(next().c_str());
        else if (a == "--no-lead") lead = false;
        else if (a == "--task") task = next();
        else if (a == "--deadband") deadband = (float)std::atof(next().c_str());
        else if (a == "--op-gvisual") op_gv = (float)std::atof(next().c_str());
        else if (a == "--op-klimb") op_kn = (float)std::atof(next().c_str());
        else if (a == "--op-blimb") op_bn = (float)std::atof(next().c_str());
        else { usage(); return 2; }
    }
    if (!verify.empty()) return runVerify(verify);
    for (char m : modes) if (!PlanarEngine::validMode(m)) { usage(); return 2; }
    if (out_dir.empty() || (grip != "causal" && grip != "null") || (task != "flower" && task != "reach") || runs < 1 ||
        log_div < 1) {
        usage(); return 2;
    }
    fs::create_directories(out_dir);

    const GripModel gm = (grip == "causal") ? GripModel::Causal : GripModel::Null;
    const int MAX_TICKS = 7500;                    // 15 s timeout
    Plant2DParams pp;
    pp.task = (task == "reach") ? 1 : 0;
    std::vector<TrialSummary> summaries;
    std::cout << "SymbioGrip planar SIL: CoreXY 4 kHz plant / 500 Hz PlanarEngine::step(), grip = " << grip
              << ", runs = " << runs << ", seed = " << seed << ", modes = " << modes << "\n";

    for (int run = 1; run <= runs; ++run) {
        std::mt19937 trial_rng(seed * 7919u + (uint32_t)run);
        std::normal_distribution<float> g(0.0f, 1.0f);
        std::uniform_real_distribution<float> u(0.0f, 1.0f);
        Operator2DParams op;
        op.grip_model = gm;
        op.pace_scale = std::min(1.25f, std::max(0.75f, 1.0f + 0.08f * g(trial_rng)));
        op.tremor_scale = std::min(1.6f, std::max(0.5f, 1.0f + 0.20f * g(trial_rng)));
        op.tremor_freq_hz = 8.0f + 3.0f * u(trial_rng);
        op.visual_delay = std::min(60, std::max(40, 50 + (int)std::lround(4.0f * g(trial_rng))));
        op.schmidt_k = schmidt_k;
        if (pace_override > 0.0f) op.pace_scale = pace_override;
        // Reach heading: drawn after the operator parameters from the same trial stream, identical across modes.
        std::uniform_real_distribution<float> uh(0.0f, 6.2831853f);
        pp.reach_heading = uh(trial_rng);
        if (op_gv >= 0.0f) op.g_visual = op_gv;
        if (op_kn >= 0.0f) op.k_limb_n = op_kn;
        if (op_bn >= 0.0f) op.b_limb_n = op_bn;
        const uint32_t noise_seed = seed * 104729u + (uint32_t)run * 31u;

        for (char mode : modes) {
            Plant2D plant(pp);
            Operator2D human(op, plant, noise_seed);
            PlanarEngine engine;
            engine.setIsoDamping(b_iso);
            engine.setPerpFixedDamping(b_perp);
            engine.setParDamping(b_par);
            engine.setAxisDamping(b_par, b_perp);
            engine.setDirectionLeadEnabled(lead);
            engine.setVelocityDeadband(deadband);
            engine.setMode(mode, plant.countsA(), plant.countsB());

            std::ostringstream name;
            name << "trial_mode_" << mode << "_run_" << run << "_sil2d.csv";
            std::ofstream out(fs::path(out_dir) / name.str());
            out << "t_ms,mode,grip_adc,counts_a,counts_b,x_m,y_m,vx_mps,vy_mps,b_along,b_across,dose_Nspm,difficulty,"
                   "tremor_rms,duty_a,duty_b,energy_mJ,contacts,theta_rad,lat_err_m,grip_true_N,pc_beta,dir_w\n";
            char line[640];
            int tick = 0;
            for (; tick < MAX_TICKS && !plant.finished(); ++tick) {
                const uint16_t adc = human.gripAdc();
                const int32_t ca = plant.countsA(), cb = plant.countsB();
                const PlanarCommand cmd = engine.step(adc, ca, cb);
                const HandInput2D hand = human.tick(tick);
                plant.advance(hand, cmd);
                if (tick % log_div == 0 || plant.finished()) {
                    const Plant2DState& s = plant.state();
                    std::snprintf(line, sizeof line,
                        "%d,%c,%u,%ld,%ld,%.6f,%.6f,%.5f,%.5f,%.3f,%.3f,%.3f,%.4f,%.4f,%.4f,%.4f,%.4f,%d,%.5f,%.7f,%.4f,%.3f,%.3f\n",
                        (tick + 1) * 2, mode, (unsigned)adc, (long)ca, (long)cb, s.x, s.y, engine.vx(), engine.vy(),
                        engine.dampingAlong(), engine.dampingAcross(), engine.dampingDose(), engine.difficulty(),
                        engine.tremorRms(), cmd.a.coast ? 0.0f : cmd.a.duty, cmd.b.coast ? 0.0f : cmd.b.duty,
                        engine.observerEnergy() * 1000.0f, s.contacts, s.theta_unwrapped, plant.lateralError(),
                        human.gripNewtons(), engine.passivityBeta(), engine.directionWeight());
                    out << line;
                }
            }
            const Plant2DState& s = plant.state();
            if (plant.isReach()) {
                out << "# reach heading_rad=" << pp.reach_heading << " target_x=" << plant.targetX() << " target_y="
                    << plant.targetY() << " entry_ms=" << (s.entry_tick < 0 ? -1 : s.entry_tick * 2) << "\n";
            }
            summaries.push_back(TrialSummary{run, mode, plant.finished(), tick * (double)CONTROL_DT_SEC, s.contacts,
                                             s.max_abs_current, engine.pcActivations(), engine.saturatedTicks(),
                                             engine.fault(), s.motor_work_j});
        }
    }

    std::ofstream man(fs::path(out_dir) / "manifest.json");
    man << "{\n  \"generator\": \"firmware/sim/planar_bench.cpp\",\n  \"data_kind\": \"sil_planar\",\n  \"task\": \"" << task << "\",\n"
        << "  \"grip_model\": \"" << grip << "\",\n  \"seed\": " << seed << ",\n  \"runs\": " << runs
        << ",\n  \"modes\": \"" << modes << "\",\n  \"schmidt_k_s\": " << schmidt_k << ", \"pace_override\": " << pace_override
        << ",\n  \"control_hz\": 500, \"plant_hz\": " << 500 * Plant2D::SUBSTEPS << ", \"log_hz\": " << 500 / log_div
        << ",\n  \"counts_per_meter\": " << COUNTS_PER_METER << ",\n"
        << "  \"damping\": {\"b_iso\": " << b_iso << ", \"b_par\": " << b_par << ", \"b_perp_fixed\": " << b_perp
        << ", \"b_perp_range_T\": [" << PLANAR_B_PERP_MIN << ", " << PLANAR_B_PERP_MAX << "], \"range_C\": [" << DAMPING_MIN
        << ", " << DAMPING_MAX << "], \"direction_lead\": " << (lead ? "true" : "false") << "},\n"
        << "  \"plant\": {\"mass_x\": " << pp.massX() << ", \"mass_y\": " << pp.massY() << ", \"b_fric\": " << pp.b_fric
        << ", \"coulomb_n\": " << pp.coulomb_n << ", \"r0_m\": " << pp.r0 << ", \"wobble_m\": " << pp.a_wobble
        << ", \"lobes\": " << pp.n_lobes << ", \"reach_dist_m\": " << pp.reach_dist << ", \"hold_s\": " << pp.hold_s << ", \"corridor_half_width_m\": " << pp.corridor_r
        << ", \"motor_kt_eff\": " << pp.motor.kt_eff << ", \"motor_r_ohm\": " << pp.motor.r_ohm << "},\n  \"trials\": [\n";
    for (size_t i = 0; i < summaries.size(); ++i) {
        const TrialSummary& t = summaries[i];
        man << "    {\"run\": " << t.run << ", \"mode\": \"" << t.mode << "\", \"completed\": " << (t.completed ? "true" : "false")
            << ", \"duration_s\": " << t.duration_s << ", \"contacts\": " << t.contacts << ", \"max_current_a\": " << t.max_current_a
            << ", \"pc_activations\": " << t.pc_activations << ", \"saturated_ticks\": " << t.sat_ticks
            << ", \"fault\": " << t.fault << ", \"motor_work_j\": " << t.motor_work_j << "}"
            << (i + 1 < summaries.size() ? ",\n" : "\n");
    }
    man << "  ]\n}\n";
    int incomplete = 0;
    for (const auto& t : summaries) incomplete += t.completed ? 0 : 1;
    std::cout << "Wrote " << summaries.size() << " trials to " << out_dir << " (" << incomplete << " timed out)\n";
    return 0;
}
