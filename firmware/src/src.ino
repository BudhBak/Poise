// SymbioGrip: adaptive haptic hand stabilizer, Arduino UNO R4 WiFi (Renesas RA4M1)
//
// Hardware-paced pipeline (docs/HardwareFabric.md):
//   GPT0 overflow (500 Hz) --ELC--> GPT1 encoder capture + ADC14 grip scan (4x average)
//   ADC scan end --> control ISR (NVIC priority 1): HapticEngine::step (admittance.h, unchanged)
//   --> GPT3 20 kHz triangle PWM (buffered, applied at the next trough) + AIN1/AIN2 via PCNTR3.
//   loop() only formats telemetry, parses commands and drives the LED pacer; it may block.
//
// Serial commands (115200 baud):
//   A / B / C  select condition (unassisted / fixed 13 N*s/m / adaptive); resets encoder + engine
//   R          reset encoder + engine + contact count, keep mode
//   P          actuator polarity test (carriage must be free to move ~5 mm)
//   S          re-run register self-test (read-only)
//
// Telemetry header (25 Hz):  t_ms,mode,grip_adc,enc_counts,vel_mps,damping_Nspm,difficulty,tremor_rms,duty,energy_mJ,contacts
// Status (1 Hz):             #STAT,t_ms,overruns,drops,max_isr_us,pc_activations,fault,armed,max_latency_us,poeg
//
// SG_AXES = 2 (CoreXY planar, PlanarEngine in planar.h, docs/Planar2D.md). UNVERIFIED ON SILICON.
//   Modes A I C X F T V (planar.h); 'P' tests motor A, then motor B (each must advance its own belt encoder).
//   Telemetry header: t_ms,mode,grip_adc,counts_a,counts_b,vx_mps,vy_mps,b_along,b_across,difficulty,
//                     tremor_rms,duty_a,duty_b,energy_mJ,contacts

#include <Arduino.h>
#include "Arduino_LED_Matrix.h"
#include "IRQManager.h"
#include "config.h"
#include "ra4m1_registers.h"
#include "admittance.h"
#include "fabric_types.h"
#if SG_AXES == 2
#include "planar.h"
#endif

#if (SG_TELEMETRY_SINK & 2)
#include <WiFiS3.h>
#include <WiFiUdp.h>
#if __has_include("secrets.h")
#include "secrets.h"            // defines SECRET_SSID, SECRET_PASS, optional SECRET_UDP_HOST
#endif
#ifndef SECRET_SSID
#define SECRET_SSID ""
#define SECRET_PASS ""
#endif
#ifndef SECRET_UDP_HOST
#define SECRET_UDP_HOST "255.255.255.255"
#endif
static WiFiUDP udp;
static bool wifi_ok = false;
#endif

#if SG_AXES == 1
static HapticEngine engine;
#else
static PlanarEngine engine;
#endif
static ArduinoLEDMatrix matrix;

// ---------------------------------------------------------------------------------------------
// State shared between the control ISR and loop()
// ---------------------------------------------------------------------------------------------

static Snapshot snap;
static volatile uint32_t snap_seq = 0;            // odd while the ISR is writing

static volatile uint32_t isr_ticks = 0;
static volatile uint32_t overruns = 0;
static volatile uint32_t max_isr_counts = 0;      // PCLKD counts (48 per us)
static volatile uint32_t max_latency_counts = 0;  // pacer overflow -> ISR entry
static volatile char cmd_request = 0;             // written by loop(), consumed by the ISR
static volatile int32_t polarity_result = 0;      // 0 = none pending, else counts moved (+1 bias)
#if SG_AXES == 2
static volatile int32_t polarity_result_b = 0;    // motor B phase: belt-B counts moved
static int last_dir_b = 0;
#endif
static volatile bool polarity_done = false;

static int32_t contacts = 0;
static uint8_t contact_refractory = 0;
static bool selftest_ok = false;
static volatile bool polarity_ok = false;
static int last_dir = 0;

static GenericIrqCfg_t control_irq = {FSP_INVALID_VECTOR, HW_CONTROL_IRQ_PRIO, ELC_EVENT_ADC0_SCAN_END};

// Polarity test state machine (runs inside the ISR): 75 ticks at 20 % duty, 75 ticks coast
// (planar: that sequence for motor A with B coasting, then for motor B with A coasting).
static uint16_t polarity_ticks = 0;
static const uint16_t POLARITY_DRIVE_TICKS = 75, POLARITY_TOTAL_TICKS = 150;

static void driveBridge(float duty) {             // signed duty, armed path only
#if MOTOR_POLARITY_INVERT
    duty = -duty;
#endif
    const int dir = duty >= 0.0f ? 1 : -1;
    if (dir != last_dir) {                        // break-before-make: one tick with the bridge stopped
        RA4M1_Hw::setPwmDuty(0.0f);
        RA4M1_Hw::bridgeDirection(0);
        last_dir = dir;
        return;
    }
    RA4M1_Hw::bridgeDirection(dir);
    RA4M1_Hw::setPwmDuty(fabsf(duty));
}

static void coastBridge() {
    RA4M1_Hw::setPwmDuty(0.0f);
    RA4M1_Hw::bridgeDirection(0);                 // IN1 = IN2 = L -> outputs OFF (high impedance)
    last_dir = 0;
}

#if SG_AXES == 2
static void driveBridgeB(float duty) {
#if MOTOR_B_POLARITY_INVERT
    duty = -duty;
#endif
    const int dir = duty >= 0.0f ? 1 : -1;
    if (dir != last_dir_b) {                      // break-before-make, as for bridge A
        RA4M1_Hw::setPwmDutyB(0.0f);
        RA4M1_Hw::bridgeDirectionB(0);
        last_dir_b = dir;
        return;
    }
    RA4M1_Hw::bridgeDirectionB(dir);
    RA4M1_Hw::setPwmDutyB(fabsf(duty));
}

static void coastBridgeB() {
    RA4M1_Hw::setPwmDutyB(0.0f);
    RA4M1_Hw::bridgeDirectionB(0);
    last_dir_b = 0;
}

static void resetBothEncoders() {
    RA4M1_Hw::resetHardwareEncoder();
    RA4M1_Hw::resetHardwareEncoderB();
}
#endif

#if SG_AXES == 1
static void handleRequest(char c) {
    if (c == 'A' || c == 'B' || c == 'C') {
        RA4M1_Hw::resetHardwareEncoder();
        engine.setMode(c, RA4M1_Hw::readHardwareEncoder());
        contacts = 0;
        contact_refractory = 0;
    } else if (c == 'R') {
        RA4M1_Hw::resetHardwareEncoder();
        engine.reset(0);
        contacts = 0;
        contact_refractory = 0;
    } else if (c == 'P' && selftest_ok && polarity_ticks == 0) {
        RA4M1_Hw::resetHardwareEncoder();
        polarity_ticks = 1;
    }
}

static void controlIsr() {
    const uint32_t t_entry = RA4M1_Hw::pacerCount();
    R_BSP_IrqStatusClear(control_irq.irq);        // IELSR.IR = 0

    RA4M1_Hw::kickWatchdog();

    const uint16_t grip_adc = RA4M1_Hw::readGripResult();
    int32_t counts = RA4M1_Hw::readLatchedEncoder();
    const bool edge = RA4M1_Hw::takeContactEdge();

    const char req = cmd_request;
    if (req) {
        cmd_request = 0;
        handleRequest(req);
        counts = RA4M1_Hw::readHardwareEncoder();
    }

    if (contact_refractory) contact_refractory--;
    if (edge && contact_refractory == 0) {
        contacts++;
        contact_refractory = CONTACT_REFRACTORY_TICKS;
    }

    MotorCommand cmd = engine.step(grip_adc, counts);
    const bool poeg = RA4M1_Hw::poegTripped();
    const bool armed = selftest_ok && polarity_ok && !poeg;

    if (polarity_ticks) {
        RA4M1_Hw::bridgeStandby(!poeg);
        if (polarity_ticks <= POLARITY_DRIVE_TICKS) driveBridge(0.20f); else coastBridge();
        if (++polarity_ticks > POLARITY_TOTAL_TICKS) {
            coastBridge();
            polarity_result = RA4M1_Hw::readHardwareEncoder();
            polarity_done = true;
            polarity_ticks = 0;
            RA4M1_Hw::resetHardwareEncoder();
            engine.reset(0);
        }
    } else {
        RA4M1_Hw::bridgeStandby(armed);
        if (!armed || cmd.coast) coastBridge(); else driveBridge(cmd.duty);
    }

    const uint32_t s = snap_seq;
    snap_seq = s + 1;
    snap.tick = isr_ticks;
    snap.grip_adc = grip_adc;
    snap.counts = counts;
    snap.mode = engine.mode();
    snap.vel = engine.velocity();
    snap.damping = engine.damping();
    snap.difficulty = engine.difficulty();
    snap.tremor = engine.tremorRms();
    snap.duty = cmd.coast ? 0.0f : cmd.duty;
    snap.energy = engine.observerEnergy();
    snap.contacts = contacts;
    snap.pc_activations = engine.pcActivations();
    snap.fault = engine.fault();
    snap_seq = s + 2;
    isr_ticks = isr_ticks + 1;

    if (t_entry > max_latency_counts) max_latency_counts = t_entry;
    const uint32_t t_exit = RA4M1_Hw::pacerCount();
    if (t_exit < t_entry) {                       // crossed a pacer boundary: a tick was lost
        overruns = overruns + 1;
        RA4M1_Hw::poegTrip();                     // hardware latch: PWM forced LOW until reset
    } else if (t_exit - t_entry > max_isr_counts) {
        max_isr_counts = t_exit - t_entry;
    }
}
#else  // SG_AXES == 2
static void handleRequest(char c) {
    if (PlanarEngine::validMode(c)) {
        resetBothEncoders();
        engine.setMode(c, 0, 0);
        contacts = 0;
        contact_refractory = 0;
    } else if (c == 'R') {
        resetBothEncoders();
        engine.reset(0, 0);
        contacts = 0;
        contact_refractory = 0;
    } else if (c == 'P' && selftest_ok && polarity_ticks == 0) {
        resetBothEncoders();
        polarity_ticks = 1;
    }
}

// Planar polarity test: ticks 1..150 exercise motor A (belt-A counts recorded), 151..300 motor B.
static void polarityStep(bool poeg) {
    RA4M1_Hw::bridgeStandby(!poeg);
    const uint16_t k = polarity_ticks;
    if (k <= POLARITY_TOTAL_TICKS) {
        coastBridgeB();
        if (k <= POLARITY_DRIVE_TICKS) driveBridge(0.20f); else coastBridge();
        if (k == POLARITY_TOTAL_TICKS) {
            polarity_result = RA4M1_Hw::readHardwareEncoder();
            resetBothEncoders();
        }
    } else {
        coastBridge();
        if (k <= POLARITY_TOTAL_TICKS + POLARITY_DRIVE_TICKS) driveBridgeB(0.20f); else coastBridgeB();
    }
    if (++polarity_ticks > 2 * POLARITY_TOTAL_TICKS) {
        coastBridge();
        coastBridgeB();
        polarity_result_b = RA4M1_Hw::readHardwareEncoderB();
        polarity_done = true;
        polarity_ticks = 0;
        resetBothEncoders();
        engine.reset(0, 0);
    }
}

static void controlIsr() {
    const uint32_t t_entry = RA4M1_Hw::pacerCount();
    R_BSP_IrqStatusClear(control_irq.irq);        // IELSR.IR = 0

    RA4M1_Hw::kickWatchdog();

    const uint16_t grip_adc = RA4M1_Hw::readGripResult();
    int32_t counts_a = RA4M1_Hw::readLatchedEncoder();    // both latched by the same ELC_GPT_A event
    int32_t counts_b = RA4M1_Hw::readLatchedEncoderB();
    const bool edge = RA4M1_Hw::takeContactEdge();

    const char req = cmd_request;
    if (req) {
        cmd_request = 0;
        handleRequest(req);
        counts_a = RA4M1_Hw::readHardwareEncoder();
        counts_b = RA4M1_Hw::readHardwareEncoderB();
    }

    if (contact_refractory) contact_refractory--;
    if (edge && contact_refractory == 0) {
        contacts++;
        contact_refractory = CONTACT_REFRACTORY_TICKS;
    }

    const PlanarCommand cmd = engine.step(grip_adc, counts_a, counts_b);
    const bool poeg = RA4M1_Hw::poegTripped();
    const bool armed = selftest_ok && polarity_ok && !poeg;

    if (polarity_ticks) {
        polarityStep(poeg);
    } else {
        RA4M1_Hw::bridgeStandby(armed);           // one STBY pin gates both channels
        if (!armed || cmd.a.coast) coastBridge(); else driveBridge(cmd.a.duty);
        if (!armed || cmd.b.coast) coastBridgeB(); else driveBridgeB(cmd.b.duty);
    }

    const uint32_t s = snap_seq;
    snap_seq = s + 1;
    snap.tick = isr_ticks;
    snap.grip_adc = grip_adc;
    snap.counts = counts_a;
    snap.counts_b = counts_b;
    snap.mode = engine.mode();
    snap.vel = engine.vx();
    snap.vel_y = engine.vy();
    snap.damping = engine.dampingAlong();
    snap.damping_across = engine.dampingAcross();
    snap.difficulty = engine.difficulty();
    snap.tremor = engine.tremorRms();
    snap.duty = cmd.a.coast ? 0.0f : cmd.a.duty;
    snap.duty_b = cmd.b.coast ? 0.0f : cmd.b.duty;
    snap.energy = engine.observerEnergy();
    snap.contacts = contacts;
    snap.pc_activations = engine.pcActivations();
    snap.fault = engine.fault();
    snap_seq = s + 2;
    isr_ticks = isr_ticks + 1;

    if (t_entry > max_latency_counts) max_latency_counts = t_entry;
    const uint32_t t_exit = RA4M1_Hw::pacerCount();
    if (t_exit < t_entry) {
        overruns = overruns + 1;
        RA4M1_Hw::poegTrip();                     // latches BOTH GTIOC3A and GTIOC3B LOW (POEG group A)
    } else if (t_exit - t_entry > max_isr_counts) {
        max_isr_counts = t_exit - t_entry;
    }
}
#endif

static bool readSnapshot(Snapshot& out) {
    for (int attempt = 0; attempt < 4; ++attempt) {
        const uint32_t s0 = snap_seq;
        if (s0 & 1U) continue;
        out = snap;
        __DMB();
        if (snap_seq == s0) return true;
    }
    return false;
}

// ---------------------------------------------------------------------------------------------
// Telemetry
// ---------------------------------------------------------------------------------------------


#if (SG_TELEMETRY_SINK & 2)
static char udp_buf[TELEMETRY_ROW_MAX * TELEMETRY_UDP_BATCH];
static uint16_t udp_len = 0;
static uint8_t udp_rows = 0;
#endif

static void emit(const RowWriter& w) {
#if (SG_TELEMETRY_SINK & 1)
    Serial.write((const uint8_t*)w.buf, w.n);     // blocking is acceptable: control runs in the ISR
#endif
#if (SG_TELEMETRY_SINK & 2)
    if (!wifi_ok) return;
    memcpy(udp_buf + udp_len, w.buf, w.n);
    udp_len += w.n;
    if (++udp_rows >= TELEMETRY_UDP_BATCH) {
        udp.beginPacket(SECRET_UDP_HOST, TELEMETRY_UDP_PORT);
        udp.write((const uint8_t*)udp_buf, udp_len);
        udp.endPacket();
        udp_len = 0;
        udp_rows = 0;
    }
#endif
}

// ---------------------------------------------------------------------------------------------
// 0.1 Hz breathing pacer on the 12x8 matrix: 4 s inhale (ring grows), 6 s exhale (ring shrinks).
// ---------------------------------------------------------------------------------------------
static void updatePacer(float difficulty) {
    static unsigned long last_ms = 0;
    static int last_radius = -2;
    const unsigned long now = millis();
    if (now - last_ms < 100) return;
    last_ms = now;

    int radius = -1;
    if (difficulty >= 0.20f) {
        const float phase = (float)(now % 10000UL) / 1000.0f;
        const float level = (phase < 4.0f) ? (phase / 4.0f) : (1.0f - (phase - 4.0f) / 6.0f);
        radius = (int)lroundf(level * 4.0f);
    }
    if (radius == last_radius) return;
    last_radius = radius;

    uint8_t frame[8][12] = {{0}};
    const int r = radius < 0 ? 0 : radius;
    for (int y = 3 - r; y <= 4 + r; ++y)
        for (int x = 5 - r; x <= 6 + r; ++x)
            if (y >= 0 && y < 8 && x >= 0 && x < 12) frame[y][x] = 1;
    matrix.renderBitmap(frame, 8, 12);
}

static bool reportPolarity(const char* motor, int32_t moved) {
    Serial.print(F("#POLARITY"));
    Serial.print(motor);
    Serial.print(F(",counts="));
    Serial.print(moved);
    if (moved >= 20) {
        Serial.println(F(",PASS"));
        return true;
    }
    if (moved <= -20) Serial.println(F(",INVERTED,swap_motor_leads_or_set_MOTOR_POLARITY_INVERT"));
    else              Serial.println(F(",NO_MOTION,check_VM_STBY_wiring"));
    return false;
}

static void handleCommands() {
    while (Serial.available() > 0) {
        const char c = (char)Serial.read();
#if SG_AXES == 1
        if (c == 'A' || c == 'B' || c == 'C' || c == 'R') {
#else
        if (PlanarEngine::validMode(c) || c == 'R') {
#endif
            cmd_request = c;
        } else if (c == 'P') {
            if (!selftest_ok) Serial.println(F("#POLARITY,SKIPPED,selftest_failed"));
            else cmd_request = c;
        } else if (c == 'S') {
            selftest_ok = RA4M1_Hw::runRegisterSelfTest(Serial) && selftest_ok;
        }
    }
    if (polarity_done) {
        polarity_done = false;
#if SG_AXES == 1
        polarity_ok = reportPolarity("", polarity_result);
#else
        const bool ok_a = reportPolarity("A", polarity_result);
        const bool ok_b = reportPolarity("B", polarity_result_b);
        polarity_ok = ok_a && ok_b;
#endif
    }
}

void setup() {
    pinMode(PIN_TB_STBY, OUTPUT);
    pinMode(PIN_TB_AIN1, OUTPUT);
    pinMode(PIN_TB_AIN2, OUTPUT);
#if SG_AXES == 2
    pinMode(PIN_TB_BIN1, OUTPUT);
    pinMode(PIN_TB_BIN2, OUTPUT);
    RA4M1_Hw::bridgeDirectionB(0);
#endif
    RA4M1_Hw::bridgeStandby(false);               // driver disabled until armed
    RA4M1_Hw::bridgeDirection(0);

    Serial.begin(TELEMETRY_BAUD);
    const unsigned long t0 = millis();
    while (!Serial && millis() - t0 < 2000) {}
#if SG_AXES == 1
    Serial.println(F("# SymbioGrip v4 hardware pipeline (UNO R4 WiFi) boot"));
#else
    Serial.println(F("# SymbioGrip planar CoreXY pipeline (UNO R4 WiFi) boot -- unverified on silicon"));
#endif

    // Timers are reserved before matrix.begin() so FspTimer hands the matrix a free GPT (GPT4).
    RA4M1_Hw::initHardwareQuadratureEncoder();
    RA4M1_Hw::initPacer();
    RA4M1_Hw::initPwmAndContact();
#if SG_AXES == 2
    RA4M1_Hw::initBeltBEncoder();
    RA4M1_Hw::initContactCapture();
#endif
    RA4M1_Hw::initPoeg();
    matrix.begin();

    const bool opamp_ok = RA4M1_Hw::initInternalOpamp();
    RA4M1_Hw::initAdcBase();
    float avcc = 0.0f;
    const bool analog_ok = RA4M1_Hw::runAnalogSelfTest(Serial, avcc);
    RA4M1_Hw::initElcLinks();
    RA4M1_Hw::armAdcPipeline();

    Serial.print(F("#SELFTEST,OPAMP.begin,")); Serial.println(opamp_ok ? F("PASS") : F("FAIL"));
    selftest_ok = RA4M1_Hw::runRegisterSelfTest(Serial) && opamp_ok && analog_ok;
    const bool irq_ok = IRQManager::getInstance().addGenericInterrupt(control_irq, controlIsr);
    Serial.print(F("#SELFTEST,IRQ.ADC0_SCAN_END,")); Serial.println(irq_ok ? F("PASS") : F("FAIL"));
    selftest_ok = selftest_ok && irq_ok;
    Serial.println(selftest_ok ? F("#SELFTEST,RESULT,PASS") : F("#SELFTEST,RESULT,FAIL_motor_disabled"));

#if (SG_TELEMETRY_SINK & 2)
    if (sizeof(SECRET_SSID) > 1) {
        wifi_ok = (WiFi.begin(SECRET_SSID, SECRET_PASS) == WL_CONNECTED) && udp.begin(TELEMETRY_UDP_PORT);
    }
    Serial.println(wifi_ok ? F("#WIFI,UDP,PASS") : F("#WIFI,UDP,FAIL_or_no_secrets"));
#endif

#if SG_AXES == 1
    engine.setMode('C', 0);
    RA4M1_Hw::resetHardwareEncoder();
#else
    engine.setMode('F', 0, 0);
    resetBothEncoders();
#endif
    if (irq_ok) {
        RA4M1_Hw::startPacerAndPwm();
        RA4M1_Hw::startWatchdog();                // only the control ISR refreshes it from now on
    }
    Serial.println(F("# Send 'P' with the carriage free to verify actuator polarity and arm the motor."));
#if SG_AXES == 1
    Serial.println(F("t_ms,mode,grip_adc,enc_counts,vel_mps,damping_Nspm,difficulty,tremor_rms,duty,energy_mJ,contacts"));
#else
    Serial.println(F("t_ms,mode,grip_adc,counts_a,counts_b,vx_mps,vy_mps,b_along,b_across,difficulty,tremor_rms,"
                     "duty_a,duty_b,energy_mJ,contacts"));
#endif
}

void loop() {
    static uint32_t last_row_tick = 0, last_stat_tick = 0, drops = 0;
    handleCommands();

    Snapshot s;
    if (!readSnapshot(s)) return;
    updatePacer(s.difficulty);

    if (s.tick - last_row_tick >= TELEMETRY_DIV) {
        const uint32_t missed = (s.tick - last_row_tick) / TELEMETRY_DIV - 1;
        if (last_row_tick != 0) drops += missed;
        last_row_tick = s.tick - (s.tick % TELEMETRY_DIV);
        RowWriter w;
        w.u32(s.tick * 2U); w.sep();              // t_ms from the hardware tick count (2 ms per tick)
        w.ch(s.mode); w.sep();
        w.u32(s.grip_adc); w.sep();
        w.i32(s.counts); w.sep();
#if SG_AXES == 2
        w.i32(s.counts_b); w.sep();
#endif
        w.fixed(s.vel, 4); w.sep();
#if SG_AXES == 2
        w.fixed(s.vel_y, 4); w.sep();
#endif
        w.fixed(s.damping, 2); w.sep();
#if SG_AXES == 2
        w.fixed(s.damping_across, 2); w.sep();
#endif
        w.fixed(s.difficulty, 3); w.sep();
        w.fixed(s.tremor, 3); w.sep();
        w.fixed(s.duty, 3); w.sep();
#if SG_AXES == 2
        w.fixed(s.duty_b, 3); w.sep();
#endif
        w.fixed(s.energy * 1000.0f, 2); w.sep();
        w.i32(s.contacts);
        w.ch('\n');
        emit(w);
    }

    if (s.tick - last_stat_tick >= 500) {
        last_stat_tick = s.tick;
        RowWriter w;
        w.str("#STAT,"); w.u32(s.tick * 2U); w.sep();
        w.u32(overruns); w.sep(); w.u32(drops); w.sep();
        w.u32(max_isr_counts / (HW_PCLKD_HZ / 1000000UL)); w.sep();
        w.u32(s.pc_activations); w.sep(); w.u32(s.fault); w.sep();
        w.u32((selftest_ok && polarity_ok && !RA4M1_Hw::poegTripped()) ? 1 : 0); w.sep();
        w.u32(max_latency_counts / (HW_PCLKD_HZ / 1000000UL)); w.sep();
        w.u32(RA4M1_Hw::poegTripped() ? 1 : 0);
        w.ch('\n');
        emit(w);
    }
}
