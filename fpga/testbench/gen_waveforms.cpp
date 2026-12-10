#include "Vchronos_top_tb.h"
#include "Vchronos_top_tb___024root.h"
#include "verilated.h"
#include "verilated_vcd_c.h"

#include <cstdint>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <memory>
#include <string>

namespace {

constexpr std::uint64_t kHalfPeriodPs = 5000ULL; // 10 ns period -> 100 MHz

struct TopSim {
    std::unique_ptr<VerilatedContext> ctx;
    std::unique_ptr<Vchronos_top_tb> dut;
    std::unique_ptr<VerilatedVcdC> trace;
    std::uint64_t time_ps = 0;

    TopSim(const std::string& vcd_path, int argc, char** argv)
        : ctx(std::make_unique<VerilatedContext>()),
          dut(std::make_unique<Vchronos_top_tb>(ctx.get())),
          trace(std::make_unique<VerilatedVcdC>()) {
        ctx->commandArgs(argc, argv);
        ctx->traceEverOn(true);
        dut->trace(trace.get(), 99);
        trace->open(vcd_path.c_str());

        dut->clk_sys = 0;
        dut->rst_n_async = 0;
        dut->spi_cs_n_i = 1;
        dut->spi_sclk_i = 0;
        dut->spi_mosi_i = 0;
        dut->mmio_wr_en_i = 0;
        dut->mmio_rd_en_i = 0;
        dut->mmio_addr_i = 0;
        dut->mmio_wdata_i = 0;
        dut->eval();
        trace->dump(time_ps);
    }

    ~TopSim() {
        if (trace) {
            trace->close();
        }
        if (dut) {
            dut->final();
        }
    }

    void tick() {
        dut->clk_sys = 1;
        dut->eval();
        time_ps += kHalfPeriodPs;
        trace->dump(time_ps);

        dut->clk_sys = 0;
        dut->eval();
        time_ps += kHalfPeriodPs;
        trace->dump(time_ps);
    }

    void mmio_write(std::uint8_t addr, std::uint16_t data) {
        dut->mmio_addr_i = addr & 0x7FU;
        dut->mmio_wdata_i = data;
        dut->mmio_wr_en_i = 1;
        tick();
        dut->mmio_wr_en_i = 0;
        dut->eval();
    }

    // Combinational non-intrusive probe at idle clock phase (0 extra cycles)
    std::uint16_t mmio_peek(std::uint8_t addr) {
        dut->mmio_addr_i = addr & 0x7FU;
        dut->mmio_rd_en_i = 1;
        dut->eval();
        const std::uint16_t val = dut->mmio_rdata_o;
        dut->mmio_rd_en_i = 0;
        dut->eval();
        return val;
    }
};

struct RtlLatencies {
    int wdt_trip_to_failsafe_cycles = -1;
    int temp_crit_to_failsafe_cycles = -1;
    int failsafe_to_pwm_override_cycles = -1;
    bool e16_ok = false;
    bool e17_ok = false;
    bool e18_ok = false;
    int pwm_high_0 = 0;
    int pwm_high_250 = 0;
    int pwm_high_650 = 0;
    int pwm_high_override = 0;
};

} // namespace

int main(int argc, char** argv) {
    const std::filesystem::path wf_dir = "results/waveforms";
    const std::filesystem::path raw_dir = "results/raw";
    std::filesystem::create_directories(wf_dir);
    std::filesystem::create_directories(raw_dir);

    RtlLatencies metrics;

    // -------------------------------------------------------------------------
    // E16: Watchdog verification waveform (periodic kick -> miss -> trip -> recovery)
    // -------------------------------------------------------------------------
    {
        TopSim sim((wf_dir / "e16_watchdog.vcd").string(), argc, argv);
        for (int i = 0; i < 4; ++i) {
            sim.tick();
        }
        sim.dut->rst_n_async = 1;
        for (int i = 0; i < 8; ++i) {
            sim.tick();
        }
        sim.mmio_write(0x00, 0xA507); // Enable + magic key
        sim.mmio_write(0x20, 4);      // WDT_TIMEOUT = 4 ticks (at TICK_CE_DIV=10 -> 40 cycles)
        sim.mmio_write(0x0C, 300);    // REQ_DUTY = 30.0%
        sim.mmio_write(0x04, 0x0001); // kick

        // Periodic kicks every 30 cycles (age stays < 4 ticks)
        for (int k = 0; k < 2; ++k) {
            for (int c = 0; c < 30; ++c) {
                sim.tick();
            }
            sim.mmio_write(0x04, 0x0001);
        }

        // Stop kicking and measure exact cycle latency from WDT expiry to FAIL_SAFE
        int wdt_trip_cycle = -1;
        int failsafe_cycle = -1;
        for (int c = 1; c <= 65; ++c) {
            sim.tick();
            const bool expired = ((sim.mmio_peek(0x28) >> 6) & 1U) != 0U;
            if (expired && wdt_trip_cycle < 0) {
                wdt_trip_cycle = c;
            }
            if (sim.dut->safety_state_o == 3U && failsafe_cycle < 0) {
                failsafe_cycle = c;
            }
        }
        if (wdt_trip_cycle >= 0 && failsafe_cycle >= 0) {
            metrics.wdt_trip_to_failsafe_cycles = failsafe_cycle - wdt_trip_cycle;
            metrics.e16_ok = (sim.dut->override_active_o == 1U && sim.dut->eff_duty_o == 1000U);
        }

        // Recover: kick WDT + fault_clear
        sim.mmio_write(0x04, 0x0001);
        sim.tick();
        sim.mmio_write(0x04, 0x0008);
        for (int c = 0; c < 25; ++c) {
            sim.tick();
        }
        metrics.e16_ok = metrics.e16_ok && (sim.dut->safety_state_o == 1U);
    }

    // -------------------------------------------------------------------------
    // E17: PWM generator verification waveform (0%, 25%, 65%, 100% safe override)
    // -------------------------------------------------------------------------
    {
        TopSim sim((wf_dir / "e17_pwm.vcd").string(), argc, argv);
        for (int i = 0; i < 4; ++i) {
            sim.tick();
        }
        sim.dut->rst_n_async = 1;
        for (int i = 0; i < 8; ++i) {
            sim.tick();
        }
        sim.mmio_write(0x00, 0xA505); // Disable WDT for clean PWM sweep, keep supervisor+dl
        sim.mmio_write(0x0C, 0);
        for (int c = 0; c < 1000; ++c) {
            sim.tick();
            metrics.pwm_high_0 += sim.dut->pwm_o;
        }
        sim.mmio_write(0x0C, 250);
        for (int c = 0; c < 1000; ++c) {
            sim.tick();
            metrics.pwm_high_250 += sim.dut->pwm_o;
        }
        sim.mmio_write(0x0C, 650);
        for (int c = 0; c < 1000; ++c) {
            sim.tick();
            metrics.pwm_high_650 += sim.dut->pwm_o;
        }
        // Trigger SW_FAULT and settle 5 cycles before measuring full 1000-step override window
        sim.mmio_write(0x00, 0xA50D);
        for (int c = 0; c < 5; ++c) {
            sim.tick();
        }
        for (int c = 0; c < 1000; ++c) {
            sim.tick();
            metrics.pwm_high_override += sim.dut->pwm_o;
        }
        metrics.e17_ok = (metrics.pwm_high_0 == 0) && (metrics.pwm_high_250 == 250) &&
                         (metrics.pwm_high_650 == 650) && (metrics.pwm_high_override == 1000);
    }

    // -------------------------------------------------------------------------
    // E18: Safety FSM & override response waveform
    // -------------------------------------------------------------------------
    {
        TopSim sim((wf_dir / "e18_safety_fsm.vcd").string(), argc, argv);
        for (int i = 0; i < 4; ++i) {
            sim.tick();
        }
        sim.dut->rst_n_async = 1;
        for (int i = 0; i < 10; ++i) {
            sim.tick();
        }
        sim.mmio_write(0x00, 0xA505); // supervisor+dl active, WDT masked for clean thermal ramp
        sim.mmio_write(0x0C, 300);
        for (int c = 0; c < 15; ++c) {
            sim.tick();
        }

        // Warning temperature (48.0 C)
        sim.mmio_write(0x08, 0x3000);
        for (int c = 0; c < 20; ++c) {
            sim.tick();
        }

        // Advance into the low phase of the 30% PWM cycle (cnt_q >= 300) so pwm_o==0 before critical fault
        for (int c = 0; c < 1000 && sim.dut->pwm_o != 0U; ++c) {
            sim.tick();
        }
        for (int c = 0; c < 5; ++c) {
            sim.tick();
        }

        // Critical temperature (56.0 C) -> measure cycles from TEMP_IN update to FAIL_SAFE and PWM=1
        sim.mmio_write(0x08, 0x3800);
        int fsm_fail_cycle = -1;
        int pwm_high_cycle = -1;
        for (int c = 1; c <= 20; ++c) {
            sim.tick();
            if (sim.dut->safety_state_o == 3U && fsm_fail_cycle < 0) {
                fsm_fail_cycle = c;
            }
            if (sim.dut->pwm_o == 1U && pwm_high_cycle < 0) {
                pwm_high_cycle = c;
            }
        }
        metrics.temp_crit_to_failsafe_cycles = fsm_fail_cycle;
        metrics.failsafe_to_pwm_override_cycles = pwm_high_cycle - fsm_fail_cycle;

        // Attempt premature clear -> blocked
        sim.mmio_write(0x04, 0x0008);
        for (int c = 0; c < 10; ++c) {
            sim.tick();
        }
        const bool stayed_safe = (sim.dut->safety_state_o == 3U);

        // Cool to 25.0 C and recover
        sim.mmio_write(0x08, 0x1900);
        sim.tick();
        sim.mmio_write(0x04, 0x0008);
        for (int c = 0; c < 20; ++c) {
            sim.tick();
        }
        metrics.e18_ok = stayed_safe && (sim.dut->safety_state_o == 1U) && (sim.dut->eff_duty_o == 300U);
    }

    std::ofstream out(raw_dir / "e16_e18_rtl_metrics.json");
    out << "{\n"
        << "  \"wdt_trip_to_failsafe_cycles\": " << metrics.wdt_trip_to_failsafe_cycles << ",\n"
        << "  \"temp_crit_to_failsafe_cycles\": " << metrics.temp_crit_to_failsafe_cycles << ",\n"
        << "  \"failsafe_to_pwm_override_cycles\": " << metrics.failsafe_to_pwm_override_cycles << ",\n"
        << "  \"pwm_high_cycles_0pct\": " << metrics.pwm_high_0 << ",\n"
        << "  \"pwm_high_cycles_25pct\": " << metrics.pwm_high_250 << ",\n"
        << "  \"pwm_high_cycles_65pct\": " << metrics.pwm_high_650 << ",\n"
        << "  \"pwm_high_cycles_override\": " << metrics.pwm_high_override << ",\n"
        << "  \"e16_passed\": " << (metrics.e16_ok ? "true" : "false") << ",\n"
        << "  \"e17_passed\": " << (metrics.e17_ok ? "true" : "false") << ",\n"
        << "  \"e18_passed\": " << (metrics.e18_ok ? "true" : "false") << "\n"
        << "}\n";

    std::cout << "E16 ok=" << metrics.e16_ok << " (wdt->failsafe=" << metrics.wdt_trip_to_failsafe_cycles
              << " cyc) | E17 ok=" << metrics.e17_ok << " | E18 ok=" << metrics.e18_ok
              << " (crit->failsafe=" << metrics.temp_crit_to_failsafe_cycles
              << " cyc, failsafe->pwm=" << metrics.failsafe_to_pwm_override_cycles << " cyc)\n";
    return (metrics.e16_ok && metrics.e17_ok && metrics.e18_ok) ? 0 : 1;
}
