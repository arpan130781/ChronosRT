#include "chronos/cosim/verilator_safety_bridge.hpp"
#include "chronos/core/simulation_clock.hpp"

#include "Vtop_cycle.h"
#include "Vtop_hybrid.h"
#include "verilated.h"
#include "verilated_vcd_c.h"

#include <algorithm>
#include <cmath>
#include <filesystem>
#include <stdexcept>

namespace chronos::cosim {

namespace {

constexpr std::uint16_t kDefaultInitSettleCycles = 2U;

struct BusSignals {
    std::uint8_t pwm_o = 0U;
    std::uint8_t safety_state_o = 0U;
    std::uint8_t override_active_o = 1U;
    std::uint8_t fault_flags_o = 0U;
    std::uint16_t eff_duty_o = 1000U;
    std::uint8_t spi_miso_o = 0U;
};

} // namespace

class VerilatorSafetyBridge::Backend {
  public:
    virtual ~Backend() = default;
    virtual void init_trace(const std::string& path) = 0;
    virtual void set_rst_n(std::uint8_t v) = 0;
    virtual void set_spi(std::uint8_t cs_n, std::uint8_t sclk, std::uint8_t mosi) = 0;
    virtual void set_mmio(std::uint8_t wr_en, std::uint8_t rd_en, std::uint8_t addr, std::uint16_t wdata) = 0;
    virtual std::uint16_t mmio_rdata() const = 0;
    virtual bool tick_ce() const = 0;
    virtual BusSignals outputs() const = 0;
    virtual void eval_comb() = 0;
    virtual void tick(std::uint64_t half_period_ps) = 0;
    virtual void finalize() = 0;
};

template <typename VTopModel>
class TypedBackend final : public VerilatorSafetyBridge::Backend {
  public:
    TypedBackend()
        : ctx_(std::make_unique<VerilatedContext>()),
          dut_(std::make_unique<VTopModel>(ctx_.get())) {
        dut_->clk_sys = 0;
        dut_->rst_n_async = 0;
        dut_->spi_cs_n_i = 1;
        dut_->spi_sclk_i = 0;
        dut_->spi_mosi_i = 0;
        dut_->mmio_wr_en_i = 0;
        dut_->mmio_rd_en_i = 0;
        dut_->mmio_addr_i = 0;
        dut_->mmio_wdata_i = 0;
        dut_->eval();
    }

    ~TypedBackend() override {
        finalize();
    }

    void init_trace(const std::string& path) override {
        if (path.empty()) {
            return;
        }
        const std::filesystem::path p(path);
        if (p.has_parent_path()) {
            std::filesystem::create_directories(p.parent_path());
        }
        ctx_->traceEverOn(true);
        trace_ = std::make_unique<VerilatedVcdC>();
        dut_->trace(trace_.get(), 99);
        trace_->open(path.c_str());
        trace_->dump(time_ps_);
    }

    void set_rst_n(std::uint8_t v) override { dut_->rst_n_async = v & 0x1U; }

    void set_spi(std::uint8_t cs_n, std::uint8_t sclk, std::uint8_t mosi) override {
        dut_->spi_cs_n_i = cs_n & 0x1U;
        dut_->spi_sclk_i = sclk & 0x1U;
        dut_->spi_mosi_i = mosi & 0x1U;
    }

    void set_mmio(std::uint8_t wr_en, std::uint8_t rd_en, std::uint8_t addr, std::uint16_t wdata) override {
        dut_->mmio_wr_en_i = wr_en & 0x1U;
        dut_->mmio_rd_en_i = rd_en & 0x1U;
        dut_->mmio_addr_i = addr & 0x7FU;
        dut_->mmio_wdata_i = wdata;
    }

    std::uint16_t mmio_rdata() const override { return static_cast<std::uint16_t>(dut_->mmio_rdata_o); }
    bool tick_ce() const override { return dut_->tick_ce_o != 0U; }

    BusSignals outputs() const override {
        BusSignals s;
        s.pwm_o = static_cast<std::uint8_t>(dut_->pwm_o & 0x1U);
        s.safety_state_o = static_cast<std::uint8_t>(dut_->safety_state_o & 0x3U);
        s.override_active_o = static_cast<std::uint8_t>(dut_->override_active_o & 0x1U);
        s.fault_flags_o = static_cast<std::uint8_t>(dut_->fault_flags_o & 0x7FU);
        s.eff_duty_o = static_cast<std::uint16_t>(dut_->eff_duty_o);
        s.spi_miso_o = static_cast<std::uint8_t>(dut_->spi_miso_o & 0x1U);
        return s;
    }

    void eval_comb() override { dut_->eval(); }

    void tick(std::uint64_t half_period_ps) override {
        dut_->clk_sys = 0;
        dut_->eval();
        if (trace_) {
            trace_->dump(time_ps_);
        }
        time_ps_ += half_period_ps;

        dut_->clk_sys = 1;
        dut_->eval();
        if (trace_) {
            trace_->dump(time_ps_);
        }
        time_ps_ += half_period_ps;
    }

    void finalize() override {
        if (finalized_) {
            return;
        }
        finalized_ = true;
        if (trace_) {
            trace_->close();
            trace_.reset();
        }
        if (dut_) {
            dut_->final();
        }
    }

  private:
    std::unique_ptr<VerilatedContext> ctx_;
    std::unique_ptr<VTopModel> dut_;
    std::unique_ptr<VerilatedVcdC> trace_;
    std::uint64_t time_ps_ = 0ULL;
    bool finalized_ = false;
};

namespace {

TimeSyncConfig make_time_sync_config(const CoSimConfig& cfg) {
    TimeSyncConfig ts;
    ts.mode = cfg.mode;
    ts.bus_mode = cfg.bus_mode;
    if (cfg.mode == CoSimMode::CycleAccurate) {
        ts.clk_freq_hz = cfg.cycle_accurate_clk_hz;
        ts.tick_ce_div = cfg.cycle_accurate_tick_div;
    } else {
        ts.clk_freq_hz = cfg.hybrid_clk_hz;
        ts.tick_ce_div = cfg.hybrid_tick_div;
    }
    return ts;
}

} // namespace

VerilatorSafetyBridge::VerilatorSafetyBridge(CoSimConfig cfg)
    : config_(std::move(cfg)),
      time_sync_(make_time_sync_config(config_)) {
    models::SafetySupervisorRef::validate_config(config_.safety_config);
    if (config_.spi_half_div_cycles < 2U) {
        throw std::invalid_argument("spi_half_div_cycles must be >= 2 for oversampled Mode-0 SPI");
    }
    if (config_.mode == CoSimMode::CycleAccurate) {
        backend_ = std::make_unique<TypedBackend<Vtop_cycle>>();
    } else {
        backend_ = std::make_unique<TypedBackend<Vtop_hybrid>>();
    }
    backend_->init_trace(config_.vcd_trace_path);
    reset(0);
}

VerilatorSafetyBridge::~VerilatorSafetyBridge() = default;
VerilatorSafetyBridge::VerilatorSafetyBridge(VerilatorSafetyBridge&&) noexcept = default;
VerilatorSafetyBridge& VerilatorSafetyBridge::operator=(VerilatorSafetyBridge&&) noexcept = default;

void VerilatorSafetyBridge::step_cycles(std::uint64_t cycles) {
    const double exact_ns = time_sync_.clk_period_ns_exact();
    const std::uint64_t half_ps = std::max<std::uint64_t>(1ULL, static_cast<std::uint64_t>(std::llround(exact_ns * 500.0)));
    for (std::uint64_t i = 0U; i < cycles; ++i) {
        backend_->tick(half_ps);
    }
    time_sync_.record_rtl_cycles(cycles);
}

void VerilatorSafetyBridge::write_reg(std::uint8_t addr, std::uint16_t data) {
    if (config_.bus_mode == CoSimBusMode::MmioDirect) {
        backend_->set_mmio(1U, 0U, addr, data);
        step_cycles(1U);
        backend_->set_mmio(0U, 0U, 0U, 0U);
        backend_->eval_comb();
        ++mmio_tx_count_;
        return;
    }

    // Bit-level 24-bit SPI Mode-0 transaction oversampled on clk_sys
    const std::uint32_t frame = reg::encode_spi_frame24(true, addr, data);
    const std::uint32_t hdiv = config_.spi_half_div_cycles;
    backend_->set_spi(1U, 0U, 0U);
    step_cycles(hdiv);
    backend_->set_spi(0U, 0U, 0U);
    step_cycles(hdiv + 2U);
    for (int bit = 23; bit >= 0; --bit) {
        const std::uint8_t mosi = static_cast<std::uint8_t>((frame >> bit) & 0x1U);
        backend_->set_spi(0U, 0U, mosi);
        step_cycles(hdiv);
        backend_->set_spi(0U, 1U, mosi);
        step_cycles(hdiv);
        backend_->set_spi(0U, 0U, mosi);
        step_cycles(hdiv);
    }
    backend_->set_spi(1U, 0U, 0U);
    step_cycles(hdiv + 2U);
    ++spi_tx_count_;
}

std::uint16_t VerilatorSafetyBridge::read_reg(std::uint8_t addr) {
    if (config_.bus_mode == CoSimBusMode::MmioDirect) {
        backend_->set_mmio(0U, 1U, addr, 0U);
        step_cycles(1U);
        const std::uint16_t val = backend_->mmio_rdata();
        backend_->set_mmio(0U, 0U, 0U, 0U);
        backend_->eval_comb();
        ++mmio_tx_count_;
        return val;
    }

    const std::uint32_t frame = reg::encode_spi_frame24(false, addr, 0U);
    const std::uint32_t hdiv = config_.spi_half_div_cycles;
    std::uint32_t rx_word = 0U;
    backend_->set_spi(1U, 0U, 0U);
    step_cycles(hdiv);
    backend_->set_spi(0U, 0U, 0U);
    step_cycles(hdiv + 2U);
    for (int bit = 23; bit >= 0; --bit) {
        const std::uint8_t mosi = static_cast<std::uint8_t>((frame >> bit) & 0x1U);
        backend_->set_spi(0U, 0U, mosi);
        step_cycles(hdiv);
        backend_->set_spi(0U, 1U, mosi);
        step_cycles(1U);
        const std::uint8_t miso = backend_->outputs().spi_miso_o;
        rx_word = (rx_word << 1U) | static_cast<std::uint32_t>(miso & 0x1U);
        step_cycles(std::max<std::uint32_t>(1U, hdiv - 1U));
        backend_->set_spi(0U, 0U, mosi);
        step_cycles(hdiv);
    }
    backend_->set_spi(1U, 0U, 0U);
    step_cycles(hdiv + 2U);
    ++spi_tx_count_;
    return static_cast<std::uint16_t>(rx_word & 0xFFFFU);
}

std::uint16_t VerilatorSafetyBridge::peek_reg(std::uint8_t addr) const {
    backend_->set_mmio(0U, 1U, addr, 0U);
    backend_->eval_comb();
    const std::uint16_t val = backend_->mmio_rdata();
    backend_->set_mmio(0U, 0U, 0U, 0U);
    backend_->eval_comb();
    return val;
}

void VerilatorSafetyBridge::configure_safety_registers() {
    const auto& sc = config_.safety_config;
    const std::uint16_t wdt_ticks = time_sync_.seconds_to_ticks(sc.watchdog_timeout_s);
    const std::uint16_t dl_ticks = time_sync_.seconds_to_ticks(sc.deadline_limit_s);

    const std::uint16_t ctrl = reg::encode_ctrl_reg(true, sc.watchdog_enabled, sc.deadline_monitor_enabled, false, true);
    write_reg(reg::kAddrCtrlReg, ctrl);
    write_reg(reg::kAddrWarnThresh, static_cast<std::uint16_t>(sc.warn_thresh_q8_8));
    write_reg(reg::kAddrCritThresh, static_cast<std::uint16_t>(sc.crit_thresh_q8_8));
    write_reg(reg::kAddrSafeDuty, sc.safe_duty_per_mille);
    write_reg(reg::kAddrWdtTimeout, wdt_ticks);
    write_reg(reg::kAddrDlLimit, dl_ticks);
    write_reg(reg::kAddrTempIn, 0x1900U);
    write_reg(reg::kAddrReqDuty, 0U);
    // Clear any spurious faults & align heartbeat kick at reset boundary
    write_reg(reg::kAddrCmdCtrl, reg::encode_cmd_ctrl(true, false, false, true, false));
    step_cycles(2U);

    last_ctrl_reg_ = ctrl;
    last_temp_q8_8_ = static_cast<std::int16_t>(0x1900);
    last_req_duty_pm_ = 0U;
}

void VerilatorSafetyBridge::reset(std::int64_t start_time_ns) {
    if (start_time_ns < 0) {
        throw std::invalid_argument("start_time_ns must be non-negative");
    }
    time_sync_.reset();
    backend_->set_mmio(0U, 0U, 0U, 0U);
    backend_->set_spi(1U, 0U, 0U);
    backend_->set_rst_n(0U);
    step_cycles(4U);
    backend_->set_rst_n(1U);
    step_cycles(3U); // Wait past 2-FF reset_sync

    configure_safety_registers();

    // Match abstract SafetyConfig::initialize_settle_s semantics on reset
    if (config_.safety_config.initialize_settle_s == 0.0) {
        step_cycles(kDefaultInitSettleCycles + 2U);
    }

    // Align to tick_ce boundary if using MMIO so virtual ticks align tightly with t=0
    if (config_.bus_mode == CoSimBusMode::MmioDirect) {
        const std::uint32_t max_wait = time_sync_.config().tick_ce_div + 2U;
        for (std::uint32_t i = 0U; i < max_wait && !backend_->tick_ce(); ++i) {
            step_cycles(1U);
        }
        write_reg(reg::kAddrCmdCtrl, reg::encode_cmd_ctrl(true, false, false, true, false));
        step_cycles(2U);
    }

    // Re-zero logical time sync after startup configuration so t=0 aligns with DEVS start time
    time_sync_.reset();
    time_sync_.commit_cycles(0U, start_time_ns);
    init_start_ns_ = start_time_ns;
    last_heartbeat_ns_ = start_time_ns;
    task_active_ = false;
    task_dl_expired_ = false;
    task_start_ns_ = start_time_ns;
    prev_wdt_expired_ = false;
    cached_status_ = models::SafetyStatus{};
    cached_status_.watchdog_timeout_count = 0U;
    cached_status_.override_activation_count = 0U;
    refresh_status_from_rtl();
}

void VerilatorSafetyBridge::refresh_status_from_rtl() {
    const BusSignals outs = backend_->outputs();
    const std::uint16_t status_raw = peek_reg(reg::kAddrStatus);
    const auto decoded = reg::decode_status_reg(status_raw);

    cached_status_.state = static_cast<models::SafetyState>(outs.safety_state_o);
    cached_status_.effective_duty_per_mille = outs.eff_duty_o;
    cached_status_.effective_duty_norm = static_cast<double>(outs.eff_duty_o) / 1000.0;
    cached_status_.override_active = (outs.override_active_o != 0U);
    cached_status_.temp_warn_live = decoded.temp_warn_live;
    cached_status_.temp_crit_live = decoded.temp_crit_live;
    cached_status_.sensor_invalid_live = decoded.sensor_invalid_live;
    cached_status_.wdt_expired_live = decoded.wdt_expired_live;
    cached_status_.latched_faults = static_cast<std::uint16_t>(outs.fault_flags_o);
    cached_status_.deadline_missed_live =
        (cached_status_.latched_faults & models::FaultFlagBit::kDeadlineMiss) != 0U;
    cached_status_.watchdog_timeout_count = peek_reg(reg::kAddrDiagWdtCnt);
    cached_status_.override_activation_count =
        static_cast<std::uint16_t>((peek_reg(reg::kAddrDiagOvfErr) >> 8U) & 0xFFU);
    prev_wdt_expired_ = cached_status_.wdt_expired_live;
}

const models::SafetyStatus& VerilatorSafetyBridge::evaluate(const models::SafetyInputs& inputs) {
    return evaluate_at_ns(core::seconds_to_ns(inputs.current_time_s), inputs);
}

const models::SafetyStatus& VerilatorSafetyBridge::evaluate_at_ns(std::int64_t target_ns,
                                                                  const models::SafetyInputs& inputs) {
    if (target_ns < time_sync_.stats().virtual_time_ns) {
        throw std::invalid_argument("target_ns must be monotonic non-decreasing");
    }

    // 1. Advance exact RTL cycles up to arrival timestamp of this event
    const std::uint64_t advance_cycles = time_sync_.plan_cycles_to_ns(target_ns);
    if (advance_cycles > 0ULL) {
        step_cycles(advance_cycles);
    }

    const std::uint64_t cyc_before_tx = time_sync_.stats().total_cycles;

    if (inputs.soft_reset) {
        write_reg(reg::kAddrCmdCtrl, reg::encode_cmd_ctrl(true, false, false, true, true));
        step_cycles(3U);
        init_start_ns_ = target_ns;
        last_heartbeat_ns_ = target_ns;
        task_active_ = false;
        task_dl_expired_ = false;
        task_start_ns_ = target_ns;
        last_prop_cycles_ = static_cast<std::int64_t>(time_sync_.stats().total_cycles - cyc_before_tx);
        time_sync_.commit_cycles(0U, target_ns);
        refresh_status_from_rtl();
        return cached_status_;
    }

    // 2. Drive only changed configuration / input registers to model authentic bus traffic
    const auto& sc = config_.safety_config;
    const std::uint16_t want_ctrl = reg::encode_ctrl_reg(
        true, sc.watchdog_enabled, sc.deadline_monitor_enabled, inputs.sw_fault_inject, true);
    if (want_ctrl != last_ctrl_reg_) {
        write_reg(reg::kAddrCtrlReg, want_ctrl);
        last_ctrl_reg_ = want_ctrl;
    }

    const std::int16_t want_temp = inputs.sensor_valid ? inputs.temp_q8_8 : reg::kInvalidTempQ8_8;
    if (want_temp != last_temp_q8_8_) {
        write_reg(reg::kAddrTempIn, static_cast<std::uint16_t>(want_temp));
        last_temp_q8_8_ = want_temp;
    }

    if (inputs.requested_duty_per_mille != last_req_duty_pm_) {
        write_reg(reg::kAddrReqDuty, inputs.requested_duty_per_mille);
        last_req_duty_pm_ = inputs.requested_duty_per_mille;
    }

    if (inputs.heartbeat_kick) {
        last_heartbeat_ns_ = target_ns;
    }
    if (inputs.task_start) {
        task_active_ = true;
        task_dl_expired_ = false;
        task_start_ns_ = target_ns;
    }
    if (inputs.task_done) {
        task_active_ = false;
        task_dl_expired_ = false;
    }

    const std::uint16_t pre_cmd = reg::encode_cmd_ctrl(
        inputs.heartbeat_kick, inputs.task_start, inputs.task_done, false, false);
    if (inputs.clear_faults && pre_cmd != 0U) {
        // Hardware sequencing invariant: kick/task strobes must propagate through always_ff
        // one cycle before fault_latch samples live_faults_i under clear_all.
        write_reg(reg::kAddrCmdCtrl, pre_cmd);
        step_cycles(1U);
        write_reg(reg::kAddrCmdCtrl, reg::encode_cmd_ctrl(false, false, false, true, false));
    } else {
        const std::uint16_t cmd = reg::encode_cmd_ctrl(
            inputs.heartbeat_kick, inputs.task_start, inputs.task_done, inputs.clear_faults, false);
        if (cmd != 0U) {
            write_reg(reg::kAddrCmdCtrl, cmd);
        }
    }

    // 3. Deterministic 3-cycle pipeline propagation (reg -> fault_latch -> safety_fsm -> pwm_o)
    step_cycles(3U);
    last_prop_cycles_ = static_cast<std::int64_t>(time_sync_.stats().total_cycles - cyc_before_tx);
    time_sync_.commit_cycles(0U, target_ns);

    refresh_status_from_rtl();
    if (cached_status_.deadline_missed_live) {
        task_dl_expired_ = true;
    }
    return cached_status_;
}

std::int64_t VerilatorSafetyBridge::next_timeout_ns() const noexcept {
    std::int64_t next_ns = -1;
    const auto update_min = [&](std::int64_t cand) {
        if (cand >= 0 && (next_ns < 0 || cand < next_ns)) {
            next_ns = cand;
        }
    };

    const auto& sc = config_.safety_config;
    if (cached_status_.state == models::SafetyState::Initialize && sc.initialize_settle_s > 0.0) {
        update_min(init_start_ns_ + core::seconds_to_ns(sc.initialize_settle_s));
    }
    const std::int64_t now_ns = time_sync_.stats().virtual_time_ns;
    if (sc.deadline_monitor_enabled && task_active_ && !task_dl_expired_) {
        const std::uint16_t dl_ticks = time_sync_.seconds_to_ticks(sc.deadline_limit_s);
        const std::int64_t dl_dur_ns =
            static_cast<std::int64_t>(dl_ticks) * time_sync_.tick_period_ns();
        const std::int64_t dl_target = task_start_ns_ + dl_dur_ns;
        update_min((dl_target > now_ns) ? dl_target : (now_ns + time_sync_.tick_period_ns()));
    }
    if (sc.watchdog_enabled && !prev_wdt_expired_) {
        const std::uint16_t wdt_ticks = time_sync_.seconds_to_ticks(sc.watchdog_timeout_s);
        const std::int64_t wdt_dur_ns =
            static_cast<std::int64_t>(wdt_ticks) * time_sync_.tick_period_ns();
        const std::int64_t wdt_target = last_heartbeat_ns_ + wdt_dur_ns;
        update_min((wdt_target > now_ns) ? wdt_target : (now_ns + time_sync_.tick_period_ns()));
    }
    return next_ns;
}

RtlTelemetrySnapshot VerilatorSafetyBridge::snapshot() const {
    const BusSignals outs = backend_->outputs();
    RtlTelemetrySnapshot s;
    s.rtl_cycles = time_sync_.stats().total_cycles;
    s.rtl_time_ns = time_sync_.stats().rtl_time_ns;
    s.virtual_time_ns = time_sync_.stats().virtual_time_ns;
    s.pwm_out = outs.pwm_o;
    s.safety_state = static_cast<models::SafetyState>(outs.safety_state_o);
    s.override_active = (outs.override_active_o != 0U);
    s.eff_duty_per_mille = outs.eff_duty_o;
    s.latched_faults = static_cast<std::uint16_t>(outs.fault_flags_o);
    s.watchdog_trip_count = peek_reg(reg::kAddrDiagWdtCnt);
    const std::uint16_t diag = peek_reg(reg::kAddrDiagOvfErr);
    s.override_count = static_cast<std::uint16_t>((diag >> 8U) & 0xFFU);
    s.bus_err_count = static_cast<std::uint16_t>(diag & 0xFFU);
    s.heartbeat_age_ticks = peek_reg(reg::kAddrHeartbeatAge);
    s.id_version = peek_reg(reg::kAddrIdVersion);
    return s;
}

} // namespace chronos::cosim
