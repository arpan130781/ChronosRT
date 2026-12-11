"""Bit-accurate Python golden reference models for ChronosRT FPGA RTL modules.

Used by cocotb automated scoreboards for directed, boundary, and seeded random verification.
"""

from __future__ import annotations

from dataclasses import dataclass, field


def to_s16(value: int) -> int:
    value &= 0xFFFF
    return value - 0x10000 if (value & 0x8000) else value


def clamp_duty(value: int, max_duty: int = 1000) -> int:
    value &= 0xFFFF
    return max_duty if value > max_duty else value


def eval_threshold_comparator(
    temp_q8_8: int,
    warn_thresh: int = 0x2D00,
    crit_thresh: int = 0x3700,
    min_valid: int = 0xEC00,
    max_valid: int = 0x7800,
    sensor_valid: bool = True,
) -> tuple[bool, bool, bool]:
    """Return (sensor_invalid, temp_warn, temp_crit) matching threshold_comparator.sv."""
    t = to_s16(temp_q8_8)
    w = to_s16(warn_thresh)
    c = to_s16(crit_thresh)
    vmin = to_s16(min_valid)
    vmax = to_s16(max_valid)

    sensor_invalid = (not sensor_valid) or (t == -32768) or (t < vmin) or (t > vmax)
    temp_crit = (not sensor_invalid) and (t >= c)
    temp_warn = (not sensor_invalid) and (t >= w)
    return sensor_invalid, temp_warn, temp_crit


@dataclass
class WatchdogModel:
    heartbeat_age: int = 0
    wdt_expired: bool = False
    wdt_trip_pulse: bool = False
    trip_count: int = 0

    def step(
        self,
        rst_n_sync: bool,
        wdt_en: bool,
        tick_ce: bool,
        kick: bool,
        timeout_ticks: int,
    ) -> None:
        if not rst_n_sync:
            self.heartbeat_age = 0
            self.wdt_expired = False
            self.wdt_trip_pulse = False
            self.trip_count = 0
            return

        self.wdt_trip_pulse = False
        timeout = timeout_ticks & 0xFFFF
        if not wdt_en:
            self.heartbeat_age = 0
            self.wdt_expired = False
        elif kick:
            self.heartbeat_age = 0
            self.wdt_expired = False
        elif tick_ce:
            if timeout == 0:
                if not self.wdt_expired:
                    self.wdt_trip_pulse = True
                    if self.trip_count != 0xFFFF:
                        self.trip_count += 1
                self.wdt_expired = True
            elif (self.heartbeat_age + 1) >= timeout:
                self.heartbeat_age = timeout
                if not self.wdt_expired:
                    self.wdt_trip_pulse = True
                    if self.trip_count != 0xFFFF:
                        self.trip_count += 1
                self.wdt_expired = True
            else:
                self.heartbeat_age += 1


@dataclass
class DeadlineSlot:
    job_id: int
    rel_epoch: int
    expired: bool = False


@dataclass
class DeadlineMonitorModel:
    num_slots: int = 8
    tick_epoch: int = 0
    slots: list[DeadlineSlot] = field(default_factory=list)
    dl_miss: bool = False

    @property
    def active(self) -> bool:
        return len(self.slots) > 0

    def step(
        self,
        rst_n_sync: bool,
        dl_en: bool,
        tick_ce: bool,
        task_start: bool,
        task_done: bool,
        dl_limit: int,
        job_id: int = 0,
    ) -> None:
        if (not rst_n_sync) or (not dl_en):
            self.tick_epoch = 0
            self.slots.clear()
            self.dl_miss = False
            return

        self.dl_miss = False
        limit = dl_limit & 0xFFFF
        jid = job_id & 0xFF
        next_epoch = (self.tick_epoch + 1) & 0xFFFF if tick_ce else self.tick_epoch

        match_idx = next((idx for idx, s in enumerate(self.slots) if s.job_id == jid), None)
        idle_self_complete = task_start and task_done and (match_idx is None)

        if task_done and (not idle_self_complete) and (match_idx is not None):
            slot = self.slots.pop(match_idx)
            age = (self.tick_epoch - slot.rel_epoch) & 0xFFFF
            if slot.expired or age > limit:
                self.dl_miss = True

        if tick_ce:
            for slot in self.slots:
                age = (self.tick_epoch - slot.rel_epoch) & 0xFFFF
                if (not slot.expired) and age >= limit:
                    slot.expired = True
                    self.dl_miss = True

        if task_start and (not idle_self_complete):
            if any(s.job_id == jid for s in self.slots):
                self.dl_miss = True
            elif len(self.slots) < self.num_slots:
                self.slots.append(DeadlineSlot(job_id=jid, rel_epoch=next_epoch, expired=False))
            else:
                self.dl_miss = True

        self.tick_epoch = next_epoch


@dataclass
class FaultLatchModel:
    latched_faults: int = 0

    def step(
        self,
        rst_n_sync: bool,
        live_faults: int,
        clear_all: bool,
        w1c_mask: int,
        width: int = 7,
    ) -> None:
        mask = (1 << width) - 1
        if not rst_n_sync:
            self.latched_faults = 0
        elif clear_all:
            self.latched_faults = live_faults & mask
        else:
            self.latched_faults = ((self.latched_faults & (~w1c_mask & mask)) | (live_faults & mask)) & mask


@dataclass
class SafetyFsmModel:
    INIT_SETTLE_CYCLES: int = 2
    MAX_DUTY: int = 1000
    state: int = 0
    settle_cnt: int = 0
    prev_override: int = 1
    override_count: int = 0

    @property
    def override_active(self) -> int:
        return 1 if self.state in (0, 3) else 0

    def target_duty(self, req_duty: int, safe_duty: int) -> int:
        return clamp_duty(safe_duty if self.override_active else req_duty, self.MAX_DUTY)

    def step(
        self,
        rst_n_sync: bool,
        supervisor_en: bool,
        soft_reset: bool,
        crit_fault: bool,
        temp_warn: bool,
    ) -> None:
        cur_ovr = self.override_active
        if (not rst_n_sync) or soft_reset:
            self.state = 0
            self.settle_cnt = 0
            self.prev_override = 1
            self.override_count = 0
            return

        if crit_fault:
            self.state = 3
        elif self.state == 0:
            if supervisor_en and (self.settle_cnt >= self.INIT_SETTLE_CYCLES):
                self.state = 2 if temp_warn else 1
            elif supervisor_en:
                self.settle_cnt += 1
        elif temp_warn:
            self.state = 2
        else:
            self.state = 1

        if cur_ovr and (not self.prev_override):
            if self.override_count != 0xFF:
                self.override_count += 1
        self.prev_override = cur_ovr


@dataclass
class PwmModel:
    PERIOD_STEPS: int = 1000
    cnt: int = 0
    pwm_o: int = 0

    def eff_duty(self, duty_req: int, safe_override: bool, safe_duty: int) -> int:
        raw = safe_duty if safe_override else duty_req
        return clamp_duty(raw, self.PERIOD_STEPS)

    def step(
        self,
        rst_n_sync: bool,
        ce_pwm: bool,
        pwm_en: bool,
        duty_req: int,
        safe_override: bool,
        safe_duty: int,
    ) -> None:
        if not rst_n_sync:
            self.cnt = 0
            self.pwm_o = 0
            return

        eff = self.eff_duty(duty_req, safe_override, safe_duty)
        next_pwm = 1 if (pwm_en and (self.cnt < eff)) else 0
        if ce_pwm:
            max_cnt = (self.PERIOD_STEPS - 1) if self.PERIOD_STEPS > 0 else 0
            self.cnt = 0 if (self.cnt >= max_cnt) else (self.cnt + 1)
        self.pwm_o = next_pwm
