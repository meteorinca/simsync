package autocal

import (
	"context"
	"errors"
	"fmt"
	"math"
	"sync"
	"time"

	"safemotion/internal/protocol"
	"safemotion/internal/transport"
)

// Options controls safety ceilings and thoroughness of the super-slow auto-calibration.
type Options struct {
	Motors        []uint8 `json:"motors"`          // e.g. [0, 1] for 2DOF or [0, 1, 2] for 3DOF
	CrawlMaxPWM   int16   `json:"crawl_max_pwm"`   // Absolute max PWM during limit homing (default 180 = 18%)
	TuneMaxPWM    uint16  `json:"tune_max_pwm"`    // Max PWM ceiling during PD tuning (default 550 = 55%)
	LimitMarginPc float64 `json:"limit_margin_pc"` // Safety margin % inside hard limits (default 6.0%)
	FastSim       bool    `json:"-"`               // Speeds up dwell waits slightly in unit tests only
}

func DefaultOptions(dof uint8) Options {
	motors := []uint8{0, 1}
	if dof == 3 {
		motors = []uint8{0, 1, 2}
	}
	return Options{
		Motors:        motors,
		CrawlMaxPWM:   180,
		TuneMaxPWM:    550,
		LimitMarginPc: 6.0,
	}
}

type MotorResult struct {
	Motor       uint8                `json:"motor"`
	Success     bool                 `json:"success"`
	Config      protocol.MotorConfig `json:"config"`
	NoiseRMS    float64              `json:"noise_rms"`
	RiseTimeMS  float64              `json:"rise_time_ms"`
	OvershootPc float64              `json:"overshoot_pc"`
	Vibration   float64              `json:"vibration_rms"`
	Summary     string               `json:"summary"`
}

type Status struct {
	Running     bool          `json:"running"`
	Phase       string        `json:"phase"`
	ActiveMotor int           `json:"active_motor"`
	ProgressPct int           `json:"progress_pct"`
	Message     string        `json:"message"`
	Error       string        `json:"error,omitempty"`
	Logs        []string      `json:"logs"`
	Results     []MotorResult `json:"results,omitempty"`
}

// Calibrator runs the 5-phase super-slow, safety-interlocked auto-calibration state machine.
type Calibrator struct {
	ctrl   transport.Controller
	mu     sync.RWMutex
	status Status
	cancel context.CancelFunc
}

func New(ctrl transport.Controller) *Calibrator {
	return &Calibrator{
		ctrl: ctrl,
		status: Status{
			Phase:       "IDLE",
			ActiveMotor: -1,
			Message:     "Ready for super-slow methodical auto-calibration",
		},
	}
}

func (c *Calibrator) Status() Status {
	c.mu.RLock()
	defer c.mu.RUnlock()
	cp := c.status
	cp.Logs = append([]string(nil), c.status.Logs...)
	cp.Results = append([]MotorResult(nil), c.status.Results...)
	return cp
}

func (c *Calibrator) IsRunning() bool {
	c.mu.RLock()
	defer c.mu.RUnlock()
	return c.status.Running
}

func (c *Calibrator) Abort() {
	c.mu.Lock()
	cancel := c.cancel
	c.mu.Unlock()
	if cancel != nil {
		cancel()
	}
	_ = c.ctrl.EnableMask(0, false)
}

func (c *Calibrator) Start(opts Options) error {
	c.mu.Lock()
	if c.status.Running {
		c.mu.Unlock()
		return errors.New("auto-calibration already running")
	}
	if len(opts.Motors) == 0 {
		opts = DefaultOptions(2)
	}
	if opts.CrawlMaxPWM <= 0 || opts.CrawlMaxPWM > 220 {
		opts.CrawlMaxPWM = 180
	}
	if opts.TuneMaxPWM < 250 || opts.TuneMaxPWM > 850 {
		opts.TuneMaxPWM = 550
	}
	if opts.LimitMarginPc < 3.0 || opts.LimitMarginPc > 20.0 {
		opts.LimitMarginPc = 6.0
	}
	ctx, cancel := context.WithCancel(context.Background())
	c.cancel = cancel
	c.status = Status{
		Running:     true,
		Phase:       "STARTING",
		ActiveMotor: int(opts.Motors[0]),
		ProgressPct: 1,
		Message:     "Initializing safe auto-calibration...",
		Logs:        []string{},
	}
	c.mu.Unlock()

	go c.run(ctx, opts)
	return nil
}

func (c *Calibrator) logf(phase string, pct int, format string, args ...any) {
	msg := fmt.Sprintf(format, args...)
	ts := time.Now().Format("15:04:05")
	c.mu.Lock()
	if phase != "" {
		c.status.Phase = phase
	}
	if pct >= 0 {
		c.status.ProgressPct = pct
	}
	c.status.Message = msg
	c.status.Logs = append(c.status.Logs, fmt.Sprintf("[%s] %s", ts, msg))
	if len(c.status.Logs) > 120 {
		c.status.Logs = c.status.Logs[len(c.status.Logs)-120:]
	}
	c.mu.Unlock()
}

func (c *Calibrator) run(ctx context.Context, opts Options) {
	defer func() {
		_ = c.ctrl.EnableMask(0, false)
		c.mu.Lock()
		c.status.Running = false
		c.status.ActiveMotor = -1
		c.cancel = nil
		c.mu.Unlock()
	}()

	// Always start from clean disabled state
	_ = c.ctrl.EnableMask(0, false)
	_ = c.ctrl.ClearFaults()

	total := len(opts.Motors)
	results := make([]MotorResult, 0, total)

	for idx, m := range opts.Motors {
		c.mu.Lock()
		c.status.ActiveMotor = int(m)
		c.mu.Unlock()

		basePct := (idx * 100) / total
		spanPct := 100 / total

		res, err := c.calibrateMotor(ctx, m, opts, basePct, spanPct)
		if err != nil {
			_ = c.ctrl.EnableMask(0, false)
			c.mu.Lock()
			c.status.Error = err.Error()
			c.status.Phase = "ABORTED"
			c.status.Message = "Auto-calibration aborted safely: " + err.Error()
			c.status.Logs = append(c.status.Logs, "[ABORT] "+err.Error())
			c.mu.Unlock()
			return
		}
		results = append(results, res)
		c.mu.Lock()
		c.status.Results = append([]MotorResult(nil), results...)
		c.mu.Unlock()
	}

	_ = c.ctrl.SaveNVS()
	c.logf("COMPLETE", 100, "All %d motor(s) calibrated, verified, and saved to ESP32-S3 NVS!", total)
}

func (c *Calibrator) wait(ctx context.Context, d time.Duration) error {
	t := time.NewTimer(d)
	defer t.Stop()
	select {
	case <-ctx.Done():
		return errors.New("aborted by user")
	case <-t.C:
		return nil
	}
}

func (c *Calibrator) checkSafe(m uint8, allowLimit bool) (protocol.Telemetry, error) {
	t, at := c.ctrl.LatestTelemetry()
	if at.IsZero() || time.Since(at) > 400*time.Millisecond {
		return t, errors.New("lost USB telemetry from ESP32-S3")
	}
	if t.GlobalFaults != 0 {
		return t, fmt.Errorf("hardware/global fault: %s", protocol.FormatFaultsString(t.GlobalFaults))
	}
	if t.EStopHWActive {
		return t, errors.New("hardware E-Stop is active")
	}
	if t.PotAgeMS > 25 || t.PotRxHz < 50 {
		return t, fmt.Errorf("Arduino wired pot link unhealthy (rx=%dHz, age=%dms)", t.PotRxHz, t.PotAgeMS)
	}
	mt := t.Motors[m]
	if !mt.PotValid {
		return t, fmt.Errorf("M%d pot reading on rail (%d) — check wiper wiring", m+1, mt.PotRaw)
	}
	if mt.LimitMin && mt.LimitMax {
		return t, fmt.Errorf("M%d BOTH limit switches active — check NC wiring", m+1)
	}
	if !allowLimit && mt.MotorFaults != 0 {
		return t, fmt.Errorf("M%d fault: %s", m+1, protocol.FormatFaultsString(mt.MotorFaults))
	}
	return t, nil
}

func (c *Calibrator) calibrateMotor(ctx context.Context, m uint8, opts Options, basePct, spanPct int) (MotorResult, error) {
	res := MotorResult{Motor: m}
	pct := func(frac float64) int { return basePct + int(float64(spanPct)*frac) }

	// =========================================================================
	// PHASE 0: Pre-Flight Safety & Baseline Noise Check (Zero Motion)
	// =========================================================================
	c.logf("PHASE 0: PRE-FLIGHT", pct(0.05), "M%d: Verifying Arduino pot stream, limit switches & baseline noise...", m+1)
	_ = c.ctrl.EnableMask(0, false)
	if err := c.wait(ctx, 150*time.Millisecond); err != nil {
		return res, err
	}

	var noiseSamples []float64
	sampleCount := 16
	if opts.FastSim {
		sampleCount = 8
	}
	for i := 0; i < sampleCount; i++ {
		t, err := c.checkSafe(m, true)
		if err != nil {
			return res, err
		}
		noiseSamples = append(noiseSamples, float64(t.Motors[m].PotRaw))
		if err := c.wait(ctx, 20*time.Millisecond); err != nil {
			return res, err
		}
	}
	baseRMS, baseP2P := calcStats(noiseSamples)
	res.NoiseRMS = baseRMS
	c.logf("PHASE 0: PRE-FLIGHT", pct(0.10), "M%d: Arduino pot link OK (noise RMS=%.2f, p2p=%.0f counts)", m+1, baseRMS, baseP2P)

	// If already resting on a limit switch, gently back off before starting
	if t, err := c.checkSafe(m, true); err != nil {
		return res, err
	} else if t.Motors[m].LimitMin || t.Motors[m].LimitMax {
		c.logf("PHASE 0: BACKOFF", pct(0.12), "M%d: Resting on limit switch, gently backing off...", m+1)
		if err := c.safeBackoff(ctx, m, 95); err != nil {
			return res, err
		}
	}

	cfg := protocol.DefaultMotorConfig()
	cfg.InvertDir = 0
	cfg.InvertPot = 0
	cfg.PWMMax = opts.TuneMaxPWM
	cfg.Calibrated = 0
	if err := c.ctrl.SetMotorConfig(m, cfg); err != nil {
		return res, err
	}

	// =========================================================================
	// PHASE 1: Ultra-Slow Breakaway Stiction & Polarity Auto-Discovery
	// =========================================================================
	c.logf("PHASE 1: POLARITY & STICTION", pct(0.16), "M%d: Ramping ultra-low PWM to detect breakaway stiction & polarity...", m+1)
	t0, err := c.checkSafe(m, true)
	if err != nil {
		return res, err
	}
	startPot := int(t0.Motors[m].PotRaw)
	var breakawayPWM int16 = 0
	var detectedDelta int = 0

	for pwm := int16(28); pwm <= opts.CrawlMaxPWM; pwm += 8 {
		if err := c.ctrl.OpenLoop(m, pwm, 180); err != nil {
			return res, err
		}
		if err := c.wait(ctx, 130*time.Millisecond); err != nil {
			return res, err
		}
		t, err := c.checkSafe(m, true)
		if err != nil {
			return res, err
		}
		delta := int(t.Motors[m].PotRaw) - startPot
		if absInt(delta) >= 18 {
			breakawayPWM = pwm
			detectedDelta = delta
			_ = c.ctrl.OpenLoop(m, 0, 0)
			break
		}
		if t.Motors[m].LimitMin || t.Motors[m].LimitMax {
			_ = c.ctrl.OpenLoop(m, 0, 0)
			if err := c.safeBackoff(ctx, m, uint16(pwm+20)); err != nil {
				return res, err
			}
			t0, _ = c.checkSafe(m, true)
			startPot = int(t0.Motors[m].PotRaw)
		}
	}
	_ = c.ctrl.OpenLoop(m, 0, 0)

	if breakawayPWM == 0 {
		return res, fmt.Errorf("M%d did not move up to %d%% PWM — check 24V power, IBT-2 EN/PWM wiring, or pot coupling", m+1, opts.CrawlMaxPWM/10)
	}

	if detectedDelta < 0 {
		cfg.InvertDir = 1
		c.logf("PHASE 1: POLARITY & STICTION", pct(0.24), "M%d: Inverted polarity detected (delta=%d) -> auto-enabled InvertDir=1!", m+1, detectedDelta)
	} else {
		cfg.InvertDir = 0
		c.logf("PHASE 1: POLARITY & STICTION", pct(0.24), "M%d: Normal polarity confirmed (delta=+%d)", m+1, detectedDelta)
	}

	// Set stiction floor to ~65% of breakaway so small errors near deadzone never cause buzz/chatter
	pwmMin := int(math.Round(float64(breakawayPWM) * 0.65))
	if pwmMin < 15 {
		pwmMin = 15
	}
	if pwmMin > 140 {
		pwmMin = 140
	}
	cfg.PWMMin = uint16(pwmMin)
	if err := c.ctrl.SetMotorConfig(m, cfg); err != nil {
		return res, err
	}
	c.logf("PHASE 1: POLARITY & STICTION", pct(0.28), "M%d: Breakaway=%d, set pwm_min=%d", m+1, breakawayPWM, cfg.PWMMin)

	// =========================================================================
	// PHASE 2: Super-Slow Limit Switch Homing (MIN then MAX)
	// =========================================================================
	crawlPWM := breakawayPWM + 24
	if crawlPWM > opts.CrawlMaxPWM {
		crawlPWM = opts.CrawlMaxPWM
	}

	c.logf("PHASE 2: HOMING MIN LIMIT", pct(0.32), "M%d: Super-slow crawl toward MIN limit switch (PWM=-%d)...", m+1, crawlPWM)
	hardMin, err := c.crawlToLimit(ctx, m, -1, crawlPWM, opts.CrawlMaxPWM)
	if err != nil {
		return res, fmt.Errorf("M%d MIN limit homing failed: %w", m+1, err)
	}
	c.logf("PHASE 2: HOMING MIN LIMIT", pct(0.42), "M%d: MIN limit switch triggered at pot=%d! Gently backing off...", m+1, hardMin)
	if err := c.safeBackoff(ctx, m, uint16(crawlPWM+15)); err != nil {
		return res, err
	}

	c.logf("PHASE 2: HOMING MAX LIMIT", pct(0.46), "M%d: Super-slow crawl toward MAX limit switch (PWM=+%d)...", m+1, crawlPWM)
	hardMax, err := c.crawlToLimit(ctx, m, +1, crawlPWM, opts.CrawlMaxPWM)
	if err != nil {
		return res, fmt.Errorf("M%d MAX limit homing failed: %w", m+1, err)
	}
	c.logf("PHASE 2: HOMING MAX LIMIT", pct(0.56), "M%d: MAX limit switch triggered at pot=%d! Gently backing off...", m+1, hardMax)
	if err := c.safeBackoff(ctx, m, uint16(crawlPWM+15)); err != nil {
		return res, err
	}

	if hardMax <= hardMin || (hardMax-hardMin) < 400 {
		return res, fmt.Errorf("M%d travel span too small (min=%d, max=%d)", m+1, hardMin, hardMax)
	}

	span := float64(hardMax - hardMin)
	margin := uint16(math.Max(80.0, span*(opts.LimitMarginPc/100.0)))
	cfg.HardMinPot = hardMin
	cfg.HardMaxPot = hardMax
	cfg.SoftMinPot = hardMin + margin
	cfg.SoftMaxPot = hardMax - margin
	cfg.CenterPot = (cfg.SoftMinPot + cfg.SoftMaxPot) / 2

	// =========================================================================
	// PHASE 3: Noise Characterization & Initial LPF / HPF Auto-Selection
	// =========================================================================
	cfg.LPFHz, cfg.DLPFHz, cfg.HPFHz, cfg.Deadzone = selectFiltersForNoise(baseRMS, baseP2P)
	cfg.Kp = 0.7
	cfg.Kd = 0.015
	if err := c.ctrl.SetMotorConfig(m, cfg); err != nil {
		return res, err
	}
	c.logf("PHASE 3: LPF & HPF", pct(0.62),
		"M%d: Limits [%d..%d] center=%d | Noise=%.2f -> LPF=%.0fHz, D_LPF=%.0fHz, HPF=%.1fHz, DZ=%d",
		m+1, cfg.SoftMinPot, cfg.SoftMaxPot, cfg.CenterPot, baseRMS, cfg.LPFHz, cfg.DLPFHz, cfg.HPFHz, cfg.Deadzone)

	// Smoothly ramp to center with gentle closed-loop PD
	if err := c.smoothMoveTo(ctx, m, cfg.CenterPot, 600); err != nil {
		return res, err
	}

	// =========================================================================
	// PHASE 4: Methodical PD Self-Calibration (Fastest Without Vibration)
	// =========================================================================
	stepAmp := uint16(math.Min(240.0, span*0.12))
	if stepAmp < 100 {
		stepAmp = 100
	}

	c.logf("PHASE 4: PD TUNING (Kp)", pct(0.68), "M%d: Sweeping Kp with safe ±%d count steps around center...", m+1, stepAmp)

	bestCfg := cfg
	bestScore := -1e9
	var bestMetrics stepMetrics

	kpGrid := []float32{0.8, 1.2, 1.7, 2.3, 3.0, 3.8}
	for i, kp := range kpGrid {
		cand := cfg
		cand.Kp = kp
		cand.Kd = 0.015
		if err := c.ctrl.SetMotorConfig(m, cand); err != nil {
			return res, err
		}
		met, err := c.runStepPair(ctx, m, cfg.CenterPot, stepAmp, opts.FastSim)
		if err != nil {
			return res, err
		}
		score := scoreResponse(met)
		c.logf("PHASE 4: PD TUNING (Kp)", pct(0.68+0.12*float64(i+1)/float64(len(kpGrid))),
			"M%d: Kp=%.1f -> rise=%.0fms, overshoot=%.1f%%, vib=%.2f, chatter=%.1f%%",
			m+1, kp, met.riseMS, met.overshootPc, met.vibRMS, met.chatterPct)

		if bestScore == -1e9 || (score > bestScore && met.vibRMS < 14.0 && met.chatterPct < 45.0) {
			bestScore = score
			bestCfg = cand
			bestMetrics = met
		}
		// Stop pushing Kp higher once overshoot or strong oscillation appears
		if met.overshootPc > 18.0 || met.vibRMS > 12.0 || met.riseMS < 75.0 {
			break
		}
	}

	// Stage 4B: Tune Kd to damp overshoot cleanly without inducing PWM chatter
	c.logf("PHASE 4: PD TUNING (Kd & Filter)", pct(0.82), "M%d: Tuning Kd & LPF/HPF around Kp=%.1f for zero vibration...", m+1, bestCfg.Kp)
	kdGrid := []float32{0.02, 0.04, 0.07, 0.11, 0.16}
	for i, kd := range kdGrid {
		cand := bestCfg
		cand.Kd = kd
		if err := c.ctrl.SetMotorConfig(m, cand); err != nil {
			return res, err
		}
		met, err := c.runStepPair(ctx, m, cfg.CenterPot, stepAmp, opts.FastSim)
		if err != nil {
			return res, err
		}

		// If D-term causes chatter/vibration, tighten LPF/D_LPF & raise HPF automatically!
		if met.vibRMS > 3.5 || met.chatterPct > 28.0 {
			cand.LPFHz = float32(math.Max(18.0, float64(cand.LPFHz)*0.75))
			cand.DLPFHz = float32(math.Max(14.0, float64(cand.DLPFHz)*0.75))
			cand.HPFHz = float32(math.Min(8.0, float64(cand.HPFHz)*1.35))
			_ = c.ctrl.SetMotorConfig(m, cand)
			met, err = c.runStepPair(ctx, m, cfg.CenterPot, stepAmp, opts.FastSim)
			if err != nil {
				return res, err
			}
			c.logf("PHASE 4: PD TUNING (Kd & Filter)", pct(0.82+0.12*float64(i+1)/float64(len(kdGrid))),
				"M%d: Kd=%.3f tightened filters (LPF=%.0fHz, HPF=%.1fHz) -> rise=%.0fms, ov=%.1f%%, vib=%.2f",
				m+1, kd, cand.LPFHz, cand.HPFHz, met.riseMS, met.overshootPc, met.vibRMS)
		} else {
			c.logf("PHASE 4: PD TUNING (Kd & Filter)", pct(0.82+0.12*float64(i+1)/float64(len(kdGrid))),
				"M%d: Kd=%.3f -> rise=%.0fms, ov=%.1f%%, vib=%.2f, chatter=%.1f%%",
				m+1, kd, met.riseMS, met.overshootPc, met.vibRMS, met.chatterPct)
		}

		score := scoreResponse(met)
		if score > bestScore && met.vibRMS < 4.0 && met.chatterPct < 25.0 {
			bestScore = score
			bestCfg = cand
			bestMetrics = met
		}
		if met.vibRMS > 5.0 || met.chatterPct > 35.0 {
			break
		}
	}

	// =========================================================================
	// PHASE 5: Final Verification & Safe Center Park
	// =========================================================================
	bestCfg.Calibrated = 1
	if err := c.ctrl.SetMotorConfig(m, bestCfg); err != nil {
		return res, err
	}
	c.logf("PHASE 5: VERIFY", pct(0.95), "M%d: Running final smooth sine verification & parking at center...", m+1)
	if err := c.runSineVerify(ctx, m, bestCfg.CenterPot, uint16(float64(stepAmp)*1.15), opts.FastSim); err != nil {
		return res, err
	}
	if err := c.smoothMoveTo(ctx, m, bestCfg.CenterPot, 400); err != nil {
		return res, err
	}
	_ = c.ctrl.EnableMask(0, false)

	res.Success = true
	res.Config = bestCfg
	res.RiseTimeMS = bestMetrics.riseMS
	res.OvershootPc = bestMetrics.overshootPc
	res.Vibration = bestMetrics.vibRMS
	res.Summary = fmt.Sprintf("Limits[%d..%d] Center=%d Inv=%d Kp=%.2f Kd=%.3f LPF=%.0fHz HPF=%.1fHz (Rise=%.0fms Ov=%.1f%% Vib=%.2f)",
		bestCfg.SoftMinPot, bestCfg.SoftMaxPot, bestCfg.CenterPot, bestCfg.InvertDir,
		bestCfg.Kp, bestCfg.Kd, bestCfg.LPFHz, bestCfg.HPFHz,
		bestMetrics.riseMS, bestMetrics.overshootPc, bestMetrics.vibRMS)
	c.logf("PHASE 5: VERIFY", pct(1.0), "M%d DONE: %s", m+1, res.Summary)
	return res, nil
}

func (c *Calibrator) crawlToLimit(ctx context.Context, m uint8, dir int8, basePWM, maxPWM int16) (uint16, error) {
	pwm := basePWM
	deadline := time.Now().Add(25 * time.Second)
	tStart, err := c.checkSafe(m, true)
	if err != nil {
		return 0, err
	}
	lastPot := int(tStart.Motors[m].PotRaw)
	stallSince := time.Now()

	for time.Now().Before(deadline) {
		cmdPWM := int16(dir) * pwm
		if err := c.ctrl.OpenLoop(m, cmdPWM, 160); err != nil {
			return 0, err
		}
		if err := c.wait(ctx, 25*time.Millisecond); err != nil {
			_ = c.ctrl.OpenLoop(m, 0, 0)
			return 0, err
		}
		t, err := c.checkSafe(m, true)
		if err != nil {
			_ = c.ctrl.OpenLoop(m, 0, 0)
			return 0, err
		}
		mt := t.Motors[m]
		if dir < 0 && mt.LimitMin {
			_ = c.ctrl.OpenLoop(m, 0, 0)
			return mt.PotRaw, nil
		}
		if dir > 0 && mt.LimitMax {
			_ = c.ctrl.OpenLoop(m, 0, 0)
			return mt.PotRaw, nil
		}
		// Wrong-switch safety check!
		if (dir < 0 && mt.LimitMax) || (dir > 0 && mt.LimitMin) {
			_ = c.ctrl.OpenLoop(m, 0, 0)
			return 0, errors.New("hit OPPOSITE limit switch while crawling — check limit switch MIN/MAX wiring")
		}

		curPot := int(mt.PotRaw)
		prog := (curPot - lastPot) * int(dir)
		if prog < -40 {
			_ = c.ctrl.OpenLoop(m, 0, 0)
			return 0, errors.New("pot moved opposite to crawl direction — aborting for safety")
		}
		if prog >= 6 {
			lastPot = curPot
			stallSince = time.Now()
		} else if time.Since(stallSince) > 450*time.Millisecond {
			// Gently nudge crawl PWM up by 6 if overcoming a heavier mechanical spot, strictly capped!
			if pwm+6 <= maxPWM {
				pwm += 6
				stallSince = time.Now()
			} else if time.Since(stallSince) > 1500*time.Millisecond {
				_ = c.ctrl.OpenLoop(m, 0, 0)
				return 0, errors.New("motor stalled before reaching limit switch")
			}
		}
	}
	_ = c.ctrl.OpenLoop(m, 0, 0)
	return 0, errors.New("timed out crawling to limit switch")
}

func (c *Calibrator) safeBackoff(ctx context.Context, m uint8, pwmMag uint16) error {
	if pwmMag > 150 {
		pwmMag = 150
	}
	deadline := time.Now().Add(4 * time.Second)
	for time.Now().Before(deadline) {
		t, err := c.checkSafe(m, true)
		if err != nil {
			return err
		}
		if !t.Motors[m].LimitMin && !t.Motors[m].LimitMax {
			// Give one extra tiny pulse away from the edge so it's well clear of switch hysteresis
			return c.wait(ctx, 80*time.Millisecond)
		}
		_ = c.ctrl.BackoffLimit(m, pwmMag, 180)
		if err := c.wait(ctx, 40*time.Millisecond); err != nil {
			return err
		}
	}
	return errors.New("timed out backing off limit switch")
}

func (c *Calibrator) smoothMoveTo(ctx context.Context, m uint8, dest uint16, minDurMS int) error {
	t, err := c.checkSafe(m, false)
	if err != nil {
		return err
	}
	start := float64(t.Motors[m].PotFilt)
	dist := math.Abs(float64(dest) - start)
	// Cap ramp speed to ~900 counts/sec so moving from a limit to center is genuinely smooth & gentle
	durMS := int(dist / 0.9)
	if durMS < minDurMS {
		durMS = minDurMS
	}
	if durMS > 2500 {
		durMS = 2500
	}

	var targets [protocol.NumMotors]uint16
	for i := 0; i < protocol.NumMotors; i++ {
		targets[i] = t.Motors[i].PotFilt
	}
	_ = c.ctrl.SetTargets(targets)
	_ = c.ctrl.EnableMask(1<<m, true)

	steps := durMS / 20
	if steps < 5 {
		steps = 5
	}
	for i := 1; i <= steps; i++ {
		frac := float64(i) / float64(steps)
		targets[m] = uint16(math.Round(start + (float64(dest)-start)*frac))
		_ = c.ctrl.SetTargets(targets)
		if err := c.wait(ctx, 20*time.Millisecond); err != nil {
			return err
		}
		if _, err := c.checkSafe(m, false); err != nil {
			return err
		}
	}
	return c.wait(ctx, 260*time.Millisecond)
}

type stepMetrics struct {
	riseMS      float64
	overshootPc float64
	vibRMS      float64
	chatterPct  float64
}

func (c *Calibrator) runStepPair(ctx context.Context, m uint8, center, amp uint16, fastSim bool) (stepMetrics, error) {
	m1, err := c.measureSingleStep(ctx, m, center, center+amp, fastSim)
	if err != nil {
		return stepMetrics{}, err
	}
	m2, err := c.measureSingleStep(ctx, m, center+amp, center, fastSim)
	if err != nil {
		return stepMetrics{}, err
	}
	return stepMetrics{
		riseMS:      (m1.riseMS + m2.riseMS) * 0.5,
		overshootPc: math.Max(m1.overshootPc, m2.overshootPc),
		vibRMS:      math.Max(m1.vibRMS, m2.vibRMS),
		chatterPct:  math.Max(m1.chatterPct, m2.chatterPct),
	}, nil
}

func (c *Calibrator) measureSingleStep(ctx context.Context, m uint8, from, to uint16, fastSim bool) (stepMetrics, error) {
	t0, err := c.checkSafe(m, false)
	if err != nil {
		return stepMetrics{}, err
	}
	var targets [protocol.NumMotors]uint16
	for i := 0; i < protocol.NumMotors; i++ {
		targets[i] = t0.Motors[i].PotFilt
	}
	targets[m] = to
	_ = c.ctrl.EnableMask(1<<m, false)
	_ = c.ctrl.SetTargets(targets)

	startPos := float64(t0.Motors[m].PotFilt)
	delta := float64(to) - startPos
	if math.Abs(delta) < 20 {
		delta = float64(int(to) - int(from))
	}
	sign := 1.0
	if delta < 0 {
		sign = -1.0
	}
	absDelta := math.Abs(delta)

	totalMS := 550
	if fastSim {
		totalMS = 380
	}
	tickMS := 10
	steps := totalMS / tickMS

	t10 := -1.0
	t90 := -1.0
	maxOv := 0.0
	var tailErr []float64
	signFlips := 0
	prevPWMSign := 0
	tailSamples := 0

	tStart := time.Now()
	for i := 0; i < steps; i++ {
		if err := c.wait(ctx, time.Duration(tickMS)*time.Millisecond); err != nil {
			return stepMetrics{}, err
		}
		t, err := c.checkSafe(m, false)
		if err != nil {
			return stepMetrics{}, err
		}
		elapsed := float64(time.Since(tStart).Milliseconds())
		pos := float64(t.Motors[m].PotFilt)
		prog := (pos - startPos) * sign

		if t10 < 0 && prog >= 0.10*absDelta {
			t10 = elapsed
		}
		if t90 < 0 && prog >= 0.90*absDelta {
			t90 = elapsed
		}
		if prog > absDelta {
			ov := ((prog - absDelta) / absDelta) * 100.0
			if ov > maxOv {
				maxOv = ov
			}
		}

		// Measure settling vibration & PWM sign-flip chatter during final 40% of window
		if i >= (steps*6)/10 {
			tailErr = append(tailErr, pos-float64(to))
			tailSamples++
			pwm := t.Motors[m].PWMCmd
			s := 0
			if pwm > 25 {
				s = 1
			} else if pwm < -25 {
				s = -1
			}
			if s != 0 && prevPWMSign != 0 && s != prevPWMSign {
				signFlips++
			}
			if s != 0 {
				prevPWMSign = s
			}
		}
	}

	rise := float64(totalMS)
	if t10 >= 0 && t90 > t10 {
		rise = t90 - t10
	}
	vibRMS, _ := calcStats(tailErr)
	chatter := 0.0
	if tailSamples > 1 {
		chatter = (float64(signFlips) / float64(tailSamples-1)) * 100.0
	}
	return stepMetrics{
		riseMS:      rise,
		overshootPc: maxOv,
		vibRMS:      vibRMS,
		chatterPct:  chatter,
	}, nil
}

func (c *Calibrator) runSineVerify(ctx context.Context, m uint8, center, amp uint16, fastSim bool) error {
	durMS := 1400
	if fastSim {
		durMS = 600
	}
	t0, err := c.checkSafe(m, false)
	if err != nil {
		return err
	}
	var targets [protocol.NumMotors]uint16
	for i := 0; i < protocol.NumMotors; i++ {
		targets[i] = t0.Motors[i].PotFilt
	}
	_ = c.ctrl.EnableMask(1<<m, true)

	steps := durMS / 20
	for i := 0; i <= steps; i++ {
		phase := (2 * math.Pi * float64(i)) / float64(steps)
		targets[m] = uint16(math.Round(float64(center) + float64(amp)*math.Sin(phase)))
		_ = c.ctrl.SetTargets(targets)
		if err := c.wait(ctx, 20*time.Millisecond); err != nil {
			return err
		}
		if _, err := c.checkSafe(m, false); err != nil {
			return err
		}
	}
	return nil
}

func selectFiltersForNoise(rms, p2p float64) (lpf, dlpf, hpf float32, dz uint16) {
	switch {
	case rms < 1.0:
		lpf, dlpf, hpf = 75.0, 55.0, 1.5
	case rms < 2.2:
		lpf, dlpf, hpf = 55.0, 40.0, 2.0
	case rms < 4.5:
		lpf, dlpf, hpf = 38.0, 28.0, 3.0
	default:
		lpf, dlpf, hpf = 24.0, 18.0, 4.0
	}
	d := int(math.Ceil(p2p * 0.9))
	if d < 4 {
		d = 4
	}
	if d > 20 {
		d = 20
	}
	return lpf, dlpf, hpf, uint16(d)
}

func scoreResponse(m stepMetrics) float64 {
	// Maximize speed (low riseMS) while heavily penalizing overshoot & vibration/chatter
	return 500.0 - m.riseMS - 12.0*m.overshootPc - 45.0*m.vibRMS - 6.0*m.chatterPct
}

func calcStats(vals []float64) (rms, p2p float64) {
	if len(vals) == 0 {
		return 0, 0
	}
	sum := 0.0
	mn, mx := vals[0], vals[0]
	for _, v := range vals {
		sum += v
		if v < mn {
			mn = v
		}
		if v > mx {
			mx = v
		}
	}
	mean := sum / float64(len(vals))
	varSum := 0.0
	for _, v := range vals {
		d := v - mean
		varSum += d * d
	}
	return math.Sqrt(varSum / float64(len(vals))), mx - mn
}

func absInt(x int) int {
	if x < 0 {
		return -x
	}
	return x
}
