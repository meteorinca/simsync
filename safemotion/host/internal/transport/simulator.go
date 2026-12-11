package transport

import (
	"math"
	"math/rand"
	"sync"
	"time"

	"safemotion/internal/protocol"
)

// SimMotorPhysics models one physical DC worm-gear actuator with stiction, inertia,
// asymmetric limit switches, pot noise, and optional inverted wiring polarity.
type SimMotorPhysics struct {
	Pos           float64 // Current pot position (0..4092)
	Vel           float64 // counts/sec
	HardMin       float64 // Physical MIN limit switch position
	HardMax       float64 // Physical MAX limit switch position
	StictionPWM   float64 // Minimum PWM to overcome static friction (e.g. 55)
	AccelPerPWM   float64 // Counts/sec^2 per unit of net PWM above stiction
	ViscousDamp   float64 // Viscous damping (1/sec)
	NoiseStd      float64 // Simulated Arduino pot noise RMS (counts)
	PhysicalInv   bool    // If true, +hwPWM physically DECREASES pot (tests auto-polarity!)
	Target        uint16
	Mode          uint8
	AppliedPWM    int16
	OLPWM         int16
	OLDeadline    time.Time
	BackoffDir    int8
	Faults        uint16
	// Filter states matching ESP32-S3 firmware
	LPFState      float64
	PrevFilt      float64
	DSmooth       float64
	DHPFOut       float64
	DHPFPrevIn    float64
	DPrimed       bool
	// Wrong-way guard state
	WWRefPos      float64
	WWTicks       int
	WWDir         int8
}

// SimController simulates the full Arduino + ESP32-S3 + 24V IBT-2 rig in software
// so the user can test the entire UI & auto-calibration safely before applying 24V!
type SimController struct {
	mu           sync.Mutex
	startAt      time.Time
	stopCh       chan struct{}
	closed       bool
	dofMode      uint8
	globalFaults uint16
	seq          uint32
	cfgs         [protocol.NumMotors]protocol.MotorConfig
	phys         [protocol.NumMotors]SimMotorPhysics
	telem        protocol.Telemetry
	telemAt      time.Time
	rng          *rand.Rand
}

func NewSimController() *SimController {
	sc := &SimController{
		startAt: time.Now(),
		stopCh:  make(chan struct{}),
		dofMode: 2,
		rng:     rand.New(rand.NewSource(42)),
	}
	defaults := [protocol.NumMotors]SimMotorPhysics{
		{
			Pos: 2046, HardMin: 430, HardMax: 3650,
			StictionPWM: 55, AccelPerPWM: 95, ViscousDamp: 12.0,
			NoiseStd: 1.4, PhysicalInv: false,
		},
		{
			// M2 intentionally physically inverted to verify Phase 1 auto-polarity detection!
			Pos: 2120, HardMin: 490, HardMax: 3580,
			StictionPWM: 62, AccelPerPWM: 90, ViscousDamp: 11.5,
			NoiseStd: 1.8, PhysicalInv: true,
		},
		{
			Pos: 2046, HardMin: 500, HardMax: 3600,
			StictionPWM: 50, AccelPerPWM: 100, ViscousDamp: 12.0,
			NoiseStd: 1.2, PhysicalInv: false,
		},
	}
	for i := 0; i < protocol.NumMotors; i++ {
		sc.cfgs[i] = protocol.DefaultMotorConfig()
		sc.phys[i] = defaults[i]
		sc.phys[i].Target = uint16(defaults[i].Pos)
		sc.phys[i].LPFState = defaults[i].Pos
		sc.phys[i].PrevFilt = defaults[i].Pos
	}
	sc.stepLocked(0.002, time.Now())
	go sc.loop()
	return sc
}

func (s *SimController) PortName() string  { return "SIMULATOR (Virtual ESP32-S3 + Arduino)" }
func (s *SimController) IsConnected() bool { return !s.closed }
func (s *SimController) IsSimulated() bool { return true }

func (s *SimController) Close() error {
	s.mu.Lock()
	defer s.mu.Unlock()
	if !s.closed {
		s.closed = true
		close(s.stopCh)
	}
	return nil
}

func (s *SimController) EStop() error {
	s.mu.Lock()
	defer s.mu.Unlock()
	s.globalFaults |= protocol.FaultEStopSW
	for i := 0; i < protocol.NumMotors; i++ {
		s.phys[i].Mode = protocol.ModeDisabled
		s.phys[i].AppliedPWM = 0
	}
	return nil
}

func (s *SimController) ClearFaults() error {
	s.mu.Lock()
	defer s.mu.Unlock()
	s.globalFaults = 0
	for i := 0; i < protocol.NumMotors; i++ {
		s.phys[i].Faults = 0
		s.phys[i].Mode = protocol.ModeDisabled
		s.phys[i].AppliedPWM = 0
	}
	return nil
}

func (s *SimController) SetTargets(targets [protocol.NumMotors]uint16) error {
	s.mu.Lock()
	defer s.mu.Unlock()
	for i := 0; i < protocol.NumMotors; i++ {
		t := targets[i]
		if t > protocol.PotMax {
			t = protocol.PotMax
		}
		s.phys[i].Target = t
	}
	return nil
}

func (s *SimController) EnableMask(mask uint8, holdCurrent bool) error {
	s.mu.Lock()
	defer s.mu.Unlock()
	for i := 0; i < protocol.NumMotors; i++ {
		if (mask&(1<<i)) != 0 && uint8(i) < s.dofMode && s.globalFaults == 0 && s.phys[i].Faults == 0 {
			if holdCurrent {
				cur := uint16(math.Round(s.phys[i].Pos))
				if cur < s.cfgs[i].SoftMinPot {
					cur = s.cfgs[i].SoftMinPot
				}
				if cur > s.cfgs[i].SoftMaxPot {
					cur = s.cfgs[i].SoftMaxPot
				}
				s.phys[i].Target = cur
			}
			s.phys[i].DPrimed = false
			s.phys[i].WWTicks = 0
			s.phys[i].Mode = protocol.ModeClosedLoop
		} else {
			s.phys[i].Mode = protocol.ModeDisabled
			s.phys[i].AppliedPWM = 0
		}
	}
	return nil
}

func (s *SimController) OpenLoop(motor uint8, pwm int16, durMS uint16) error {
	s.mu.Lock()
	defer s.mu.Unlock()
	if motor >= protocol.NumMotors || s.globalFaults != 0 {
		return nil
	}
	if pwm > 250 {
		pwm = 250
	}
	if pwm < -250 {
		pwm = -250
	}
	if pwm == 0 || durMS == 0 {
		s.phys[motor].Mode = protocol.ModeDisabled
		s.phys[motor].OLPWM = 0
	} else {
		s.phys[motor].OLPWM = pwm
		s.phys[motor].OLDeadline = time.Now().Add(time.Duration(durMS) * time.Millisecond)
		s.phys[motor].Mode = protocol.ModeOpenLoop
	}
	return nil
}

func (s *SimController) BackoffLimit(motor uint8, pwmMag uint16, durMS uint16) error {
	s.mu.Lock()
	defer s.mu.Unlock()
	if motor >= protocol.NumMotors || s.globalFaults != 0 {
		return nil
	}
	if pwmMag > 160 {
		pwmMag = 160
	}
	p := &s.phys[motor]
	onMin := p.Pos <= p.HardMin
	onMax := p.Pos >= p.HardMax
	if !onMin && !onMax {
		return nil
	}
	p.Faults &^= (protocol.FaultLimitMin | protocol.FaultLimitMax)
	if onMin {
		p.BackoffDir = 1
	} else {
		p.BackoffDir = -1
	}
	p.OLPWM = int16(p.BackoffDir) * int16(pwmMag)
	p.OLDeadline = time.Now().Add(time.Duration(durMS) * time.Millisecond)
	p.Mode = protocol.ModeBackoff
	return nil
}

func (s *SimController) SetMotorConfig(motor uint8, cfg protocol.MotorConfig) error {
	s.mu.Lock()
	defer s.mu.Unlock()
	if motor < protocol.NumMotors {
		s.cfgs[motor] = cfg
	}
	return nil
}

func (s *SimController) GetMotorConfig(motor uint8) (protocol.MotorConfig, error) {
	return s.CachedConfig(motor), nil
}

func (s *SimController) SaveNVS() error { return nil }

func (s *SimController) SetDOF(dof uint8) error {
	s.mu.Lock()
	defer s.mu.Unlock()
	if dof == 2 || dof == 3 {
		s.dofMode = dof
	}
	return nil
}

func (s *SimController) Ping() error { return nil }

func (s *SimController) LatestTelemetry() (protocol.Telemetry, time.Time) {
	s.mu.Lock()
	defer s.mu.Unlock()
	return s.telem, s.telemAt
}

func (s *SimController) CachedConfig(motor uint8) protocol.MotorConfig {
	s.mu.Lock()
	defer s.mu.Unlock()
	if motor >= protocol.NumMotors {
		return protocol.DefaultMotorConfig()
	}
	return s.cfgs[motor]
}

func (s *SimController) loop() {
	ticker := time.NewTicker(2 * time.Millisecond) // 500 Hz physics tick
	defer ticker.Stop()
	last := time.Now()
	for {
		select {
		case <-s.stopCh:
			return
		case now := <-ticker.C:
			dt := now.Sub(last).Seconds()
			if dt <= 0 || dt > 0.02 {
				dt = 0.002
			}
			last = now
			s.mu.Lock()
			s.stepLocked(dt, now)
			s.mu.Unlock()
		}
	}
}

func (s *SimController) stepLocked(dt float64, now time.Time) {
	s.seq++
	t := protocol.Telemetry{
		UptimeMS:     uint32(now.Sub(s.startAt).Milliseconds()),
		GlobalFaults: s.globalFaults,
		PotRxHz:      1000,
		PotCRCErr:    0,
		PotAgeMS:     1,
		LoopUS:       38,
		DOFMode:      s.dofMode,
		Seq:          s.seq,
	}

	for m := 0; m < protocol.NumMotors; m++ {
		p := &s.phys[m]
		c := &s.cfgs[m]

		onMin := p.Pos <= p.HardMin
		onMax := p.Pos >= p.HardMax

		// Noisy pot reading from simulated Arduino
		noise := s.rng.NormFloat64() * p.NoiseStd
		raw := p.Pos + noise
		if raw < 0 {
			raw = 0
		}
		if raw > protocol.PotMax {
			raw = protocol.PotMax
		}

		// Feedback LPF
		if c.LPFHz > 1 {
			alpha := (dt * 2 * math.Pi * float64(c.LPFHz)) / (1 + dt*2*math.Pi*float64(c.LPFHz))
			p.LPFState += alpha * (raw - p.LPFState)
		} else {
			p.LPFState = raw
		}
		filt := p.LPFState

		var logicalPWM int16
		enableHW := false

		if p.Mode == protocol.ModeClosedLoop && s.globalFaults == 0 && p.Faults == 0 {
			if onMin {
				p.Faults |= protocol.FaultLimitMin
				p.Mode = protocol.ModeDisabled
			} else if onMax {
				p.Faults |= protocol.FaultLimitMax
				p.Mode = protocol.ModeDisabled
			} else {
				tgt := float64(p.Target)
				if tgt < float64(c.SoftMinPot) {
					tgt = float64(c.SoftMinPot)
				}
				if tgt > float64(c.SoftMaxPot) {
					tgt = float64(c.SoftMaxPot)
				}
				err := tgt - filt
				vel := 0.0
				if p.DPrimed {
					rawVel := (filt - p.PrevFilt) / dt
					dlpf := float64(c.DLPFHz)
					if dlpf < 1 {
						dlpf = 35
					}
					aL := (dt * 2 * math.Pi * dlpf) / (1 + dt*2*math.Pi*dlpf)
					p.DSmooth += aL * (rawVel - p.DSmooth)
					if c.HPFHz > 0.2 {
						rc := 1.0 / (2 * math.Pi * float64(c.HPFHz))
						aH := rc / (rc + dt)
						p.DHPFOut = aH * (p.DHPFOut + p.DSmooth - p.DHPFPrevIn)
						p.DHPFPrevIn = p.DSmooth
						vel = p.DHPFOut
					} else {
						vel = p.DSmooth
					}
				} else {
					p.DPrimed = true
				}
				p.PrevFilt = filt

				if math.Abs(err) > float64(c.Deadzone) {
					u := float64(c.Kp)*err - float64(c.Kd)*vel
					if u > 1 {
						u += float64(c.PWMMin)
					} else if u < -1 {
						u -= float64(c.PWMMin)
					}
					ceil := float64(c.PWMMax)
					if u > ceil {
						u = ceil
					}
					if u < -ceil {
						u = -ceil
					}
					logicalPWM = int16(math.Round(u))
				}
				enableHW = true

				// Wrong-way guard in simulator (matches ESP32-S3: only when pwm_dir == err_dir)
				errDir := int8(0)
				if err > 60 {
					errDir = 1
				} else if err < -60 {
					errDir = -1
				}
				pwmDir := int8(0)
				if logicalPWM > int16(c.PWMMin+35) {
					pwmDir = 1
				} else if logicalPWM < -int16(c.PWMMin+35) {
					pwmDir = -1
				}
				if errDir != 0 && pwmDir == errDir {
					if errDir != p.WWDir {
						p.WWDir = errDir
						p.WWRefPos = filt
						p.WWTicks = 0
					} else {
						p.WWTicks++
						delta := (filt - p.WWRefPos) * float64(errDir)
						velAlong := p.DSmooth * float64(errDir)
						if delta < -50 && velAlong < -60 && p.WWTicks >= 60 {
							p.Faults |= protocol.FaultWrongWay
							s.globalFaults |= protocol.FaultWrongWay
							p.Mode = protocol.ModeDisabled
							enableHW = false
							logicalPWM = 0
						} else if p.WWTicks >= 110 {
							p.WWRefPos = filt
							p.WWTicks = 0
						}
					}
				} else {
					p.WWTicks = 0
					p.WWDir = 0
				}
			}
		} else if p.Mode == protocol.ModeOpenLoop && s.globalFaults == 0 {
			if now.After(p.OLDeadline) {
				p.Mode = protocol.ModeDisabled
				p.OLPWM = 0
			} else {
				// Directional limit check on physical motion
				effSign := 1.0
				if (c.InvertDir != 0) != p.PhysicalInv {
					effSign = -1.0
				}
				physDir := float64(p.OLPWM) * effSign
				if (physDir < 0 && onMin) || (physDir > 0 && onMax) {
					p.Mode = protocol.ModeDisabled
					p.OLPWM = 0
				} else {
					logicalPWM = p.OLPWM
					enableHW = true
				}
			}
		} else if p.Mode == protocol.ModeBackoff && s.globalFaults == 0 {
			stillOn := (p.BackoffDir > 0 && onMin) || (p.BackoffDir < 0 && onMax)
			if now.After(p.OLDeadline) || !stillOn {
				p.Mode = protocol.ModeDisabled
				p.OLPWM = 0
			} else {
				logicalPWM = p.OLPWM
				enableHW = true
			}
		} else {
			p.DPrimed = false
			p.PrevFilt = filt
		}

		// Convert logicalPWM -> physical motor torque (accounting for InvertDir vs PhysicalInv)
		hwPWM := float64(logicalPWM)
		if c.InvertDir != 0 {
			hwPWM = -hwPWM
		}
		physPWM := hwPWM
		if p.PhysicalInv {
			physPWM = -physPWM
		}
		if !enableHW {
			physPWM = 0
			logicalPWM = 0
		}

		// Apply stiction + 2nd-order DC motor dynamics
		netPWM := 0.0
		if math.Abs(physPWM) > p.StictionPWM {
			if physPWM > 0 {
				netPWM = physPWM - p.StictionPWM
			} else {
				netPWM = physPWM + p.StictionPWM
			}
		}
		accel := netPWM*p.AccelPerPWM - p.ViscousDamp*p.Vel
		p.Vel += accel * dt
		if !enableHW && math.Abs(p.Vel) < 15 {
			p.Vel = 0
		}
		p.Pos += p.Vel * dt

		// Mechanical hard stops slightly beyond limit switches
		if p.Pos < p.HardMin-4 {
			p.Pos = p.HardMin - 4
			if p.Vel < 0 {
				p.Vel = 0
			}
		}
		if p.Pos > p.HardMax+4 {
			p.Pos = p.HardMax + 4
			if p.Vel > 0 {
				p.Vel = 0
			}
		}

		p.AppliedPWM = logicalPWM

		t.Motors[m] = protocol.MotorTelemetry{
			PotRaw:      uint16(math.Round(raw)),
			PotFilt:     uint16(math.Round(filt)),
			Target:      p.Target,
			PWMCmd:      logicalPWM,
			NoiseRMS:    p.NoiseStd,
			NoiseP2P:    uint16(math.Round(p.NoiseStd * 5.0)),
			MotorFaults: p.Faults,
			Mode:        p.Mode,
			LimitMin:    p.Pos <= p.HardMin,
			LimitMax:    p.Pos >= p.HardMax,
			PotValid:    true,
		}
	}

	s.telem = t
	s.telemAt = now
}
