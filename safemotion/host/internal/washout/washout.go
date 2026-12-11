package washout

import (
	"math"
	"sync"

	"safemotion/internal/protocol"
)

type Biquad struct {
	b0, b1, b2, a1, a2 float64
	z1, z2             float64
	active             bool
}

func (f *Biquad) SetLPF(fc, fs float64) {
	if fc <= 0.1 || fc >= fs*0.45 {
		f.active = false
		return
	}
	w0 := 2 * math.Pi * fc / fs
	c, s := math.Cos(w0), math.Sin(w0)
	alpha := s / math.Sqrt2
	a0 := 1 + alpha
	f.b0 = ((1 - c) * 0.5) / a0
	f.b1 = (1 - c) / a0
	f.b2 = ((1 - c) * 0.5) / a0
	f.a1 = (-2 * c) / a0
	f.a2 = (1 - alpha) / a0
	f.active = true
}

func (f *Biquad) SetHPF(fc, fs float64) {
	if fc <= 0.05 || fc >= fs*0.45 {
		f.active = false
		return
	}
	w0 := 2 * math.Pi * fc / fs
	c, s := math.Cos(w0), math.Sin(w0)
	alpha := s / math.Sqrt2
	a0 := 1 + alpha
	f.b0 = ((1 + c) * 0.5) / a0
	f.b1 = -(1 + c) / a0
	f.b2 = ((1 + c) * 0.5) / a0
	f.a1 = (-2 * c) / a0
	f.a2 = (1 - alpha) / a0
	f.active = true
}

func (f *Biquad) Step(x float64) float64 {
	if !f.active {
		return x
	}
	y := f.b0*x + f.z1
	f.z1 = f.b1*x - f.a1*y + f.z2
	f.z2 = f.b2*x - f.a2*y
	return y
}

func (f *Biquad) Reset() { f.z1, f.z2 = 0, 0 }

type Input struct {
	SurgeG  float64
	SwayG   float64
	HeaveG  float64
	Pitch   float64
	Roll    float64
	SuspAvg float64
	SuspLR  float64
	SuspFB  float64
	YawSlip float64
}

type Config struct {
	DOFMode        int     `json:"dof_mode"`
	MasterGain     float64 `json:"master_gain"`
	PitchMix       float64 `json:"pitch_mix"`
	RollMix        float64 `json:"roll_mix"`
	HeaveMix       float64 `json:"heave_mix"`
	SurgeMaxG      float64 `json:"surge_max_g"`
	SwayMaxG       float64 `json:"sway_max_g"`
	HeaveMax       float64 `json:"heave_max"`
	SoftKnee       float64 `json:"soft_knee"`
	SurgeHPHz      float64 `json:"surge_hp_hz"`
	SurgeLPHz      float64 `json:"surge_lp_hz"`
	SwayHPHz       float64 `json:"sway_hp_hz"`
	SwayLPHz       float64 `json:"sway_lp_hz"`
	OutputLPHz     float64 `json:"output_lp_hz"`
	CrankLinearize bool    `json:"crank_linearize"`
	CrankMaxDeg    float64 `json:"crank_max_deg"`
}

func DefaultConfig() Config {
	return Config{
		DOFMode:        2,
		MasterGain:     0.55,
		PitchMix:       0.75,
		RollMix:        0.75,
		HeaveMix:       0.35,
		SurgeMaxG:      1.8,
		SwayMaxG:       1.8,
		HeaveMax:       1.5,
		SoftKnee:       1.25,
		SurgeHPHz:      0.65,
		SurgeLPHz:      1.20,
		SwayHPHz:       0.65,
		SwayLPHz:       1.20,
		OutputLPHz:     26.0,
		CrankLinearize: true,
		CrankMaxDeg:    50.0,
	}
}

type Engine struct {
	mu       sync.Mutex
	fs       float64
	cfg      Config
	surgeHP  Biquad
	surgeLP  Biquad
	swayHP   Biquad
	swayLP   Biquad
	heaveHP  Biquad
	outLP    [protocol.NumMotors]Biquad
}

func NewEngine(fs float64, cfg Config) *Engine {
	e := &Engine{fs: fs}
	e.SetConfig(cfg)
	return e
}

func (e *Engine) Config() Config {
	e.mu.Lock()
	defer e.mu.Unlock()
	return e.cfg
}

func (e *Engine) SetConfig(cfg Config) {
	e.mu.Lock()
	defer e.mu.Unlock()
	e.cfg = cfg
	e.surgeHP.SetHPF(cfg.SurgeHPHz, e.fs)
	e.surgeLP.SetLPF(cfg.SurgeLPHz, e.fs)
	e.swayHP.SetHPF(cfg.SwayHPHz, e.fs)
	e.swayLP.SetLPF(cfg.SwayLPHz, e.fs)
	e.heaveHP.SetHPF(1.5, e.fs)
	for i := 0; i < protocol.NumMotors; i++ {
		e.outLP[i].SetLPF(cfg.OutputLPHz, e.fs)
	}
}

func (e *Engine) Reset() {
	e.mu.Lock()
	defer e.mu.Unlock()
	e.surgeHP.Reset()
	e.surgeLP.Reset()
	e.swayHP.Reset()
	e.swayLP.Reset()
	e.heaveHP.Reset()
	for i := 0; i < protocol.NumMotors; i++ {
		e.outLP[i].Reset()
	}
}

func softSat(x, knee float64) float64 {
	if knee <= 0.1 {
		knee = 1.0
	}
	return math.Tanh(x * knee)
}

// Step computes safe 12-bit motor targets strictly bounded by each motor's calibrated soft limits!
func (e *Engine) Step(in Input, motorCfgs [protocol.NumMotors]protocol.MotorConfig) [protocol.NumMotors]uint16 {
	e.mu.Lock()
	defer e.mu.Unlock()
	c := e.cfg

	surgeNorm := softSat(in.SurgeG/math.Max(0.2, c.SurgeMaxG), c.SoftKnee)
	swayNorm := softSat(in.SwayG/math.Max(0.2, c.SwayMaxG), c.SoftKnee)
	heaveNorm := softSat(in.HeaveG/math.Max(0.2, c.HeaveMax), c.SoftKnee)

	pitch := (0.55*e.surgeHP.Step(surgeNorm) + 0.45*e.surgeLP.Step(surgeNorm) + 0.15*in.Pitch + 0.15*in.SuspFB) * c.PitchMix
	roll := (0.55*e.swayHP.Step(swayNorm) + 0.45*e.swayLP.Step(swayNorm) + 0.15*in.Roll + 0.15*in.SuspLR) * c.RollMix
	heave := e.heaveHP.Step(heaveNorm) * c.HeaveMix

	var raw [protocol.NumMotors]float64
	raw[0] = (pitch + roll + heave) * c.MasterGain
	raw[1] = (pitch - roll + heave) * c.MasterGain
	if c.DOFMode == 3 {
		raw[2] = (-pitch + heave + 0.4*in.YawSlip) * c.MasterGain
	}

	var out [protocol.NumMotors]uint16
	maxRad := c.CrankMaxDeg * math.Pi / 180.0
	if maxRad < 0.2 {
		maxRad = 0.85
	}

	for m := 0; m < protocol.NumMotors; m++ {
		v := math.Tanh(e.outLP[m].Step(raw[m]))
		if c.CrankLinearize {
			s := v * math.Sin(maxRad)
			if s > 0.99 {
				s = 0.99
			}
			if s < -0.99 {
				s = -0.99
			}
			v = math.Asin(s) / maxRad
		}

		mc := motorCfgs[m]
		center := float64(mc.CenterPot)
		halfUp := float64(mc.SoftMaxPot) - center
		halfDn := center - float64(mc.SoftMinPot)
		if halfUp < 10 {
			halfUp = 10
		}
		if halfDn < 10 {
			halfDn = 10
		}

		var tgt float64
		if v >= 0 {
			tgt = center + v*halfUp
		} else {
			tgt = center + v*halfDn
		}
		if tgt < float64(mc.SoftMinPot) {
			tgt = float64(mc.SoftMinPot)
		}
		if tgt > float64(mc.SoftMaxPot) {
			tgt = float64(mc.SoftMaxPot)
		}
		out[m] = uint16(math.Round(tgt))
	}
	return out
}
