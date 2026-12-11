package protocol

import (
	"encoding/binary"
	"errors"
	"math"
	"strings"
)

const (
	NumMotors = 3
	PotMax    = 4092
	PotMid    = 2046
	PWMScale  = 1000

	Sync0 byte = 0x53 // 'S'
	Sync1 byte = 0x4D // 'M'

	// Host -> ESP32-S3 Commands
	CmdEStop        byte = 0x01
	CmdClearFaults  byte = 0x02
	CmdSetTargets   byte = 0x03
	CmdEnableMask   byte = 0x04
	CmdOpenLoop     byte = 0x05
	CmdSetMotorCfg  byte = 0x06
	CmdGetMotorCfg  byte = 0x07
	CmdSaveNVS      byte = 0x08
	CmdSetStreamHz  byte = 0x09
	CmdSetDOF       byte = 0x0A
	CmdBackoffLimit byte = 0x0B
	CmdPing         byte = 0x0F

	// ESP32-S3 -> Host Packets
	PktTelemetry byte = 0x81
	PktMotorCfg  byte = 0x82
	PktAck       byte = 0x83

	// Fault Bitmask
	FaultNone        uint16 = 0
	FaultEStopHW     uint16 = 1 << 0
	FaultEStopSW     uint16 = 1 << 1
	FaultPotTimeout  uint16 = 1 << 2
	FaultPotRail     uint16 = 1 << 3
	FaultLimitMin    uint16 = 1 << 4
	FaultLimitMax    uint16 = 1 << 5
	FaultLimitBoth   uint16 = 1 << 6
	FaultWrongWay    uint16 = 1 << 7
	FaultStall       uint16 = 1 << 8
	FaultHostTimeout uint16 = 1 << 9

	// Operating Modes
	ModeDisabled   uint8 = 0
	ModeClosedLoop uint8 = 1
	ModeOpenLoop   uint8 = 2
	ModeBackoff    uint8 = 3

	MotorCfgSize   = 40
	MotorTelemSize = 20
	TelemetrySize  = 20 + NumMotors*MotorTelemSize // 80 bytes
)

// MotorConfig matches sm_motor_cfg_t in safe_config.h (40 bytes packed LE).
type MotorConfig struct {
	Kp          float32 `json:"kp"`
	Kd          float32 `json:"kd"`
	LPFHz       float32 `json:"lpf_hz"`
	HPFHz       float32 `json:"hpf_hz"`
	DLPFHz      float32 `json:"d_lpf_hz"`
	PWMMin      uint16  `json:"pwm_min"`
	PWMMax      uint16  `json:"pwm_max"`
	Deadzone    uint16  `json:"deadzone"`
	HardMinPot  uint16  `json:"hard_min_pot"`
	HardMaxPot  uint16  `json:"hard_max_pot"`
	SoftMinPot  uint16  `json:"soft_min_pot"`
	SoftMaxPot  uint16  `json:"soft_max_pot"`
	CenterPot   uint16  `json:"center_pot"`
	InvertDir   uint8   `json:"invert_dir"`
	InvertPot   uint8   `json:"invert_pot"`
	Calibrated  uint8   `json:"calibrated"`
	Reserved    uint8   `json:"-"`
}

func DefaultMotorConfig() MotorConfig {
	return MotorConfig{
		Kp:         0.8,
		Kd:         0.015,
		LPFHz:      45.0,
		HPFHz:      2.0,
		DLPFHz:     35.0,
		PWMMin:     45,
		PWMMax:     350,
		Deadzone:   6,
		HardMinPot: 200,
		HardMaxPot: 3892,
		SoftMinPot: 400,
		SoftMaxPot: 3692,
		CenterPot:  PotMid,
	}
}

// MotorTelemetry matches sm_motor_telem_t in safe_config.h (20 bytes packed LE).
type MotorTelemetry struct {
	PotRaw       uint16  `json:"pot_raw"`
	PotFilt      uint16  `json:"pot_filt"`
	Target       uint16  `json:"target"`
	PWMCmd       int16   `json:"pwm_cmd"`
	NoiseRMS     float64 `json:"noise_rms"`
	NoiseP2P     uint16  `json:"noise_p2p"`
	MotorFaults  uint16  `json:"motor_faults"`
	Mode         uint8   `json:"mode"`
	LimitMin     bool    `json:"limit_min"`
	LimitMax     bool    `json:"limit_max"`
	PotValid     bool    `json:"pot_valid"`
}

// Telemetry matches sm_telemetry_t in safe_config.h (80 bytes packed LE).
type Telemetry struct {
	UptimeMS      uint32                    `json:"uptime_ms"`
	GlobalFaults  uint16                    `json:"global_faults"`
	PotRxHz       uint16                    `json:"pot_rx_hz"`
	PotCRCErr     uint16                    `json:"pot_crc_err"`
	PotAgeMS      uint16                    `json:"pot_age_ms"`
	LoopUS        uint16                    `json:"loop_us"`
	DOFMode       uint8                     `json:"dof_mode"`
	EStopHWActive bool                      `json:"estop_hw_active"`
	Seq           uint32                    `json:"seq"`
	Motors        [NumMotors]MotorTelemetry `json:"motors"`
}

// CRC16 computes CRC-16/CCITT-FALSE (poly 0x1021, init 0xFFFF).
func CRC16(data []byte) uint16 {
	var crc uint16 = 0xFFFF
	for _, b := range data {
		crc ^= uint16(b) << 8
		for i := 0; i < 8; i++ {
			if (crc & 0x8000) != 0 {
				crc = (crc << 1) ^ 0x1021
			} else {
				crc <<= 1
			}
		}
	}
	return crc
}

// EncodeFrame wraps cmd + payload into [0x53][0x4D][cmd][len][payload...][crc_lo][crc_hi].
func EncodeFrame(cmd byte, payload []byte) []byte {
	n := len(payload)
	buf := make([]byte, 6+n)
	buf[0] = Sync0
	buf[1] = Sync1
	buf[2] = cmd
	buf[3] = byte(n)
	copy(buf[4:4+n], payload)
	crc := CRC16(buf[2 : 4+n])
	binary.LittleEndian.PutUint16(buf[4+n:], crc)
	return buf
}

func EncodeMotorConfig(c MotorConfig) []byte {
	b := make([]byte, MotorCfgSize)
	binary.LittleEndian.PutUint32(b[0:4], math.Float32bits(c.Kp))
	binary.LittleEndian.PutUint32(b[4:8], math.Float32bits(c.Kd))
	binary.LittleEndian.PutUint32(b[8:12], math.Float32bits(c.LPFHz))
	binary.LittleEndian.PutUint32(b[12:16], math.Float32bits(c.HPFHz))
	binary.LittleEndian.PutUint32(b[16:20], math.Float32bits(c.DLPFHz))
	binary.LittleEndian.PutUint16(b[20:22], c.PWMMin)
	binary.LittleEndian.PutUint16(b[22:24], c.PWMMax)
	binary.LittleEndian.PutUint16(b[24:26], c.Deadzone)
	binary.LittleEndian.PutUint16(b[26:28], c.HardMinPot)
	binary.LittleEndian.PutUint16(b[28:30], c.HardMaxPot)
	binary.LittleEndian.PutUint16(b[30:32], c.SoftMinPot)
	binary.LittleEndian.PutUint16(b[32:34], c.SoftMaxPot)
	binary.LittleEndian.PutUint16(b[34:36], c.CenterPot)
	b[36] = c.InvertDir
	b[37] = c.InvertPot
	b[38] = c.Calibrated
	b[39] = c.Reserved
	return b
}

func DecodeMotorConfig(b []byte) (MotorConfig, error) {
	if len(b) < MotorCfgSize {
		return MotorConfig{}, errors.New("short motor config payload")
	}
	return MotorConfig{
		Kp:         math.Float32frombits(binary.LittleEndian.Uint32(b[0:4])),
		Kd:         math.Float32frombits(binary.LittleEndian.Uint32(b[4:8])),
		LPFHz:      math.Float32frombits(binary.LittleEndian.Uint32(b[8:12])),
		HPFHz:      math.Float32frombits(binary.LittleEndian.Uint32(b[12:16])),
		DLPFHz:     math.Float32frombits(binary.LittleEndian.Uint32(b[16:20])),
		PWMMin:     binary.LittleEndian.Uint16(b[20:22]),
		PWMMax:     binary.LittleEndian.Uint16(b[22:24]),
		Deadzone:   binary.LittleEndian.Uint16(b[24:26]),
		HardMinPot: binary.LittleEndian.Uint16(b[26:28]),
		HardMaxPot: binary.LittleEndian.Uint16(b[28:30]),
		SoftMinPot: binary.LittleEndian.Uint16(b[30:32]),
		SoftMaxPot: binary.LittleEndian.Uint16(b[32:34]),
		CenterPot:  binary.LittleEndian.Uint16(b[34:36]),
		InvertDir:  b[36],
		InvertPot:  b[37],
		Calibrated: b[38],
		Reserved:   b[39],
	}, nil
}

func DecodeTelemetry(b []byte) (Telemetry, error) {
	if len(b) < TelemetrySize {
		return Telemetry{}, errors.New("short telemetry payload")
	}
	var t Telemetry
	t.UptimeMS = binary.LittleEndian.Uint32(b[0:4])
	t.GlobalFaults = binary.LittleEndian.Uint16(b[4:6])
	t.PotRxHz = binary.LittleEndian.Uint16(b[6:8])
	t.PotCRCErr = binary.LittleEndian.Uint16(b[8:10])
	t.PotAgeMS = binary.LittleEndian.Uint16(b[10:12])
	t.LoopUS = binary.LittleEndian.Uint16(b[12:14])
	t.DOFMode = b[14]
	t.EStopHWActive = b[15] != 0
	t.Seq = binary.LittleEndian.Uint32(b[16:20])

	for m := 0; m < NumMotors; m++ {
		o := 20 + m*MotorTelemSize
		bits := b[o+15]
		t.Motors[m] = MotorTelemetry{
			PotRaw:      binary.LittleEndian.Uint16(b[o : o+2]),
			PotFilt:     binary.LittleEndian.Uint16(b[o+2 : o+4]),
			Target:      binary.LittleEndian.Uint16(b[o+4 : o+6]),
			PWMCmd:      int16(binary.LittleEndian.Uint16(b[o+6 : o+8])),
			NoiseRMS:    float64(binary.LittleEndian.Uint16(b[o+8:o+10])) / 100.0,
			NoiseP2P:    binary.LittleEndian.Uint16(b[o+10 : o+12]),
			MotorFaults: binary.LittleEndian.Uint16(b[o+12 : o+14]),
			Mode:        b[o+14],
			LimitMin:    (bits & 1) != 0,
			LimitMax:    (bits & 2) != 0,
			PotValid:    (bits & 4) != 0,
		}
	}
	return t, nil
}

// FormatFaults returns human-readable fault names for a bitmask.
func FormatFaults(mask uint16) []string {
	if mask == 0 {
		return nil
	}
	var out []string
	if mask&FaultEStopHW != 0 {
		out = append(out, "HW_ESTOP")
	}
	if mask&FaultEStopSW != 0 {
		out = append(out, "SW_ESTOP")
	}
	if mask&FaultPotTimeout != 0 {
		out = append(out, "ARDUINO_POT_LINK_TIMEOUT")
	}
	if mask&FaultPotRail != 0 {
		out = append(out, "POT_WIRE_RAIL_FAULT")
	}
	if mask&FaultLimitMin != 0 {
		out = append(out, "LIMIT_MIN_HIT")
	}
	if mask&FaultLimitMax != 0 {
		out = append(out, "LIMIT_MAX_HIT")
	}
	if mask&FaultLimitBoth != 0 {
		out = append(out, "BOTH_LIMIT_SWITCHES_FAULT")
	}
	if mask&FaultWrongWay != 0 {
		out = append(out, "WRONG_WAY_RUNAWAY_STOP")
	}
	if mask&FaultStall != 0 {
		out = append(out, "MOTOR_STALL_STOP")
	}
	if mask&FaultHostTimeout != 0 {
		out = append(out, "HOST_WATCHDOG_TIMEOUT")
	}
	return out
}

func FormatFaultsString(mask uint16) string {
	list := FormatFaults(mask)
	if len(list) == 0 {
		return "OK"
	}
	return strings.Join(list, ", ")
}
