package transport

import (
	"encoding/binary"
	"errors"
	"fmt"
	"io"
	"sort"
	"strings"
	"sync"
	"time"

	"go.bug.st/serial"
	"go.bug.st/serial/enumerator"

	"safemotion/internal/protocol"
)

// Controller abstracts the ESP32-S3 USB-C hardware link (or --sim physics simulator).
type Controller interface {
	PortName() string
	IsConnected() bool
	IsSimulated() bool
	Close() error

	EStop() error
	ClearFaults() error
	SetTargets(targets [protocol.NumMotors]uint16) error
	EnableMask(mask uint8, holdCurrent bool) error
	OpenLoop(motor uint8, pwm int16, durMS uint16) error
	BackoffLimit(motor uint8, pwmMag uint16, durMS uint16) error
	SetMotorConfig(motor uint8, cfg protocol.MotorConfig) error
	GetMotorConfig(motor uint8) (protocol.MotorConfig, error)
	SaveNVS() error
	SetDOF(dof uint8) error
	Ping() error

	LatestTelemetry() (protocol.Telemetry, time.Time)
	CachedConfig(motor uint8) protocol.MotorConfig
}

// SerialController talks binary CRC-16 frames to the ESP32-S3 over Native USB-C.
type SerialController struct {
	mu        sync.Mutex
	portName  string
	port      serial.Port
	connected bool
	stopCh    chan struct{}

	telemMu   sync.RWMutex
	telem     protocol.Telemetry
	telemAt   time.Time
	cfgs      [protocol.NumMotors]protocol.MotorConfig
	cfgRespCh chan cfgResp
}

type cfgResp struct {
	motor uint8
	cfg   protocol.MotorConfig
}

// AutoDetectPort finds an ESP32-S3 native USB-C port (VID 303A) or returns the first available COM port.
func AutoDetectPort(explicit string) (string, error) {
	if explicit != "" {
		return explicit, nil
	}
	ports, err := enumerator.GetDetailedPortsList()
	if err != nil {
		return "", err
	}
	if len(ports) == 0 {
		return "", errors.New("no serial ports found")
	}
	sort.Slice(ports, func(i, j int) bool { return ports[i].Name < ports[j].Name })
	// Prefer Espressif native USB VID 303A (ESP32-S3)
	for _, p := range ports {
		if strings.EqualFold(p.VID, "303A") {
			return p.Name, nil
		}
	}
	return ports[0].Name, nil
}

func OpenSerial(portName string) (*SerialController, error) {
	p, err := serial.Open(portName, &serial.Mode{
		BaudRate: 921600,
		DataBits: 8,
		Parity:   serial.NoParity,
		StopBits: serial.OneStopBit,
	})
	if err != nil {
		return nil, fmt.Errorf("open %s: %w", portName, err)
	}
	_ = p.SetReadTimeout(20 * time.Millisecond)

	sc := &SerialController{
		portName:  portName,
		port:      p,
		connected: true,
		stopCh:    make(chan struct{}),
		cfgRespCh: make(chan cfgResp, 8),
	}
	for i := 0; i < protocol.NumMotors; i++ {
		sc.cfgs[i] = protocol.DefaultMotorConfig()
	}

	go sc.readLoop()
	go sc.pingLoop()

	// Pull initial configs from ESP32-S3 NVS
	for m := uint8(0); m < protocol.NumMotors; m++ {
		if cfg, err := sc.GetMotorConfig(m); err == nil {
			sc.telemMu.Lock()
			sc.cfgs[m] = cfg
			sc.telemMu.Unlock()
		}
	}
	return sc, nil
}

func (s *SerialController) PortName() string  { return s.portName }
func (s *SerialController) IsSimulated() bool { return false }

func (s *SerialController) IsConnected() bool {
	s.mu.Lock()
	defer s.mu.Unlock()
	return s.connected
}

func (s *SerialController) Close() error {
	s.mu.Lock()
	defer s.mu.Unlock()
	if !s.connected {
		return nil
	}
	s.connected = false
	close(s.stopCh)
	return s.port.Close()
}

func (s *SerialController) send(cmd byte, payload []byte) error {
	s.mu.Lock()
	defer s.mu.Unlock()
	if !s.connected {
		return errors.New("controller disconnected")
	}
	frame := protocol.EncodeFrame(cmd, payload)
	_, err := s.port.Write(frame)
	return err
}

func (s *SerialController) EStop() error       { return s.send(protocol.CmdEStop, nil) }
func (s *SerialController) ClearFaults() error { return s.send(protocol.CmdClearFaults, nil) }
func (s *SerialController) SaveNVS() error     { return s.send(protocol.CmdSaveNVS, nil) }
func (s *SerialController) Ping() error        { return s.send(protocol.CmdPing, nil) }
func (s *SerialController) SetDOF(dof uint8) error {
	return s.send(protocol.CmdSetDOF, []byte{dof})
}

func (s *SerialController) SetTargets(targets [protocol.NumMotors]uint16) error {
	var p [6]byte
	binary.LittleEndian.PutUint16(p[0:2], targets[0])
	binary.LittleEndian.PutUint16(p[2:4], targets[1])
	binary.LittleEndian.PutUint16(p[4:6], targets[2])
	return s.send(protocol.CmdSetTargets, p[:])
}

func (s *SerialController) EnableMask(mask uint8, holdCurrent bool) error {
	h := byte(0)
	if holdCurrent {
		h = 1
	}
	return s.send(protocol.CmdEnableMask, []byte{mask, h})
}

func (s *SerialController) OpenLoop(motor uint8, pwm int16, durMS uint16) error {
	var p [5]byte
	p[0] = motor
	binary.LittleEndian.PutUint16(p[1:3], uint16(pwm))
	binary.LittleEndian.PutUint16(p[3:5], durMS)
	return s.send(protocol.CmdOpenLoop, p[:])
}

func (s *SerialController) BackoffLimit(motor uint8, pwmMag uint16, durMS uint16) error {
	var p [5]byte
	p[0] = motor
	binary.LittleEndian.PutUint16(p[1:3], pwmMag)
	binary.LittleEndian.PutUint16(p[3:5], durMS)
	return s.send(protocol.CmdBackoffLimit, p[:])
}

func (s *SerialController) SetMotorConfig(motor uint8, cfg protocol.MotorConfig) error {
	if motor >= protocol.NumMotors {
		return errors.New("invalid motor index")
	}
	raw := protocol.EncodeMotorConfig(cfg)
	p := make([]byte, 1+len(raw))
	p[0] = motor
	copy(p[1:], raw)
	if err := s.send(protocol.CmdSetMotorCfg, p); err != nil {
		return err
	}
	s.telemMu.Lock()
	s.cfgs[motor] = cfg
	s.telemMu.Unlock()
	return nil
}

func (s *SerialController) GetMotorConfig(motor uint8) (protocol.MotorConfig, error) {
	if err := s.send(protocol.CmdGetMotorCfg, []byte{motor}); err != nil {
		return protocol.MotorConfig{}, err
	}
	deadline := time.After(400 * time.Millisecond)
	for {
		select {
		case r := <-s.cfgRespCh:
			if r.motor == motor {
				return r.cfg, nil
			}
		case <-deadline:
			return s.CachedConfig(motor), errors.New("timeout waiting for motor config")
		}
	}
}

func (s *SerialController) LatestTelemetry() (protocol.Telemetry, time.Time) {
	s.telemMu.RLock()
	defer s.telemMu.RUnlock()
	return s.telem, s.telemAt
}

func (s *SerialController) CachedConfig(motor uint8) protocol.MotorConfig {
	s.telemMu.RLock()
	defer s.telemMu.RUnlock()
	if motor >= protocol.NumMotors {
		return protocol.DefaultMotorConfig()
	}
	return s.cfgs[motor]
}

func (s *SerialController) pingLoop() {
	t := time.NewTicker(250 * time.Millisecond)
	defer t.Stop()
	for {
		select {
		case <-s.stopCh:
			return
		case <-t.C:
			_ = s.Ping()
		}
	}
}

func (s *SerialController) readLoop() {
	chunk := make([]byte, 256)
	var frame [256]byte
	fpos := 0
	expected := 0

	for {
		select {
		case <-s.stopCh:
			return
		default:
		}

		n, err := s.port.Read(chunk)
		if err != nil && !errors.Is(err, io.EOF) {
			time.Sleep(10 * time.Millisecond)
			continue
		}
		for i := 0; i < n; i++ {
			b := chunk[i]
			if fpos == 0 {
				if b == protocol.Sync0 {
					frame[fpos] = b
					fpos++
				}
				continue
			}
			if fpos == 1 {
				if b == protocol.Sync1 {
					frame[fpos] = b
					fpos++
				} else if b == protocol.Sync0 {
					fpos = 1
				} else {
					fpos = 0
				}
				continue
			}
			frame[fpos] = b
			fpos++
			if fpos == 4 {
				plen := int(frame[3])
				if plen > 160 {
					fpos = 0
					continue
				}
				expected = 6 + plen
			}
			if fpos >= 4 && fpos == expected {
				plen := int(frame[3])
				calc := protocol.CRC16(frame[2 : 4+plen])
				got := binary.LittleEndian.Uint16(frame[4+plen : 6+plen])
				if calc == got {
					s.handlePacket(frame[2], frame[4:4+plen])
				}
				fpos = 0
				expected = 0
			}
		}
	}
}

func (s *SerialController) handlePacket(cmd byte, payload []byte) {
	switch cmd {
	case protocol.PktTelemetry:
		if t, err := protocol.DecodeTelemetry(payload); err == nil {
			s.telemMu.Lock()
			s.telem = t
			s.telemAt = time.Now()
			s.telemMu.Unlock()
		}
	case protocol.PktMotorCfg:
		if len(payload) >= 1+protocol.MotorCfgSize {
			m := payload[0]
			if cfg, err := protocol.DecodeMotorConfig(payload[1:]); err == nil && m < protocol.NumMotors {
				s.telemMu.Lock()
				s.cfgs[m] = cfg
				s.telemMu.Unlock()
				select {
				case s.cfgRespCh <- cfgResp{motor: m, cfg: cfg}:
				default:
				}
			}
		}
	}
}
