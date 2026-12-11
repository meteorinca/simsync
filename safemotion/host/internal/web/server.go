package web

import (
	_ "embed"
	"encoding/json"
	"net/http"
	"sync"
	"time"

	"github.com/gorilla/websocket"

	"safemotion/internal/autocal"
	"safemotion/internal/protocol"
	"safemotion/internal/telemetry"
	"safemotion/internal/transport"
	"safemotion/internal/washout"
)

//go:embed index.html
var indexHTML []byte

type AppState interface {
	DriveEnabled() bool
	SetDriveEnabled(on bool)
	LatestUDP() (telemetry.Frame, time.Time, uint64)
}

type Server struct {
	ctrl    transport.Controller
	cal     *autocal.Calibrator
	wash    *washout.Engine
	app     AppState
	upgrader websocket.Upgrader
	mu      sync.Mutex
}

func NewServer(ctrl transport.Controller, cal *autocal.Calibrator, wash *washout.Engine, app AppState) *Server {
	return &Server{
		ctrl: ctrl,
		cal:  cal,
		wash: wash,
		app:  app,
		upgrader: websocket.Upgrader{
			CheckOrigin: func(r *http.Request) bool { return true },
		},
	}
}

func (s *Server) Handler() http.Handler {
	mux := http.NewServeMux()
	mux.HandleFunc("/", s.handleIndex)
	mux.HandleFunc("/ws", s.handleWS)
	mux.HandleFunc("/api/estop", s.handleEStop)
	mux.HandleFunc("/api/clear-faults", s.handleClearFaults)
	mux.HandleFunc("/api/enable", s.handleEnable)
	mux.HandleFunc("/api/nudge", s.handleNudge)
	mux.HandleFunc("/api/backoff", s.handleBackoff)
	mux.HandleFunc("/api/motor-config", s.handleMotorConfig)
	mux.HandleFunc("/api/save-nvs", s.handleSaveNVS)
	mux.HandleFunc("/api/dof", s.handleDOF)
	mux.HandleFunc("/api/drive", s.handleDrive)
	mux.HandleFunc("/api/washout", s.handleWashout)
	mux.HandleFunc("/api/autocal/start", s.handleAutoCalStart)
	mux.HandleFunc("/api/autocal/abort", s.handleAutoCalAbort)
	return mux
}

func (s *Server) handleIndex(w http.ResponseWriter, r *http.Request) {
	w.Header().Set("Content-Type", "text/html; charset=utf-8")
	_, _ = w.Write(indexHTML)
}

func writeJSON(w http.ResponseWriter, v any) {
	w.Header().Set("Content-Type", "application/json")
	_ = json.NewEncoder(w).Encode(v)
}

func (s *Server) handleEStop(w http.ResponseWriter, r *http.Request) {
	s.app.SetDriveEnabled(false)
	s.cal.Abort()
	_ = s.ctrl.EStop()
	writeJSON(w, map[string]any{"ok": true})
}

func (s *Server) handleClearFaults(w http.ResponseWriter, r *http.Request) {
	_ = s.ctrl.ClearFaults()
	writeJSON(w, map[string]any{"ok": true})
}

func (s *Server) handleEnable(w http.ResponseWriter, r *http.Request) {
	var req struct {
		Mask uint8 `json:"mask"`
		Hold bool  `json:"hold"`
	}
	if err := json.NewDecoder(r.Body).Decode(&req); err != nil {
		http.Error(w, err.Error(), 400)
		return
	}
	if req.Mask == 0 {
		s.app.SetDriveEnabled(false)
	}
	if err := s.ctrl.EnableMask(req.Mask, req.Hold); err != nil {
		http.Error(w, err.Error(), 500)
		return
	}
	writeJSON(w, map[string]any{"ok": true})
}

func (s *Server) handleNudge(w http.ResponseWriter, r *http.Request) {
	var req struct {
		Motor uint8 `json:"motor"`
		Delta int   `json:"delta"`
	}
	if err := json.NewDecoder(r.Body).Decode(&req); err != nil {
		http.Error(w, err.Error(), 400)
		return
	}
	if req.Motor >= protocol.NumMotors {
		http.Error(w, "invalid motor", 400)
		return
	}
	if req.Delta > 200 {
		req.Delta = 200
	}
	if req.Delta < -200 {
		req.Delta = -200
	}
	t, _ := s.ctrl.LatestTelemetry()
	var targets [protocol.NumMotors]uint16
	for i := 0; i < protocol.NumMotors; i++ {
		targets[i] = t.Motors[i].Target
	}
	cfg := s.ctrl.CachedConfig(req.Motor)
	next := int(t.Motors[req.Motor].Target) + req.Delta
	if next < int(cfg.SoftMinPot) {
		next = int(cfg.SoftMinPot)
	}
	if next > int(cfg.SoftMaxPot) {
		next = int(cfg.SoftMaxPot)
	}
	targets[req.Motor] = uint16(next)
	_ = s.ctrl.SetTargets(targets)
	writeJSON(w, map[string]any{"ok": true, "target": next})
}

func (s *Server) handleBackoff(w http.ResponseWriter, r *http.Request) {
	var req struct {
		Motor uint8 `json:"motor"`
	}
	if err := json.NewDecoder(r.Body).Decode(&req); err != nil {
		http.Error(w, err.Error(), 400)
		return
	}
	_ = s.ctrl.BackoffLimit(req.Motor, 95, 250)
	writeJSON(w, map[string]any{"ok": true})
}

func (s *Server) handleMotorConfig(w http.ResponseWriter, r *http.Request) {
	if r.Method == http.MethodGet {
		cfgs := [protocol.NumMotors]protocol.MotorConfig{
			s.ctrl.CachedConfig(0),
			s.ctrl.CachedConfig(1),
			s.ctrl.CachedConfig(2),
		}
		writeJSON(w, cfgs)
		return
	}
	var req struct {
		Motor  uint8                `json:"motor"`
		Config protocol.MotorConfig `json:"config"`
	}
	if err := json.NewDecoder(r.Body).Decode(&req); err != nil {
		http.Error(w, err.Error(), 400)
		return
	}
	if err := s.ctrl.SetMotorConfig(req.Motor, req.Config); err != nil {
		http.Error(w, err.Error(), 500)
		return
	}
	writeJSON(w, map[string]any{"ok": true})
}

func (s *Server) handleSaveNVS(w http.ResponseWriter, r *http.Request) {
	_ = s.ctrl.SaveNVS()
	writeJSON(w, map[string]any{"ok": true})
}

func (s *Server) handleDOF(w http.ResponseWriter, r *http.Request) {
	var req struct {
		DOF uint8 `json:"dof"`
	}
	if err := json.NewDecoder(r.Body).Decode(&req); err != nil {
		http.Error(w, err.Error(), 400)
		return
	}
	_ = s.ctrl.SetDOF(req.DOF)
	wcfg := s.wash.Config()
	wcfg.DOFMode = int(req.DOF)
	s.wash.SetConfig(wcfg)
	writeJSON(w, map[string]any{"ok": true})
}

func (s *Server) handleDrive(w http.ResponseWriter, r *http.Request) {
	var req struct {
		Enabled bool `json:"enabled"`
	}
	if err := json.NewDecoder(r.Body).Decode(&req); err != nil {
		http.Error(w, err.Error(), 400)
		return
	}
	if req.Enabled && s.cal.IsRunning() {
		http.Error(w, "cannot enable drive mode during auto-calibration", 409)
		return
	}
	s.app.SetDriveEnabled(req.Enabled)
	writeJSON(w, map[string]any{"ok": true, "drive_enabled": s.app.DriveEnabled()})
}

func (s *Server) handleWashout(w http.ResponseWriter, r *http.Request) {
	if r.Method == http.MethodGet {
		writeJSON(w, s.wash.Config())
		return
	}
	var cfg washout.Config
	if err := json.NewDecoder(r.Body).Decode(&cfg); err != nil {
		http.Error(w, err.Error(), 400)
		return
	}
	s.wash.SetConfig(cfg)
	writeJSON(w, map[string]any{"ok": true})
}

func (s *Server) handleAutoCalStart(w http.ResponseWriter, r *http.Request) {
	var opts autocal.Options
	_ = json.NewDecoder(r.Body).Decode(&opts)
	s.app.SetDriveEnabled(false)
	if err := s.cal.Start(opts); err != nil {
		http.Error(w, err.Error(), 409)
		return
	}
	writeJSON(w, map[string]any{"ok": true})
}

func (s *Server) handleAutoCalAbort(w http.ResponseWriter, r *http.Request) {
	s.cal.Abort()
	writeJSON(w, map[string]any{"ok": true})
}

type wsPayload struct {
	Port          string                                `json:"port"`
	Connected     bool                                  `json:"connected"`
	Simulated     bool                                  `json:"simulated"`
	DriveEnabled  bool                                  `json:"drive_enabled"`
	FaultText     string                                `json:"fault_text"`
	Telemetry     protocol.Telemetry                    `json:"telemetry"`
	Configs       [protocol.NumMotors]protocol.MotorConfig `json:"configs"`
	AutoCal       autocal.Status                        `json:"autocal"`
	UDPPackets    uint64                                `json:"udp_packets"`
	UDPActive     bool                                  `json:"udp_active"`
	SurgeG        float64                               `json:"surge_g"`
	SwayG         float64                               `json:"sway_g"`
	HeaveG        float64                               `json:"heave_g"`
	SpeedKmh      float64                               `json:"speed_kmh"`
}

func (s *Server) handleWS(w http.ResponseWriter, r *http.Request) {
	conn, err := s.upgrader.Upgrade(w, r, nil)
	if err != nil {
		return
	}
	defer conn.Close()

	ticker := time.NewTicker(33 * time.Millisecond) // ~30 fps live telemetry to browser
	defer ticker.Stop()

	for range ticker.C {
		telem, _ := s.ctrl.LatestTelemetry()
		udpFrame, udpAt, udpCnt := s.app.LatestUDP()
		msg := wsPayload{
			Port:         s.ctrl.PortName(),
			Connected:    s.ctrl.IsConnected(),
			Simulated:    s.ctrl.IsSimulated(),
			DriveEnabled: s.app.DriveEnabled(),
			FaultText:    protocol.FormatFaultsString(telem.GlobalFaults),
			Telemetry:    telem,
			Configs: [protocol.NumMotors]protocol.MotorConfig{
				s.ctrl.CachedConfig(0),
				s.ctrl.CachedConfig(1),
				s.ctrl.CachedConfig(2),
			},
			AutoCal:    s.cal.Status(),
			UDPPackets: udpCnt,
			UDPActive:  !udpAt.IsZero() && time.Since(udpAt) < 500*time.Millisecond,
			SurgeG:     udpFrame.SurgeG,
			SwayG:      udpFrame.SwayG,
			HeaveG:     udpFrame.HeaveG,
			SpeedKmh:   udpFrame.Speed * 3.6,
		}
		if err := conn.WriteJSON(msg); err != nil {
			return
		}
	}
}
