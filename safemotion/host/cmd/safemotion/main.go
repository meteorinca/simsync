package main

import (
	"flag"
	"fmt"
	"log"
	"net/http"
	"os"
	"os/signal"
	"sync"
	"syscall"
	"time"

	"safemotion/internal/autocal"
	"safemotion/internal/protocol"
	"safemotion/internal/telemetry"
	"safemotion/internal/transport"
	"safemotion/internal/washout"
	"safemotion/internal/web"
)

type appRuntime struct {
	mu           sync.RWMutex
	driveEnabled bool
	lastFrame    telemetry.Frame
	lastFrameAt  time.Time
	udpCount     uint64
}

func (a *appRuntime) DriveEnabled() bool {
	a.mu.RLock()
	defer a.mu.RUnlock()
	return a.driveEnabled
}

func (a *appRuntime) SetDriveEnabled(on bool) {
	a.mu.Lock()
	a.driveEnabled = on
	a.mu.Unlock()
}

func (a *appRuntime) LatestUDP() (telemetry.Frame, time.Time, uint64) {
	a.mu.RLock()
	defer a.mu.RUnlock()
	return a.lastFrame, a.lastFrameAt, a.udpCount
}

func (a *appRuntime) OnUDP(f telemetry.Frame) {
	a.mu.Lock()
	a.lastFrame = f
	a.lastFrameAt = time.Now()
	a.udpCount++
	a.mu.Unlock()
}

func main() {
	portFlag := flag.String("port", "", "ESP32-S3 USB-C COM port (auto-detected if empty)")
	udpPort := flag.Int("udp", 20777, "Dirt Rally 2.0 UDP port")
	httpAddr := flag.String("http", "127.0.0.1:7090", "Web UI bind address")
	simMode := flag.Bool("sim", false, "Run with built-in virtual ESP32-S3 + Arduino physics simulator (no hardware required)")
	flag.Parse()

	var ctrl transport.Controller
	if *simMode {
		log.Println("Starting in --sim mode (Virtual ESP32-S3 + Arduino Pot Bridge + Limit Switches)")
		ctrl = transport.NewSimController()
	} else {
		pName, err := transport.AutoDetectPort(*portFlag)
		if err != nil {
			log.Fatalf("ESP32-S3 USB-C port not found (%v). Use --port COMx or --sim to test without hardware.", err)
		}
		sc, err := transport.OpenSerial(pName)
		if err != nil {
			log.Fatalf("Failed to open %s: %v", pName, err)
		}
		ctrl = sc
		log.Printf("Connected to ESP32-S3 on %s", pName)
	}
	defer func() {
		_ = ctrl.EnableMask(0, false)
		_ = ctrl.Close()
	}()

	wash := washout.NewEngine(250.0, washout.DefaultConfig())
	cal := autocal.New(ctrl)
	app := &appRuntime{}

	// Start Dirt Rally 2.0 UDP listener
	udpListener := telemetry.NewListener(*udpPort)
	go func() {
		log.Printf("Listening for Dirt Rally 2.0 UDP telemetry on :%d", *udpPort)
		if err := udpListener.Run(app.OnUDP); err != nil {
			log.Printf("UDP listener error: %v", err)
		}
	}()
	defer udpListener.Stop()

	// 250 Hz motion cueing loop (active ONLY when Drive Mode is explicitly enabled and AutoCal is idle)
	stopMotion := make(chan struct{})
	go func() {
		ticker := time.NewTicker(4 * time.Millisecond)
		defer ticker.Stop()
		wasDriving := false

		for {
			select {
			case <-stopMotion:
				return
			case <-ticker.C:
				if !app.DriveEnabled() || cal.IsRunning() {
					if wasDriving {
						_ = ctrl.EnableMask(0, false)
						wash.Reset()
						wasDriving = false
					}
					continue
				}

				if !wasDriving {
					// Enable active DOF motors cleanly from current position
					dof := wash.Config().DOFMode
					mask := uint8(0x03)
					if dof == 3 {
						mask = 0x07
					}
					_ = ctrl.EnableMask(mask, true)
					wasDriving = true
				}

				f, at, _ := app.LatestUDP()
				var in washout.Input
				if !at.IsZero() && time.Since(at) < 400*time.Millisecond {
					in = washout.Input{
						SurgeG:  f.SurgeG,
						SwayG:   f.SwayG,
						HeaveG:  f.HeaveG,
						Pitch:   f.Pitch,
						Roll:    f.Roll,
						SuspAvg: f.SuspAvg,
						SuspLR:  f.SuspLR,
						SuspFB:  f.SuspFB,
						YawSlip: f.YawSlip,
					}
				}
				cfgs := [protocol.NumMotors]protocol.MotorConfig{
					ctrl.CachedConfig(0),
					ctrl.CachedConfig(1),
					ctrl.CachedConfig(2),
				}
				targets := wash.Step(in, cfgs)
				_ = ctrl.SetTargets(targets)
			}
		}
	}()
	defer close(stopMotion)

	// Start HTTP/WebSocket UI
	srv := web.NewServer(ctrl, cal, wash, app)
	httpServer := &http.Server{Addr: *httpAddr, Handler: srv.Handler()}
	go func() {
		log.Printf("SafeMotion Webapp running at http://%s", *httpAddr)
		if err := httpServer.ListenAndServe(); err != nil && err != http.ErrServerClosed {
			log.Fatalf("HTTP server error: %v", err)
		}
	}()

	sigCh := make(chan os.Signal, 1)
	signal.Notify(sigCh, os.Interrupt, syscall.SIGTERM)
	<-sigCh
	fmt.Println("\nShutting down safely — disabling all motors...")
	cal.Abort()
	_ = ctrl.EnableMask(0, false)
}
