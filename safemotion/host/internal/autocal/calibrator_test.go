package autocal

import (
	"testing"
	"time"

	"safemotion/internal/transport"
)

func TestFullAutoCalibrationOnSimulatedRig(t *testing.T) {
	sim := transport.NewSimController()
	defer sim.Close()

	// Wait a moment for simulator telemetry to warm up
	time.Sleep(40 * time.Millisecond)

	cal := New(sim)
	opts := DefaultOptions(2)
	opts.FastSim = true

	if err := cal.Start(opts); err != nil {
		t.Fatalf("failed to start calibration: %v", err)
	}

	deadline := time.Now().Add(75 * time.Second)
	for time.Now().Before(deadline) {
		st := cal.Status()
		if !st.Running {
			if st.Error != "" {
				t.Fatalf("calibration failed at phase %s: %s\nLogs:\n%v", st.Phase, st.Error, st.Logs)
			}
			if len(st.Results) != 2 {
				t.Fatalf("expected 2 motor results, got %d", len(st.Results))
			}

			r0 := st.Results[0]
			r1 := st.Results[1]

			// Verify M1 normal polarity & M2 inverted polarity auto-detection!
			if r0.Config.InvertDir != 0 {
				t.Fatalf("expected M1 InvertDir=0, got %d", r0.Config.InvertDir)
			}
			if r1.Config.InvertDir != 1 {
				t.Fatalf("expected M2 InvertDir=1 (auto-detected!), got %d", r1.Config.InvertDir)
			}

			// Verify accurate limit switch discovery (M1 ~430..3650, M2 ~490..3580)
			if r0.Config.HardMinPot < 400 || r0.Config.HardMinPot > 460 ||
				r0.Config.HardMaxPot < 3620 || r0.Config.HardMaxPot > 3680 {
				t.Fatalf("M1 limits out of expected range: %d..%d", r0.Config.HardMinPot, r0.Config.HardMaxPot)
			}
			if r1.Config.HardMinPot < 460 || r1.Config.HardMinPot > 520 ||
				r1.Config.HardMaxPot < 3550 || r1.Config.HardMaxPot > 3610 {
				t.Fatalf("M2 limits out of expected range: %d..%d", r1.Config.HardMinPot, r1.Config.HardMaxPot)
			}

			// Verify calibrated PD & filters are sane and vibration is low
			for _, r := range st.Results {
				if r.Config.Calibrated != 1 {
					t.Fatalf("M%d not marked calibrated", r.Motor+1)
				}
				if r.Config.Kp < 0.8 || r.Config.LPFHz < 15 || r.Config.HPFHz < 0.5 {
					t.Fatalf("M%d unexpected PD/filter config: %+v", r.Motor+1, r.Config)
				}
				t.Logf("M%d calibrated cleanly: %s", r.Motor+1, r.Summary)
			}
			return
		}
		time.Sleep(50 * time.Millisecond)
	}
	t.Fatalf("auto-calibration timed out; last status: %+v", cal.Status())
}
