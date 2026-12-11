package protocol

import (
	"encoding/binary"
	"math"
	"testing"
)

func TestMotorConfigRoundTrip(t *testing.T) {
	in := DefaultMotorConfig()
	in.Kp = 2.75
	in.Kd = 0.042
	in.LPFHz = 38.5
	in.HPFHz = 3.2
	in.DLPFHz = 28.0
	in.PWMMin = 62
	in.PWMMax = 650
	in.Deadzone = 8
	in.HardMinPot = 412
	in.HardMaxPot = 3680
	in.SoftMinPot = 580
	in.SoftMaxPot = 3510
	in.CenterPot = 2045
	in.InvertDir = 1
	in.Calibrated = 1

	raw := EncodeMotorConfig(in)
	if len(raw) != MotorCfgSize {
		t.Fatalf("expected %d bytes, got %d", MotorCfgSize, len(raw))
	}
	out, err := DecodeMotorConfig(raw)
	if err != nil {
		t.Fatalf("decode failed: %v", err)
	}
	if math.Abs(float64(out.Kp-in.Kp)) > 1e-5 ||
		math.Abs(float64(out.Kd-in.Kd)) > 1e-5 ||
		out.HardMinPot != in.HardMinPot ||
		out.HardMaxPot != in.HardMaxPot ||
		out.InvertDir != in.InvertDir ||
		out.Calibrated != in.Calibrated {
		t.Fatalf("roundtrip mismatch: got %+v want %+v", out, in)
	}
}

func TestFrameCRC(t *testing.T) {
	payload := []byte{1, 2, 3, 4}
	frame := EncodeFrame(CmdPing, payload)
	if frame[0] != Sync0 || frame[1] != Sync1 || frame[2] != CmdPing || frame[3] != 4 {
		t.Fatalf("bad header: %x", frame[:4])
	}
	gotCRC := binary.LittleEndian.Uint16(frame[8:10])
	wantCRC := CRC16(frame[2:8])
	if gotCRC != wantCRC {
		t.Fatalf("CRC mismatch: got 0x%04x want 0x%04x", gotCRC, wantCRC)
	}
}
