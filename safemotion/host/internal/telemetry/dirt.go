package telemetry

import (
	"encoding/binary"
	"math"
	"net"
	"time"
)

// Frame holds one parsed Dirt Rally 2.0 (extradata=3, 264B or 256B) UDP packet.
type Frame struct {
	Timestamp time.Time
	Speed     float64
	RPM       float64
	Gear      int
	SurgeG    float64
	SwayG     float64
	HeaveG    float64
	Pitch     float64
	Roll      float64
	SuspLR    float64
	SuspFB    float64
	SuspAvg   float64
	YawSlip   float64
}

type Listener struct {
	port     int
	conn     *net.UDPConn
	prevVelY float64
	prevTime time.Time
	hasPrev  bool
}

func NewListener(port int) *Listener { return &Listener{port: port} }

func (l *Listener) Run(onFrame func(Frame)) error {
	addr := &net.UDPAddr{Port: l.port, IP: net.IPv4zero}
	conn, err := net.ListenUDP("udp", addr)
	if err != nil {
		return err
	}
	l.conn = conn
	defer conn.Close()

	var buf [512]byte
	for {
		n, _, err := conn.ReadFromUDP(buf[:])
		if err != nil {
			return nil
		}
		if n < 256 {
			continue
		}
		onFrame(l.parseCodemasters(buf[:n]))
	}
}

func (l *Listener) Stop() {
	if l.conn != nil {
		_ = l.conn.Close()
	}
}

func readF32(b []byte, idx int) float64 {
	off := idx * 4
	if off+4 > len(b) {
		return 0
	}
	v := float64(math.Float32frombits(binary.LittleEndian.Uint32(b[off : off+4])))
	if math.IsNaN(v) || math.IsInf(v, 0) {
		return 0
	}
	return v
}

func clamp(v, lo, hi float64) float64 {
	if v < lo {
		return lo
	}
	if v > hi {
		return hi
	}
	return v
}

func (l *Listener) parseCodemasters(b []byte) Frame {
	now := time.Now()
	velX := readF32(b, 8)
	velY := readF32(b, 9)
	velZ := readF32(b, 10)
	rollX := readF32(b, 11)
	rollY := readF32(b, 12)
	rollZ := readF32(b, 13)
	fwdX := readF32(b, 14)
	fwdY := readF32(b, 15)
	fwdZ := readF32(b, 16)

	pitch := math.Asin(clamp(fwdY, -1, 1))
	roll := math.Asin(clamp(rollY, -1, 1))

	heaveG := 0.0
	if l.hasPrev {
		dt := now.Sub(l.prevTime).Seconds()
		if dt > 0.001 && dt < 0.2 {
			heaveG = ((velY - l.prevVelY) / dt) / 9.81
		}
	}
	l.prevVelY = velY
	l.prevTime = now
	l.hasPrev = true

	suspVelRL := readF32(b, 21)
	suspVelRR := readF32(b, 22)
	suspVelFL := readF32(b, 23)
	suspVelFR := readF32(b, 24)

	latVel := velX*rollX + velY*rollY + velZ*rollZ
	fwdVel := velX*fwdX + velY*fwdY + velZ*fwdZ
	speed := math.Sqrt(velX*velX + velY*velY + velZ*velZ)
	yawSlip := 0.0
	if speed > 3.0 {
		yawSlip = math.Atan2(latVel, math.Abs(fwdVel)+1.0)
	}

	return Frame{
		Timestamp: now,
		Speed:     speed,
		RPM:       readF32(b, 37) * 10.0,
		Gear:      int(math.Round(readF32(b, 33))),
		SwayG:     readF32(b, 34),
		SurgeG:    readF32(b, 35),
		HeaveG:    heaveG,
		Pitch:     pitch,
		Roll:      roll,
		SuspAvg:   (suspVelRL + suspVelRR + suspVelFL + suspVelFR) * 0.25,
		SuspLR:    ((suspVelFL + suspVelRL) - (suspVelFR + suspVelRR)) * 0.5,
		SuspFB:    ((suspVelFL + suspVelFR) - (suspVelRL + suspVelRR)) * 0.5,
		YawSlip:   yawSlip,
	}
}
