package arm

import (
	"context"
	"math"
	"testing"
)

func TestSetPercentOpenRejectsOutOfRange(t *testing.T) {
	g := &frankaGripper{}
	for _, v := range []float64{-0.1, 1.1, math.NaN()} {
		if err := g.SetPercentOpen(context.Background(), v, nil); err == nil {
			t.Fatalf("SetPercentOpen(%v) returned nil error", v)
		}
	}
}

func TestGripperProperties(t *testing.T) {
	props, err := (&frankaGripper{}).Properties(context.Background(), nil)
	if err != nil || !props.PercentOpenSupported {
		t.Fatalf("Properties() = %+v, %v", props, err)
	}
}
