package frame

import "testing"

func TestSlowFrameDoesNotCreateUpdateBacklog(t *testing.T) {
	var updates, draws int
	var frame func(float64, float64, float64) = WithPhysics(func(dt float64) {
		if dt != 1.0/60 {
			t.Fatalf("unexpected physics step %v", dt)
		}
		updates++
	}, func(_, _, _ float64) { draws++ })
	for _, dt := range []float64{0, 1.0 / 120, 1.0 / 120, 2, 1.0 / 60} {
		frame(dt, 800, 500)
	}
	if updates != 4 || draws != 5 {
		t.Fatalf("got %d updates and %d draws", updates, draws)
	}
}
