// Package frame schedules fixed physics ticks on the browser animation loop.
package frame

import "math"

// WithPhysics limits catch-up work so a slow update cannot starve rendering or input.
func WithPhysics(update func(float64), draw func(float64, float64, float64)) (onFrame func(float64, float64, float64)) {
	const tick float64 = 1.0 / 60
	var elapsed float64 = tick
	onFrame = func(dt, width, height float64) {
		elapsed += dt
		if elapsed >= tick {
			update(tick)
			elapsed = math.Mod(elapsed, tick)
		}
		draw(dt, width, height)
	}
	return
}
